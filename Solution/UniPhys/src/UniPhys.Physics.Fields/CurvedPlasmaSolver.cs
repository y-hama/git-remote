using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>領域の端での扱い。</summary>
public enum CurvedEdge
{
    /// <summary>反対側の端とつながる。</summary>
    Periodic,
    /// <summary>外へ流れ出る。外からは入らない。</summary>
    Outflow,
    /// <summary>回転の軸。軸の向こう側は、同じ値を裏返したもの。</summary>
    Axis,
    /// <summary>初めの値のまま変えない。</summary>
    Fixed,
}

/// <summary>計算する範囲。座標は CurvedSpace の (1, 2, 3)。</summary>
/// <param name="Low">範囲の始まり。</param>
/// <param name="High">範囲の終わり。</param>
public sealed record CurvedGrid(int First, int Second, int Third, Vector3D Low, Vector3D High, (CurvedEdge Low, CurvedEdge High) FirstEdges, (CurvedEdge Low, CurvedEdge High) SecondEdges)
{
    public Vector3D Spacing => new((High.X - Low.X) / First, (High.Y - Low.Y) / Second, (High.Z - Low.Z) / Third);
    public int Count => First * Second * Third;

    /// <summary>格子の中心の座標。</summary>
    public Vector3D Center(int i, int j, int k) => Low + new Vector3D((i + 0.5) * Spacing.X, (j + 0.5) * Spacing.Y, (k + 0.5) * Spacing.Z);
}

/// <summary>曲がった時空の中の、磁場を持つ気体のある点の状態。</summary>
/// <param name="Density">気体とともに動く人が測った、静止質量の密度。</param>
/// <param name="Energy">同じ人が測った、熱のエネルギーの密度。</param>
/// <param name="Velocity">座標の3つの向きの、4元速度から空間の流れの分を除いたもの（ローレンツ因子 × 静止している人から見た速度）。</param>
/// <param name="Magnetic">磁場の成分 *F^{it}。</param>
public readonly record struct CurvedPlasmaState(double Density, double Energy, Vector3D Velocity, Vector3D Magnetic);

/// <summary>
/// 決まった曲がった時空の中で、磁場を持つ気体の運動を解く（一般相対論的な理想 MHD）。
/// 質量、エネルギー、角運動量は、格子の間の流れの差で進めるので、端から出入りした分のほかは変わらない。磁場の湧き出しは増えない（flux-CT）。
/// </summary>
/// <remarks>
/// 流れは HLL 法、空間は制限付きの2次、時間は中点法。気体の重さが時空を曲げる効果は含まない。
/// 真空は扱えないので、密度と熱に下限を置く。下限で足した質量は Added で数える。
/// </remarks>
public sealed class CurvedPlasmaSolver : IDisposable
{
    private const int parts = 8, ghost = 2;
    /// <summary>1つの場所の計量の値の数。共変成分10、反変成分10、体積。</summary>
    private const int metricParts = 21;

    private readonly CurvedGrid grid;
    private readonly Accelerator accelerator;
    private readonly CurvedShape shape;
    private readonly int blocks, columns, edges;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> now, middle, held, flux, corrected, geometry, speed, added;
    private readonly Action<Index1D, CurvedShape, ArrayView<float>, ArrayView<float>, ArrayView<float>> hold;
    private readonly Action<Index1D, CurvedShape, ArrayView<float>> fillFirst, fillSecond;
    private readonly Action<Index1D, CurvedShape, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>> pass;
    private readonly Action<Index1D, CurvedShape, ArrayView<float>, ArrayView<float>> turn;
    private readonly Action<Index1D, CurvedShape, CurvedUpdate, float> advance;

    /// <param name="heatRatio">比熱比 γ。</param>
    /// <param name="start">初めの状態。引数は座標。potential を渡した時は、磁場の値は使わない。</param>
    /// <param name="potential">ベクトルポテンシャルの3つめの成分 A₃。引数は座標 (1, 2)。磁力線が (1, 2) の面の中にある磁場を、湧き出しなしに作る。</param>
    /// <param name="floor">密度の下限。引数は座標 1。熱のエネルギーの下限は、その 1/100 倍。</param>
    public CurvedPlasmaSolver(Accelerator accelerator, CurvedSpace space, CurvedGrid grid, Func<Vector3D, CurvedPlasmaState> start, double heatRatio = 4.0 / 3,
        Func<double, double, double>? potential = null, Func<double, double>? floor = null)
    {
        (this.accelerator, this.grid) = (accelerator, grid);
        var block = accelerator.AcceleratorType == AcceleratorType.CPU ? 128 : 1;
        var (n1, n2, n3) = (grid.First + 2 * ghost, grid.Second + 2 * ghost, grid.Third);
        var h = grid.Spacing;
        shape = new()
        {
            First = n1, Second = n2, Third = n3, Block = block, HeatRatio = (float)heatRatio, H1 = (float)h.X, H2 = (float)h.Y, H3 = (float)h.Z,
            EdgeA = (int)grid.FirstEdges.Low, EdgeB = (int)grid.FirstEdges.High, EdgeC = (int)grid.SecondEdges.Low, EdgeD = (int)grid.SecondEdges.High,
        };
        (blocks, columns, edges) = ((shape.Count + block - 1) / block, n2 * n3, n1 * n3);
        geometry = accelerator.Allocate1D(Measure(space, n1, n2, floor ?? (_ => 1e-6)));

        var p = new float[parts * shape.Count];
        for (var k = 0; k < n3; k++)
            for (var j = 0; j < n2; j++)
                for (var i = 0; i < n1; i++)
                {
                    var at = grid.Center(i - ghost, j - ghost, k);
                    // 端の外側にも初めの値を入れ、変えない端で使う。
                    var s = start(at);
                    var field = s.Magnetic;
                    if (potential is not null)
                    {
                        double A(int di, int dj) => potential(grid.Low.X + (i - ghost + di) * h.X, grid.Low.Y + (j - ghost + dj) * h.Y);
                        // 磁場の湧き出しを、流れの式と同じ「角で測る差」で 0 にする。
                        var volume = CurvedSpace.Invert(space.At(at.X, at.Y)).Volume;
                        field = volume > 0 ? new((A(0, 1) - A(0, 0) + A(1, 1) - A(1, 0)) / (-2 * h.Y * volume), (A(1, 0) - A(0, 0) + A(1, 1) - A(0, 1)) / (2 * h.X * volume), 0) : Vector3D.Zero;
                    }
                    double[] values = [s.Density, s.Energy, s.Velocity.X, s.Velocity.Y, s.Velocity.Z, field.X, field.Y, field.Z];
                    for (var q = 0; q < parts; q++)
                        p[q * shape.Count + shape.Index(i, j, k)] = (float)values[q];
                }
        (now, middle) = (accelerator.Allocate1D(p), accelerator.Allocate1D(p));
        held = accelerator.Allocate1D<float>(parts * shape.Count);
        (flux, corrected) = (accelerator.Allocate1D<float>(3 * parts * shape.Count), accelerator.Allocate1D<float>(3 * parts * shape.Count));
        (speed, added) = (accelerator.Allocate1D<float>(blocks), accelerator.Allocate1D<float>(blocks));
        hold = accelerator.LoadAutoGroupedStreamKernel<Index1D, CurvedShape, ArrayView<float>, ArrayView<float>, ArrayView<float>>(Hold);
        fillFirst = accelerator.LoadAutoGroupedStreamKernel<Index1D, CurvedShape, ArrayView<float>>(FillFirst);
        fillSecond = accelerator.LoadAutoGroupedStreamKernel<Index1D, CurvedShape, ArrayView<float>>(FillSecond);
        pass = accelerator.LoadAutoGroupedStreamKernel<Index1D, CurvedShape, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>>(Pass);
        turn = accelerator.LoadAutoGroupedStreamKernel<Index1D, CurvedShape, ArrayView<float>, ArrayView<float>>(Turn);
        advance = accelerator.LoadAutoGroupedStreamKernel<Index1D, CurvedShape, CurvedUpdate, float>(Advance);
        Fill(now);
    }

    public CurvedGrid Grid => grid;
    public double Time { get; private set; }
    public int Steps { get; private set; }
    /// <summary>密度の下限を保つために足した質量。</summary>
    public double Added { get; private set; }

    /// <summary>計量の表。格子の中心、手前の面 1、手前の面 2 の3か所の値と、中心での勾配と下限。</summary>
    private float[] Measure(CurvedSpace space, int n1, int n2, Func<double, double> floor)
    {
        var cells = n1 * n2;
        var table = new float[(3 * metricParts + 21) * cells];
        var h = grid.Spacing;
        Parallel.For(0, cells, c =>
        {
            var (i, j) = (c % n1, c / n1);
            var center = grid.Center(i - ghost, j - ghost, 0);
            for (var place = 0; place < 3; place++)
            {
                var (x, y) = (center.X - (place == 1 ? h.X / 2 : 0), center.Y - (place == 2 ? h.Y / 2 : 0));
                var g = space.At(x, y);
                // 軸の上では体積が 0 になり、逆行列が無い。流れも 0 なので、隣の値で代える。
                var (inverse, volume) = CurvedSpace.Invert(g);
                var flat = !double.IsFinite(inverse[3, 3]) || Math.Abs(inverse[3, 3]) > 1e12;
                if (flat)
                    (g, volume) = (space.At(x, y + 1e-3 * h.Y), 0);
                if (flat)
                    inverse = CurvedSpace.Invert(g).Inverse;
                var part = 0;
                foreach (var m in (double[][,])[g, inverse])
                    for (var a = 0; a < 4; a++)
                        for (var b = a; b < 4; b++)
                            table[(place * metricParts + part++) * cells + c] = (float)m[a, b];
                table[(place * metricParts + 20) * cells + c] = (float)volume;
            }
            for (var axis = 0; axis < 2; axis++)
            {
                const double step = 1e-4;
                var (dx, dy) = axis == 0 ? (step, 0.0) : (0.0, step);
                var (a2, a1, b1, b2) = (space.At(center.X - 2 * dx, center.Y - 2 * dy), space.At(center.X - dx, center.Y - dy), space.At(center.X + dx, center.Y + dy), space.At(center.X + 2 * dx, center.Y + 2 * dy));
                var part = 0;
                for (var a = 0; a < 4; a++)
                    for (var b = a; b < 4; b++)
                        table[(3 * metricParts + 10 * axis + part++) * cells + c] = (float)((8 * (b1[a, b] - a1[a, b]) - (b2[a, b] - a2[a, b])) / (12 * step));
            }
            table[(3 * metricParts + 20) * cells + c] = (float)floor(center.X);
        });
        return table;
    }

    /// <summary>時刻 end まで進める。刻みは、最も速い波が格子の幅の courant 倍だけ進む時間。</summary>
    public void Advance(double end, double courant = 0.4)
    {
        while (Time < end)
        {
            // 初めの保存量を求め、半歩先の状態から1歩分の変化を求める（中点法）。
            hold(blocks, shape, now.View, geometry.View, held.View);
            pass(blocks, shape, now.View, geometry.View, flux.View, speed.View);
            var fastest = speed.GetAsArray1D().Max();
            if (!float.IsFinite(fastest))
                throw new InvalidOperationException("曲がった時空の気体の計算が発散しました。");
            var dt = Math.Min(courant / fastest, end - Time);
            Move(now, middle, dt / 2);
            pass(blocks, shape, middle.View, geometry.View, flux.View, speed.View);
            Move(middle, now, dt);
            Added += added.GetAsArray1D().Sum(v => (double)v) * grid.Spacing.X * grid.Spacing.Y * grid.Spacing.Z;
            Time = end - Time <= dt ? end : Time + dt;
            Steps++;
        }
    }

    private void Move(MemoryBuffer1D<float, Stride1D.Dense> from, MemoryBuffer1D<float, Stride1D.Dense> to, double dt)
    {
        turn(blocks, shape, flux.View, corrected.View);
        advance(blocks, shape, new(from.View, held.View, corrected.View, geometry.View, to.View, added.View), (float)dt);
        Fill(to);
        accelerator.Synchronize();
    }

    private void Fill(MemoryBuffer1D<float, Stride1D.Dense> state)
    {
        fillFirst(columns, shape, state.View);
        fillSecond(edges, shape, state.View);
    }

    /// <summary>格子の中心の状態。並びは、1つめの座標が最も速く変わる。</summary>
    public CurvedPlasmaState[] Read()
    {
        accelerator.Synchronize();
        var (p, n) = (now.GetAsArray1D(), shape.Count);
        return [.. from k in Enumerable.Range(0, grid.Third)
                   from j in Enumerable.Range(0, grid.Second)
                   from i in Enumerable.Range(0, grid.First)
                   let c = shape.Index(i + ghost, j + ghost, k)
                   select new CurvedPlasmaState(p[c], p[n + c], new(p[2 * n + c], p[3 * n + c], p[4 * n + c]), new(p[5 * n + c], p[6 * n + c], p[7 * n + c]))];
    }

    /// <summary>質量、エネルギー（静止質量の分を除く）、角運動量の合計と、磁場の湧き出しの最大 × 格子の幅 ÷ 磁場の最大。</summary>
    public (double Mass, double Energy, double Spin, double Divergence) Totals()
    {
        hold(blocks, shape, now.View, geometry.View, held.View);
        accelerator.Synchronize();
        var (u, n, h) = (held.GetAsArray1D(), shape.Count, grid.Spacing);
        double mass = 0, energy = 0, spin = 0, worst = 0, strongest = 1e-30;
        double Field(int part, int i, int j, int k) => u[part * n + shape.Index(i, j, (k + grid.Third) % grid.Third)];
        for (var k = 0; k < grid.Third; k++)
            for (var j = ghost; j < grid.Second + ghost; j++)
                for (var i = ghost; i < grid.First + ghost; i++)
                {
                    var c = shape.Index(i, j, k);
                    (mass, energy, spin) = (mass + u[c], energy - u[n + c], spin + u[4 * n + c]);
                    if (i == ghost || j == ghost)
                        continue;
                    // 格子の角で測った湧き出し。
                    double sum = 0;
                    for (var q = 0; q < 8; q++)
                    {
                        var (a, b, d) = (q & 1, q >> 1 & 1, q >> 2);
                        sum += ((1 - 2 * a) * Field(5, i - a, j - b, k - d) / h.X + (1 - 2 * b) * Field(6, i - a, j - b, k - d) / h.Y + (1 - 2 * d) * Field(7, i - a, j - b, k - d) / h.Z) / 4;
                    }
                    worst = Math.Max(worst, Math.Abs(sum));
                    strongest = Math.Max(strongest, Math.Abs(u[5 * n + c]) / h.X + Math.Abs(u[6 * n + c]) / h.Y);
                }
        var volume = h.X * h.Y * h.Z;
        return (mass * volume, energy * volume, spin * volume, worst / strongest);
    }

    /// <summary>1つめの座標の面 at を、外向きに通り過ぎる質量、エネルギー、角運動量の毎秒の量。</summary>
    public (double Mass, double Energy, double Spin) Passing(int at)
    {
        pass(blocks, shape, now.View, geometry.View, flux.View, speed.View);
        accelerator.Synchronize();
        var (f, n) = (flux.GetAsArray1D(), shape.Count);
        double Sum(int part) => (from k in Enumerable.Range(0, grid.Third) from j in Enumerable.Range(ghost, grid.Second) select (double)f[part * n + shape.Index(at + ghost, j, k)]).Sum() * grid.Spacing.Y * grid.Spacing.Z;
        return (Sum(0), -Sum(1), Sum(4));
    }

    public void Dispose()
    {
        foreach (var buffer in (IDisposable[])[now, middle, held, flux, corrected, geometry, speed, added])
            buffer.Dispose();
    }

    // ここから先はカーネル。

    private static CurvedMetric Metric(CurvedShape s, ArrayView<float> geometry, int place, int cell)
    {
        var (n, c) = (s.First * s.Second, cell % (s.First * s.Second));
        var from = place * metricParts * n + c;
        return new()
        {
            Down = new(geometry[from], geometry[from + n], geometry[from + 2 * n], geometry[from + 3 * n], geometry[from + 4 * n], geometry[from + 5 * n], geometry[from + 6 * n], geometry[from + 7 * n], geometry[from + 8 * n], geometry[from + 9 * n]),
            Up = new(geometry[from + 10 * n], geometry[from + 11 * n], geometry[from + 12 * n], geometry[from + 13 * n], geometry[from + 14 * n], geometry[from + 15 * n], geometry[from + 16 * n], geometry[from + 17 * n], geometry[from + 18 * n], geometry[from + 19 * n]),
            Volume = geometry[from + 20 * n],
        };
    }

    private static CurvedCell Load(ArrayView<float> p, int n, int i) =>
        new(p[i], p[n + i], p[2 * n + i], p[3 * n + i], p[4 * n + i], p[5 * n + i], p[6 * n + i], p[7 * n + i]);

    private static void Save(ArrayView<float> p, int n, int i, CurvedCell c)
    {
        p[i] = c.Mass;
        p[n + i] = c.Energy;
        p[2 * n + i] = c.V1;
        p[3 * n + i] = c.V2;
        p[4 * n + i] = c.V3;
        p[5 * n + i] = c.B1;
        p[6 * n + i] = c.B2;
        p[7 * n + i] = c.B3;
    }

    /// <summary>4元速度と、それに垂直な磁場の4元ベクトル。</summary>
    private static CurvedMotion Motion(CurvedMetric g, CurvedCell c)
    {
        var inner = g.Down.Eleven * c.V1 * c.V1 + g.Down.TwentyTwo * c.V2 * c.V2 + g.Down.ThirtyThree * c.V3 * c.V3
            + 2 * (g.Down.Twelve * c.V1 * c.V2 + g.Down.Thirteen * c.V1 * c.V3 + g.Down.TwentyThree * c.V2 * c.V3);
        var gamma = XMath.Sqrt(1 + XMath.Max(0, inner));
        // 静止している人の時計と座標の時計の比 α。g^{tt} = −1/α²。
        var lapse = 1 / XMath.Sqrt(-g.Up.Zero);
        var u = new CurvedFour(gamma / lapse, c.V1 - gamma * lapse * g.Up.One, c.V2 - gamma * lapse * g.Up.Two, c.V3 - gamma * lapse * g.Up.Three);
        var down = g.Down.Times(u);
        var bt = c.B1 * down.A + c.B2 * down.B + c.B3 * down.C;
        var b = new CurvedFour(bt, (c.B1 + bt * u.A) / u.T, (c.B2 + bt * u.B) / u.T, (c.B3 + bt * u.C) / u.T);
        var bDown = g.Down.Times(b);
        return new() { U = u, Down = down, B = b, BDown = bDown, Square = XMath.Max(0, CurvedFour.Dot(b, bDown)) };
    }

    /// <summary>向き axis（0 は時間）の流れ。時間の向きの流れが、保存する量になる。</summary>
    private static CurvedCell Flow(float ratio, CurvedMetric g, CurvedCell c, CurvedMotion m, int axis)
    {
        var pressure = (ratio - 1) * c.Energy;
        var all = c.Mass + c.Energy + pressure + m.Square;
        var push = pressure + m.Square / 2;
        float u = m.U.Part(axis), b = m.B.Part(axis);
        var mass = c.Mass * u;
        // T^axis_t + ρu^axis。静止質量の分を先に引き、丸めで失われにくくする。
        var bound = 1 + m.Down.T;
        var energy = mass * bound + (c.Energy + pressure + m.Square) * u * m.Down.T - b * m.BDown.T + (axis == 0 ? push : 0);
        return new CurvedCell(mass, energy,
            all * u * m.Down.A - b * m.BDown.A + (axis == 1 ? push : 0),
            all * u * m.Down.B - b * m.BDown.B + (axis == 2 ? push : 0),
            all * u * m.Down.C - b * m.BDown.C + (axis == 3 ? push : 0),
            m.B.A * u - b * m.U.A, m.B.B * u - b * m.U.B, m.B.C * u - b * m.U.C) * g.Volume;
    }

    private static void Hold(Index1D block, CurvedShape s, ArrayView<float> p, ArrayView<float> geometry, ArrayView<float> held)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
        {
            var g = Metric(s, geometry, 0, i);
            var c = Load(p, n, i);
            Save(held, n, i, Flow(s.HeatRatio, g, c, Motion(g, c), 0));
        }
    }

    /// <summary>1つめの座標の、端の外側の値を埋める。</summary>
    private static void FillFirst(Index1D at, CurvedShape s, ArrayView<float> p)
    {
        int j = at % s.Second, k = at / s.Second, last = s.First - ghost;
        for (var q = 0; q < parts; q++)
            for (var g = 0; g < ghost; g++)
            {
                var from = q * s.Count;
                if (s.EdgeA == (int)CurvedEdge.Periodic)
                    p[from + s.Index(g, j, k)] = p[from + s.Index(last - ghost + g, j, k)];
                else if (s.EdgeA == (int)CurvedEdge.Outflow)
                    p[from + s.Index(g, j, k)] = q == 2 ? XMath.Min(0, p[from + s.Index(ghost, j, k)]) : p[from + s.Index(ghost, j, k)];
                if (s.EdgeB == (int)CurvedEdge.Periodic)
                    p[from + s.Index(last + g, j, k)] = p[from + s.Index(ghost + g, j, k)];
                else if (s.EdgeB == (int)CurvedEdge.Outflow)
                    p[from + s.Index(last + g, j, k)] = q == 2 ? XMath.Max(0, p[from + s.Index(last - 1, j, k)]) : p[from + s.Index(last - 1, j, k)];
            }
    }

    private static void FillSecond(Index1D at, CurvedShape s, ArrayView<float> p)
    {
        int i = at % s.First, k = at / s.First, last = s.Second - ghost;
        for (var q = 0; q < parts; q++)
            for (var g = 0; g < ghost; g++)
            {
                var from = q * s.Count;
                // 軸を越えると、2つめの向きの成分は裏返る。
                var sign = q is 3 or 6 ? -1f : 1f;
                if (s.EdgeC == (int)CurvedEdge.Periodic)
                    p[from + s.Index(i, g, k)] = p[from + s.Index(i, last - ghost + g, k)];
                else if (s.EdgeC == (int)CurvedEdge.Axis)
                    p[from + s.Index(i, g, k)] = sign * p[from + s.Index(i, 2 * ghost - 1 - g, k)];
                else if (s.EdgeC == (int)CurvedEdge.Outflow)
                    p[from + s.Index(i, g, k)] = p[from + s.Index(i, ghost, k)];
                if (s.EdgeD == (int)CurvedEdge.Periodic)
                    p[from + s.Index(i, last + g, k)] = p[from + s.Index(i, ghost + g, k)];
                else if (s.EdgeD == (int)CurvedEdge.Axis)
                    p[from + s.Index(i, last + g, k)] = sign * p[from + s.Index(i, last - 1 - g, k)];
                else if (s.EdgeD == (int)CurvedEdge.Outflow)
                    p[from + s.Index(i, last + g, k)] = p[from + s.Index(i, last - 1, k)];
            }
    }

    /// <summary>それぞれの格子の、手前の面を通る流れと、波が格子を横切る速さを求める。</summary>
    private static void Pass(Index1D block, CurvedShape s, ArrayView<float> p, ArrayView<float> geometry, ArrayView<float> flux, ArrayView<float> speed)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        float fastest = 0;
        for (int c = block * s.Block; c < end; c++)
        {
            int i = c % s.First, j = c / s.First % s.Second, k = c / (s.First * s.Second);
            // 角の電場に使う分まで、1つ外側の面も求める。
            var inside = i >= ghost && i < s.First - ghost && j >= ghost && j < s.Second - ghost;
            float total = 0;
            for (var axis = 1; axis <= 3; axis++)
            {
                var to = (axis - 1) * parts * n;
                var (a, b) = axis == 1 ? (i, j) : axis == 2 ? (j, i) : (ghost, IntrinsicMath.Min(i, j));
                var (countA, countB) = axis == 1 ? (s.First, s.Second) : axis == 2 ? (s.Second, s.First) : (2 * ghost + 1, IntrinsicMath.Max(s.First, s.Second));
                var near = axis == 3 ? i >= 1 && j >= 1 && i < s.First - 1 && j < s.Second - 1 : a >= ghost && a <= countA - ghost && b >= 1 && b < countB - 1;
                if (!near)
                {
                    Save(flux.SubView(to, parts * n), n, c, new CurvedCell());
                    continue;
                }
                var g = Metric(s, geometry, axis == 3 ? 0 : axis, c);
                CurvedCell l, r;
                if (axis == 3 && s.Third == 1)
                    l = r = Load(p, n, c);
                else
                {
                    var back = s.Beside(i, j, k, axis, -1);
                    l = Look(Load(p, n, s.Beside(i, j, k, axis, -2)), Load(p, n, back), Load(p, n, c), 0.5f);
                    r = Look(Load(p, n, back), Load(p, n, c), Load(p, n, s.Beside(i, j, k, axis, 1)), -0.5f);
                }
                var (motionL, motionR) = (Motion(g, l), Motion(g, r));
                var (lowL, highL) = Waves(s.HeatRatio, g, l, motionL, axis);
                var (lowR, highR) = Waves(s.HeatRatio, g, r, motionR, axis);
                float low = XMath.Min(0, XMath.Min(lowL, lowR)), high = XMath.Max(0, XMath.Max(highL, highR));
                var width = 1 / (high - low);
                var flow = (Flow(s.HeatRatio, g, l, motionL, axis) * high + Flow(s.HeatRatio, g, r, motionR, axis) * -low
                    + (Flow(s.HeatRatio, g, r, motionR, 0) + Flow(s.HeatRatio, g, l, motionL, 0) * -1) * (low * high)) * width;
                Save(flux.SubView(to, parts * n), n, c, flow);
                if (axis < 3 || s.Third > 1)
                    total += XMath.Max(-low, high) / (axis == 1 ? s.H1 : axis == 2 ? s.H2 : s.H3);
            }
            // 値が壊れた格子があれば、それを残して呼び出し側に知らせる。
            if (inside && !float.IsNaN(fastest) && !(total <= fastest))
                fastest = total;
        }
        speed[block] = fastest;
    }

    private static CurvedCell Look(CurvedCell back, CurvedCell here, CurvedCell next, float offset) => new(
        Value(back.Mass, here.Mass, next.Mass, offset), Value(back.Energy, here.Energy, next.Energy, offset),
        Value(back.V1, here.V1, next.V1, offset), Value(back.V2, here.V2, next.V2, offset), Value(back.V3, here.V3, next.V3, offset),
        Value(back.B1, here.B1, next.B1, offset), Value(back.B2, here.B2, next.B2, offset), Value(back.B3, here.B3, next.B3, offset));

    /// <summary>傾きを、両側の差の2倍と、真ん中の差のうち、最も小さいものにする（MC 制限）。山と谷では 0 にする。</summary>
    private static float Value(float back, float here, float next, float offset)
    {
        var (a, b) = (here - back, next - here);
        if (a * b <= 0)
            return here;
        var slope = XMath.Min(2 * XMath.Min(XMath.Abs(a), XMath.Abs(b)), XMath.Abs(a + b) / 2);
        return here + offset * (a > 0 ? slope : -slope);
    }

    /// <summary>磁場と圧力で伝わる最も速い波の、座標で測った速さ。どの向きへも同じ速さで伝わるとみなし、上から見積もる。</summary>
    private static (float Low, float High) Waves(float ratio, CurvedMetric g, CurvedCell c, CurvedMotion m, int axis)
    {
        var heavy = c.Mass + ratio * c.Energy;
        var sound = ratio * (ratio - 1) * c.Energy / heavy;
        var alfven = m.Square / (heavy + m.Square);
        var square = XMath.Min(sound + alfven - sound * alfven, 0.999999f);
        float ut = m.U.T, ui = m.U.Part(axis);
        var a = ut * ut - (g.Up.Zero + ut * ut) * square;
        var b = 2 * (ut * ui - (g.Up.Time(axis) + ut * ui) * square);
        var d = ui * ui - (g.Up.Own(axis) + ui * ui) * square;
        var root = XMath.Sqrt(XMath.Max(0, b * b - 4 * a * d));
        return ((b - root) / (2 * a), (b + root) / (2 * a));
    }

    /// <summary>面を通る磁場の流れを、格子の辺の電場から作り直す（flux-CT、Tóth 2000）。角で測った磁場の湧き出しが変わらなくなる。</summary>
    private static void Turn(Index1D block, CurvedShape s, ArrayView<float> flux, ArrayView<float> corrected)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int c = block * s.Block; c < end; c++)
        {
            int i = c % s.First, j = c / s.First % s.Second, k = c / (s.First * s.Second);
            for (var part = 0; part < 3 * parts; part++)
                corrected[part * n + c] = flux[part * n + c];
            if (i < 1 || j < 1 || i >= s.First - 1 || j >= s.Second - 1)
                continue;
            for (var axis = 1; axis <= 3; axis++)
            {
                var to = (axis - 1) * parts * n;
                corrected[to + (4 + axis) * n + c] = 0;
                for (var other = 1; other <= 3; other++)
                    if (other != axis)
                        corrected[to + (4 + other) * n + c] = (Edge(s, flux, i, j, k, axis, other, 0) + Edge(s, flux, i, j, k, axis, other, 1)) / 2;
            }
        }
    }

    /// <summary>面 axis の、other の向きの辺（up = 0 は手前、1 は奥）の電場。まわりの4つの面の平均。</summary>
    private static float Edge(CurvedShape s, ArrayView<float> flux, int i, int j, int k, int axis, int other, int up)
    {
        var n = s.Count;
        int fromA = ((axis - 1) * parts + 4 + other) * n, fromB = ((other - 1) * parts + 4 + axis) * n;
        var here = s.Beside(i, j, k, other, up);
        int hi = here % s.First, hj = here / s.First % s.Second, hk = here / (s.First * s.Second);
        return (flux[fromA + here] + flux[fromA + s.Beside(hi, hj, hk, other, -1)] - flux[fromB + here] - flux[fromB + s.Beside(hi, hj, hk, axis, -1)]) / 4;
    }

    /// <summary>流れの差と、時空の曲がりによる力で進め、密度、熱、速度、磁場に戻す。</summary>
    private static void Advance(Index1D block, CurvedShape s, CurvedUpdate v, float dt)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        var tableSize = s.First * s.Second;
        float gained = 0;
        for (int c = block * s.Block; c < end; c++)
        {
            int i = c % s.First, j = c / s.First % s.Second, k = c / (s.First * s.Second);
            if (i < ghost || j < ghost || i >= s.First - ghost || j >= s.Second - ghost)
                continue;
            var g = Metric(s, v.Geometry, 0, c);
            var from = Load(v.From, n, c);
            var m = Motion(g, from);
            var kept = Load(v.Held, n, c);
            for (var axis = 1; axis <= 3; axis++)
            {
                var flux = v.Flux.SubView((axis - 1) * parts * n, parts * n);
                kept += (Load(flux, n, c) + Load(flux, n, s.Beside(i, j, k, axis, 1)) * -1) * (dt / (axis == 1 ? s.H1 : axis == 2 ? s.H2 : s.H3));
            }
            var place = 3 * metricParts * tableSize + c % tableSize;
            var force = dt * g.Volume / 2;
            kept = kept with
            {
                V1 = kept.V1 + force * Bend(s.HeatRatio, g, from, m, v.Geometry, place, tableSize),
                V2 = kept.V2 + force * Bend(s.HeatRatio, g, from, m, v.Geometry, place + 10 * tableSize, tableSize),
            };
            var least = v.Geometry[place + 20 * tableSize];
            var found = Solve(s.HeatRatio, g, kept, from, least);
            Save(v.To, n, c, found.Cell);
            gained += found.Added;
        }
        v.Added[block] = gained;
    }

    /// <summary>時空の曲がりによる力 T^{κλ} ∂g_{κλ}。place から始まる表に、計量の勾配がある。</summary>
    private static float Bend(float ratio, CurvedMetric g, CurvedCell c, CurvedMotion m, ArrayView<float> table, int place, int n)
    {
        var pressure = (ratio - 1) * c.Energy;
        var all = c.Mass + c.Energy + pressure + m.Square;
        var push = pressure + m.Square / 2;
        return table[place] * Stress(all, push, m.U.T, m.U.T, m.B.T, m.B.T, g.Up.Zero)
            + 2 * table[place + n] * Stress(all, push, m.U.T, m.U.A, m.B.T, m.B.A, g.Up.One)
            + 2 * table[place + 2 * n] * Stress(all, push, m.U.T, m.U.B, m.B.T, m.B.B, g.Up.Two)
            + 2 * table[place + 3 * n] * Stress(all, push, m.U.T, m.U.C, m.B.T, m.B.C, g.Up.Three)
            + table[place + 4 * n] * Stress(all, push, m.U.A, m.U.A, m.B.A, m.B.A, g.Up.Eleven)
            + 2 * table[place + 5 * n] * Stress(all, push, m.U.A, m.U.B, m.B.A, m.B.B, g.Up.Twelve)
            + 2 * table[place + 6 * n] * Stress(all, push, m.U.A, m.U.C, m.B.A, m.B.C, g.Up.Thirteen)
            + table[place + 7 * n] * Stress(all, push, m.U.B, m.U.B, m.B.B, m.B.B, g.Up.TwentyTwo)
            + 2 * table[place + 8 * n] * Stress(all, push, m.U.B, m.U.C, m.B.B, m.B.C, g.Up.TwentyThree)
            + table[place + 9 * n] * Stress(all, push, m.U.C, m.U.C, m.B.C, m.B.C, g.Up.ThirtyThree);
    }

    private static float Stress(float all, float push, float ua, float ub, float ba, float bb, float up) => all * ua * ub + push * up - ba * bb;

    /// <summary>
    /// 保存する量から、密度、熱、速度を求める。W =（質量 + 熱 + 圧力）γ² から静止質量の分を引いた値を、ただ1つの未知数とする方程式を解く（Mignone–McKinney 2007）。
    /// 解けない時は、前の速度と熱を使う。
    /// </summary>
    private static (CurvedCell Cell, float Added) Solve(float ratio, CurvedMetric g, CurvedCell kept, CurvedCell before, float least)
    {
        var scale = 1 / g.Volume;
        var lapse = 1 / XMath.Sqrt(-g.Up.Zero);
        float b1 = kept.B1 * scale, b2 = kept.B2 * scale, b3 = kept.B3 * scale;
        var mass = kept.Mass * scale * lapse;
        float q1 = kept.V1 * scale * lapse, q2 = kept.V2 * scale * lapse, q3 = kept.V3 * scale * lapse;
        float s1 = g.Up.One * lapse * lapse, s2 = g.Up.Two * lapse * lapse, s3 = g.Up.Three * lapse * lapse;
        var energy = -kept.Energy * scale + (s1 * q1 + s2 * q2 + s3 * q3) / lapse + mass * (1 - lapse) / lapse;
        // 静止している人が測る磁場と、運動量。
        float m1 = b1 * lapse, m2 = b2 * lapse, m3 = b3 * lapse;
        var field = g.Down.Eleven * m1 * m1 + g.Down.TwentyTwo * m2 * m2 + g.Down.ThirtyThree * m3 * m3 + 2 * (g.Down.Twelve * m1 * m2 + g.Down.Thirteen * m1 * m3 + g.Down.TwentyThree * m2 * m3);
        var way = q1 * m1 + q2 * m2 + q3 * m3;
        var lift = 1 / (lapse * lapse);
        var p1 = (g.Up.Eleven + s1 * s1 * lift) * q1 + (g.Up.Twelve + s1 * s2 * lift) * q2 + (g.Up.Thirteen + s1 * s3 * lift) * q3;
        var p2 = (g.Up.Twelve + s1 * s2 * lift) * q1 + (g.Up.TwentyTwo + s2 * s2 * lift) * q2 + (g.Up.TwentyThree + s2 * s3 * lift) * q3;
        var p3 = (g.Up.Thirteen + s1 * s3 * lift) * q1 + (g.Up.TwentyThree + s2 * s3 * lift) * q2 + (g.Up.ThirtyThree + s3 * s3 * lift) * q3;
        var square = XMath.Max(0, p1 * q1 + p2 * q2 + p3 * q3);
        var share = (ratio - 1) / ratio;

        // 前の値から始める。
        var old = Motion(g, before).U.T * lapse;
        var w = (ratio * before.Energy * old * old + mass * (old * old - 1) / (old + 1));
        float speed2 = 0, gamma = 1, pressure = 0;
        var good = mass > 0;
        for (var round = 0; round < 40 && good; round++)
        {
            var all = w + mass;
            var top = square + way * way * (field + 2 * all) / (all * all);
            var bottom = field + all;
            speed2 = top / (bottom * bottom);
            if (!(speed2 < 0.9999f))
            {
                // 速さが光速を超える見積もりは、W が小さすぎる。
                w = w * 2 + 0.1f * XMath.Sqrt(square) + 1e-6f * mass;
                good = round < 39;
                continue;
            }
            gamma = 1 / XMath.Sqrt(1 - speed2);
            var warm = w - mass * gamma * gamma * speed2 / (gamma + 1);
            pressure = share * warm / (gamma * gamma);
            var error = w + field / 2 * (1 + speed2) - way * way / (2 * all * all) - pressure - energy;
            var bend = -2 / (bottom * bottom * bottom) * (square + way * way * (3 * all * (all + field) + field * field) / (all * all * all));
            var slope = 1 + field / 2 * bend + way * way / (all * all * all) - share * (1 / (gamma * gamma) - all * bend + mass * gamma / 2 * bend);
            var change = error / slope;
            w = XMath.Max(w - change, -0.999f * mass);
            if (XMath.Abs(change) <= 1e-6f * XMath.Abs(w))
                break;
        }
        CurvedCell cell;
        good = good && pressure > 0 && float.IsFinite(w) && speed2 < 0.9999f;
        if (good)
        {
            var all = w + mass;
            var turn = gamma / (all + field);
            cell = new(mass / gamma, pressure / (ratio - 1), turn * (p1 + way * m1 / all), turn * (p2 + way * m2 / all), turn * (p3 + way * m3 / all), b1, b2, b3);
        }
        else
            cell = before with { Mass = mass > 0 ? mass / old : before.Mass, B1 = b1, B2 = b2, B3 = b3 };

        // 密度と熱が下限より小さい所と、磁場のエネルギーが質量の 50 倍を超える所には、物質を足す。
        var motion = Motion(g, cell);
        var floor = XMath.Max(least, motion.Square / 50);
        var added = 0f;
        if (!(cell.Mass >= floor))
        {
            added = (floor - cell.Mass) * motion.U.T * g.Volume;
            cell = cell with { Mass = floor };
        }
        if (!(cell.Energy >= least / 100))
            cell = cell with { Energy = least / 100 };
        // 真空に近い所の速さの上限。
        var most = 50f;
        var now = motion.U.T * lapse;
        if (now > most)
        {
            var slow = XMath.Sqrt((most * most - 1) / (now * now - 1));
            cell = cell with { V1 = cell.V1 * slow, V2 = cell.V2 * slow, V3 = cell.V3 * slow };
        }
        return (cell, added);
    }
}

/// <summary>格子の形。端の外側の2つずつを含む。</summary>
public record struct CurvedShape
{
    public int First, Second, Third, Block, EdgeA, EdgeB, EdgeC, EdgeD;
    public float HeatRatio, H1, H2, H3;

    public readonly int Count => First * Second * Third;
    public readonly int Index(int i, int j, int k) => (k * Second + j) * First + i;
    /// <summary>axis の向きに by だけ離れた格子。3つめの向きは、1周してつながる。</summary>
    public readonly int Beside(int i, int j, int k, int axis, int by) =>
        axis == 1 ? Index(i + by, j, k) : axis == 2 ? Index(i, j + by, k) : Index(i, j, ((k + by) % Third + Third) % Third);
}

/// <summary>物理量の組。保存する量とその流れにも使い、その時の V は運動量になる。</summary>
public readonly record struct CurvedCell(float Mass, float Energy, float V1, float V2, float V3, float B1, float B2, float B3)
{
    public static CurvedCell operator +(CurvedCell a, CurvedCell b) => new(a.Mass + b.Mass, a.Energy + b.Energy, a.V1 + b.V1, a.V2 + b.V2, a.V3 + b.V3, a.B1 + b.B1, a.B2 + b.B2, a.B3 + b.B3);
    public static CurvedCell operator *(CurvedCell a, float s) => new(a.Mass * s, a.Energy * s, a.V1 * s, a.V2 * s, a.V3 * s, a.B1 * s, a.B2 * s, a.B3 * s);
}

/// <summary>4元ベクトル。</summary>
public readonly record struct CurvedFour(float T, float A, float B, float C)
{
    public float Part(int axis) => axis == 0 ? T : axis == 1 ? A : axis == 2 ? B : C;
    public static float Dot(CurvedFour a, CurvedFour b) => a.T * b.T + a.A * b.A + a.B * b.B + a.C * b.C;
}

/// <summary>4×4 の対称な行列。0 は時間、1〜3 は空間の座標。</summary>
public readonly record struct CurvedTable(float Zero, float One, float Two, float Three, float Eleven, float Twelve, float Thirteen, float TwentyTwo, float TwentyThree, float ThirtyThree)
{
    public CurvedFour Times(CurvedFour v) => new(
        Zero * v.T + One * v.A + Two * v.B + Three * v.C, One * v.T + Eleven * v.A + Twelve * v.B + Thirteen * v.C,
        Two * v.T + Twelve * v.A + TwentyTwo * v.B + TwentyThree * v.C, Three * v.T + Thirteen * v.A + TwentyThree * v.B + ThirtyThree * v.C);
    public float Time(int axis) => axis == 1 ? One : axis == 2 ? Two : Three;
    public float Own(int axis) => axis == 1 ? Eleven : axis == 2 ? TwentyTwo : ThirtyThree;
}

/// <summary>ある場所の計量。Volume は √−g。</summary>
public struct CurvedMetric
{
    public CurvedTable Down, Up;
    public float Volume;
}

/// <summary>気体の4元速度 U と、磁場の4元ベクトル B、それぞれの共変成分、磁場の大きさの2乗。</summary>
public struct CurvedMotion
{
    public CurvedFour U, Down, B, BDown;
    public float Square;
}

/// <summary>1歩進めるカーネルに渡す配列。</summary>
public readonly record struct CurvedUpdate(ArrayView<float> From, ArrayView<float> Held, ArrayView<float> Flux, ArrayView<float> Geometry, ArrayView<float> To, ArrayView<float> Added);
