using System.Runtime.Intrinsics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>3つの向きに共通の格子。中央は細かく等間隔で、遠くへ行くほど粗い。</summary>
/// <param name="Cells">1つの向きの、端から端までの格子の数（偶数）。Mirror の向きでは、その半分だけを計算する。</param>
/// <param name="Finest">中央の格子の幅。</param>
/// <param name="Reach">中心から外側の端までの距離。</param>
/// <param name="Core">ほぼ等間隔にする範囲の、中心からの距離。</param>
/// <param name="Depth">z の向きの Core。負なら、ほかの向きと同じ。</param>
/// <param name="MirrorX">x = 0 の面で裏返しに対称とみなし、正の側だけを解く。</param>
public sealed record SpacetimeGrid(int Cells, double Finest, double Reach, double Core = 0, bool MirrorX = false, bool MirrorY = false, bool MirrorZ = false, double Depth = -1)
{
    private double DepthCore => Depth < 0 ? Core : Depth;

    /// <summary>格子1つごとに幅が広がる割合。0 なら等間隔。GrowthZ は z の向き。</summary>
    public double Growth { get; } = Fit(Cells / 2, Finest, Reach, Core);
    public double GrowthZ { get; } = Fit(Cells / 2, Finest, Reach, Depth < 0 ? Core : Depth);

    private static double Fit(int half, double finest, double reach, double core)
    {
        if (finest * half >= reach)
            return 0;
        var (low, high) = (1e-6, 1.0);
        for (var i = 0; i < 60; i++)
        {
            var middle = (low + high) / 2;
            (low, high) = Place(half, middle, finest, core).Place < reach ? (middle, high) : (low, middle);
        }
        return low;
    }

    /// <summary>位置 = h (ξ + (e^{g(ξ−c)} − e^{−g(ξ+c)}) / g)。c は Core の番号で、g は Growth。</summary>
    private static (double Place, double First, double Second) Place(double index, double growth, double finest, double core)
    {
        var c = core / finest;
        var h = finest / (1 + 2 * Math.Exp(-growth * c));
        double up = Math.Exp(growth * (index - c)), down = Math.Exp(-growth * (index + c));
        return (h * (index + (up - down) / growth), h * (1 + up + down), h * growth * (up - down));
    }

    /// <summary>格子の中心から数えた番号（半端も可）の位置と、番号で微分した値、2回微分した値。</summary>
    /// <param name="direction">x、y、z の順に 0、1、2。</param>
    public (double Place, double First, double Second) Map(double index, int direction)
    {
        var (growth, core) = direction == 2 ? (GrowthZ, DepthCore) : (Growth, Core);
        return growth == 0 ? (index * Finest, Finest, 0) : Place(index, growth, Finest, core);
    }

    /// <summary>x と y の向きの、隣の格子との幅の違いが growth になるように、中央の幅を決めた格子。</summary>
    public static SpacetimeGrid Fitted(int cells, double reach, double core, double depth, double growth, bool mirrorY)
    {
        var (low, high) = (reach / cells * 1e-3, 2 * reach / cells);
        for (var i = 0; i < 60; i++)
            (low, high) = new SpacetimeGrid(cells, (low + high) / 2, reach, core).Growth > growth ? ((low + high) / 2, high) : (low, (low + high) / 2);
        return new(cells, high, reach, core, MirrorY: mirrorY, MirrorZ: true, Depth: depth);
    }

    /// <summary>1つの向きの、計算する格子の数。</summary>
    public int Count(bool mirror) => mirror ? Cells / 2 : Cells;

    /// <summary>ある位置の、中心から数えた番号（半端も可）。</summary>
    public double IndexOf(double place, int direction)
    {
        // 位置は番号とともに必ず増えるので、範囲を半分ずつ狭める。
        var (low, high) = (-(double)Cells, (double)Cells);
        for (var i = 0; i < 60; i++)
            (low, high) = Map((low + high) / 2, direction).Place < place ? ((low + high) / 2, high) : (low, (low + high) / 2);
        return low;
    }

    /// <summary>格子の番号の、中心から数えた値。</summary>
    public double Offset(int cell, bool mirror) => cell + 0.5 - (mirror ? 0 : Cells / 2.0);
}

/// <summary>時空のある点の値。単位は G = c = 1。</summary>
/// <param name="Shrink">χ。空間の体積の −2/3 乗で、平らなら 1、ブラックホールの中心で 0。</param>
/// <param name="Shape">体積の変化を除いた空間の計量 γ̃。並びは xx, xy, xz, yy, yz, zz。</param>
/// <param name="Lapse">時計の進み α。遠くで 1。</param>
/// <param name="Shift">座標の流れ β。</param>
/// <param name="Bend">外部曲率の跡 K̂。</param>
/// <param name="Strain">外部曲率の残り Ã。並びは Shape と同じ。</param>
/// <param name="Theta">拘束条件のずれ Θ。正しい解では 0。</param>
public sealed record SpacetimePoint(double Shrink, double[] Shape, double Lapse, Vector3D Shift, double Bend, double[] Strain, double Theta)
{
    /// <summary>そこにある気体。無ければ null。</summary>
    public GasPoint? Gas { get; init; }
}

/// <summary>1点の気体。単位は時空と同じ（G = c = 1）。</summary>
/// <param name="Density">気体と一緒に動く人が測る、粒子の質量の密度。</param>
/// <param name="Flow">ローレンツ因子 × 速度（座標の成分、上付き）。</param>
public readonly record struct GasPoint(double Density, double Pressure, Vector3D Flow);

/// <summary>気体の性質。圧力 = (Index − 1) × 密度 × 内部エネルギー。</summary>
/// <param name="Floor">これより薄い所は、何も無いのと同じとみなし、この密度の冷たい気体で埋める。</param>
/// <param name="Cold">最も冷たい時の、圧力 ÷ 密度。</param>
public sealed record GasLaw(double Index, double Floor, double Cold);

/// <summary>
/// 真空のアインシュタイン方程式を解き、時空そのものの時間変化を求める。ブラックホールの衝突や重力波に使う。
/// </summary>
/// <remarks>
/// 式は Z4c（Hilditch ほか 2013）。BSSN 法に、拘束条件のずれを波として外へ逃がす量 Θ を加えたもの。
/// 座標は 1+log と Γ-driver で決め、ブラックホールは動く穴（puncture）として扱う。
/// 空間は4次の差分、時間は4次の Runge–Kutta。FP32 の桁を保つため、平らな時空との差だけを持つ。
/// </remarks>
public sealed class SpacetimeSolver : IDisposable
{
    internal const int Parts = 22, Ghost = 3;
    // 並び: χ、γ̃ 6個、K̂、Ã 6個、Γ̃ 3個、Θ、α、β 3個。
    /// <summary>気体がある時に加わる量。保存される量（質量、運動量 3個、エネルギー）と、そこから求めた密度、流れ 3個、圧力。</summary>
    internal const int Kept = 22, Gas = 27, GasParts = 10;
    internal const int Chi = 0, Metric = 1, Bend = 7, Strain = 8, Gamma = 14, Theta = 17, Lapse = 18, Shift = 19;

    private readonly Accelerator accelerator;
    private readonly SpacetimeGrid grid;
    private SpacetimeShape shape;
    private readonly int count, blocks, slots;
    /// <summary>向きごとの、位置、番号の微分 dξ/dx、d²ξ/dx²。</summary>
    private readonly float[] table;
    /// <summary>CPU で、8個ずつ計算する時の値。並びは now、stage、sum、next。</summary>
    private readonly float[][]? lanes;
    private readonly MemoryBuffer1D<float, Stride1D.Dense>[] buffers = [];
    private readonly MemoryBuffer1D<float, Stride1D.Dense>? axis;
    private readonly Action<Index1D, SpacetimeShape, int, ArrayView<float>>? mirror;
    private readonly Action<Index1D, SpacetimeShape, float, float, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>>? derive;
    private readonly Action<Index1D, SpacetimeShape, ArrayView<float>>? restore;

    /// <param name="start">初めの時空。引数は位置。Shape と Strain は、体積 1、跡 0 に直して使う。</param>
    /// <param name="slowing">座標の流れを抑える強さ η。全質量の逆数の 2 倍くらいにする。</param>
    /// <param name="damping">拘束条件のずれを弱める強さ κ₁。弱すぎると、動くブラックホールの中心で生まれたずれが積もり、計算が壊れる。</param>
    /// <param name="smoothing">格子の幅ほどの細かい波を消す強さ。</param>
    /// <param name="gas">時空と一緒に動く気体の性質。null なら、何も無い空間。</param>
    /// <param name="wide">CPU で、8個ずつまとめて計算する。結果は同じで、速さだけが違う。</param>
    public SpacetimeSolver(Accelerator accelerator, SpacetimeGrid grid, Func<Vector3D, SpacetimePoint> start, double slowing = 2, double damping = 1, double smoothing = 0.1, bool wide = true, GasLaw? gas = null)
    {
        (this.accelerator, this.grid) = (accelerator, grid);
        var (nx, ny, nz) = (grid.Count(grid.MirrorX) + 2 * Ghost, grid.Count(grid.MirrorY) + 2 * Ghost, grid.Count(grid.MirrorZ) + 2 * Ghost);
        var n = Math.Max(nx, Math.Max(ny, nz));
        // CPU では、差分で読む場所が近くに集まるように、量を x の行ごとに並べる。
        slots = Parts + (gas is null ? 0 : GasParts);
        var rows = wide && accelerator.AcceleratorType == AcceleratorType.CPU && nx - 2 * Ghost >= Vector256<float>.Count;
        shape = new()
        {
            N = nx, NY = ny, NZ = nz, Line = n, Part = rows ? nx : nx * ny * nz, Row = rows ? slots * nx : nx, Plane = rows ? slots * nx * ny : nx * ny,
            Block = accelerator.AcceleratorType == AcceleratorType.CPU ? 64 : 1, Slowing = (float)slowing, Damping = (float)damping, Smoothing = (float)smoothing,
            MirrorX = grid.MirrorX ? 1 : 0, MirrorY = grid.MirrorY ? 1 : 0, MirrorZ = grid.MirrorZ ? 1 : 0,
            Slots = slots, Index = (float)(gas?.Index ?? 0), Floor = (float)(gas?.Floor ?? 0), Cold = (float)(gas?.Cold ?? 0), Still = 0.05f,
        };
        count = nx * ny * nz;
        blocks = (count + shape.Block - 1) / shape.Block;
        table = Pinned(9 * n);
        for (var d = 0; d < 3; d++)
            for (var i = 0; i < n; i++)
            {
                var (place, first, second) = grid.Map(grid.Offset(i - Ghost, Mirrored(d)), d);
                (table[3 * d * n + i], table[(3 * d + 1) * n + i], table[(3 * d + 2) * n + i]) = ((float)place, (float)(1 / first), (float)(-second / (first * first * first)));
            }

        var u = Begin(start);
        if (rows)
        {
            lanes = [u, Pinned(slots * count), Pinned(slots * count), Pinned(slots * count)];
            u.CopyTo(lanes[1], 0);
            return;
        }
        axis = accelerator.Allocate1D(table);
        buffers = [accelerator.Allocate1D(u), accelerator.Allocate1D(u), accelerator.Allocate1D<float>(slots * count), accelerator.Allocate1D<float>(slots * count)];
        mirror = accelerator.LoadAutoGroupedStreamKernel<Index1D, SpacetimeShape, int, ArrayView<float>>(SpacetimeKernels.Mirror);
        derive = accelerator.LoadAutoGroupedStreamKernel<Index1D, SpacetimeShape, float, float, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>>(SpacetimeKernels.Derive);
        restore = accelerator.LoadAutoGroupedStreamKernel<Index1D, SpacetimeShape, ArrayView<float>>(SpacetimeKernels.Restore);
    }

    private static float[] Pinned(int size) => GC.AllocateArray<float>(size, pinned: true);

    /// <summary>初めの値。計量の体積を 1、曲率の跡を 0 にし、Γ̃ を計量の差分から求める。</summary>
    private float[] Begin(Func<Vector3D, SpacetimePoint> start)
    {
        var (n, u) = (shape.Line, Pinned(slots * count));
        Parallel.For(0, shape.NZ, k =>
        {
            for (var j = 0; j < shape.NY; j++)
                for (var i = 0; i < shape.N; i++)
                {
                    var p = start(Place(i, j, k));
                    var g = p.Shape;
                    var size = Math.Cbrt(g[0] * (g[3] * g[5] - g[4] * g[4]) - g[1] * (g[1] * g[5] - g[4] * g[2]) + g[2] * (g[1] * g[4] - g[3] * g[2]));
                    double[] v = [p.Shrink - 1, g[0] / size - 1, g[1] / size, g[2] / size, g[3] / size - 1, g[4] / size, g[5] / size - 1, p.Bend, .. p.Strain, 0, 0, 0, p.Theta, p.Lapse - 1, p.Shift.X, p.Shift.Y, p.Shift.Z];
                    var at = shape.At(i, j, k);
                    for (var q = 0; q < Parts; q++)
                        u[q * shape.Part + at] = (float)v[q];
                    if (slots == Parts)
                        continue;
                    var gas = p.Gas ?? new(0, 0, Vector3D.Zero);
                    double[] w = [gas.Density, gas.Flow.X, gas.Flow.Y, gas.Flow.Z, gas.Pressure];
                    for (var q = 0; q < w.Length; q++)
                        u[(Gas + q) * shape.Part + at] = (float)w[q];
                }
        });
        Parallel.For(0, shape.NZ, k =>
        {
            for (var j = 0; j < shape.NY; j++)
                for (var i = 0; i < shape.N; i++)
                {
                    SpacetimeKernels.Restore<One, ArrayOne>(new(u), shape.Part, shape.At(i, j, k));
                    if (slots > Parts)
                        GasRate<One>.Store(new ArrayOne(u), shape, shape.At(i, j, k));
                }
        });
        Fill(u);
        Parallel.For(3, shape.NZ - 3, k =>
        {
            for (var j = 3; j < shape.NY - 3; j++)
                for (var i = 3; i < shape.N - 3; i++)
                {
                    var (at, part) = (shape.At(i, j, k), shape.Part);
                    var gamma = SpacetimeRate<One>.Connect(new Near<One, ArrayOne>(new(u), shape, at, new(table[n + i]), new(table[4 * n + j]), new(table[7 * n + k]), new(0), new(0), new(0)));
                    (u[14 * part + at], u[15 * part + at], u[16 * part + at]) = (gamma.X.Value, gamma.Y.Value, gamma.Z.Value);
                }
        });
        Fill(u);
        return u;
    }

    public SpacetimeGrid Grid => grid;
    public double Time { get; private set; }
    /// <summary>時計の進みがこれより遅い所の気体は、取り除く。地平面の中だけに収まる値にする。</summary>
    public double Still { get => shape.Still; set => shape.Still = (float)value; }
    /// <summary>計算できる最も長い刻み。</summary>
    public double LongestStep => 0.4 * grid.Finest;

    private bool Mirrored(int direction) => direction == 0 ? grid.MirrorX : direction == 1 ? grid.MirrorY : grid.MirrorZ;

    private Vector3D Place(int i, int j, int k) => new(grid.Map(grid.Offset(i - Ghost, grid.MirrorX), 0).Place, grid.Map(grid.Offset(j - Ghost, grid.MirrorY), 1).Place, grid.Map(grid.Offset(k - Ghost, grid.MirrorZ), 2).Place);

    /// <summary>格子の中心の位置。</summary>
    public Vector3D Center(int i, int j, int k) => Place(i + Ghost, j + Ghost, k + Ghost);

    /// <summary>対称な面の向こう側を埋める時の、面に沿う行の並びの数。</summary>
    private int Planes(int direction) => direction == 2 ? shape.NY : shape.NZ;

    private void Fill(float[] u)
    {
        for (var d = 0; d < 3; d++)
            if (Mirrored(d))
                Parallel.For(0, Planes(d), plane => SpacetimeKernels.Mirror<One, ArrayOne>(new(u), shape, d, plane));
    }

    public void Step(double dt)
    {
        // k1〜k4 の重みは 1/6、1/3、1/3、1/6。次の段の位置は 1/2、1/2、1。最後の段の後は、重みを付けた和が答え。
        ReadOnlySpan<(double Weight, double Next)> stages = [(1.0 / 6, 0.5), (1.0 / 3, 0.5), (1.0 / 3, 1), (1.0 / 6, 0)];
        if (lanes != null)
        {
            lanes[0].CopyTo(lanes[2], 0);
            foreach (var (weight, next) in stages)
            {
                Wide((float)(weight * dt), (float)(next * dt), last: next == 0);
                (lanes[1], lanes[3]) = (lanes[3], lanes[1]);
            }
            (lanes[0], lanes[2]) = (lanes[2], lanes[0]);
            lanes[0].CopyTo(lanes[1], 0);
        }
        else
        {
            buffers[2].View.CopyFrom(buffers[0].View);
            foreach (var (weight, next) in stages)
            {
                derive!(blocks, shape, (float)(weight * dt), (float)(next * dt), axis!.View, buffers[0].View, buffers[1].View, buffers[2].View, buffers[3].View);
                var u = buffers[next == 0 ? 2 : 3].View;
                restore!(blocks, shape, u);
                for (var d = 0; d < 3; d++)
                    if (Mirrored(d))
                        mirror!(Planes(d), shape, d, u);
                (buffers[1], buffers[3]) = (buffers[3], buffers[1]);
            }
            (buffers[0], buffers[2]) = (buffers[2], buffers[0]);
            buffers[1].View.CopyFrom(buffers[0].View);
        }
        Time += dt;
    }

    /// <summary>1つの段を、x の向きに8個ずつまとめて計算する。</summary>
    private void Wide(float weight, float reach, bool last)
    {
        var (n, end, size) = (shape.Line, shape.N, Vector256<float>.Count);
        var (now, stage, sum, next) = (lanes![0], lanes[1], lanes[2], lanes[3]);
        var step = new SpacetimeStage<Eight, ArraySource>(shape, weight, reach, ArraySource.Of(table), ArraySource.Of(now), ArraySource.Of(stage), ArraySource.Of(sum), ArraySource.Of(next));
        var edge = new SpacetimeStage<One, ArrayOne>(shape, weight, reach, new(table), new(now), new(stage), new(sum), new(next));
        var result = last ? sum : next;
        Parallel.For(shape.MirrorZ != 0 ? Ghost : 0, shape.NZ, () => Pinned(RowJet<Eight, ArraySource>.Slots * n), (k, _, row) =>
        {
            for (var j = shape.MirrorY != 0 ? Ghost : 0; j < shape.NY; j++)
            {
                var inside = SpacetimeKernels.Inside(shape, Ghost, j, k, Ghost);
                float y = table[3 * n + j], z = table[6 * n + k], dy = table[4 * n + j], dz = table[7 * n + k];
                (Eight, Eight) ys = (Eight.Of(dy), Eight.Of(table[5 * n + j])), zs = (Eight.Of(dz), Eight.Of(table[8 * n + k]));
                if (inside)
                    for (var part = 0; part < Parts; part++)
                        step.Differ(part, j, k, ArraySource.Of(row), size, ys, zs);
                for (var i = Ghost; i < end - Ghost; i += size)
                {
                    // 最後の組は、前の組と重ねて、はみ出さないようにする。
                    var at = Math.Min(i, end - Ghost - size);
                    var fresh = new Eight(Vector256.CreateSequence((float)(at - i), 1f));
                    if (inside)
                        step.Inner(at, j, k, ArraySource.Of(row), ys.Item1, zs.Item1, fresh);
                    else
                        step.Outer(at, j, k, (Eight.Of(y), Eight.Of(dy)), (Eight.Of(z), Eight.Of(dz)), fresh);
                }
                for (var i = shape.MirrorX != 0 ? Ghost : 0; i < Ghost; i++)
                    edge.Outer(i, j, k, (new(y), new(dy)), (new(z), new(dz)), new(0));
                for (var i = end - Ghost; i < end; i++)
                    edge.Outer(i, j, k, (new(y), new(dy)), (new(z), new(dz)), new(0));
            }
            return row;
        }, _ => { });
        Parallel.For(0, shape.NZ, k =>
        {
            for (var j = 0; j < shape.NY; j++)
                for (var i = 0; i < end; i += size)
                {
                    var at = shape.At(Math.Min(i, end - size), j, k);
                    SpacetimeKernels.Restore<Eight, ArraySource>(ArraySource.Of(result), shape.Part, at);
                    if (slots > Parts)
                        GasRate<Eight>.Recover(ArraySource.Of(result), shape, at);
                }
        });
        Fill(result);
    }

    /// <summary>時刻 end まで、できるだけ長い刻みで進める。</summary>
    public void Advance(double end)
    {
        var steps = (int)Math.Ceiling((end - Time) / LongestStep - 1e-9);
        var dt = (end - Time) / Math.Max(steps, 1);
        for (var i = 0; i < steps; i++)
            Step(dt);
        accelerator.Synchronize();
    }

    /// <summary>外へ出ていく重力波の強さ Ψ4 の実部と虚部を読む。引数は番号。端の3つの層と z 軸の上では求められない。</summary>
    public Func<int, int, int, (double Plus, double Cross)> Waves()
    {
        accelerator.Synchronize();
        var u = lanes?[0] ?? buffers[0].GetAsArray1D();
        var n = shape.Line;
        return (i, j, k) =>
        {
            (i, j, k) = (i + Ghost, j + Ghost, k + Ghost);
            var near = new Near<One, ArrayOne>(new(u), shape, shape.At(i, j, k), new(table[n + i]), new(table[4 * n + j]), new(table[7 * n + k]), new(table[2 * n + i]), new(table[5 * n + j]), new(table[8 * n + k]));
            var wave = SpacetimeRate<One>.Wave(near, new(new(table[i]), new(table[3 * n + j]), new(table[6 * n + k])));
            return (wave.X.Value, wave.Y.Value);
        };
    }

    /// <summary>今の時空の写しをとる。</summary>
    public SpacetimeSnapshot Snapshot()
    {
        accelerator.Synchronize();
        return new(grid, shape, lanes?[0].ToArray() ?? buffers[0].GetAsArray1D(), Time);
    }

    /// <summary>格子の中心の値を読む。引数は番号で、並びは x が最も速く変わる。</summary>
    public Func<int, int, int, SpacetimePoint> Read()
    {
        accelerator.Synchronize();
        var u = lanes?[0].ToArray() ?? buffers[0].GetAsArray1D();
        return (i, j, k) =>
        {
            var at = shape.At(i + Ghost, j + Ghost, k + Ghost);
            double V(int part) => u[part * shape.Part + at];
            return new(1 + V(Chi), [1 + V(1), V(2), V(3), 1 + V(4), V(5), 1 + V(6)], 1 + V(Lapse), new(V(Shift), V(Shift + 1), V(Shift + 2)), V(Bend), [V(8), V(9), V(10), V(11), V(12), V(13)], V(Theta))
            {
                Gas = slots > Parts ? new GasPoint(V(Gas), V(Gas + 4), new(V(Gas + 1), V(Gas + 2), V(Gas + 3))) : null,
            };
        };
    }

    public void Dispose()
    {
        axis?.Dispose();
        foreach (var buffer in buffers)
            buffer.Dispose();
    }
}

/// <summary>カーネルに渡す格子の大きさと係数。</summary>
public struct SpacetimeShape
{
    /// <summary>端の余分も含めた、x、y、z の向きの格子の数と、その最大。</summary>
    public int N, NY, NZ, Line;
    /// <summary>値の並びの中の、量、y、z の向きの間隔。</summary>
    public int Part, Row, Plane;
    public int Block, MirrorX, MirrorY, MirrorZ;
    public float Slowing, Damping, Smoothing;
    /// <summary>1点が持つ量の数。気体がある時は SpacetimeSolver.Parts より多い。</summary>
    public int Slots;
    /// <summary>気体の性質。GasLaw と同じ。</summary>
    public float Index, Floor, Cold;
    /// <summary>時計の進みがこれより遅い所の気体は、取り除く。</summary>
    public float Still;

    public readonly int At(int i, int j, int k) => k * Plane + j * Row + i;
}
