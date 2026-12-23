using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>光速に近い速さで動く物質の、ある点の状態。光速を1とする単位。</summary>
/// <param name="Density">物質とともに動く人が測った、静止質量の密度。</param>
/// <param name="Velocity">速度。</param>
/// <param name="Pressure">物質とともに動く人が測った圧力。形のゆがみによる応力は含まない。</param>
public readonly record struct RelativisticState(double Density, Vector3D Velocity, double Pressure)
{
    public double Gamma => 1 / Math.Sqrt(1 - Vector3D.Dot(Velocity, Velocity));
}

/// <summary>物質の性質。光速を1とする単位。流体は、形を変えても力を出さない固体の極限として、同じ式で解く。</summary>
/// <param name="HeatRatio">比熱比 γ。1 より大きく 2 以下。</param>
/// <param name="Density">変形していない時の密度。固体だけで使う。</param>
/// <param name="Bulk">変形していない時の体積弾性率。0 なら気体。</param>
/// <param name="ShearSpeed">横波の速さ。0 なら流体。</param>
public readonly record struct RelativisticMatter(double HeatRatio, double Density = 1, double Bulk = 0, double ShearSpeed = 0)
{
    /// <summary>変形していない時の縦波の速さ。</summary>
    public double LongitudinalSpeed => Math.Sqrt(Bulk / Density + 4 * ShearSpeed * ShearSpeed / 3);
}

/// <summary>軸のまわりに一様な流れの、吹き出し口。軸に沿う端の、この数の格子の値を、始めのまま保つ。</summary>
/// <param name="Radius">軸から外の向きの、格子の数。0 なら、吹き出し口は無い。</param>
/// <param name="Depth">軸に沿う向きの、格子の数。</param>
public readonly record struct RelativisticNozzle(int Radius, int Depth)
{
    public bool Holds(int x, int y) => x < Radius && y < Depth;
}

/// <summary>
/// 特殊相対論の連続体を解く。速さが光速に近くても、熱や応力のエネルギーが質量と同じくらい大きくても成り立つ。
/// 質量、運動量、エネルギーは、格子の間の流れの差で進めるので、合計が変わらない。流れは、流体では HLLC 法、固体では HLL 法で求める。空間、時間とも2次精度。
/// </summary>
/// <remarks>
/// 固体の変形は、今の場所から「変形していない時の場所」への写像の勾配 A で表す（GPR と同じ）。時空の中の写像なので、
/// ローレンツ収縮は変形に数えられず、応力は物質とともに動く人から見た変形だけで決まる。
/// 応力が ρc² の約 10⁻⁵ 倍より小さい物では、FP32 の丸めに埋もれる。その時は、ニュートンの極限（GprSolver）が正しい。
/// </remarks>
public sealed class RelativisticSolver : IDisposable
{
    private const int flows = 8;

    private readonly FieldGrid grid;
    private readonly FieldShape shape;
    private readonly int blocks;
    private readonly Substance matter;
    private readonly Accelerator accelerator;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> matterFlow, matterBefore, map, mapBefore, state, flux, speed;
    private readonly Action<Index1D, FieldShape, Substance, Views> read, pass;
    private readonly Action<Index1D, FieldShape, Substance, Views, ArrayView<float>> measure;
    private readonly Action<Index1D, FieldShape, Substance, Views, Views, Pace> advance;

    /// <param name="grid">端は Periodic か、流れがそのまま出ていく Open。</param>
    /// <param name="start">初めの状態。引数は場所。</param>
    /// <param name="nozzle">軸のまわりに一様な流れを解く時の、吹き出し口。null なら、直線の座標で解く。</param>
    /// <param name="shape">固体の、変形していない時の場所への写像。null なら、今の場所と同じ。動く物では、止まっている人から見て縮んでいない形になるので、物質とともに動く人には伸びて見える。</param>
    public RelativisticSolver(Accelerator accelerator, FieldGrid grid, RelativisticMatter matter, Func<Vector3D, RelativisticState> start, Func<Vector3D, Vector3D>? shape = null, RelativisticNozzle? nozzle = null)
    {
        if (nozzle is not null && (matter.ShearSpeed > 0 || grid.Z != 1 || grid.Edges.X != FieldEdge.Open || grid.Edges.Y != FieldEdge.Open))
            throw new ArgumentException("軸のまわりに一様な流れは、流体だけを、X を軸からの距離、Y を軸に沿う位置とする開いた格子で解けます。");
        if (grid.Edges.X == FieldEdge.Conductor || grid.Edges.Y == FieldEdge.Conductor || grid.Edges.Z == FieldEdge.Conductor)
            throw new ArgumentException("電気を通す壁には対応していません。");
        if (matter.HeatRatio is not (> 1 and <= 2) || matter.LongitudinalSpeed >= 1)
            throw new ArgumentException("音が光より速くなる物質です。比熱比は 1 より大きく 2 以下、縦波の速さは光速より小さくしてください。");
        (this.accelerator, this.grid) = (accelerator, grid);
        var blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? 256 : 1;
        this.shape = new FieldShape(grid, 0) with { Block = blockSize };
        blocks = (grid.Count + blockSize - 1) / blockSize;
        this.matter = new((float)matter.HeatRatio, (float)(matter.Bulk / matter.HeatRatio), (float)(matter.Bulk / (matter.HeatRatio - 1) / matter.Density), (float)(matter.ShearSpeed * matter.ShearSpeed), nozzle is null ? 0 : 1, nozzle?.Radius ?? 0, nozzle?.Depth ?? 0);
        var (n, h) = (grid.Count, grid.Spacing);
        var (u, a, w) = (new float[5 * n], new float[matter.ShearSpeed > 0 ? 9 * n : nozzle is null ? 9 : n], new float[5 * n]);
        for (var i = 0; i < n; i++)
        {
            var corner = h * new Vector3D(i % grid.X, i / grid.X % grid.Y, i / (grid.X * grid.Y));
            var s = start(corner + 0.5 * h * Vector3D.One);
            if (Vector3D.Dot(s.Velocity, s.Velocity) >= 1)
                throw new ArgumentException("速さを光速より小さくしてください。");
            var full = new Vector3D[3];
            if (matter.ShearSpeed > 0)
                for (var axis = 0; axis < 3; axis++)
                {
                    // 格子の両端の差。写像が端で飛ばないよう、格子が1つの向きには変形していないとみなす。
                    var (middle, half) = (corner + 0.5 * h * Vector3D.One, 0.5 * h * Unit(axis));
                    full[axis] = shape is null ? Unit(axis) : (shape(middle + half) - shape(middle - half)) * (1 / h);
                    for (var k = 0; k < 3; k++)
                        a[(3 * k + axis) * n + i] = (float)Part(full[axis], k);
                }
            var g = s.Gamma;
            var (rho, p) = (s.Density, s.Pressure);
            var energy = rho + (p + matter.Bulk) / (matter.HeatRatio - 1) - rho * matter.Bulk / (matter.HeatRatio - 1) / matter.Density;
            var (more, push) = Shear(full, s.Velocity, rho);
            var all = energy + more.Own + p;
            var momentum = all * g * g * s.Velocity + push;
            u[i] = (float)(rho * g);
            if (nozzle is { } mouth && mouth.Holds(i % grid.X, i / grid.X % grid.Y))
                a[i] = u[i];
            // 静止質量の分を先に引き、残りのエネルギーが丸めで失われないようにする。
            u[4 * n + i] = (float)(all * g * g - p + more.Moving - rho * g);
            for (var axis = 0; axis < 3; axis++)
            {
                u[(1 + axis) * n + i] = (float)Part(momentum, axis);
                w[(1 + axis) * n + i] = (float)(g * Part(s.Velocity, axis));
            }
            (w[i], w[4 * n + i]) = ((float)rho, (float)p);
        }
        (matterFlow, matterBefore, map, mapBefore, state) = (accelerator.Allocate1D(u), accelerator.Allocate1D(u), accelerator.Allocate1D(a), accelerator.Allocate1D(a), accelerator.Allocate1D(w));
        (flux, speed) = (accelerator.Allocate1D<float>(3 * flows * n), accelerator.Allocate1D<float>(blocks));
        read = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, Substance, Views>(ReadState);
        pass = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, Substance, Views>(Pass);
        measure = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, Substance, Views, ArrayView<float>>(Measure);
        advance = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, Substance, Views, Views, Pace>(Advance);

        // 形のゆがみが持つエネルギーと、それが運ぶ運動量。カーネルの Strain と同じ式。
        ((double Own, double Moving), Vector3D) Shear(Vector3D[] columns, Vector3D v, double rho)
        {
            if (matter.ShearSpeed == 0)
                return ((0, 0), Vector3D.Zero);
            var flow = columns[0] * v.X + columns[1] * v.Y + columns[2] * v.Z;
            var g = new double[3, 3];
            for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++)
                    g[i, j] = columns.Sum(c => Part(c, i) * Part(c, j)) - Part(flow, i) * Part(flow, j);
            var trace = g[0, 0] + g[1, 1] + g[2, 2];
            var square = 0.0;
            var turned = new double[3];
            for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++)
                {
                    square += g[i, j] * g[i, j];
                    turned[i] += (g[i, j] - (i == j ? trace / 3 : 0)) * Part(flow, j);
                }
            var stiff = rho * matter.ShearSpeed * matter.ShearSpeed;
            var pulled = new Vector3D(turned[0], turned[1], turned[2]);
            return ((stiff * (square - trace * trace / 3) / 4, stiff * Vector3D.Dot(pulled, flow)), stiff * new Vector3D(Vector3D.Dot(pulled, columns[0]), Vector3D.Dot(pulled, columns[1]), Vector3D.Dot(pulled, columns[2])));
        }
    }

    /// <summary>物質全体を押す力 ÷ 静止質量。止まっている人から見た値で、どこでも同じ。</summary>
    public Vector3D Thrust { get; set; }

    /// <summary>光が進む距離で測った時刻。</summary>
    public double Time { get; private set; }
    public int Steps { get; private set; }

    private Views Now => new(matterFlow.View, map.View, state.View, flux.View);

    /// <summary>時刻 end まで進める。刻みは、最も速い波が格子の幅の courant 倍だけ進む時間。</summary>
    public void Advance(double end, double courant = 0.4)
    {
        var (now, before) = (Now, new Views(matterBefore.View, mapBefore.View, state.View, flux.View));
        while (Time < end)
        {
            read(blocks, shape, matter, now);
            measure(blocks, shape, matter, now, speed.View);
            var fastest = speed.GetAsArray1D().Max();
            if (!float.IsFinite(fastest))
                throw new InvalidOperationException("光速に近い物質の計算が発散しました。");
            var dt = Math.Min(courant * grid.Spacing / fastest, end - Time);
            matterFlow.View.CopyTo(matterBefore.View);
            map.View.CopyTo(mapBefore.View);
            var push = Thrust * dt;
            var pace = new Pace((float)(dt / grid.Spacing), 0, (float)push.X, (float)push.Y, (float)push.Z);
            // 2段の Runge–Kutta 法。2段目は、進めた値と初めの値の平均になる。
            for (var stage = 0; stage < 2; stage++)
            {
                if (stage > 0)
                    read(blocks, shape, matter, now);
                pass(blocks, shape, matter, now);
                advance(blocks, shape, matter, now, before, pace with { Keep = stage == 0 ? 0 : 0.5f });
            }
            accelerator.Synchronize();
            Time = end - Time <= dt ? end : Time + dt;
            Steps++;
        }
    }

    /// <summary>格子の中心の状態。</summary>
    public RelativisticState[] Read()
    {
        read(blocks, shape, matter, Now);
        accelerator.Synchronize();
        var (w, n) = (state.GetAsArray1D(), grid.Count);
        return [.. Enumerable.Range(0, n).Select(i =>
        {
            var u = new Vector3D(w[n + i], w[2 * n + i], w[3 * n + i]);
            return new RelativisticState(w[i], u * (1 / Math.Sqrt(1 + Vector3D.Dot(u, u))), w[4 * n + i]);
        })];
    }

    /// <summary>格子ごとの、吹き出し口から出た物質の割合。吹き出し口のある流れだけで使う。</summary>
    public float[] Shares()
    {
        accelerator.Synchronize();
        var (tagged, all) = (map.GetAsArray1D(), matterFlow.GetAsArray1D());
        return [.. tagged.Select((v, i) => Math.Clamp(v / all[i], 0, 1))];
    }

    /// <summary>静止質量、運動量、エネルギー（静止質量の分を除く）の合計。</summary>
    public (double Mass, Vector3D Momentum, double Energy) Totals()
    {
        var (u, n, volume) = (matterFlow.GetAsArray1D(), grid.Count, Math.Pow(grid.Spacing, 3));
        double Sum(int part) => u.AsSpan(part * n, n).ToArray().Sum(v => (double)v) * volume;
        return (Sum(0), new(Sum(1), Sum(2), Sum(3)), Sum(4));
    }

    public void Dispose()
    {
        foreach (var buffer in (IDisposable[])[matterFlow, matterBefore, map, mapBefore, state, flux, speed])
            buffer.Dispose();
    }

    private static double Part(Vector3D v, int axis) => axis switch { 0 => v.X, 1 => v.Y, _ => v.Z };
    private static Vector3D Unit(int axis) => axis switch { 0 => Vector3D.UnitX, 1 => Vector3D.UnitY, _ => Vector3D.UnitZ };

    /// <summary>1ステップの長さと、力。</summary>
    public readonly record struct Pace(float Ratio, float Keep, float PushX, float PushY, float PushZ);

    /// <summary>カーネルに渡す物質の性質。圧力は (γ−1)(エネルギー密度 − 質量) − γ Stiff の形で決まる。</summary>
    /// <param name="Stiff">体積弾性率 ÷ γ。気体では 0。</param>
    /// <param name="Rest">変形していない時のエネルギーを 0 とするために引く、質量あたりのエネルギー。</param>
    /// <param name="Shear">横波の速さの2乗。流体では 0。</param>
    /// <param name="Round">1 なら、X を軸からの距離とする、軸のまわりに一様な流れ。Y の始めの端は、鏡に映したように流れを跳ね返す。</param>
    /// <param name="Mouth">値を保つ、吹き出し口の格子の数。軸から外の向き。</param>
    /// <param name="Throat">同じく、軸に沿う向き。</param>
    public readonly record struct Substance(float HeatRatio, float Stiff, float Rest, float Shear, int Round, int Mouth, int Throat);

    /// <summary>カーネルに渡す配列。State は、密度、速度 × ローレンツ因子、圧力の順。</summary>
    public readonly record struct Views(ArrayView<float> Matter, ArrayView<float> Map, ArrayView<float> State, ArrayView<float> Flux);

    /// <summary>面の片側の状態。U は速度 × ローレンツ因子で、面に垂直な成分と、面に沿う2つの成分。A は、面に垂直、沿う2つの向きの順の、写像の勾配。</summary>
    public struct Side
    {
        public float Density, U, U1, U2, Pressure;
        public Float3x A, A1, A2;
    }

    /// <summary>物質の座標の3成分。</summary>
    public readonly record struct Float3x(float X, float Y, float Z)
    {
        public static Float3x operator +(Float3x a, Float3x b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Float3x operator *(Float3x a, float s) => new(a.X * s, a.Y * s, a.Z * s);
        public static float Dot(Float3x a, Float3x b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    }

    /// <summary>保存する量か、その流れ。</summary>
    public readonly record struct Flow(float Mass, float Normal, float First, float Second, float Energy)
    {
        public static Flow operator +(Flow a, Flow b) => new(a.Mass + b.Mass, a.Normal + b.Normal, a.First + b.First, a.Second + b.Second, a.Energy + b.Energy);
        public static Flow operator -(Flow a, Flow b) => new(a.Mass - b.Mass, a.Normal - b.Normal, a.First - b.First, a.Second - b.Second, a.Energy - b.Energy);
        public static Flow operator *(Flow a, float s) => new(a.Mass * s, a.Normal * s, a.First * s, a.Second * s, a.Energy * s);
    }

    /// <summary>
    /// 形のゆがみによる、エネルギーの密度 Own、応力のうち静止している人に見える分 Moving（エネルギー）、P（運動量）、T（面に垂直な応力の3成分）。
    /// </summary>
    public struct Tension
    {
        public float Own, Moving, P, P1, P2, T, T1, T2;
    }

    /// <summary>
    /// 物質とともに動く人から見た変形 G = AAᵀ − (Av)(Av)ᵀ を求め、応力 ρ c_s² (G² − tr(G) G / 3) を、止まっている人から見た成分にする。
    /// </summary>
    private static Tension Strain(float shear, float density, Float3x a, Float3x a1, Float3x a2, float v, float v1, float v2)
    {
        var w = a * v + a1 * v1 + a2 * v2;
        var xx = a.X * a.X + a1.X * a1.X + a2.X * a2.X - w.X * w.X;
        var yy = a.Y * a.Y + a1.Y * a1.Y + a2.Y * a2.Y - w.Y * w.Y;
        var zz = a.Z * a.Z + a1.Z * a1.Z + a2.Z * a2.Z - w.Z * w.Z;
        var xy = a.X * a.Y + a1.X * a1.Y + a2.X * a2.Y - w.X * w.Y;
        var xz = a.X * a.Z + a1.X * a1.Z + a2.X * a2.Z - w.X * w.Z;
        var yz = a.Y * a.Z + a1.Y * a1.Z + a2.Y * a2.Z - w.Y * w.Z;
        var third = (xx + yy + zz) / 3;
        (xx, yy, zz) = (xx - third, yy - third, zz - third);
        var stiff = density * shear;
        var m = Turned(xx, yy, zz, xy, xz, yz, w);
        var n = Turned(xx, yy, zz, xy, xz, yz, a);
        return new()
        {
            Own = stiff * (xx * xx + yy * yy + zz * zz + 2 * (xy * xy + xz * xz + yz * yz)) / 4,
            Moving = stiff * Float3x.Dot(m, w), P = stiff * Float3x.Dot(m, a), P1 = stiff * Float3x.Dot(m, a1), P2 = stiff * Float3x.Dot(m, a2),
            T = stiff * Float3x.Dot(n, a), T1 = stiff * Float3x.Dot(n, a1), T2 = stiff * Float3x.Dot(n, a2),
        };
    }

    private static Float3x Turned(float xx, float yy, float zz, float xy, float xz, float yz, Float3x k) =>
        new(xx * k.X + xy * k.Y + xz * k.Z, xy * k.X + yy * k.Y + yz * k.Z, xz * k.X + yz * k.Y + zz * k.Z);

    private static Float3x Column(ArrayView<float> map, int n, int axis, int i) => new(map[axis * n + i], map[(3 + axis) * n + i], map[(6 + axis) * n + i]);

    /// <summary>質量を除いたエネルギーの密度。圧力と密度から決まる。</summary>
    private static float Inner(Substance m, float density, float pressure) => (pressure + m.HeatRatio * m.Stiff) / (m.HeatRatio - 1) - density * m.Rest;

    /// <summary>保存する量から、密度、速度、圧力を求める。圧力を1つの未知数とする方程式を、ニュートン法で解く。</summary>
    private static void ReadState(Index1D block, FieldShape s, Substance m, Views v)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
        {
            float mass = v.Matter[i], x = v.Matter[n + i], y = v.Matter[2 * n + i], z = v.Matter[3 * n + i], energy = v.Matter[4 * n + i];
            float ux = v.State[n + i], uy = v.State[2 * n + i], uz = v.State[3 * n + i], pressure = v.State[4 * n + i];
            var gamma = XMath.Sqrt(1 + ux * ux + uy * uy + uz * uz);
            var tension = new Tension();
            // 応力の分は、前の速度で見積もって引き、答えが変わらなくなるまで繰り返す。流体では1回で済む。
            for (var round = 0; round < 40; round++)
            {
                if (m.Shear > 0)
                    tension = Strain(m.Shear, mass / gamma, Column(v.Map, n, 0, i), Column(v.Map, n, 1, i), Column(v.Map, n, 2, i), ux / gamma, uy / gamma, uz / gamma);
                float px = x - tension.P, py = y - tension.P1, pz = z - tension.P2, rest = energy - tension.Moving;
                var square = px * px + py * py + pz * pz;
                // 全エネルギー + 圧力は、運動量より大きい。
                var least = XMath.Sqrt(square) * (1 + 1e-6f) - rest - mass;
                pressure = XMath.Max(pressure, least);
                for (var k = 0; k < 30; k++)
                {
                    var all = rest + mass + pressure;
                    var speed2 = XMath.Min(square / (all * all), 1 - 1e-6f);
                    gamma = 1 / XMath.Sqrt(1 - speed2);
                    var density = mass / gamma;
                    // エネルギー密度 − 質量の密度。大きな数の引き算を避けた形。
                    var inner = rest * (1 - speed2) - density * speed2 * gamma / (gamma + 1) - pressure * speed2;
                    var found = (m.HeatRatio - 1) * (inner - tension.Own + density * m.Rest) - m.HeatRatio * m.Stiff;
                    var sound = SoundSquare(m, density, pressure);
                    var change = (found - pressure) / (1 - speed2 * sound);
                    var next = XMath.Max(pressure + change, least);
                    if (m.Stiff == 0)
                        next = XMath.Max(next, 1e-12f * mass);
                    var done = XMath.Abs(next - pressure) <= 1e-7f * (pressure + m.HeatRatio * m.Stiff);
                    pressure = next;
                    if (done)
                        break;
                }
                var total = rest + mass + pressure;
                gamma = 1 / XMath.Sqrt(1 - XMath.Min(square / (total * total), 1 - 1e-6f));
                float nx = gamma * px / total, ny = gamma * py / total, nz = gamma * pz / total;
                var moved = XMath.Abs(nx - ux) + XMath.Abs(ny - uy) + XMath.Abs(nz - uz);
                (ux, uy, uz) = (nx, ny, nz);
                gamma = XMath.Sqrt(1 + ux * ux + uy * uy + uz * uz);
                if (m.Shear == 0 || moved <= 1e-6f * gamma)
                    break;
            }
            v.State[i] = mass / gamma;
            v.State[n + i] = ux;
            v.State[2 * n + i] = uy;
            v.State[3 * n + i] = uz;
            v.State[4 * n + i] = pressure;
        }
    }

    /// <summary>圧力だけで伝わる音の速さの2乗。</summary>
    private static float SoundSquare(Substance m, float density, float pressure) =>
        m.HeatRatio * (pressure + m.Stiff) / (density + Inner(m, density, pressure) + pressure);

    /// <summary>止まっている人から見た、最も速い波の速さ。軸の正の向きと負の向き。</summary>
    private static (float Low, float High) Waves(Substance m, Side k)
    {
        var square = k.U * k.U + k.U1 * k.U1 + k.U2 * k.U2;
        var gamma2 = 1 + square;
        var sound = SoundSquare(m, k.Density, k.Pressure);
        if (m.Shear > 0)
        {
            // 引き延ばした物では、波も速くなる。A の大きさで上から見積もる。
            var stretch = (Float3x.Dot(k.A, k.A) + Float3x.Dot(k.A1, k.A1) + Float3x.Dot(k.A2, k.A2)) / 3;
            sound += 4f / 3 * m.Shear * k.Density * stretch * stretch / (k.Density + Inner(m, k.Density, k.Pressure) + k.Pressure);
        }
        sound = XMath.Min(sound, 0.9999f);
        // 速度の合成。横に動いている分だけ、進む向きの速さは減る。
        var normal2 = k.U * k.U / gamma2;
        var speed2 = square / gamma2;
        var root = XMath.Sqrt(sound * (1 - normal2 - (speed2 - normal2) * sound) / gamma2);
        var (middle, bottom) = (k.U / XMath.Sqrt(gamma2) * (1 - sound), 1 - speed2 * sound);
        return ((middle - root) / bottom, (middle + root) / bottom);
    }

    /// <summary>波が進む速さの、軸ごとの和の、ブロックの中での最大。</summary>
    private static void Measure(Index1D block, FieldShape s, Substance m, Views v, ArrayView<float> speed)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        float fastest = 0;
        for (int i = block * s.Block; i < end; i++)
        {
            float total = 0;
            for (var axis = 0; axis < 3; axis++)
                if (s.Along(axis, i).Count > 1)
                {
                    var (low, high) = Waves(m, Look(v, m, n, axis, i, i, i, 0));
                    total += XMath.Max(-low, high);
                }
            // 値が壊れた格子があれば、それを残して呼び出し側に知らせる。
            if (!float.IsNaN(fastest) && !(total <= fastest))
                fastest = total;
        }
        speed[block] = fastest;
    }

    /// <summary>それぞれの格子の、手前の面を通る流れを求める。</summary>
    private static void Pass(Index1D block, FieldShape s, Substance m, Views v)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
            for (var axis = 0; axis < 3; axis++)
            {
                var along = s.Along(axis, i);
                Side left, right;
                if (along.Count == 1)
                    // 解かない向きには一様なので、その格子の値だけで決まる。
                    left = right = Look(v, m, n, axis, i, i, i, 0);
                else
                {
                    var back = along.Back(i);
                    left = Look(v, m, n, axis, s.Along(axis, back).Back(back), back, i, 0.5f);
                    right = Look(v, m, n, axis, back, i, along.Next(i), -0.5f);
                    if (m.Round != 0 && axis == 1 && back == i)
                    {
                        // 鏡の面。向こう側では、同じ流れが逆向きに進んでいる。
                        left = right;
                        left.U = -right.U;
                    }
                }
                Store(v, n, i, axis, m, left, right);
                if (m.Round != 0)
                {
                    // 吹き出し口から出た物質の割合は、流れと一緒に運ばれる。
                    var (to, back) = (axis * flows * n + i, along.Back(i));
                    var through = v.Flux[to];
                    v.Flux[to + 5 * n] = through * (through > 0 ? Share(v, along.Count == 1 ? i : s.Along(axis, back).Back(back), back, i, 0.5f) : Share(v, back, i, along.Next(i), -0.5f));
                }
            }
    }

    private static void Store(Views v, int n, int i, int axis, Substance m, Side l, Side r)
    {
        var (heldL, flowL) = Move(m, l);
        var (heldR, flowR) = Move(m, r);
        var (lowL, highL) = Waves(m, l);
        var (lowR, highR) = Waves(m, r);
        float low = XMath.Min(lowL, lowR), high = XMath.Max(highL, highR);
        Flow flow;
        float share;
        if (low >= 0)
            (flow, share) = (flowL, 0);
        else if (high <= 0)
            (flow, share) = (flowR, 1);
        else
        {
            var width = 1 / (high - low);
            var middle = (heldR * high - heldL * low + flowL - flowR) * width;
            flow = (flowL * high - flowR * low + (heldR - heldL) * (low * high)) * width;
            share = -low * width;
            if (m.Shear == 0)
                flow = Contact(l, r, heldL, heldR, flowL, flowR, low, high, middle, flow);
        }
        var to = axis * flows * n + i;
        v.Flux[to] = flow.Mass;
        v.Flux[to + n] = flow.Normal;
        v.Flux[to + 2 * n] = flow.First;
        v.Flux[to + 3 * n] = flow.Second;
        v.Flux[to + 4 * n] = flow.Energy;
        if (m.Shear == 0)
            return;
        // 変形していない時の場所が、面を通り過ぎる速さ。波に挟まれた所では、A の面に垂直な成分の飛びで薄める。
        float gammaL = Gamma(l), gammaR = Gamma(r);
        var past = (l.A * l.U + l.A1 * l.U1 + l.A2 * l.U2) * ((1 - share) / gammaL) + (r.A * r.U + r.A1 * r.U1 + r.A2 * r.U2) * (share / gammaR);
        if (low < 0 && high > 0)
            past += (r.A + l.A * -1) * (low * high / (high - low));
        v.Flux[to + 5 * n] = past.X;
        v.Flux[to + 6 * n] = past.Y;
        v.Flux[to + 7 * n] = past.Z;
    }

    private static float Gamma(Side k) => XMath.Sqrt(1 + k.U * k.U + k.U1 * k.U1 + k.U2 * k.U2);

    /// <summary>流体の、接触面を区別した流れ（HLLC 法、Mignone–Bodo 2005）。</summary>
    /// <param name="middle">2つの波に挟まれた所の平均。</param>
    /// <param name="mean">接触面を区別しない流れ（HLL 法）。</param>
    private static Flow Contact(Side l, Side r, Flow heldL, Flow heldR, Flow flowL, Flow flowR, float low, float high, Flow middle, Flow mean)
    {
        // エネルギーには、分けて持っている質量の分を足す。
        float energy = middle.Energy + middle.Mass, through = mean.Energy + mean.Mass;
        var b = energy + mean.Normal;
        var root = XMath.Sqrt(XMath.Max(0, b * b - 4 * through * middle.Normal));
        // 引き算で桁が落ちない形の、2次方程式の解。
        var contact = b + root > 0 ? 2 * middle.Normal / (b + root) : 0;
        var pressure = mean.Normal - through * contact;
        var left = contact >= 0;
        var (k, held, flow, wave) = left ? (l, heldL, flowL, low) : (r, heldR, flowR, high);
        var v = k.U / Gamma(k);
        var (width, before) = (1 / (wave - contact), wave - v);
        var all = ((held.Energy + held.Mass) * before + pressure * contact - k.Pressure * v) * width;
        var mass = held.Mass * before * width;
        var star = new Flow(mass, (held.Normal * before + pressure - k.Pressure) * width, held.First * before * width, held.Second * before * width, all - mass);
        return flow + (star - held) * wave;
    }

    /// <summary>状態 k が持つ保存量と、そのまま流れる時の流れ。</summary>
    private static (Flow Held, Flow Moving) Move(Substance m, Side k)
    {
        var gamma = Gamma(k);
        float v = k.U / gamma, v1 = k.U1 / gamma, v2 = k.U2 / gamma;
        var t = m.Shear > 0 ? Strain(m.Shear, k.Density, k.A, k.A1, k.A2, v, v1, v2) : new Tension();
        var mass = k.Density * gamma;
        var inner = Inner(m, k.Density, k.Pressure) + t.Own;
        var all = (k.Density + inner + k.Pressure) * gamma;
        var u2 = gamma * gamma - 1;
        var held = new Flow(mass, all * k.U + t.P, all * k.U1 + t.P1, all * k.U2 + t.P2,
            mass * (u2 / (gamma + 1)) + inner * gamma * gamma + k.Pressure * u2 + t.Moving);
        var flow = new Flow(mass * v, all * k.U * v + k.Pressure + t.T, all * k.U1 * v + t.T1, all * k.U2 * v + t.T2, held.Normal - mass * v);
        return (held, flow);
    }

    /// <summary>格子 here の中の傾きを制限付きで見積もり、中心から offset 格子だけ離れた面の値を求める。</summary>
    private static Side Look(Views v, Substance m, int n, int axis, int back, int here, int next, float offset)
    {
        var (first, second) = ((axis + 1) % 3, (axis + 2) % 3);
        var side = new Side
        {
            Density = Value(v.State, 0, back, here, next, offset),
            U = Value(v.State, (1 + axis) * n, back, here, next, offset),
            U1 = Value(v.State, (1 + first) * n, back, here, next, offset),
            U2 = Value(v.State, (1 + second) * n, back, here, next, offset),
            Pressure = Value(v.State, 4 * n, back, here, next, offset),
        };
        if (m.Shear > 0)
        {
            side.A = Mapped(v.Map, n, axis, back, here, next, offset);
            side.A1 = Mapped(v.Map, n, first, back, here, next, offset);
            side.A2 = Mapped(v.Map, n, second, back, here, next, offset);
        }
        return side;
    }

    private static Float3x Mapped(ArrayView<float> map, int n, int axis, int back, int here, int next, float offset) => new(
        Value(map, axis * n, back, here, next, offset), Value(map, (3 + axis) * n, back, here, next, offset), Value(map, (6 + axis) * n, back, here, next, offset));

    private static float Share(Views v, int back, int here, int next, float offset)
    {
        var middle = v.Map[here] / v.Matter[here];
        var (a, b) = (middle - v.Map[back] / v.Matter[back], v.Map[next] / v.Matter[next] - middle);
        return a * b > 0 ? middle + offset * (2 * a * b / (a + b)) : middle;
    }

    private static float Value(ArrayView<float> state, int part, int back, int here, int next, float offset)
    {
        var middle = state[part + here];
        var (a, b) = (middle - state[part + back], state[part + next] - middle);
        // 両側の傾きの調和平均（van Leer）。山と谷では 0 にして、新しい山を作らない。
        return a * b > 0 ? middle + offset * (2 * a * b / (a + b)) : middle;
    }

    /// <summary>流れの差と力で進め、Keep の割合で初めの値と混ぜる。</summary>
    private static void Advance(Index1D block, FieldShape s, Substance m, Views v, Views before, Pace pace)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
            if (m.Round == 0 || i % s.X >= m.Mouth || i / s.X >= m.Throat)
                Change(i, s, m, v, before, pace);
    }

    private static void Change(int i, FieldShape s, Substance m, Views v, Views before, Pace pace)
    {
        var n = s.Count;
        float tagged = 0, mass = 0, x = 0, y = 0, z = 0, energy = 0;
        for (var axis = 0; axis < 3; axis++)
        {
            // 開いた端では、最後の面の流れを、1つ手前の面と同じとみなす。
            var (from, next) = (axis * flows * n, s.Along(axis, i).Next(i));
            // 軸から離れる向きでは、面の広さが距離に比例する。
            float wide = 1, narrow = 1;
            if (m.Round != 0 && axis == 0)
                (wide, narrow) = ((i % s.X + 1) / (i % s.X + 0.5f), i % s.X / (i % s.X + 0.5f));
            mass += wide * v.Flux[from + next] - narrow * v.Flux[from + i];
            energy += wide * v.Flux[from + 4 * n + next] - narrow * v.Flux[from + 4 * n + i];
            var normal = wide * v.Flux[from + n + next] - narrow * v.Flux[from + n + i];
            var first = wide * v.Flux[from + 2 * n + next] - narrow * v.Flux[from + 2 * n + i];
            var second = wide * v.Flux[from + 3 * n + next] - narrow * v.Flux[from + 3 * n + i];
            x += axis == 0 ? normal : axis == 1 ? second : first;
            y += axis == 1 ? normal : axis == 2 ? second : first;
            z += axis == 2 ? normal : axis == 0 ? second : first;
            if (m.Round != 0)
                tagged += wide * v.Flux[from + 5 * n + next] - narrow * v.Flux[from + 5 * n + i];
            // どの場所の物質かを表す写像の勾配は、その軸に沿う流れだけで変わる。
            if (m.Shear > 0)
                for (var k = 0; k < 3; k++)
                    Mix(v.Map, before.Map, (3 * k + axis) * n + i, (v.Flux[from + (5 + k) * n + next] - v.Flux[from + (5 + k) * n + i]) * pace.Ratio, pace.Keep);
        }
        if (m.Round != 0)
        {
            // 横から押す圧力が、外へ押し出す分。静かな所では、面の広さの違いとちょうど打ち消し合う。
            x -= v.State[4 * n + i] / (i % s.X + 0.5f);
            Mix(v.Map, before.Map, i, tagged * pace.Ratio, pace.Keep);
        }
        // 力は静止質量に比例し、仕事の分だけエネルギーが増える。
        var held = v.Matter[i];
        var gamma = XMath.Sqrt(1 + v.State[n + i] * v.State[n + i] + v.State[2 * n + i] * v.State[2 * n + i] + v.State[3 * n + i] * v.State[3 * n + i]);
        var work = (pace.PushX * v.State[n + i] + pace.PushY * v.State[2 * n + i] + pace.PushZ * v.State[3 * n + i]) / gamma;
        Mix(v.Matter, before.Matter, i, mass * pace.Ratio, pace.Keep);
        Mix(v.Matter, before.Matter, n + i, x * pace.Ratio - held * pace.PushX, pace.Keep);
        Mix(v.Matter, before.Matter, 2 * n + i, y * pace.Ratio - held * pace.PushY, pace.Keep);
        Mix(v.Matter, before.Matter, 3 * n + i, z * pace.Ratio - held * pace.PushZ, pace.Keep);
        Mix(v.Matter, before.Matter, 4 * n + i, energy * pace.Ratio - held * work, pace.Keep);
    }

    private static void Mix(ArrayView<float> now, ArrayView<float> before, int k, float change, float keep) => now[k] = keep * before[k] + (1 - keep) * (now[k] - change);
}
