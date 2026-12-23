using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>磁場を持つ流体の、ある点の状態。磁場は、μ₀ = 1 とする単位で測る。</summary>
public readonly record struct PlasmaState(double Density, Vector3D Velocity, double Pressure, Vector3D Magnetic);

/// <summary>
/// 磁場を持つ流体の方程式（理想 MHD）を解く。抵抗の無い極限で、磁力線は流体とともに動く。
/// 質量、運動量、エネルギーは、格子の間の流れの差で進めるので、合計が変わらない。流れは HLLD 法で求める。
/// 磁場は格子の面に置き、辺の電場の差で進めるので、磁場の湧き出しは増えない（constrained transport）。空間、時間とも2次精度。
/// </summary>
public sealed class PlasmaSolver : IDisposable
{
    private const int flows = 7;

    private readonly FieldGrid grid;
    private readonly FieldShape shape;
    private readonly int blocks;
    private readonly double gamma;
    private readonly Accelerator accelerator;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> fluid, magnetic, fluidBefore, magneticBefore, state, flux, field, speed;
    private readonly Action<Index1D, FieldShape, PlasmaViews> read, pass, turn;
    private readonly Action<Index1D, FieldShape, PlasmaViews, ArrayView<float>> measure;
    private readonly Action<Index1D, FieldShape, PlasmaViews, ArrayView<float>, ArrayView<float>, float, float> advance;

    /// <param name="grid">端は Periodic か、流れがそのまま出ていく Open。</param>
    /// <param name="start">初めの状態。引数は場所。磁場は potential を渡せばそちらで決まる。</param>
    /// <param name="heatRatio">比熱比 γ。</param>
    /// <param name="potential">ベクトルポテンシャル。磁場の湧き出しを丸めの範囲で 0 にする。</param>
    public PlasmaSolver(Accelerator accelerator, FieldGrid grid, Func<Vector3D, PlasmaState> start, double heatRatio = 5.0 / 3, Func<Vector3D, Vector3D>? potential = null)
    {
        if (grid.Edges.X == FieldEdge.Conductor || grid.Edges.Y == FieldEdge.Conductor || grid.Edges.Z == FieldEdge.Conductor)
            throw new ArgumentException("電気を通す壁には対応していません。");
        (this.accelerator, this.grid, gamma) = (accelerator, grid, heatRatio);
        var blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? 256 : 1;
        shape = new FieldShape(grid, 0) with { Block = blockSize };
        blocks = (grid.Count + blockSize - 1) / blockSize;
        var (n, h) = (grid.Count, grid.Spacing);
        var (u, b) = (new float[5 * n], new float[3 * n]);
        for (var i = 0; i < n; i++)
        {
            var corner = h * new Vector3D(i % grid.X, i / grid.X % grid.Y, i / (grid.X * grid.Y));
            for (var axis = 0; axis < 3; axis++)
                b[axis * n + i] = (float)(potential is null ? Part(start(corner + 0.5 * h * (Vector3D.One - Unit(axis))).Magnetic, axis) : Curl(corner, axis));
        }
        for (var i = 0; i < n; i++)
        {
            var s = start(h * new Vector3D(i % grid.X + 0.5, i / grid.X % grid.Y + 0.5, i / (grid.X * grid.Y) + 0.5));
            double energy = s.Pressure / (gamma - 1) + s.Density * Vector3D.Dot(s.Velocity, s.Velocity) / 2;
            for (var axis = 0; axis < 3; axis++)
            {
                var along = shape.Along(axis, i);
                var middle = (b[axis * n + i] + b[axis * n + along.Next(i)]) / 2.0;
                energy += middle * middle / 2;
                u[(1 + axis) * n + i] = (float)(s.Density * Part(s.Velocity, axis));
            }
            (u[i], u[4 * n + i]) = ((float)s.Density, (float)energy);
        }
        (fluid, magnetic, fluidBefore, magneticBefore) = (accelerator.Allocate1D(u), accelerator.Allocate1D(b), accelerator.Allocate1D(u), accelerator.Allocate1D(b));
        (state, flux, field, speed) = (accelerator.Allocate1D<float>(8 * n), accelerator.Allocate1D<float>(3 * flows * n), accelerator.Allocate1D<float>(3 * n), accelerator.Allocate1D<float>(blocks));
        read = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, PlasmaViews>(ReadState);
        pass = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, PlasmaViews>(Pass);
        turn = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, PlasmaViews>(Turn);
        measure = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, PlasmaViews, ArrayView<float>>(Measure);
        advance = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, PlasmaViews, ArrayView<float>, ArrayView<float>, float, float>(Advance);

        // 面を貫く磁場は、面のふちに沿ったベクトルポテンシャルの和に等しい。
        double Curl(Vector3D corner, int axis)
        {
            var (p, q) = (Unit((axis + 1) % 3) * h, Unit((axis + 2) % 3) * h);
            double Along(Vector3D from, Vector3D edge, int part) => Part(potential!(from + edge * 0.5), part);
            return (Along(corner + p, q, (axis + 2) % 3) - Along(corner, q, (axis + 2) % 3) - Along(corner + q, p, (axis + 1) % 3) + Along(corner, p, (axis + 1) % 3)) / h;
        }
    }

    public double Time { get; private set; }
    public int Steps { get; private set; }

    /// <summary>時刻 end まで進める。刻みは、最も速い波が格子の幅の courant 倍だけ進む時間。</summary>
    public void Advance(double end, double courant = 0.8)
    {
        var views = new PlasmaViews(fluid.View, magnetic.View, state.View, flux.View, field.View, (float)gamma);
        while (Time < end)
        {
            read(blocks, shape, views);
            measure(blocks, shape, views, speed.View);
            var fastest = speed.GetAsArray1D().Max();
            if (!float.IsFinite(fastest))
                throw new InvalidOperationException("磁場を持つ流体の計算が発散しました。");
            var dt = Math.Min(courant * grid.Spacing / fastest, end - Time);
            var ratio = (float)(dt / grid.Spacing);
            fluid.View.CopyTo(fluidBefore.View);
            magnetic.View.CopyTo(magneticBefore.View);
            // 2段の Runge–Kutta 法。2段目は、進めた値と初めの値の平均になる。
            for (var stage = 0; stage < 2; stage++)
            {
                if (stage > 0)
                    read(blocks, shape, views);
                pass(blocks, shape, views);
                turn(blocks, shape, views);
                advance(blocks, shape, views, fluidBefore.View, magneticBefore.View, ratio, stage == 0 ? 0 : 0.5f);
            }
            accelerator.Synchronize();
            Time = end - Time <= dt ? end : Time + dt;
            Steps++;
        }
    }

    /// <summary>格子の中心の状態。</summary>
    public PlasmaState[] Read()
    {
        read(blocks, shape, new PlasmaViews(fluid.View, magnetic.View, state.View, flux.View, field.View, (float)gamma));
        accelerator.Synchronize();
        var (w, n) = (state.GetAsArray1D(), grid.Count);
        var found = new PlasmaState[n];
        for (var i = 0; i < n; i++)
            found[i] = new(w[i], new(w[n + i], w[2 * n + i], w[3 * n + i]), w[4 * n + i], new(w[5 * n + i], w[6 * n + i], w[7 * n + i]));
        return found;
    }

    /// <summary>奥行きの向きに一様な時の、格子の角でのベクトルポテンシャルの z 成分。X + 1 × Y + 1 点。磁力線は、この値の等高線になる。</summary>
    /// <remarks>面を貫く磁場の湧き出しが 0 なので、どの順に足しても同じ値になる。</remarks>
    public float[] Potential()
    {
        var (b, nx, ny, h) = (magnetic.GetAsArray1D(), grid.X, grid.Y, grid.Spacing);
        var a = new double[(nx + 1) * (ny + 1)];
        for (var j = 0; j <= ny; j++)
        for (var i = 0; i <= nx; i++)
            if (j > 0 && i < nx)
                a[j * (nx + 1) + i] = a[(j - 1) * (nx + 1) + i] + h * b[(j - 1) * nx + i];
            else if (j < ny && i > 0)
                a[j * (nx + 1) + i] = a[j * (nx + 1) + i - 1] - h * b[grid.Count + j * nx + i - 1];
            else if (i > 0)
                a[^1] = 2 * a[^(nx + 2)] - a[^(2 * nx + 3)];
        return Array.ConvertAll(a, v => (float)v);
    }

    /// <summary>質量、運動量、エネルギーの合計と、磁場の湧き出しの最大 × 格子の幅。</summary>
    public (double Mass, Vector3D Momentum, double Energy, double Divergence) Totals()
    {
        var (u, b, n, volume) = (fluid.GetAsArray1D(), magnetic.GetAsArray1D(), grid.Count, Math.Pow(grid.Spacing, 3));
        double Sum(int part) => u.AsSpan(part * n, n).ToArray().Sum(v => (double)v) * volume;
        var worst = 0.0;
        for (var i = 0; i < n; i++)
        {
            var total = 0.0;
            for (var axis = 0; axis < 3; axis++)
                total += (double)b[axis * n + shape.Along(axis, i).Next(i)] - b[axis * n + i];
            // 開いた端の外側の面は計算していない。
            if (!OnOpenEdge(i))
                worst = Math.Max(worst, Math.Abs(total));
        }
        return (Sum(0), new(Sum(1), Sum(2), Sum(3)), Sum(4), worst);

        bool OnOpenEdge(int i) => Enumerable.Range(0, 3).Select(axis => shape.Along(axis, i)).Any(a => a.Ring == 0 && a.At == a.Count - 1);
    }

    public void Dispose()
    {
        foreach (var buffer in (IDisposable[])[fluid, magnetic, fluidBefore, magneticBefore, state, flux, field, speed])
            buffer.Dispose();
    }

    private static double Part(Vector3D v, int axis) => axis switch { 0 => v.X, 1 => v.Y, _ => v.Z };
    private static Vector3D Unit(int axis) => axis switch { 0 => Vector3D.UnitX, 1 => Vector3D.UnitY, _ => Vector3D.UnitZ };

    /// <summary>密度、速度、圧力、格子の中心の磁場を求める。</summary>
    private static void ReadState(Index1D block, FieldShape s, PlasmaViews v)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
        {
            var density = v.Fluid[i];
            float moving = 0, held = 0;
            for (var axis = 0; axis < 3; axis++)
            {
                var velocity = v.Fluid[(1 + axis) * n + i] / density;
                var b = (v.Magnetic[axis * n + i] + v.Magnetic[axis * n + s.Along(axis, i).Next(i)]) / 2;
                v.State[(1 + axis) * n + i] = velocity;
                v.State[(5 + axis) * n + i] = b;
                moving += velocity * velocity;
                held += b * b;
            }
            v.State[i] = density;
            v.State[4 * n + i] = (v.Gamma - 1) * (v.Fluid[4 * n + i] - (density * moving + held) / 2);
        }
    }

    /// <summary>1つの刻みで波が進む速さ。軸ごとの速さの和の、ブロックの中での最大。</summary>
    private static void Measure(Index1D block, FieldShape s, PlasmaViews v, ArrayView<float> speed)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        float fastest = 0;
        for (int i = block * s.Block; i < end; i++)
        {
            float bx = v.State[5 * n + i], by = v.State[6 * n + i], bz = v.State[7 * n + i];
            float total = 0;
            for (var axis = 0; axis < 3; axis++)
                if (s.Along(axis, i).Count > 1)
                    total += XMath.Abs(v.State[(1 + axis) * n + i]) + Fast(v.Gamma, v.State[i], v.State[4 * n + i], v.State[(5 + axis) * n + i], bx * bx + by * by + bz * bz);
            // 値が壊れた格子があれば、それを残して呼び出し側に知らせる。
            if (!float.IsNaN(fastest) && !(total <= fastest))
                fastest = total;
        }
        speed[block] = fastest;
    }

    /// <summary>磁場と圧力の両方で伝わる、最も速い波の速さ。</summary>
    private static float Fast(float gamma, float density, float pressure, float normal, float square)
    {
        var (sound, all) = (gamma * pressure / density, (gamma * pressure + square) / density);
        return XMath.Sqrt((all + XMath.Sqrt(XMath.Max(0, all * all - 4 * sound * normal * normal / density))) / 2);
    }

    /// <summary>それぞれの格子の、手前の面を通る流れを求める。</summary>
    private static void Pass(Index1D block, FieldShape s, PlasmaViews v)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
            for (var axis = 0; axis < 3; axis++)
            {
                var along = s.Along(axis, i);
                if (along.Count == 1)
                {
                    // 解かない向きには一様なので、その格子の値だけで決まる。
                    Store(v, n, i, axis, Riemann(v.Gamma, Side(v, n, axis, i, i, i, 0), Side(v, n, axis, i, i, i, 0), v.Magnetic[axis * n + i]));
                    continue;
                }
                var back = along.Back(i);
                var left = Side(v, n, axis, s.Along(axis, back).Back(back), back, i, 0.5f);
                var right = Side(v, n, axis, back, i, along.Next(i), -0.5f);
                Store(v, n, i, axis, Riemann(v.Gamma, left, right, v.Magnetic[axis * n + i]));
            }
    }

    private static void Store(PlasmaViews v, int n, int i, int axis, PlasmaFlow f)
    {
        var to = axis * flows * n + i;
        v.Flux[to] = f.Mass;
        v.Flux[to + n] = f.Normal;
        v.Flux[to + 2 * n] = f.First;
        v.Flux[to + 3 * n] = f.Second;
        v.Flux[to + 4 * n] = f.Energy;
        v.Flux[to + 5 * n] = f.MagneticFirst;
        v.Flux[to + 6 * n] = f.MagneticSecond;
    }

    /// <summary>格子 here の中の傾きを制限付きで見積もり、中心から offset 格子だけ離れた面の値を求める。</summary>
    private static PlasmaSide Side(PlasmaViews v, int n, int axis, int back, int here, int next, float offset)
    {
        var (first, second) = ((axis + 1) % 3, (axis + 2) % 3);
        return new(
            Value(v.State, 0, back, here, next, offset),
            Value(v.State, (1 + axis) * n, back, here, next, offset),
            Value(v.State, (1 + first) * n, back, here, next, offset),
            Value(v.State, (1 + second) * n, back, here, next, offset),
            Value(v.State, 4 * n, back, here, next, offset),
            Value(v.State, (5 + first) * n, back, here, next, offset),
            Value(v.State, (5 + second) * n, back, here, next, offset));
    }

    private static float Value(ArrayView<float> state, int part, int back, int here, int next, float offset)
    {
        var middle = state[part + here];
        var (a, b) = (middle - state[part + back], state[part + next] - middle);
        // 両側の傾きの調和平均（van Leer）。山と谷では 0 にして、新しい山を作らない。
        return a * b > 0 ? middle + offset * (2 * a * b / (a + b)) : middle;
    }

    /// <summary>左右の状態が触れた面を通る流れ（HLLD 法、Miyoshi–Kusano 2005）。5つの波（速い波2つ、Alfvén 波2つ、接触面）を区別する。</summary>
    /// <param name="b">面を貫く磁場。</param>
    private static PlasmaFlow Riemann(float gamma, PlasmaSide l, PlasmaSide r, float b)
    {
        float squareL = b * b + l.B1 * l.B1 + l.B2 * l.B2, squareR = b * b + r.B1 * r.B1 + r.B2 * r.B2;
        float totalL = l.Pressure + squareL / 2, totalR = r.Pressure + squareR / 2;
        var energyL = l.Pressure / (gamma - 1) + (l.Density * (l.V * l.V + l.V1 * l.V1 + l.V2 * l.V2) + squareL) / 2;
        var energyR = r.Pressure / (gamma - 1) + (r.Density * (r.V * r.V + r.V1 * r.V1 + r.V2 * r.V2) + squareR) / 2;
        var fast = XMath.Max(Fast(gamma, l.Density, l.Pressure, b, squareL), Fast(gamma, r.Density, r.Pressure, b, squareR));
        float waveL = XMath.Min(l.V, r.V) - fast, waveR = XMath.Max(l.V, r.V) + fast;
        if (waveL >= 0)
            return Plain(l, totalL, energyL, b);
        if (waveR <= 0)
            return Plain(r, totalR, energyR, b);

        // 質量が波を横切る速さと、接触面の速さ、その両側で等しい圧力。
        float massL = l.Density * (waveL - l.V), massR = r.Density * (waveR - r.V);
        var middle = (massR * r.V - massL * l.V - totalR + totalL) / (massR - massL);
        var pressure = (massR * totalL - massL * totalR + massL * massR * (r.V - l.V)) / (massR - massL);
        var starL = Star(l, massL, waveL, middle, pressure, b, totalL, energyL);
        var starR = Star(r, massR, waveR, middle, pressure, b, totalR, energyR);
        float rootL = XMath.Sqrt(starL.Density), rootR = XMath.Sqrt(starR.Density), size = XMath.Abs(b), sign = b >= 0 ? 1 : -1;
        float turnL = middle - size / rootL, turnR = middle + size / rootR;
        var left = middle >= 0;
        var flow = left ? Move(Plain(l, totalL, energyL, b), l, energyL, starL, waveL) : Move(Plain(r, totalR, energyR, b), r, energyR, starR, waveR);
        if (left ? turnL >= 0 : turnR <= 0)
            return flow;

        // Alfvén 波の内側。
        var sum = rootL + rootR;
        var v1 = (rootL * starL.V1 + rootR * starR.V1 + (starR.B1 - starL.B1) * sign) / sum;
        var v2 = (rootL * starL.V2 + rootR * starR.V2 + (starR.B2 - starL.B2) * sign) / sum;
        var b1 = (rootL * starR.B1 + rootR * starL.B1 + rootL * rootR * (starR.V1 - starL.V1) * sign) / sum;
        var b2 = (rootL * starR.B2 + rootR * starL.B2 + rootL * rootR * (starR.V2 - starL.V2) * sign) / sum;
        var star = left ? starL : starR;
        var (root, wave) = left ? (-rootL * sign, turnL) : (rootR * sign, turnR);
        var gained = root * (star.V1 * star.B1 + star.V2 * star.B2 - v1 * b1 - v2 * b2);
        return new(flow.Mass, flow.Normal,
            flow.First + wave * star.Density * (v1 - star.V1), flow.Second + wave * star.Density * (v2 - star.V2),
            flow.Energy + wave * gained, flow.MagneticFirst + wave * (b1 - star.B1), flow.MagneticSecond + wave * (b2 - star.B2));
    }

    /// <summary>速い波の内側の状態。Pressure には、エネルギー密度を入れて返す。</summary>
    private static PlasmaSide Star(PlasmaSide k, float mass, float wave, float middle, float pressure, float b, float total, float energy)
    {
        var width = wave - middle;
        var bottom = mass * width - b * b;
        float v1 = k.V1, v2 = k.V2, b1 = k.B1, b2 = k.B2;
        // 分母が 0 に近い時は、横向きの成分が変わらない極限になる。
        if (XMath.Abs(bottom) > 1e-6f * pressure)
        {
            var (push, stretch) = (b * (middle - k.V) / bottom, (mass * (wave - k.V) - b * b) / bottom);
            (v1, v2, b1, b2) = (v1 - k.B1 * push, v2 - k.B2 * push, b1 * stretch, b2 * stretch);
        }
        var held = ((wave - k.V) * energy - total * k.V + pressure * middle + b * (k.V * b + k.V1 * k.B1 + k.V2 * k.B2 - middle * b - v1 * b1 - v2 * b2)) / width;
        return new(mass / width, middle, v1, v2, held, b1, b2);
    }

    /// <summary>状態 k がそのまま流れる時の流れ。</summary>
    private static PlasmaFlow Plain(PlasmaSide k, float total, float energy, float b) => new(
        k.Density * k.V, k.Density * k.V * k.V + total - b * b, k.Density * k.V * k.V1 - b * k.B1, k.Density * k.V * k.V2 - b * k.B2,
        (energy + total) * k.V - b * (k.V * b + k.V1 * k.B1 + k.V2 * k.B2), k.B1 * k.V - b * k.V1, k.B2 * k.V - b * k.V2);

    /// <summary>波 wave を越えて、状態 k から star に移った時の流れ。</summary>
    private static PlasmaFlow Move(PlasmaFlow f, PlasmaSide k, float energy, PlasmaSide star, float wave) => new(
        f.Mass + wave * (star.Density - k.Density), f.Normal + wave * (star.Density * star.V - k.Density * k.V),
        f.First + wave * (star.Density * star.V1 - k.Density * k.V1), f.Second + wave * (star.Density * star.V2 - k.Density * k.V2),
        f.Energy + wave * (star.Pressure - energy), f.MagneticFirst + wave * (star.B1 - k.B1), f.MagneticSecond + wave * (star.B2 - k.B2));

    /// <summary>格子の辺の電場を求める。まわりの4つの面の値を、流れの風上の傾きで補う（Gardiner–Stone 2005）。</summary>
    private static void Turn(Index1D block, FieldShape s, PlasmaViews v)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
            for (var c = 0; c < 3; c++)
            {
                var (a, b) = ((c + 1) % 3, (c + 2) % 3);
                int backA = s.Along(a, i).Back(i), backB = s.Along(b, i).Back(i), corner = s.Along(b, backA).Back(backA);
                int fluxA = a * flows * n, fluxB = b * flows * n;
                // a の面では −F(B_b)、b の面では +F(B_a) が、c の向きの電場になる。
                float a0 = -v.Flux[fluxA + 5 * n + backB], a1 = -v.Flux[fluxA + 5 * n + i];
                float b0 = v.Flux[fluxB + 6 * n + backA], b1 = v.Flux[fluxB + 6 * n + i];
                float low = Center(v, n, a, b, corner), right = Center(v, n, a, b, backB), up = Center(v, n, a, b, backA), high = Center(v, n, a, b, i);
                var sum = a0 + a1 + b0 + b1;
                sum += Upwind(v.Flux[fluxA + backB], b0 - low, b1 - right);
                sum += Upwind(v.Flux[fluxA + i], b0 - up, b1 - high);
                sum += Upwind(v.Flux[fluxB + backA], a0 - low, a1 - up);
                sum += Upwind(v.Flux[fluxB + i], a0 - right, a1 - high);
                v.Field[c * n + i] = sum / 4;
            }
    }

    private static float Upwind(float flow, float behind, float ahead) => flow > 0 ? behind : flow < 0 ? ahead : (behind + ahead) / 2;

    /// <summary>格子の中心の電場 −v×B の、a と b に垂直な成分。</summary>
    private static float Center(PlasmaViews v, int n, int a, int b, int i) =>
        v.State[(1 + b) * n + i] * v.State[(5 + a) * n + i] - v.State[(1 + a) * n + i] * v.State[(5 + b) * n + i];

    /// <summary>流れと電場の差で進め、keep の割合で初めの値と混ぜる。</summary>
    private static void Advance(Index1D block, FieldShape s, PlasmaViews v, ArrayView<float> fluidBefore, ArrayView<float> magneticBefore, float ratio, float keep)
    {
        var n = s.Count;
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
        {
            float mass = 0, x = 0, y = 0, z = 0, energy = 0;
            for (var axis = 0; axis < 3; axis++)
            {
                var along = s.Along(axis, i);
                // 開いた端では、最後の面の流れを、1つ手前の面と同じとみなす。
                var (from, next) = (axis * flows * n, along.Next(i));
                mass += v.Flux[from + next] - v.Flux[from + i];
                energy += v.Flux[from + 4 * n + next] - v.Flux[from + 4 * n + i];
                var normal = v.Flux[from + n + next] - v.Flux[from + n + i];
                var first = v.Flux[from + 2 * n + next] - v.Flux[from + 2 * n + i];
                var second = v.Flux[from + 3 * n + next] - v.Flux[from + 3 * n + i];
                x += axis == 0 ? normal : axis == 1 ? second : first;
                y += axis == 1 ? normal : axis == 2 ? second : first;
                z += axis == 2 ? normal : axis == 0 ? second : first;
            }
            Mix(v.Fluid, fluidBefore, i, mass * ratio, keep);
            Mix(v.Fluid, fluidBefore, n + i, x * ratio, keep);
            Mix(v.Fluid, fluidBefore, 2 * n + i, y * ratio, keep);
            Mix(v.Fluid, fluidBefore, 3 * n + i, z * ratio, keep);
            Mix(v.Fluid, fluidBefore, 4 * n + i, energy * ratio, keep);
            for (var a = 0; a < 3; a++)
            {
                var (b, c) = ((a + 1) % 3, (a + 2) % 3);
                var change = v.Field[c * n + s.Along(b, i).Next(i)] - v.Field[c * n + i] - v.Field[b * n + s.Along(c, i).Next(i)] + v.Field[b * n + i];
                Mix(v.Magnetic, magneticBefore, a * n + i, change * ratio, keep);
            }
        }
    }

    private static void Mix(ArrayView<float> now, ArrayView<float> before, int k, float change, float keep) => now[k] = keep * before[k] + (1 - keep) * (now[k] - change);
}

/// <summary>面の片側の状態。V、V1、V2 は、面に垂直な成分と、面に沿う2つの成分。</summary>
public readonly record struct PlasmaSide(float Density, float V, float V1, float V2, float Pressure, float B1, float B2);

/// <summary>面を通る流れ。</summary>
public readonly record struct PlasmaFlow(float Mass, float Normal, float First, float Second, float Energy, float MagneticFirst, float MagneticSecond);

/// <summary>カーネルに渡す配列。</summary>
public readonly record struct PlasmaViews(ArrayView<float> Fluid, ArrayView<float> Magnetic, ArrayView<float> State, ArrayView<float> Flux, ArrayView<float> Field, float Gamma);
