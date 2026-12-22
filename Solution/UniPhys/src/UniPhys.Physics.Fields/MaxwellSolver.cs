using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>電磁場の領域の端の扱い。</summary>
public enum FieldEdge
{
    /// <summary>電気を完全に通す壁。波を跳ね返す。</summary>
    Conductor,
    /// <summary>反対側の端とつながる。</summary>
    Periodic,
    /// <summary>外へ出ていく波を吸収する。</summary>
    Open,
}

/// <summary>電磁場を持つ格子。原点は領域の角。</summary>
/// <param name="Spacing">格子の幅。</param>
/// <param name="Edges">x、y、z の向きの端の扱い。格子が1つの向きは、必ず Periodic にする。</param>
public sealed record FieldGrid(int X, int Y, int Z, double Spacing, (FieldEdge X, FieldEdge Y, FieldEdge Z) Edges)
{
    public int Count => X * Y * Z;
    public int Index(int x, int y, int z) => x + X * (y + Y * z);

    /// <summary>電場の成分 axis を持つ点。格子の辺の中央。</summary>
    public Vector3D ElectricPoint(int axis, int x, int y, int z) => Spacing * new Vector3D(x + (axis == 0 ? 0.5 : 0), y + (axis == 1 ? 0.5 : 0), z + (axis == 2 ? 0.5 : 0));
}

/// <summary>その場所の物質の、真空に対する誘電率と透磁率、導電率。</summary>
public readonly record struct FieldMatter(double Permittivity = 1, double Permeability = 1, double Conductivity = 0);

/// <summary>電流を流す格子の辺。Density は、流れの強さが 1 の時の電流密度。</summary>
public readonly record struct FieldCurrent(int Axis, int Cell, double Density)
{
    /// <summary>2つ目の時間の変化に従う分。向きや時期の違う電流を、一度に流せる。</summary>
    public double Second { get; init; }
}

/// <summary>場を調べる点と、その値。</summary>
public record struct FieldPoint(float X, float Y, float Z);

/// <summary>ある時刻の場。成分ごとに、格子の数だけ並ぶ。磁束密度は、電場と同じ時刻の値。</summary>
public sealed record FieldState(float[] Electric, float[] Magnetic, double ElectricEnergy, double MagneticEnergy, double Heat)
{
    public double Energy => ElectricEnergy + MagneticEnergy;
}

/// <summary>
/// Maxwell 方程式を解く（Yee 格子の FDTD 法）。単位は c = ε₀ = μ₀ = 1。
/// 電場を格子の辺、磁場を面に置くので、磁場の湧き出しは増えず、電荷の保存とガウスの法則が丸めの範囲で保たれる。
/// </summary>
public sealed class MaxwellSolver : IDisposable
{
    /// <summary>波を吸収する層の厚さ（格子の数）。</summary>
    public const int Layer = 10;

    private readonly FieldGrid grid;
    private readonly FieldShape shape;
    private readonly int blockSize, blocks;
    private readonly FieldCurrent[] currents;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> electric, magnetic, keep, gain, stiffness, conductivity, heat, electricMemory, magneticMemory, profile, before, density;
    private readonly MemoryBuffer1D<int, Stride1D.Dense> edges;
    private readonly Accelerator accelerator;
    private readonly Action<Index1D, FieldShape, FieldViews> turnMagnetic;
    private readonly Action<Index1D, FieldShape, FieldViews, float> turnElectric;
    private readonly Action<Index1D, ArrayView<int>, ArrayView<float>, ArrayView<float>> remember;
    private readonly Action<Index1D, ArrayView<int>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, float> drive;
    private readonly Action<Index1D, FieldShape, FieldViews, ArrayView<FieldPoint>, ArrayView<FieldPoint>, int> probe;
    private readonly double[] permittivity;

    /// <param name="matter">格子の中心の物質。端の吸収する層の中は、真空にする。</param>
    /// <param name="currents">電流を流す場所。</param>
    /// <param name="start">初めの電場。</param>
    /// <param name="courant">時間の刻み ÷ 安定に解ける上限。</param>
    public MaxwellSolver(Accelerator accelerator, FieldGrid grid, Func<Vector3D, FieldMatter>? matter = null, IReadOnlyList<FieldCurrent>? currents = null, Func<int, Vector3D, double>? start = null, double courant = 0.95)
    {
        (this.accelerator, this.grid, this.currents) = (accelerator, grid, [.. currents ?? []]);
        Check(grid.X, grid.Edges.X);
        Check(grid.Y, grid.Edges.Y);
        Check(grid.Z, grid.Edges.Z);
        var axes = new[] { grid.X, grid.Y, grid.Z }.Count(n => n > 1);
        TimeStep = courant * grid.Spacing / Math.Sqrt(Math.Max(1, axes));
        shape = new(grid, (float)(TimeStep / grid.Spacing));
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? 1024 : 1;
        blocks = (grid.Count + blockSize - 1) / blockSize;

        var n = grid.Count;
        var cells = new FieldMatter[n];
        for (var i = 0; i < n; i++)
            cells[i] = matter?.Invoke(grid.Spacing * new Vector3D(i % grid.X + 0.5, i / grid.X % grid.Y + 0.5, i / (grid.X * grid.Y) + 0.5)) ?? new(1);
        permittivity = new double[3 * n];
        var (a, b, s, c, e) = (new float[3 * n], new float[3 * n], new float[3 * n], new float[3 * n], new float[3 * n]);
        Parallel.For(0, 3 * n, i =>
        {
            var (axis, cell) = (i / n, i % n);
            var (x, y, z) = (cell % grid.X, cell / grid.X % grid.Y, cell / (grid.X * grid.Y));
            // 電場の成分は、まわりの4つの格子の物質を平均する。境の面に沿う電場は両側で等しいため。
            double eps = 0, sigma = 0;
            for (var k = 0; k < 4; k++)
            {
                var (p, q) = (k & 1, k >> 1);
                var m = axis switch { 0 => At(x, y - p, z - q), 1 => At(x - p, y, z - q), _ => At(x - p, y - q, z) };
                (eps, sigma) = (eps + m.Permittivity / 4, sigma + m.Conductivity / 4);
            }
            // 導体の中の減り方を厳密に解く。導電率がどれだけ大きくても発散しない。
            var decay = sigma * TimeStep / eps;
            a[i] = (float)Math.Exp(-decay);
            b[i] = (float)((decay > 1e-9 ? -double.ExpM1(-decay) / decay : 1) / eps);
            // この解き方は、誘電率を少し大きくして真ん中の時刻の電場で熱を数えることに等しい。エネルギーはその値で数える。
            permittivity[i] = decay > 1e-4 ? eps * decay / 2 / Math.Tanh(decay / 2) : eps * (1 + decay * decay / 12);
            c[i] = (float)sigma;
            // 磁束密度は面を貫く向きに連続なので、1/μ を両側で平均する。
            var other = axis switch { 0 => At(x - 1, y, z), 1 => At(x, y - 1, z), _ => At(x, y, z - 1) };
            s[i] = (float)((1 / cells[cell].Permeability + 1 / other.Permeability) / 2);
            if (start is not null && !shape.Grounded(axis, x, y, z))
                e[i] = (float)start(axis, grid.ElectricPoint(axis, x, y, z));
        });
        (keep, gain, stiffness, conductivity, electric) = (accelerator.Allocate1D(a), accelerator.Allocate1D(b), accelerator.Allocate1D(s), accelerator.Allocate1D(c), accelerator.Allocate1D(e));
        magnetic = accelerator.Allocate1D(new float[3 * n]);
        heat = accelerator.Allocate1D(new float[n]);
        electricMemory = accelerator.Allocate1D(new float[Math.Max(1, shape.MemorySize)]);
        magneticMemory = accelerator.Allocate1D(new float[Math.Max(1, shape.MemorySize)]);
        profile = accelerator.Allocate1D(Absorber());
        edges = accelerator.Allocate1D(this.currents.Length == 0 ? [0] : this.currents.Select(j => j.Axis * n + j.Cell).ToArray());
        density = accelerator.Allocate1D(this.currents.Length == 0 ? [0f] : this.currents.SelectMany(j => new[] { (float)j.Density, (float)j.Second }).ToArray());
        before = accelerator.Allocate1D(new float[Math.Max(1, 2 * this.currents.Length)]);
        turnMagnetic = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, FieldViews>(TurnMagnetic);
        turnElectric = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, FieldViews, float>(TurnElectric);
        remember = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<int>, ArrayView<float>, ArrayView<float>>(Remember);
        drive = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<int>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, float>(Drive);
        probe = accelerator.LoadAutoGroupedStreamKernel<Index1D, FieldShape, FieldViews, ArrayView<FieldPoint>, ArrayView<FieldPoint>, int>(Probe);

        FieldMatter At(int x, int y, int z) => cells[grid.Index((x + grid.X) % grid.X, (y + grid.Y) % grid.Y, (z + grid.Z) % grid.Z)];

        static void Check(int count, FieldEdge edge)
        {
            if (count == 1 && edge != FieldEdge.Periodic)
                throw new ArgumentException("格子が1つの向きは、端をつなげる必要があります。");
            if (edge == FieldEdge.Open && count <= 2 * Layer)
                throw new ArgumentException("波を吸収する層が、領域に収まりません。");
        }
    }

    public FieldGrid Grid => grid;
    public double TimeStep { get; }
    public int Steps { get; private set; }

    /// <summary>電場の時刻。</summary>
    public double Time => Steps * TimeStep;

    /// <summary>時間を steps 回進める。</summary>
    /// <param name="current">時刻ごとの電流の強さ。</param>
    /// <param name="second">2つ目の時間の変化。</param>
    public void Step(int steps = 1, Func<double, double>? current = null, Func<double, double>? second = null)
    {
        var views = Views;
        for (var i = 0; i < steps; i++)
        {
            turnMagnetic(blocks, shape with { Block = blockSize }, views);
            if (currents.Length > 0)
                remember(currents.Length, edges.View, electric.View, before.View);
            turnElectric(blocks, shape with { Block = blockSize }, views, (float)TimeStep);
            if (currents.Length > 0)
                drive(currents.Length, edges.View, density.View, gain.View, electric.View, before.View, (float)(TimeStep * (current?.Invoke(Time + TimeStep / 2) ?? 0)), (float)(TimeStep * (second?.Invoke(Time + TimeStep / 2) ?? 0)));
            Steps++;
        }
        accelerator.Synchronize();
    }

    /// <summary>電流が場にした仕事の合計。</summary>
    public double Work => currents.Length == 0 ? 0 : before.GetAsArray1D().Skip(currents.Length).Sum(w => (double)w) * Math.Pow(grid.Spacing, 3);

    private FieldViews Views => new(electric.View, magnetic.View, keep.View, gain.View, stiffness.View, conductivity.View, heat.View, electricMemory.View, magneticMemory.View, profile.View);

    /// <summary>吸収する層の外の、好きな点の場を調べる。まわりの8つの値を、距離に応じて混ぜる。</summary>
    /// <param name="electricField">電場なら true、磁束密度なら false。磁束密度も、電場と同じ時刻の値にする。</param>
    public FieldPoint[] Probe(FieldPoint[] at, bool electricField)
    {
        if (at.Length == 0)
            return [];
        using var points = accelerator.Allocate1D(at);
        using var values = accelerator.Allocate1D<FieldPoint>(at.Length);
        probe(at.Length, shape, Views, points.View, values.View, electricField ? 1 : 0);
        accelerator.Synchronize();
        return values.GetAsArray1D();
    }

    /// <summary>今の場を読む。エネルギーには、吸収する層の中を含めない。</summary>
    public FieldState Read()
    {
        var (e, b, h, nu) = (electric.GetAsArray1D(), magnetic.GetAsArray1D(), heat.GetAsArray1D(), stiffness.GetAsArray1D());
        var (n, volume) = (grid.Count, Math.Pow(grid.Spacing, 3));
        double electricEnergy = 0, magneticEnergy = 0;
        var synchronized = new float[3 * n];
        for (var i = 0; i < n; i++)
        {
            var (x, y, z) = (i % grid.X, i / grid.X % grid.Y, i / (grid.X * grid.Y));
            var inside = Clear(x, grid.X, grid.Edges.X) && Clear(y, grid.Y, grid.Edges.Y) && Clear(z, grid.Z, grid.Edges.Z);
            // 磁場は半刻み前の値。次の値との平均で電場の時刻に合わせ、エネルギーは積で数える。
            var dx = Ahead(2, y, grid.Y, grid.X, shape.RingY) - Ahead(1, z, grid.Z, grid.X * grid.Y, shape.RingZ);
            var dy = Ahead(0, z, grid.Z, grid.X * grid.Y, shape.RingZ) - Ahead(2, x, grid.X, 1, shape.RingX);
            var dz = Ahead(1, x, grid.X, 1, shape.RingX) - Ahead(0, y, grid.Y, grid.X, shape.RingY);
            Turn(0, dx);
            Turn(1, dy);
            Turn(2, dz);

            double Ahead(int component, int at, int count, int stride, int ring)
            {
                var here = component * n + i;
                double next = at + 1 < count ? e[here + stride] : ring != 0 ? e[here - (count - 1) * stride] : 0;
                return (next - e[here]) * shape.Ratio;
            }

            void Turn(int component, double change)
            {
                var k = component * n + i;
                synchronized[k] = (float)(b[k] - change / 2);
                if (!inside)
                    return;
                electricEnergy += permittivity[k] * e[k] * e[k] / 2;
                magneticEnergy += nu[k] * b[k] * (b[k] - change) / 2;
            }
        }
        static bool Clear(int at, int count, FieldEdge edge) => edge != FieldEdge.Open || at >= Layer && at < count - Layer;

        return new(e, synchronized, electricEnergy * volume, magneticEnergy * volume, h.Sum(q => (double)q) * volume);
    }

    /// <summary>格子の点から湧き出す電束。ガウスの法則により、その点の電荷に等しい。物質は変わらないとする。</summary>
    public double Charge(float[] electric, int x, int y, int z)
    {
        var (n, here) = (grid.Count, grid.Index(x, y, z));
        double Flow(int axis, int back) => Dielectric(axis, here) * electric[axis * n + here] - Dielectric(axis, back) * electric[axis * n + back];
        double Dielectric(int axis, int cell) => permittivity[axis * n + cell];
        return grid.Spacing * grid.Spacing * (Flow(0, grid.Index((x + grid.X - 1) % grid.X, y, z)) + Flow(1, grid.Index(x, (y + grid.Y - 1) % grid.Y, z)) + Flow(2, grid.Index(x, y, (z + grid.Z - 1) % grid.Z)));
    }

    public void Dispose()
    {
        foreach (var buffer in (IDisposable[])[electric, magnetic, keep, gain, stiffness, conductivity, heat, electricMemory, magneticMemory, profile, before, density, edges])
            buffer.Dispose();
    }

    /// <summary>吸収する層の係数（CPML）。電場の微分（辺と辺の間）と磁場の微分（格子の点）の、それぞれの深さで決める。</summary>
    private float[] Absorber()
    {
        var values = new float[2 * 2 * 2 * Layer];
        for (var kind = 0; kind < 2; kind++)
            for (var slot = 0; slot < 2 * Layer; slot++)
            {
                var place = slot + (kind == 0 ? 0.5 : 0);
                var depth = (slot < Layer ? Layer - place : place - Layer) / Layer;
                var sigma = 0.8 * 4 / grid.Spacing * Math.Pow(depth, 3);
                // この振動数より遅い変化は吸収できない。領域に収まる最も長い波より、ずっと小さくする。
                var alpha = 0.1 / (Math.Max(grid.X, Math.Max(grid.Y, grid.Z)) * grid.Spacing) * (1 - depth);
                var b = Math.Exp(-(sigma + alpha) * TimeStep);
                values[2 * (kind * 2 * Layer + slot)] = (float)b;
                values[2 * (kind * 2 * Layer + slot) + 1] = (float)(sigma > 0 ? sigma / (sigma + alpha) * (b - 1) : 0);
            }
        return values;
    }

    // 大きな構造体を格子ごとに何度も渡すと、CPU ではその写しに時間の大半を使う。使う配列だけを渡す。

    /// <summary>∂B/∂t = −∇×E。</summary>
    private static void TurnMagnetic(Index1D block, FieldShape s, FieldViews v)
    {
        var (b, e, memory, profile, n, ratio) = (v.Magnetic, v.Electric, v.MagneticMemory, v.Profile, s.Count, s.Ratio);
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
        {
            var (x, y, z) = (s.AlongX(i), s.AlongY(i), s.AlongZ(i));
            b[i] -= Ahead(e, memory, profile, ratio, y, 2 * n + i, 0) - Ahead(e, memory, profile, ratio, z, n + i, 0);
            b[n + i] -= Ahead(e, memory, profile, ratio, z, i, 1) - Ahead(e, memory, profile, ratio, x, 2 * n + i, 0);
            b[2 * n + i] -= Ahead(e, memory, profile, ratio, x, n + i, 1) - Ahead(e, memory, profile, ratio, y, i, 1);
        }
    }

    /// <summary>ε ∂E/∂t = ∇×(B/μ) − σE。</summary>
    private static void TurnElectric(Index1D block, FieldShape s, FieldViews v, float dt)
    {
        var (b, nu, memory, profile, n, ratio) = (v.Magnetic, v.Stiffness, v.ElectricMemory, v.Profile, s.Count, s.Ratio);
        var (e, keep, gain, conductivity, heat) = (v.Electric, v.Keep, v.Gain, v.Conductivity, v.Heat);
        var end = IntrinsicMath.Min((block + 1) * s.Block, n);
        for (int i = block * s.Block; i < end; i++)
        {
            var (x, y, z) = (s.AlongX(i), s.AlongY(i), s.AlongZ(i));
            var ex = Behind(b, nu, memory, profile, ratio, y, 2 * n + i, 0) - Behind(b, nu, memory, profile, ratio, z, n + i, 0);
            var ey = Behind(b, nu, memory, profile, ratio, z, i, 1) - Behind(b, nu, memory, profile, ratio, x, 2 * n + i, 0);
            var ez = Behind(b, nu, memory, profile, ratio, x, n + i, 1) - Behind(b, nu, memory, profile, ratio, y, i, 1);
            float warm = 0;
            if (!y.OnWall && !z.OnWall)
                warm += Turn(e, keep, gain, conductivity, i, ex, dt);
            if (!x.OnWall && !z.OnWall)
                warm += Turn(e, keep, gain, conductivity, n + i, ey, dt);
            if (!x.OnWall && !y.OnWall)
                warm += Turn(e, keep, gain, conductivity, 2 * n + i, ez, dt);
            if (warm > 0)
                heat[i] += warm;
        }
    }

    /// <summary>電場の成分を1つ進め、出た熱を返す。</summary>
    private static float Turn(ArrayView<float> electric, ArrayView<float> keep, ArrayView<float> gain, ArrayView<float> conductivity, int k, float curl, float dt)
    {
        var old = electric[k];
        var now = keep[k] * old + gain[k] * curl;
        electric[k] = now;
        return conductivity[k] * dt * (old + now) * (old + now) / 4;
    }

    /// <summary>電場の、次の格子との差。</summary>
    private static float Ahead(ArrayView<float> electric, ArrayView<float> memory, ArrayView<float> profile, float ratio, FieldAxis axis, int here, int which)
    {
        var next = axis.At + 1 < axis.Count ? electric[here + axis.Stride] : axis.Ring != 0 ? electric[here - (axis.Count - 1) * axis.Stride] : 0;
        var slope = (next - electric[here]) * ratio;
        return axis.Clear ? slope : Absorb(memory, profile, slope, axis, which, 0);
    }

    /// <summary>磁場 B/μ の、前の格子との差。</summary>
    private static float Behind(ArrayView<float> magnetic, ArrayView<float> stiffness, ArrayView<float> memory, ArrayView<float> profile, float ratio, FieldAxis axis, int here, int which)
    {
        var back = axis.At > 0 ? here - axis.Stride : axis.Ring != 0 ? here + (axis.Count - 1) * axis.Stride : here;
        var slope = (stiffness[here] * magnetic[here] - stiffness[back] * magnetic[back]) * ratio;
        return axis.Clear ? slope : Absorb(memory, profile, slope, axis, which, 1);
    }

    /// <summary>吸収する層の中で、微分を引き伸ばす。</summary>
    private static float Absorb(ArrayView<float> memory, ArrayView<float> profile, float slope, FieldAxis axis, int which, int kind)
    {
        var slot = axis.At < Layer ? axis.At : axis.At - (axis.Count - 2 * Layer);
        var cell = 2 * (axis.Place * 2 * Layer + slot) + which + axis.Layer - 1;
        var row = 2 * (kind * 2 * Layer + slot);
        var kept = profile[row] * memory[cell] + profile[row + 1] * slope;
        memory[cell] = kept;
        return slope + kept;
    }

    private static void Remember(Index1D i, ArrayView<int> edges, ArrayView<float> electric, ArrayView<float> before) => before[i] = electric[edges[i]];

    private static void Drive(Index1D i, ArrayView<int> edges, ArrayView<float> density, ArrayView<float> gain, ArrayView<float> electric, ArrayView<float> before, float amount, float second)
    {
        var (k, flow) = (edges[i], density[2 * i] * amount + density[2 * i + 1] * second);
        electric[k] -= gain[k] * flow;
        before[edges.IntLength + i] -= flow * (before[i] + electric[k]) / 2;
    }

    private static void Probe(Index1D i, FieldShape s, FieldViews v, ArrayView<FieldPoint> at, ArrayView<FieldPoint> values, int electric)
    {
        var p = at[i];
        // 電場は辺の真ん中、磁束密度は面の真ん中にある。
        var (a, b) = electric != 0 ? (0.5f, 0f) : (0f, 0.5f);
        values[i] = new(Mix(s, v, p.X - a, p.Y - b, p.Z - b, 0, electric), Mix(s, v, p.X - b, p.Y - a, p.Z - b, 1, electric), Mix(s, v, p.X - b, p.Y - b, p.Z - a, 2, electric));
    }

    private static float Mix(FieldShape s, FieldViews v, float x, float y, float z, int component, int electric)
    {
        var (i, j, k) = ((int)MathF.Floor(x), (int)MathF.Floor(y), (int)MathF.Floor(z));
        var (fx, fy, fz) = (x - i, y - j, z - k);
        var total = 0f;
        for (var c = 0; c < 8; c++)
        {
            var (dx, dy, dz) = (c & 1, c >> 1 & 1, c >> 2);
            var weight = (dx == 0 ? 1f - fx : fx) * (dy == 0 ? 1f - fy : fy) * (dz == 0 ? 1f - fz : fz);
            var here = Fold(i + dx, s.X) + s.X * (Fold(j + dy, s.Y) + s.Y * Fold(k + dz, s.Z));
            total += weight * (electric != 0 ? v.Electric[component * s.Count + here] : Now(s, v, component, here));
        }
        return total;
    }

    private static int Fold(int i, int count) => (i % count + count) % count;

    /// <summary>電場と同じ時刻の磁束密度。計算で持っている値は半刻み前のもの。</summary>
    private static float Now(FieldShape s, FieldViews v, int component, int i)
    {
        var (u, w) = ((component + 1) % 3, (component + 2) % 3);
        return v.Magnetic[component * s.Count + i] - (Rise(s, v, s.Along(u, i), w * s.Count + i) - Rise(s, v, s.Along(w, i), u * s.Count + i)) / 2;
    }

    private static float Rise(FieldShape s, FieldViews v, FieldAxis axis, int here)
    {
        var next = axis.At + 1 < axis.Count ? v.Electric[here + axis.Stride] : axis.Ring != 0 ? v.Electric[here - (axis.Count - 1) * axis.Stride] : 0;
        return (next - v.Electric[here]) * s.Ratio;
    }
}

/// <summary>カーネルに渡す格子の形。</summary>
public readonly record struct FieldShape
{
    public int X { get; init; }
    public int Y { get; init; }
    public int Z { get; init; }
    public int RingX { get; init; }
    public int RingY { get; init; }
    public int RingZ { get; init; }
    /// <summary>吸収する層の記憶の始まり + 1。層が無ければ 0。</summary>
    public int LayerX { get; init; }
    public int LayerY { get; init; }
    public int LayerZ { get; init; }
    public int MemorySize { get; init; }
    public int Block { get; init; }
    /// <summary>時間の刻み ÷ 格子の幅。</summary>
    public float Ratio { get; init; }

    public FieldShape(FieldGrid grid, float ratio)
    {
        (X, Y, Z, Ratio, Block) = (grid.X, grid.Y, grid.Z, ratio, 1);
        (RingX, RingY, RingZ) = (Ring(grid.Edges.X), Ring(grid.Edges.Y), Ring(grid.Edges.Z));
        var size = 0;
        LayerX = Reserve(grid.Edges.X, Y * Z);
        LayerY = Reserve(grid.Edges.Y, X * Z);
        LayerZ = Reserve(grid.Edges.Z, X * Y);
        MemorySize = size;

        static int Ring(FieldEdge edge) => edge == FieldEdge.Periodic ? 1 : 0;

        int Reserve(FieldEdge edge, int area)
        {
            if (edge != FieldEdge.Open)
                return 0;
            var from = size + 1;
            size += 2 * 2 * MaxwellSolver.Layer * area;
            return from;
        }
    }

    public int Count => X * Y * Z;
    public FieldAxis AlongX(int i) => new(i % X, X, 1, RingX, LayerX, i / X);
    public FieldAxis AlongY(int i) => new(i / X % Y, Y, X, RingY, LayerY, i % X + i / (X * Y) * X);
    public FieldAxis AlongZ(int i) => new(i / (X * Y), Z, X * Y, RingZ, LayerZ, i % (X * Y));

    public FieldAxis Along(int axis, int i) => axis == 0 ? AlongX(i) : axis == 1 ? AlongY(i) : AlongZ(i);

    /// <summary>電気を通す壁の面の上で、面に沿う電場の成分か。常に 0 になる。</summary>
    public bool Grounded(int axis, int x, int y, int z) =>
        axis != 0 && x == 0 && RingX == 0 || axis != 1 && y == 0 && RingY == 0 || axis != 2 && z == 0 && RingZ == 0;
}

/// <summary>ある格子の、1つの軸に沿った位置。</summary>
/// <param name="Stride">隣の格子までの、並びの中の間隔。</param>
/// <param name="Layer">吸収する層の記憶の始まり + 1。層が無ければ 0。</param>
/// <param name="Place">軸に垂直な面の中での番号。</param>
public readonly record struct FieldAxis(int At, int Count, int Stride, int Ring, int Layer, int Place)
{
    public bool OnWall => At == 0 && Ring == 0;

    /// <summary>吸収する層の外にあるか。</summary>
    public bool Clear => Layer == 0 || At >= MaxwellSolver.Layer && At < Count - MaxwellSolver.Layer;

    /// <summary>1つ手前の格子の番号。端では、つながっていれば反対側、そうでなければ自分。</summary>
    public int Back(int i) => At > 0 ? i - Stride : Ring != 0 ? i + (Count - 1) * Stride : i;

    /// <summary>1つ先の格子の番号。</summary>
    public int Next(int i) => At + 1 < Count ? i + Stride : Ring != 0 ? i - (Count - 1) * Stride : i;
}

/// <summary>カーネルに渡す配列。</summary>
public readonly record struct FieldViews(ArrayView<float> Electric, ArrayView<float> Magnetic, ArrayView<float> Keep, ArrayView<float> Gain, ArrayView<float> Stiffness, ArrayView<float> Conductivity, ArrayView<float> Heat, ArrayView<float> ElectricMemory, ArrayView<float> MagneticMemory, ArrayView<float> Profile);
