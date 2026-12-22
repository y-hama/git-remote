using System.Numerics;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Micro;

/// <summary>
/// 電気を帯びた粒子の間の力 q₁q₂/r²。
/// 周期境界では粒子の像が無限に続くので、近くの分（erfc で弱めたもの）と、遠くまで及ぶなめらかな分に分ける（Ewald の方法）。
/// ここではなめらかな分を、電荷を格子に配って高速フーリエ変換で解く（滑らかな粒子メッシュ Ewald 法）。近くの分は ParticleSolver が足す。
/// 周期境界でない時は、すべての組をそのまま足す。
/// </summary>
public sealed class ElectricForce : IDisposable
{
    /// <summary>電荷を配る B スプラインの次数。1粒子の電荷を軸ごとに6点へ配る。</summary>
    private const int order = 6;
    /// <summary>分け方の速さ × 格子の幅。小さいほど正確になる。</summary>
    private const double fineness = 0.35;

    private readonly bool periodic;
    private readonly int blockSize, count;
    private readonly Mesh mesh;
    private readonly double[] charges;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> charge, energy, influence;
    private readonly MemoryBuffer1D<long, Stride1D.Dense> spread;
    private readonly MemoryBuffer1D<Wave, Stride1D.Dense> field;
    private readonly Fourier? fourier;
    private readonly Action<Index1D, int, Mesh, Ions> put, take, direct;
    private readonly Action<Index1D, int, Mesh, Ions> load, filter;

    /// <param name="cutoff">近くの分を打ち切る距離。</param>
    public ElectricForce(Accelerator accelerator, double[] charges, int count, Vector3D size, bool periodic, double cutoff)
    {
        (this.charges, this.count, this.periodic) = (charges, count, periodic);
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? 64 : 1;
        // 打ち切る距離で、近くの分が 10 万分の 1 未満になるように分ける。
        Split = periodic ? 3.2 / cutoff : 0;
        int Points(double length) => periodic ? (int)BitOperations.RoundUpToPowerOf2((uint)Math.Max(8, Math.Ceiling(length * Split / fineness))) : 1;
        // 小数点以下を整数で足すと、並列に足す順番が変わっても同じ答えになる。
        var fixedPoint = (float)(Math.Pow(2, 32) / charges.Max(Math.Abs));
        mesh = new() { X = Points(size.X), Y = Points(size.Y), Z = Points(size.Z), Size = Point3.From(size), Fixed = fixedPoint };
        var cells = mesh.X * mesh.Y * mesh.Z;
        charge = accelerator.Allocate1D(Array.ConvertAll(charges, q => (float)q));
        energy = accelerator.Allocate1D<float>(count);
        spread = accelerator.Allocate1D<long>(cells);
        field = accelerator.Allocate1D<Wave>(cells);
        influence = accelerator.Allocate1D(periodic ? Influence(size) : [0f]);
        fourier = periodic ? new(accelerator, mesh.X, mesh.Y, mesh.Z) : null;
        put = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Mesh, Ions>(Put);
        take = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Mesh, Ions>(Take);
        direct = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Mesh, Ions>(Direct);
        load = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Mesh, Ions>(Load);
        filter = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Mesh, Ions>(Filter);
    }

    /// <summary>Ewald の方法の分け方。近くの分は erfc(Split·r)/r。周期境界でない時は 0。</summary>
    public double Split { get; }

    /// <summary>力を forces に足す。</summary>
    public void Add(ArrayView<Point3> positions, ArrayView<int> types, ArrayView<Point3> forces)
    {
        var ions = new Ions { Positions = positions, Forces = forces, Types = types, Charges = charge.View, Energy = energy.View, Spread = spread.View, Field = field.View, Influence = influence.View };
        var (blocks, parts) = (Blocks(count), Blocks(field.IntExtent));
        if (!periodic)
        {
            direct(blocks, blockSize, mesh, ions);
            return;
        }
        spread.MemSetToZero();
        put(blocks, blockSize, mesh, ions);
        load(parts, blockSize, mesh, ions);
        fourier!.Apply(field.View, false, 0, 1, 2);
        filter(parts, blockSize, mesh, ions);
        fourier.Apply(field.View, true, 0, 1, 2);
        take(blocks, blockSize, mesh, ions);
    }

    /// <summary>最後に Add を呼んだ時の配置の電気のエネルギー。近くの分は含まない。</summary>
    /// <param name="kindOf">粒子の種類。</param>
    public double Energy(byte[] kindOf)
    {
        var sum = energy.GetAsArray1D().Sum(e => (double)e);
        // 格子の分には、自分自身の電荷との間の分が入っているので引く。
        return sum - Split / Math.Sqrt(Math.PI) * kindOf.Sum(k => charges[k] * charges[k]);
    }

    public void Dispose()
    {
        foreach (var b in (IDisposable?[])[charge, energy, influence, spread, field, fourier])
            b?.Dispose();
    }

    private int Blocks(int n) => (n + blockSize - 1) / blockSize;

    /// <summary>波数ごとの、電荷から電位への係数。スプラインで配ったことによる弱まりも戻す。</summary>
    private float[] Influence(Vector3D size)
    {
        // スプラインの格子点での値の、離散フーリエ変換の大きさの2乗。
        static double[] Weakening(int n) =>
            [.. Enumerable.Range(0, n).Select(m => Enumerable.Range(1, order - 1).Aggregate(Complex.Zero, (s, k) => s + Spline(k) * Complex.FromPolarCoordinates(1, 2 * Math.PI * m * k / n))).Select(c => c.Real * c.Real + c.Imaginary * c.Imaginary)];
        var (bx, by, bz) = (Weakening(mesh.X), Weakening(mesh.Y), Weakening(mesh.Z));
        static double Number(int i, int n, double length) => 2 * Math.PI * (i <= n / 2 ? i : i - n) / length;
        var result = new float[mesh.X * mesh.Y * mesh.Z];
        for (var i = 1; i < result.Length; i++)
        {
            var (x, y, z) = (i % mesh.X, i / mesh.X % mesh.Y, i / (mesh.X * mesh.Y));
            var k = new Vector3D(Number(x, mesh.X, size.X), Number(y, mesh.Y, size.Y), Number(z, mesh.Z, size.Z));
            var k2 = Vector3D.Dot(k, k);
            result[i] = (float)(4 * Math.PI / (size.X * size.Y * size.Z) * Math.Exp(-k2 / (4 * Split * Split)) / k2 / (bx[x] * by[y] * bz[z]));
        }
        return result;
    }

    /// <summary>6次の B スプライン（0〜6 で 0 でない）。桁落ちしないように、対称性を使って 3 以下で計算する。</summary>
    private static float Spline(float u)
    {
        var v = u > 3f ? 6f - u : u;
        return v <= 0f ? 0f : (Fifth(v) - 6f * Fifth(v - 1f) + 15f * Fifth(v - 2f)) / 120f;
    }

    private static float Slope(float u)
    {
        var v = u > 3f ? 6f - u : u;
        var slope = v <= 0f ? 0f : (Fourth(v) - 6f * Fourth(v - 1f) + 15f * Fourth(v - 2f)) / 24f;
        return u > 3f ? -slope : slope;
    }

    private static float Fourth(float v) => v > 0f ? v * v * (v * v) : 0f;
    private static float Fifth(float v) => v > 0f ? v * v * (v * v) * v : 0f;

    /// <summary>粒子の左の格子点と、そこからの距離（格子の幅を単位とする）。</summary>
    private static (int, float) Place(float x, float length, int n)
    {
        var u = x / length * n;
        var floor = XMath.Floor(u);
        return ((int)floor, u - floor);
    }

    private static int Wrap(int i, int n) => i & (n - 1);

    private static void Put(Index1D block, int width, Mesh m, Ions s)
    {
        var end = XMath.Min((block + 1) * width, s.Positions.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var p = s.Positions[i];
            var q = s.Charges[s.Types[i]] * m.Fixed;
            var (x, u) = Place(p.X, m.Size.X, m.X);
            var (y, v) = Place(p.Y, m.Size.Y, m.Y);
            var (z, w) = Place(p.Z, m.Size.Z, m.Z);
            for (var c = 0; c < order; c++)
            for (var b = 0; b < order; b++)
            {
                var row = m.X * (Wrap(y - b, m.Y) + m.Y * Wrap(z - c, m.Z));
                var part = q * Spline(v + b) * Spline(w + c);
                for (var a = 0; a < order; a++)
                    Atomic.Add(ref s.Spread[row + Wrap(x - a, m.X)], (long)(part * Spline(u + a)));
            }
        }
    }

    private static void Load(Index1D block, int width, Mesh m, Ions s)
    {
        var end = XMath.Min((block + 1) * width, s.Field.IntLength);
        for (int i = block * width; i < end; i++)
            s.Field[i] = new(s.Spread[i] / m.Fixed, 0f);
    }

    private static void Filter(Index1D block, int width, Mesh m, Ions s)
    {
        var end = XMath.Min((block + 1) * width, s.Field.IntLength);
        for (int i = block * width; i < end; i++)
            s.Field[i] = new(s.Field[i].Re * s.Influence[i], s.Field[i].Im * s.Influence[i]);
    }

    private static void Take(Index1D block, int width, Mesh m, Ions s)
    {
        var end = XMath.Min((block + 1) * width, s.Positions.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var p = s.Positions[i];
            var q = s.Charges[s.Types[i]];
            var (x, u) = Place(p.X, m.Size.X, m.X);
            var (y, v) = Place(p.Y, m.Size.Y, m.Y);
            var (z, w) = Place(p.Z, m.Size.Z, m.Z);
            var sum = 0f;
            var f = new Point3(0f, 0f, 0f);
            for (var c = 0; c < order; c++)
            for (var b = 0; b < order; b++)
            {
                var row = m.X * (Wrap(y - b, m.Y) + m.Y * Wrap(z - c, m.Z));
                var (along, turned) = (0f, 0f);
                for (var a = 0; a < order; a++)
                {
                    var value = s.Field[row + Wrap(x - a, m.X)].Re;
                    along += value * Spline(u + a);
                    turned += value * Slope(u + a);
                }
                sum += along * Spline(v + b) * Spline(w + c);
                f += new Point3(turned * Spline(v + b) * Spline(w + c), along * Slope(v + b) * Spline(w + c), along * Spline(v + b) * Slope(w + c));
            }
            s.Energy[i] = 0.5f * q * sum;
            s.Forces[i] -= new Point3(f.X * m.X / m.Size.X, f.Y * m.Y / m.Size.Y, f.Z * m.Z / m.Size.Z) * q;
        }
    }

    private static void Direct(Index1D block, int width, Mesh m, Ions s)
    {
        var end = XMath.Min((block + 1) * width, s.Positions.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var p = s.Positions[i];
            var q = s.Charges[s.Types[i]];
            var sum = 0f;
            var f = new Point3(0f, 0f, 0f);
            for (var j = 0; j < s.Positions.IntLength; j++)
            {
                if (j == i)
                    continue;
                var d = p - s.Positions[j];
                var near = 1f / XMath.Sqrt(Point3.Dot(d, d));
                var u = s.Charges[s.Types[j]] * near;
                sum += u;
                f += d * (u * near * near);
            }
            s.Energy[i] = 0.5f * q * sum;
            s.Forces[i] += f * q;
        }
    }

    /// <summary>1 − erf(x) と e^(−x²)。誤差は 1.5×10⁻⁷ 以下（Abramowitz–Stegun 7.1.26）。</summary>
    public static (float Faint, float Bell) Faded(float x)
    {
        var bell = XMath.Exp(-x * x);
        var t = 1f / (1f + 0.3275911f * x);
        return (t * (0.254829592f + t * (-0.284496736f + t * (1.421413741f + t * (-1.453152027f + t * 1.061405429f)))) * bell, bell);
    }

    public struct Mesh
    {
        public int X, Y, Z;
        public Point3 Size;
        public float Fixed;
    }

    public struct Ions
    {
        public ArrayView<Point3> Positions, Forces;
        public ArrayView<int> Types;
        public ArrayView<float> Charges, Energy, Influence;
        public ArrayView<long> Spread;
        public ArrayView<Wave> Field;
    }
}
