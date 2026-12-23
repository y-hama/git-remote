using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>星の1つ。質量、位置、速度の単位は、使う側で重力定数とそろえる。</summary>
public readonly record struct Star(double Mass, Vector3D Position, Vector3D Velocity);

/// <summary>
/// たくさんの星が、ニュートンの万有引力で互いに引き合う運動を解く。すべての組の力を、近似せずに足す。
/// </summary>
/// <remarks>
/// 蛙跳び法（2次）で進めるので、エネルギーのずれが積もらない。
/// 星どうしがすれ違う瞬間に力が無限大にならないよう、星に大きさ softening のぼけを持たせる（Plummer の式）。
/// </remarks>
public sealed class StarSolver : IDisposable
{
    private readonly Accelerator accelerator;
    private readonly int count, block, blocks;
    private readonly float background;
    private float softening2;
    private readonly double gravity;
    private readonly float[] masses;
    /// <summary>CPU で力を求める時の、成分ごとに並べた位置と質量。GPU では使わない。</summary>
    private readonly float[]? lanes;
    private readonly StarPoint[] scratch;
    private readonly MemoryBuffer1D<StarPoint, Stride1D.Dense> positions, velocities, forces;
    private readonly Action<Index1D, int, float, ArrayView<StarPoint>, ArrayView<StarPoint>> pull;
    private readonly Action<Index1D, int, float, float, float, ArrayView<StarPoint>, ArrayView<StarPoint>, ArrayView<StarPoint>> move;

    /// <param name="gravity">重力定数。</param>
    /// <param name="softening">星のぼけの大きさ。星の間隔より十分小さくする。</param>
    /// <param name="background">原点から離れる向きに、距離に比例して働く加速度の係数。暗黒エネルギーの反発を表す。</param>
    /// <param name="wide">CPU で、いくつもの組を一度に計算する命令を使う。</param>
    public StarSolver(Accelerator accelerator, IReadOnlyList<Star> stars, double gravity = 1, double softening = 0, bool wide = true, double background = 0)
    {
        (this.accelerator, this.gravity, count, softening2) = (accelerator, gravity, stars.Count, (float)(softening * softening));
        this.background = (float)background;
        block = accelerator.AcceleratorType == AcceleratorType.CPU ? 64 : 1;
        blocks = (count + block - 1) / block;
        lanes = wide && accelerator.AcceleratorType == AcceleratorType.CPU ? new float[4 * Padded] : null;
        scratch = new StarPoint[lanes is null ? 0 : count];
        masses = [.. stars.Select(s => (float)s.Mass)];
        // 力の計算では、質量に重力定数を掛けた値を使う。
        positions = accelerator.Allocate1D(stars.Select(s => new StarPoint((float)s.Position.X, (float)s.Position.Y, (float)s.Position.Z, (float)(gravity * s.Mass))).ToArray());
        velocities = accelerator.Allocate1D(stars.Select(s => new StarPoint((float)s.Velocity.X, (float)s.Velocity.Y, (float)s.Velocity.Z, 0)).ToArray());
        forces = accelerator.Allocate1D<StarPoint>(count);
        pull = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, float, ArrayView<StarPoint>, ArrayView<StarPoint>>(Pull);
        move = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, float, float, float, ArrayView<StarPoint>, ArrayView<StarPoint>, ArrayView<StarPoint>>(Move);
        Attract();
        accelerator.Synchronize();
    }

    /// <summary>命令の幅の倍数に切り上げた、星の数。</summary>
    private int Padded => (count + Vector512<float>.Count - 1) / Vector512<float>.Count * Vector512<float>.Count;

    public double Time { get; private set; }

    /// <summary>星のぼけの大きさを、次のステップから変える。</summary>
    public void Soften(double softening) => softening2 = (float)(softening * softening);

    /// <summary>刻み dt で steps 回進める。</summary>
    public void Step(double dt, int steps = 1)
    {
        for (var i = 0; i < steps; i++)
        {
            move(blocks, block, (float)(dt / 2), (float)dt, background, positions.View, velocities.View, forces.View);
            Attract();
            move(blocks, block, (float)(dt / 2), 0, background, positions.View, velocities.View, forces.View);
            Time += dt;
        }
        accelerator.Synchronize();
    }

    public Star[] Read()
    {
        var (x, v) = (positions.GetAsArray1D(), velocities.GetAsArray1D());
        return [.. x.Select((p, i) => new Star(masses[i], new(p.X, p.Y, p.Z), new(v[i].X, v[i].Y, v[i].Z)))];
    }

    /// <summary>最も深い所の、重力ポテンシャルの大きさ。</summary>
    public double Depth() => forces.GetAsArray1D().Max(f => f.W);

    private void Attract()
    {
        if (lanes is null)
        {
            pull(blocks, block, softening2, positions.View, forces.View);
            return;
        }
        accelerator.Synchronize();
        positions.View.CopyToCPU(scratch);
        // 余った所の質量は 0 なので、力に加わらない。
        var n = Padded;
        for (var i = 0; i < count; i++)
            (lanes[i], lanes[n + i], lanes[2 * n + i], lanes[3 * n + i]) = (scratch[i].X, scratch[i].Y, scratch[i].Z, scratch[i].W);
        Parallel.For(0, blocks, at =>
        {
            var parts = MemoryMarshal.Cast<float, Vector512<float>>(lanes.AsSpan());
            var m = parts.Length / 4;
            var px = parts[..m];
            var py = parts.Slice(m, m);
            var pz = parts.Slice(2 * m, m);
            var pw = parts.Slice(3 * m, m);
            var (soft, half, three) = (Vector512.Create(softening2), Vector512.Create(0.5f), Vector512.Create(3f));
            for (var i = at * block; i < Math.Min((at + 1) * block, count); i++)
            {
                var (ox, oy, oz) = (Vector512.Create(lanes[i]), Vector512.Create(lanes[n + i]), Vector512.Create(lanes[2 * n + i]));
                Vector512<float> x = default, y = default, z = default, potential = default;
                for (var j = 0; j < px.Length; j++)
                {
                    var (dx, dy, dz) = (px[j] - ox, py[j] - oy, pz[j] - oz);
                    var square = Vector512.MultiplyAddEstimate(dx, dx, Vector512.MultiplyAddEstimate(dy, dy, dz * dz));
                    var whole = square + soft;
                    // 平方根の逆数の近似値を、ニュートン法で1回直すと、FP32 の桁まで合う。
                    var guess = Guess(whole);
                    var near = half * guess * (three - whole * guess * guess);
                    // 自分自身（同じ位置）からは、力もエネルギーも受けない。
                    near = Vector512.ConditionalSelect(Vector512.Equals(square, Vector512<float>.Zero), Vector512<float>.Zero, near);
                    var u = pw[j] * near;
                    var strength = u * near * near;
                    x = Vector512.MultiplyAddEstimate(dx, strength, x);
                    y = Vector512.MultiplyAddEstimate(dy, strength, y);
                    z = Vector512.MultiplyAddEstimate(dz, strength, z);
                    potential += u;
                }
                scratch[i] = new(Vector512.Sum(x), Vector512.Sum(y), Vector512.Sum(z), Vector512.Sum(potential));
            }
        });
        forces.View.CopyFromCPU(scratch);
    }

    /// <summary>平方根の逆数の近似値。専用の命令があれば使う。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Vector512<float> Guess(Vector512<float> v) =>
        Avx512F.IsSupported ? Avx512F.ReciprocalSqrt14(v)
        : Avx.IsSupported ? Vector512.Create(Avx.ReciprocalSqrt(v.GetLower()), Avx.ReciprocalSqrt(v.GetUpper()))
        : Vector512<float>.One / Vector512.Sqrt(v);

    /// <summary>運動エネルギー、引力の位置エネルギー、運動量。</summary>
    public (double Kinetic, double Potential, Vector3D Momentum) Totals()
    {
        var (stars, held) = (Read(), forces.GetAsArray1D());
        var (kinetic, potential, momentum) = (0.0, 0.0, Vector3D.Zero);
        for (var i = 0; i < count; i++)
        {
            kinetic += stars[i].Mass * Vector3D.Dot(stars[i].Velocity, stars[i].Velocity) / 2;
            // 力と一緒に求めた、ほかの星すべての (G × 質量 ÷ 距離) の和。組を2回ずつ数えるので半分にする。
            potential -= stars[i].Mass * held[i].W / 2;
            momentum += stars[i].Velocity * stars[i].Mass;
        }
        return (kinetic, potential, momentum);
    }

    public void Dispose()
    {
        positions.Dispose();
        velocities.Dispose();
        forces.Dispose();
    }

    private static void Pull(Index1D at, int block, float softening2, ArrayView<StarPoint> positions, ArrayView<StarPoint> forces)
    {
        var n = positions.IntLength;
        var end = IntrinsicMath.Min((at + 1) * block, n);
        for (int i = at * block; i < end; i++)
        {
            var own = positions[i];
            float x = 0, y = 0, z = 0, potential = 0;
            for (var j = 0; j < n; j++)
            {
                var other = positions[j];
                float dx = other.X - own.X, dy = other.Y - own.Y, dz = other.Z - own.Z;
                var square = dx * dx + dy * dy + dz * dz + softening2;
                var near = j == i || square == 0 ? 0 : XMath.Rsqrt(square);
                var u = other.W * near;
                var strength = u * near * near;
                x += dx * strength;
                y += dy * strength;
                z += dz * strength;
                potential += u;
            }
            forces[i] = new(x, y, z, potential);
        }
    }

    /// <summary>速度を kick の時間だけ、位置を drift の時間だけ進める。</summary>
    private static void Move(Index1D at, int block, float kick, float drift, float background, ArrayView<StarPoint> positions, ArrayView<StarPoint> velocities, ArrayView<StarPoint> forces)
    {
        var end = IntrinsicMath.Min((at + 1) * block, positions.IntLength);
        for (int i = at * block; i < end; i++)
        {
            var (p, v, f) = (positions[i], velocities[i], forces[i]);
            v = new(v.X + (f.X + background * p.X) * kick, v.Y + (f.Y + background * p.Y) * kick, v.Z + (f.Z + background * p.Z) * kick, 0);
            velocities[i] = v;
            positions[i] = new(p.X + v.X * drift, p.Y + v.Y * drift, p.Z + v.Z * drift, p.W);
        }
    }
}

/// <summary>カーネルで使う位置、速度、力。W は、位置では重力定数 × 質量、力ではポテンシャル。</summary>
public readonly record struct StarPoint(float X, float Y, float Z, float W);
