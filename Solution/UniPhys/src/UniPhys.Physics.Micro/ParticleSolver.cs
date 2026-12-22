using System.Runtime.InteropServices;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Micro;

/// <summary>粒子の種類。長さ・エネルギー・質量の単位は、使う側で1つに決める。</summary>
/// <param name="Mass">質量。</param>
/// <param name="Size">Lennard-Jones ポテンシャル 4ε[(σ/r)¹² − (σ/r)⁶] の σ。</param>
/// <param name="Well">同じく ε。</param>
/// <param name="Charge">電荷。距離 r にある2つの電荷のエネルギーが q₁q₂/r になる単位で表す。</param>
public readonly record struct ParticleKind(double Mass, double Size, double Well, double Charge = 0);

public readonly record struct Particle(Vector3D Position, Vector3D Velocity, int Kind = 0);

public enum ParticleBoundary
{
    /// <summary>反対側の面とつながる。無限に続く物質を表す。</summary>
    Periodic,
    /// <summary>動かない壁で跳ね返る。</summary>
    Walls,
    /// <summary>囲いが無い。</summary>
    Open,
}

/// <summary>
/// 原子の量子的な広がりとゆらぎの扱い（経路積分）。1つの原子を、ばねで輪につないだ Beads 個の写しで表す。
/// 写しが多いほど、量子力学の熱平衡に近づく。1つなら古典の粒子になる。
/// </summary>
/// <param name="Beads">写しの数。</param>
/// <param name="Temperature">温度（エネルギーの単位）。輪のばねの強さを決め、周りの熱とのやり取りでこの温度に保つ。</param>
/// <param name="Planck">換算プランク定数 ħ。使う単位での値。</param>
/// <param name="Damping">輪の中心の、周りとのやり取りの速さ。つり合った後の状態はこの値によらない。</param>
public sealed record PathIntegral(int Beads, double Temperature, double Planck, double Damping, int Seed = 1);

/// <summary>系全体の量。経路積分では、写しの平均。</summary>
/// <param name="Potential">打ち切った所で 0 になるようにずらしたポテンシャルの和。運動エネルギーとの和が保存する。</param>
/// <param name="Pairs">打ち切り距離の中にある組の数。</param>
/// <param name="Kinetic">運動エネルギー。経路積分では、輪の広がりと力から求めた量子力学の値（中心ビリアル法）。</param>
/// <param name="Virial">Σ r·F（組ごとに1回）。</param>
public readonly record struct ParticleTotals(double Kinetic, double Potential, double Virial, long Pairs, Vector3D Momentum)
{
    public double Energy => Kinetic + Potential;
}

/// <summary>
/// 古典の分子動力学。粒子の間の力を足し、速度ベルレ法で進める。
/// 近い組だけを調べるため、打ち切り距離より少し広い範囲の粒子の一覧を持ち、粒子が動いたら作り直す。
/// </summary>
public sealed class ParticleSolver : IDisposable
{
    /// <summary>一覧に入れる範囲を、打ち切り距離よりどれだけ広くとるか（最も大きい σ に対する割合）。</summary>
    private const double margin = 0.3;

    private readonly Accelerator accelerator;
    private readonly ParticleKind[] kinds;
    private readonly double cutoff, skin;
    private readonly int count, blockSize, blocks;
    private readonly int[] order;
    private readonly byte[] kindOf;
    private readonly Vector3D size;
    private readonly ParticleBoundary boundary;
    private readonly (int X, int Y, int Z) cells;

    private readonly MemoryBuffer1D<Point3, Stride1D.Dense> positions, listed, velocities, forces;
    private readonly MemoryBuffer1D<int, Stride1D.Dense> types, counts, starts, flag;
    private readonly MemoryBuffer1D<PairData, Stride1D.Dense> pairs;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> weights, charge;
    private readonly MemoryBuffer1D<PairSums, Stride1D.Dense> sums;
    private MemoryBuffer1D<int, Stride1D.Dense> neighbors;
    private int most;
    private readonly ElectricForce? electric;

    private readonly Action<Index1D, int, Settings, State> kickDrift, kick, list, push, measure, ring;
    private readonly PathIntegral? path;
    private readonly double trap;
    private readonly int atoms, beads;
    private readonly MemoryBuffer1D<int, Stride1D.Dense> layers, places, owners;
    private readonly MemoryBuffer1D<Point3, Stride1D.Dense> modes;
    private readonly MemoryBuffer1D<Bump, Stride1D.Dense> bumps;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> mixing;
    private readonly MemoryBuffer1D<RingMode, Stride1D.Dense> turning;
    private uint shaken;

    /// <param name="size">箱の大きさ。粒子は 0〜size に置く。</param>
    /// <param name="cutoffSizes">力を打ち切る距離 ÷ 最も大きい σ。</param>
    /// <param name="path">経路積分の条件。無ければ古典の粒子として解く。</param>
    /// <param name="trap">箱の中心へ引き戻すばねの強さ（エネルギーは trap × 距離² ÷ 2）。</param>
    public ParticleSolver(Accelerator accelerator, IReadOnlyList<ParticleKind> kinds, IReadOnlyList<Particle> particles, Vector3D size, ParticleBoundary boundary, double timeStep, double cutoffSizes = 3, PathIntegral? path = null, double trap = 0)
    {
        (this.path, this.trap, atoms, beads) = (path, trap, particles.Count, path?.Beads ?? 1);
        if (path is not null)
        {
            if (boundary == ParticleBoundary.Walls)
                throw new ArgumentException("経路積分では、跳ね返る壁を使えない。");
            if (kinds.Any(k => k.Charge != 0))
                throw new ArgumentException("経路積分では、電荷を持つ粒子はまだ使えない。");
            // 写しごとに並べる。初めはすべて同じ場所に置き、ばねと熱のゆらぎで広がるのを待つ。
            particles = [.. Enumerable.Repeat(particles, beads).SelectMany(p => p)];
        }
        (this.accelerator, this.kinds, this.size, this.boundary, count, TimeStep) = (accelerator, [.. kinds], size, boundary, particles.Count, timeStep);
        var largest = kinds.Max(k => k.Size);
        (cutoff, skin) = (cutoffSizes * largest, margin * largest);
        if (boundary == ParticleBoundary.Periodic && Math.Min(size.X, Math.Min(size.Y, size.Z)) < 2 * cutoff)
            throw new ArgumentException("箱は、打ち切り距離の2倍より大きくする。");
        if (boundary == ParticleBoundary.Periodic)
            skin = Math.Min(skin, Math.Min(size.X, Math.Min(size.Y, size.Z)) / 2 - cutoff);
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? 64 : 1;
        blocks = (count + blockSize - 1) / blockSize;
        // 隣のマスだけを調べればよいように、マスの幅は一覧の範囲より大きくする。周期境界では、3つ未満だと同じマスを2回数える。
        int Split(double length) => (int)Math.Clamp(Math.Floor(length / (cutoff + skin)), 1, 128) is var n && n < 3 && boundary == ParticleBoundary.Periodic ? 1 : Math.Max(1, n);
        cells = (Split(size.X), Split(size.Y), Split(size.Z));

        order = [.. Enumerable.Range(0, count)];
        kindOf = [.. particles.Select(p => (byte)p.Kind)];
        positions = accelerator.Allocate1D(particles.Select(p => Point3.From(p.Position)).ToArray());
        velocities = accelerator.Allocate1D(particles.Select(p => Point3.From(p.Velocity)).ToArray());
        listed = accelerator.Allocate1D<Point3>(count);
        forces = accelerator.Allocate1D<Point3>(count);
        types = accelerator.Allocate1D<int>(count);
        counts = accelerator.Allocate1D<int>(count);
        starts = accelerator.Allocate1D<int>(cells.X * cells.Y * cells.Z + 1);
        flag = accelerator.Allocate1D<int>(1);
        sums = accelerator.Allocate1D<PairSums>(count);
        weights = accelerator.Allocate1D(kinds.Select(k => (float)(1 / k.Mass)).ToArray());
        pairs = accelerator.Allocate1D((from a in kinds from b in kinds select PairData.Of(a, b, cutoff)).ToArray());
        neighbors = accelerator.Allocate1D<int>(1);
        bumps = accelerator.Allocate1D<Bump>(count);
        bumps.MemSetToZero();
        layers = accelerator.Allocate1D<int>(count);
        places = accelerator.Allocate1D<int>(count);
        owners = accelerator.Allocate1D<int>(count);
        modes = accelerator.Allocate1D<Point3>(path is null ? 1 : 2 * count);
        mixing = accelerator.Allocate1D(Mixing(beads));
        turning = accelerator.Allocate1D([.. Enumerable.Range(0, beads).Select(Mode)]);
        var charges = kinds.Select(k => k.Charge).ToArray();
        if (charges.Any(q => q != 0))
        {
            var (total, whole) = (particles.Sum(p => charges[p.Kind]), particles.Sum(p => Math.Abs(charges[p.Kind])));
            if (boundary == ParticleBoundary.Periodic && Math.Abs(total) > 1e-9 * whole)
                throw new ArgumentException("周期境界では、電荷の合計を 0 にする。無限に続く電荷のエネルギーは決まらない。");
            electric = new(accelerator, charges, count, size, boundary == ParticleBoundary.Periodic, cutoff);
        }
        charge = accelerator.Allocate1D(Array.ConvertAll(charges, q => (float)q));

        kickDrift = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Settings, State>(KickDrift);
        kick = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Settings, State>(Kick);
        list = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Settings, State>(List);
        push = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Settings, State>(Push);
        ring = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Settings, State>(Ring);
        measure = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, Settings, State>(Measure);
        Relist();
        Pull();
    }

    public double TimeStep { get; }
    public int Count => count;
    public double Volume => size.X * size.Y * size.Z;
    /// <summary>力を打ち切る距離。</summary>
    public double Cutoff => cutoff;
    /// <summary>近くの粒子の一覧を作り直した回数。</summary>
    public long Relists { get; private set; }

    public void Step(int steps = 1)
    {
        for (var i = 0; i < steps; i++)
        {
            kickDrift(blocks, blockSize, Values, Views);
            if (path is not null)
            {
                ring((atoms + blockSize - 1) / blockSize, blockSize, Values, Views);
                shaken++;
            }
            if (Raised())
                Relist();
            Pull();
            kick(blocks, blockSize, Values, Views);
        }
        accelerator.Synchronize();
    }

    /// <summary>今の配置での力を求める。</summary>
    private void Pull()
    {
        push(blocks, blockSize, Values, Views);
        electric?.Add(positions.View, types.View, forces.View);
    }

    public ParticleTotals Totals()
    {
        measure(blocks, blockSize, Values, Views);
        accelerator.Synchronize();
        var (s, v) = (sums.GetAsArray1D(), velocities.GetAsArray1D());
        double potential = 0, virial = 0, kinetic = 0, charged = 0;
        var (near, momentum) = (0L, Vector3D.Zero);
        for (var i = 0; i < count; i++)
        {
            (potential, virial, near, charged) = (potential + s[i].Potential, virial + s[i].Virial, near + s[i].Near, charged + s[i].Electric);
            var (mass, velocity) = (kinds[kindOf[i]].Mass, v[i].ToDouble());
            kinetic += 0.5 * mass * Vector3D.Dot(velocity, velocity);
            momentum += velocity * mass;
        }
        // 組を両側から数えているので、半分にする。距離に反比例するエネルギーでは、Σ r·F はエネルギーそのものになる。
        charged = charged / 2 + (electric?.Energy(kindOf) ?? 0);
        if (path is not null)
        {
            // 輪の中心のまわりの広がりと力から、量子力学の運動エネルギーを求める。古典の運動の分は温度で決まる。
            var spread = s.Sum(x => (double)x.Spread);
            return new(1.5 * atoms * path.Temperature + spread / 2 / beads, potential / 2 / beads + s.Sum(x => (double)x.Held) / beads, virial / 2 / beads, near / 2 / beads, momentum * (1.0 / beads));
        }
        return new(kinetic, potential / 2 + charged + s.Sum(x => (double)x.Held), virial / 2 + charged, near / 2, momentum);
    }

    /// <summary>初めに渡した順番での、今の粒子。経路積分では、すべての写しを、1つ目の写しの全粒子、2つ目の写しの全粒子の順に返す。周期境界では、箱を越えた分を足した位置（つながった軌道）を返す。</summary>
    public Particle[] Read()
    {
        var (p, v, result) = (positions.GetAsArray1D(), velocities.GetAsArray1D(), new Particle[count]);
        for (var i = 0; i < count; i++)
            result[order[i]] = new(p[i].ToDouble() + turns[i], v[i].ToDouble(), kindOf[i]);
        return result;
    }

    /// <summary>これまでに壁から受けた、運動量、箱の角のまわりの角運動量、壁を垂直に押した力積の大きさの合計。</summary>
    public (Vector3D Momentum, Vector3D AngularMomentum, double Push) Outside()
    {
        var all = bumps.GetAsArray1D();
        return (all.Aggregate(Vector3D.Zero, (s, b) => s + b.Kick.ToDouble()), all.Aggregate(Vector3D.Zero, (s, b) => s + b.Turn.ToDouble()), all.Sum(b => (double)b.Push));
    }

    /// <summary>すべての速度を同じ割合で変える。望む温度の状態を用意するために使う。</summary>
    public void ScaleVelocities(double factor)
    {
        var v = velocities.GetAsArray1D();
        for (var i = 0; i < count; i++)
            v[i] = Point3.From(v[i].ToDouble() * factor);
        velocities.CopyFromCPU(v);
    }

    /// <summary>速度を、初めに渡した順番で入れ替える。</summary>
    public void SetVelocities(IReadOnlyList<Vector3D> values)
    {
        var v = new Point3[count];
        for (var i = 0; i < count; i++)
            v[i] = Point3.From(values[order[i]]);
        velocities.CopyFromCPU(v);
    }

    public void Dispose()
    {
        foreach (var b in (IDisposable[])[positions, listed, velocities, forces, types, counts, starts, flag, pairs, weights, sums, neighbors, charge, layers, places, owners, modes, mixing, turning, bumps])
            b.Dispose();
        electric?.Dispose();
    }

    private Settings Values => new()
    {
        TimeStep = (float)TimeStep, Reach = (float)((cutoff + skin) * (cutoff + skin)), Cutoff = (float)(cutoff * cutoff), Slack = (float)(skin * skin / 4),
        Size = Point3.From(size), Boundary = (int)boundary, X = cells.X, Y = cells.Y, Z = cells.Z, Kinds = kinds.Length, Most = most, Split = (float)(electric?.Split ?? 0), Trap = (float)trap, Atoms = atoms, Beads = beads, Quantum = path is null ? 0 : 1,
        Heat = (float)((path?.Temperature ?? 0) * beads), Seed = (uint)(path?.Seed ?? 0), Turn = shaken,
    };

    private State Views => new()
    {
        Positions = positions.View, Listed = listed.View, Velocities = velocities.View, Forces = forces.View, Types = types.View, Counts = counts.View,
        Starts = starts.View, Flag = flag.View, Neighbors = neighbors.View, Pairs = pairs.View, Weights = weights.View, Charges = charge.View, Layers = layers.View, Places = places.View, Atoms = owners.View, Modes = modes.View, Bumps = bumps.View, Mixing = mixing.View, Turning = turning.View, Sums = sums.View,
    };

    private readonly int[] flagRead = new int[1];
    /// <summary>周期境界で、箱を越えた分のずれ。</summary>
    private Vector3D[] turns = [];

    private bool Raised()
    {
        flag.CopyToCPU(flagRead);
        if (flagRead[0] == 0)
            return false;
        flag.MemSetToZero();
        return true;
    }

    /// <summary>粒子をマスの順に並べ替え、近くの粒子の一覧を作り直す。</summary>
    private void Relist()
    {
        Relists++;
        var (p, v) = (positions.GetAsArray1D(), velocities.GetAsArray1D());
        if (turns.Length == 0)
            turns = new Vector3D[count];
        var at = new int[count];
        var first = new int[cells.X * cells.Y * cells.Z + 1];
        for (var i = 0; i < count; i++)
        {
            if (boundary == ParticleBoundary.Periodic)
            {
                var q = p[i].ToDouble();
                var shift = new Vector3D(Math.Floor(q.X / size.X) * size.X, Math.Floor(q.Y / size.Y) * size.Y, Math.Floor(q.Z / size.Z) * size.Z);
                if (shift != Vector3D.Zero)
                {
                    turns[i] += shift;
                    p[i] = Point3.From(q - shift);
                }
            }
            // 囲いの無い時に箱から出た粒子は、端のマスに入れる。近い組が隣どうしのマスにあることは変わらない。
            int Part(float x, double length, int n) => Math.Clamp((int)Math.Floor(x / length * n), 0, n - 1);
            at[i] = Part(p[i].X, size.X, cells.X) + cells.X * (Part(p[i].Y, size.Y, cells.Y) + cells.Y * Part(p[i].Z, size.Z, cells.Z));
            first[at[i] + 1]++;
        }
        for (var c = 1; c < first.Length; c++)
            first[c] += first[c - 1];
        var next = first.ToArray();
        var (p2, v2, t2, o2, k2) = (new Point3[count], new Point3[count], new Vector3D[count], new int[count], new byte[count]);
        for (var i = 0; i < count; i++)
        {
            var j = next[at[i]]++;
            (p2[j], v2[j], t2[j], o2[j], k2[j]) = (p[i], v[i], turns[i], order[i], kindOf[i]);
        }
        turns = t2;
        o2.CopyTo(order, 0);
        k2.CopyTo(kindOf, 0);
        positions.CopyFromCPU(p2);
        listed.CopyFromCPU(p2);
        velocities.CopyFromCPU(v2);
        types.CopyFromCPU(Array.ConvertAll(k2, k => (int)k));
        starts.CopyFromCPU(first);
        layers.CopyFromCPU(Array.ConvertAll(o2, o => o / atoms));
        owners.CopyFromCPU(Array.ConvertAll(o2, o => o % atoms));
        var where = new int[count];
        for (var i = 0; i < count; i++)
            where[o2[i]] = i;
        places.CopyFromCPU(where);
        while (true)
        {
            list(blocks, blockSize, Values, Views);
            accelerator.Synchronize();
            var longest = counts.GetAsArray1D().Max();
            if (longest <= most)
                break;
            most = longest + longest / 4 + 8;
            neighbors.Dispose();
            neighbors = accelerator.Allocate1D<int>((long)most * count);
        }
    }

    /// <summary>輪の写しを、独立な振動の成分に分ける係数。行が成分、列が写し。逆の変換は行と列を入れ替えたもの。</summary>
    private static float[] Mixing(int beads)
    {
        double Of(int k, int b) => k == 0 ? Math.Sqrt(1.0 / beads)
            : 2 * k < beads ? Math.Sqrt(2.0 / beads) * Math.Cos(2 * Math.PI * k * b / beads)
            : 2 * k == beads ? Math.Sqrt(1.0 / beads) * (b % 2 == 0 ? 1 : -1)
            : Math.Sqrt(2.0 / beads) * Math.Sin(2 * Math.PI * k * b / beads);
        return [.. from k in Enumerable.Range(0, beads) from b in Enumerable.Range(0, beads) select (float)Of(k, b)];
    }

    /// <summary>輪の成分 k の、半ステップの振動と1ステップの熱のやり取り。</summary>
    private RingMode Mode(int k)
    {
        if (path is null)
            return default;
        var speed = 2 * beads * path.Temperature / path.Planck * Math.Sin(Math.PI * k / beads);
        var half = TimeStep / 2;
        // 振動する成分は、最も速く落ち着く速さ（振動数の2倍）でやり取りさせる。
        var keep = Math.Exp(-(k == 0 ? path.Damping : 2 * speed) * TimeStep);
        return new()
        {
            Cos = (float)Math.Cos(speed * half), Reach = (float)(k == 0 ? half : Math.Sin(speed * half) / speed), Pull = (float)(-speed * Math.Sin(speed * half)),
            Keep = (float)keep, Shake = (float)Math.Sqrt(1 - keep * keep),
        };
    }

    private static Point3 Apart(Point3 a, Point3 b, Settings s)
    {
        var d = a - b;
        if (s.Boundary != (int)ParticleBoundary.Periodic)
            return d;
        return new(Near(d.X, s.Size.X), Near(d.Y, s.Size.Y), Near(d.Z, s.Size.Z));
    }

    private static float Near(float d, float length) => d > 0.5f * length ? d - length : d < -0.5f * length ? d + length : d;

    private static void KickDrift(Index1D block, int width, Settings s, State state)
    {
        var end = XMath.Min((block + 1) * width, state.Positions.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var v = state.Velocities[i] + state.Forces[i] * (0.5f * s.TimeStep * state.Weights[state.Types[i]]);
            state.Velocities[i] = v;
            // 経路積分では、輪のばねと合わせて Ring で動かす。
            if (s.Quantum != 0)
                continue;
            var p = state.Positions[i] + v * s.TimeStep;
            if (s.Boundary == (int)ParticleBoundary.Walls)
            {
                var before = v;
                (p.X, v.X) = Bounce(p.X, v.X, s.Size.X);
                (p.Y, v.Y) = Bounce(p.Y, v.Y, s.Size.Y);
                (p.Z, v.Z) = Bounce(p.Z, v.Z, s.Size.Z);
                var kick = (v - before) * (1f / state.Weights[state.Types[i]]);
                if (Point3.Dot(kick, kick) > 0f)
                    state.Bumps[i] = new()
                    {
                        Kick = state.Bumps[i].Kick + kick, Turn = state.Bumps[i].Turn + Point3.Cross(p, kick),
                        Push = state.Bumps[i].Push + XMath.Abs(kick.X) + XMath.Abs(kick.Y) + XMath.Abs(kick.Z),
                    };
            }
            state.Positions[i] = p;
            state.Velocities[i] = v;
            var moved = p - state.Listed[i];
            if (Point3.Dot(moved, moved) > s.Slack)
                state.Flag[0] = 1;
        }
    }

    private static (float, float) Bounce(float x, float v, float length) => x < 0f ? (-x, -v) : x > length ? (2f * length - x, -v) : (x, v);

    /// <summary>輪を、互いに独立な振動の成分に分けて厳密に動かし、成分ごとに周りの熱とやり取りさせる。</summary>
    private static void Ring(Index1D block, int width, Settings s, State state)
    {
        var end = XMath.Min((block + 1) * width, s.Atoms);
        for (int i = block * width; i < end; i++)
        {
            var origin = state.Positions[state.Places[i]];
            var noise = XMath.Sqrt(s.Heat * state.Weights[state.Types[state.Places[i]]]);
            // 箱の端をまたいだ写しも、1つ目の写しに近い側で数える。
            for (var k = 0; k < s.Beads; k++)
            {
                var (at, speed) = (new Point3(0f, 0f, 0f), new Point3(0f, 0f, 0f));
                for (var b = 0; b < s.Beads; b++)
                {
                    var j = state.Places[i + b * s.Atoms];
                    at += Apart(state.Positions[j], origin, s) * state.Mixing[k * s.Beads + b];
                    speed += state.Velocities[j] * state.Mixing[k * s.Beads + b];
                }
                var m = state.Turning[k];
                var index = (uint)(2 * (i + k * s.Atoms));
                var (x, y) = Dice.Normal(s.Seed, s.Turn, index);
                var (z, _) = Dice.Normal(s.Seed, s.Turn, index + 1);
                // 半分動かし、熱をやり取りし、残りの半分を動かす。
                (at, speed) = (at * m.Cos + speed * m.Reach, at * m.Pull + speed * m.Cos);
                speed = speed * m.Keep + new Point3(x, y, z) * (noise * m.Shake);
                (at, speed) = (at * m.Cos + speed * m.Reach, at * m.Pull + speed * m.Cos);
                state.Modes[2 * (i + k * s.Atoms)] = at;
                state.Modes[2 * (i + k * s.Atoms) + 1] = speed;
            }
            for (var b = 0; b < s.Beads; b++)
            {
                var (at, speed) = (new Point3(0f, 0f, 0f), new Point3(0f, 0f, 0f));
                for (var k = 0; k < s.Beads; k++)
                {
                    at += state.Modes[2 * (i + k * s.Atoms)] * state.Mixing[k * s.Beads + b];
                    speed += state.Modes[2 * (i + k * s.Atoms) + 1] * state.Mixing[k * s.Beads + b];
                }
                var j = state.Places[i + b * s.Atoms];
                var before = state.Positions[j];
                var p = before + (at - Apart(before, origin, s));
                state.Velocities[j] = speed;
                state.Positions[j] = p;
                var moved = p - state.Listed[j];
                if (Point3.Dot(moved, moved) > s.Slack)
                    state.Flag[0] = 1;
            }
        }
    }

    private static void Kick(Index1D block, int width, Settings s, State state)
    {
        var end = XMath.Min((block + 1) * width, state.Positions.IntLength);
        for (int i = block * width; i < end; i++)
            state.Velocities[i] += state.Forces[i] * (0.5f * s.TimeStep * state.Weights[state.Types[i]]);
    }

    private static void List(Index1D block, int width, Settings s, State state)
    {
        var end = XMath.Min((block + 1) * width, state.Positions.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var p = state.Positions[i];
            var (cx, cy, cz) = (Part(p.X, s.Size.X, s.X), Part(p.Y, s.Size.Y, s.Y), Part(p.Z, s.Size.Z, s.Z));
            var found = 0;
            var (rx, ry, rz) = (s.X > 1 ? 1 : 0, s.Y > 1 ? 1 : 0, s.Z > 1 ? 1 : 0);
            for (var dz = -rz; dz <= rz; dz++)
            for (var dy = -ry; dy <= ry; dy++)
            for (var dx = -rx; dx <= rx; dx++)
            {
                var (x, y, z) = (cx + dx, cy + dy, cz + dz);
                if (s.Boundary == (int)ParticleBoundary.Periodic)
                    (x, y, z) = ((x + s.X) % s.X, (y + s.Y) % s.Y, (z + s.Z) % s.Z);
                else if (x < 0 || y < 0 || z < 0 || x >= s.X || y >= s.Y || z >= s.Z)
                    continue;
                var c = x + s.X * (y + s.Y * z);
                for (var j = state.Starts[c]; j < state.Starts[c + 1]; j++)
                {
                    // 経路積分では、同じ番号の写しどうしだけが力を及ぼし合う。
                    if (j == i || state.Layers[j] != state.Layers[i])
                        continue;
                    var d = Apart(p, state.Positions[j], s);
                    if (Point3.Dot(d, d) >= s.Reach)
                        continue;
                    if (found < s.Most)
                        state.Neighbors[(long)i * s.Most + found] = j;
                    found++;
                }
            }
            state.Counts[i] = found;
        }
    }

    private static int Part(float x, float length, int n) => XMath.Clamp((int)XMath.Floor(x / length * n), 0, n - 1);

    private static void Push(Index1D block, int width, Settings s, State state)
    {
        var end = XMath.Min((block + 1) * width, state.Positions.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var p = state.Positions[i];
            var row = state.Types[i] * s.Kinds;
            var f = (p - s.Size * 0.5f) * -s.Trap;
            for (var k = 0; k < state.Counts[i]; k++)
            {
                var j = state.Neighbors[(long)i * s.Most + k];
                var d = Apart(p, state.Positions[j], s);
                var r2 = Point3.Dot(d, d);
                if (r2 >= s.Cutoff)
                    continue;
                var pair = state.Pairs[row + state.Types[j]];
                var q = pair.Size / r2;
                var q3 = q * q * q;
                f += d * (pair.Well * q3 * (12f * q3 - 6f) / r2);
                if (s.Split > 0f)
                {
                    var r = XMath.Sqrt(r2);
                    var (rest, bell) = ElectricForce.Faded(s.Split * r);
                    f += d * (state.Charges[state.Types[i]] * state.Charges[state.Types[j]] * (rest / r + 1.1283792f * s.Split * bell) / r2);
                }
            }
            state.Forces[i] = f;
        }
    }

    private static void Measure(Index1D block, int width, Settings s, State state)
    {
        var end = XMath.Min((block + 1) * width, state.Positions.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var p = state.Positions[i];
            var row = state.Types[i] * s.Kinds;
            var away = p - s.Size * 0.5f;
            var sum = new PairSums { Held = 0.5f * s.Trap * Point3.Dot(away, away) };
            if (s.Quantum != 0)
            {
                // 輪の中心からのずれ × 力。
                var (middle, atom) = (new Point3(0f, 0f, 0f), state.Atoms[i]);
                for (var b = 0; b < s.Beads; b++)
                    middle += Apart(state.Positions[state.Places[atom + b * s.Atoms]], p, s);
                sum.Spread = Point3.Dot(middle * (1f / s.Beads), state.Forces[i]);
            }
            for (var k = 0; k < state.Counts[i]; k++)
            {
                var j = state.Neighbors[(long)i * s.Most + k];
                var d = Apart(p, state.Positions[j], s);
                var r2 = Point3.Dot(d, d);
                if (r2 >= s.Cutoff)
                    continue;
                var pair = state.Pairs[row + state.Types[j]];
                var q = pair.Size / r2;
                var q3 = q * q * q;
                sum.Potential += pair.Well * q3 * (q3 - 1f) - pair.Shift;
                sum.Virial += pair.Well * q3 * (12f * q3 - 6f);
                sum.Near++;
                if (s.Split > 0f)
                {
                    var r = XMath.Sqrt(r2);
                    sum.Electric += state.Charges[state.Types[i]] * state.Charges[state.Types[j]] * ElectricForce.Faded(s.Split * r).Faint / r;
                }
            }
            state.Sums[i] = sum;
        }
    }

    public struct Settings
    {
        /// <summary>一覧に入れる距離、力を打ち切る距離、一覧を作り直すまでに動ける距離の、2乗。</summary>
        public float Reach, Cutoff, Slack;
        public float TimeStep;
        /// <summary>電気の力の、近くの分と格子で解く分の分け方。0 なら近くの分は無い。</summary>
        public float Split;
        public Point3 Size;
        public int Boundary, X, Y, Z, Kinds, Most, Atoms, Beads, Quantum;
        public float Trap, Heat;
        public uint Seed, Turn;
    }

    public struct State
    {
        public ArrayView<Point3> Positions, Listed, Velocities, Forces, Modes;
        public ArrayView<int> Types, Counts, Starts, Flag, Neighbors, Layers, Places, Atoms;
        public ArrayView<PairData> Pairs;
        public ArrayView<float> Weights, Charges, Mixing;
        public ArrayView<RingMode> Turning;
        public ArrayView<Bump> Bumps;
        public ArrayView<PairSums> Sums;
    }
}

/// <summary>種類の組ごとの係数。Size は σ²、Well は 4ε。Shift は、打ち切る距離でのポテンシャルの値。</summary>
public struct PairData
{
    public float Size, Well, Shift;

    /// <summary>種類の違う粒子の間は、σ の算術平均と ε の幾何平均を使う（Lorentz–Berthelot の規則）。</summary>
    public static PairData Of(ParticleKind a, ParticleKind b, double cutoff)
    {
        var (size, well) = ((a.Size + b.Size) / 2, 4 * Math.Sqrt(a.Well * b.Well));
        var q3 = Math.Pow(size / cutoff, 6);
        return new() { Size = (float)(size * size), Well = (float)well, Shift = (float)(well * q3 * (q3 - 1)) };
    }
}

/// <summary>1つの場所の粒子が壁から受けた力積の合計。</summary>
public struct Bump
{
    public Point3 Kick, Turn;
    public float Push;
}

/// <summary>経路積分の輪の、1つの成分の進め方。</summary>
public struct RingMode
{
    public float Cos, Reach, Pull, Keep, Shake;
}

public struct PairSums
{
    public float Potential, Virial, Electric, Held, Spread;
    public int Near;
}

[StructLayout(LayoutKind.Sequential)]
public struct Point3(float x, float y, float z)
{
    public float X = x, Y = y, Z = z;

    public static Point3 operator +(Point3 a, Point3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Point3 operator -(Point3 a, Point3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Point3 operator *(Point3 a, float s) => new(a.X * s, a.Y * s, a.Z * s);
    public static float Dot(Point3 a, Point3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    public static Point3 Cross(Point3 a, Point3 b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    public static Point3 From(Vector3D v) => new((float)v.X, (float)v.Y, (float)v.Z);
    public readonly Vector3D ToDouble() => new(X, Y, Z);
}
