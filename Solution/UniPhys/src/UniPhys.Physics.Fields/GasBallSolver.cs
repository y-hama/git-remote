using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>気体の粒の、始めの状態。長さ、時間、質量は、光速と重力定数を 1 とし、ブラックホールがあればその質量も 1 とする単位で表す。</summary>
/// <param name="Position">ブラックホールの Kerr–Schild 座標での位置。</param>
/// <param name="Flow">速度 × ローレンツ因子（4元速度の、下付きの空間成分）。</param>
/// <param name="Stiffness">圧力 = Stiffness × 密度^γ の係数。熱を受けると増える。</param>
public readonly record struct GasGrain(double Mass, Vector3D Position, Vector3D Flow, double Stiffness);

/// <summary>気体の粒の、今の状態。</summary>
/// <param name="Density">気体と一緒に動く人が測る密度。</param>
/// <param name="Velocity">座標の速度。</param>
/// <param name="Energy">遠くへ逃げた時に残るエネルギー ÷ 静止エネルギー − 1。負なら、ブラックホールに捕まっている。粒どうしの引力は含まない。</param>
public readonly record struct GasState(double Mass, Vector3D Position, Vector3D Velocity, double Density, double Stiffness, double Energy);

/// <summary>
/// 自分の重力でまとまった気体（星）が、ブラックホールの曲がった時空の中で動く様子を、たくさんの粒で解く（一般相対論の SPH）。
/// </summary>
/// <remarks>
/// 式は、粒の作用から導いた形（Monaghan–Price 2001、Liptai–Price 2019）。圧力の力と、衝撃波で運動が熱に変わる分は、
/// 全部の粒のエネルギーと運動量を変えない。時空は決まったままとするので、星の質量がブラックホールより十分小さい時に使える。
/// 粒どうしの引力は、星と一緒に動く人から見たニュートンの引力とする。
/// </remarks>
public sealed class GasBallSolver
{
    /// <summary>粒の広がり ÷ 粒の間隔。1つの粒は、約 58 個の粒と触れ合う。</summary>
    private const double width = 1.2;
    /// <summary>衝撃波の無い所での粘りと、衝撃波での粘り。</summary>
    private const double calm = 0.05, rough = 1;
    /// <summary>音か流れが、粒の広がりを横切る時間に対する、1回の計算の長さ。</summary>
    private const double courant = 0.3;

    private readonly KerrSpace? space;
    private readonly double gamma, softening;
    private readonly bool weight;
    private readonly NearTree tree = new();
    private readonly int[] names;
    private int count;
    private readonly double[] m, x, y, z, px, py, pz, k, h;
    /// <summary>粒の数の密度、広がりの違いの補正、圧力の項、エンタルピー、時計の進みの逆数、密度、音速、粘り、圧縮の速さ。</summary>
    private readonly double[] n, omega, push, w, rate, rho, sound, thick, squeeze;
    private readonly double[] vx, vy, vz, fx, fy, fz, heat, scratch, reaches;
    private readonly double[] tx, ty, tz;
    private float[] lanes = [];
    private StarPoint[] pull = [];

    /// <param name="space">ブラックホール。無ければ、平らな時空で解く。</param>
    /// <param name="gamma">比熱比。</param>
    /// <param name="softening">粒どうしの引力を丸める長さ。0 なら、引力を計算しない。</param>
    public GasBallSolver(IReadOnlyList<GasGrain> grains, double gamma, double softening, KerrSpace? space = null)
    {
        (this.space, this.gamma, this.softening, weight, count) = (space, gamma, softening, softening > 0, grains.Count);
        double[] New() => new double[count];
        (m, x, y, z, px, py, pz, k, h) = (New(), New(), New(), New(), New(), New(), New(), New(), New());
        (n, omega, push, w, rate, rho, sound, thick, squeeze) = (New(), New(), New(), New(), New(), New(), New(), New(), New());
        (vx, vy, vz, fx, fy, fz, heat, scratch, reaches) = (New(), New(), New(), New(), New(), New(), New(), New(), New());
        (tx, ty, tz) = (New(), New(), New());
        names = [.. Enumerable.Range(0, count)];
        for (var i = 0; i < count; i++)
        {
            var g = grains[i];
            (m[i], x[i], y[i], z[i], k[i], w[i], thick[i]) = (g.Mass, g.Position.X, g.Position.Y, g.Position.Z, g.Stiffness, 1, calm);
            (px[i], py[i], pz[i]) = (g.Flow.X, g.Flow.Y, g.Flow.Z);
        }
        // 始めの広がりは、近くの粒の間隔から探す。
        tree.Build(x, y, z, count);
        Guess();
        Weigh();
        Each(i =>
        {
            Recover(i);
            (px[i], py[i], pz[i]) = (px[i] * w[i], py[i] * w[i], pz[i] * w[i]);
        });
        Evaluate();
    }

    public double Time { get; private set; }
    public int Count => count;
    /// <summary>ブラックホールに落ちた質量。</summary>
    public double Swallowed { get; private set; }
    /// <summary>落ちた気体が、落ちる直前に持っていたエネルギー。静止エネルギーは除く。</summary>
    public double Lost { get; private set; }
    public long Turns { get; private set; }

    private void Each(Action<int> action)
    {
        const int block = 64;
        Parallel.For(0, (count + block - 1) / block, b =>
        {
            for (var i = b * block; i < Math.Min((b + 1) * block, count); i++)
                action(i);
        });
    }

    /// <summary>始めからの番号と、今の状態。落ちた粒は含まない。</summary>
    public (int Name, GasState State)[] Read()
    {
        var result = new (int, GasState)[count];
        for (var i = 0; i < count; i++)
            result[i] = (names[i], new(m[i], new(x[i], y[i], z[i]), new(vx[i], vy[i], vz[i]), rho[i], k[i], Energy(i)));
        return result;
    }

    private double Energy(int i)
    {
        var (p, s) = (new Vector3D(px[i], py[i], pz[i]), w[i]);
        var (f, l) = space is { } hole ? hole.Pull(new(x[i], y[i], z[i]), hole.Radius(new(x[i], y[i], z[i]))) : (0, Vector3D.Zero);
        return Whole(p, s, f, Vector3D.Dot(l, p)) - 1 - (s - 1) * (gamma - 1) / gamma / rate[i];
    }

    /// <summary>運動、熱、ブラックホールの重力を合わせたエネルギーと、粒どうしの引力のエネルギー。静止エネルギーは除く。</summary>
    public (double Gas, double Pull) Totals()
    {
        var (gas, own) = (0.0, 0.0);
        for (var i = 0; i < count; i++)
        {
            gas += m[i] * Energy(i);
            if (weight)
                own -= m[i] * pull[i].W / rate[i] / 2;
        }
        return (gas, own);
    }

    /// <summary>熱を受けずに、動きだけを遅くする。つり合いを探す時に使う。</summary>
    public void Calm(double share)
    {
        for (var i = 0; i < count; i++)
            (px[i], py[i], pz[i]) = (px[i] * share, py[i] * share, pz[i] * share);
    }

    /// <summary>時間 time だけ進める。</summary>
    /// <param name="frozen">熱を加えない。つり合いを探す時に使う。</param>
    public void Advance(double time, bool frozen = false)
    {
        var end = Time + time;
        while (count > 0)
        {
            var left = end - Time;
            var steps = Math.Ceiling(left / Longest() * (1 - 1e-9));
            Step(left / Math.Max(steps, 1), frozen);
            // 計算が壊れて値が NaN になった時も、ここで止まる。
            if (!(steps > 1))
                break;
        }
        Time = end;
    }

    /// <summary>安定に進められる、1回の計算の長さ。</summary>
    public double Longest()
    {
        var locks = new object();
        var least = double.MaxValue;
        Parallel.For(0, count, () => double.MaxValue, (i, _, own) =>
        {
            var force = Math.Sqrt(fx[i] * fx[i] + fy[i] * fy[i] + fz[i] * fz[i]);
            return Math.Min(own, Math.Min(courant * h[i] / (scratch[i] + 1e-30), 0.25 * Math.Sqrt(h[i] / (force + 1e-30))));
        }, own =>
        {
            lock (locks)
                least = Math.Min(least, own);
        });
        return least;
    }

    private void Step(double dt, bool frozen)
    {
        Each(i =>
        {
            Kick(i, dt / 2, frozen);
            Drift(i, dt);
            // 圧力と粘りの力は速度によるので、始めの力で予想した、終わりの運動量で求める。
            (tx[i], ty[i], tz[i]) = (px[i], py[i], pz[i]);
            (px[i], py[i], pz[i]) = (px[i] + fx[i] * dt / 2, py[i] + fy[i] * dt / 2, pz[i] + fz[i] * dt / 2);
            h[i] *= Math.Exp(Math.Clamp(-squeeze[i] * dt / 3, -0.2, 0.2));
            var fade = 0.2 * sound[i] / (h[i] * rate[i]);
            thick[i] = calm + (thick[i] - calm) * Math.Exp(-fade * dt);
            thick[i] += (rough - thick[i]) * (1 - Math.Exp(-Math.Max(squeeze[i], 0) * dt));
        });
        Time += dt;
        Turns++;
        Swallow();
        Evaluate();
        Each(i =>
        {
            (px[i], py[i], pz[i]) = (tx[i], ty[i], tz[i]);
            Kick(i, dt / 2, frozen);
        });
    }

    private void Kick(int i, double dt, bool frozen)
    {
        (px[i], py[i], pz[i]) = (px[i] + fx[i] * dt, py[i] + fy[i] * dt, pz[i] + fz[i] * dt);
        if (!frozen)
            k[i] += heat[i] * dt;
    }

    /// <summary>地平面の中に入った粒を除く。もう外へ影響しない。</summary>
    private void Swallow()
    {
        if (space is not { } hole)
            return;
        var kept = 0;
        for (var i = 0; i < count; i++)
        {
            if (hole.Radius(new(x[i], y[i], z[i])) < 0.9 * hole.Horizon)
            {
                Swallowed += m[i];
                Lost += m[i] * Energy(i);
                continue;
            }
            if (kept != i)
            {
                foreach (var a in (ReadOnlySpan<double[]>)[m, x, y, z, px, py, pz, k, h, w, rate, thick, tx, ty, tz])
                    a[kept] = a[i];
                names[kept] = names[i];
            }
            kept++;
        }
        count = kept;
    }

    /// <summary>−p_t。エンタルピー mass の粒の、遠くから見たエネルギー。s は l·p。</summary>
    private static double Whole(Vector3D p, double mass, double f, double s) =>
        (-f * s + Math.Sqrt((1 + f) * (Vector3D.Dot(p, p) + mass * mass) - f * s * s)) / (1 + f);

    /// <summary>圧力の無い時の、座標の速度と、運動量の変わる速さ。</summary>
    private static (Vector3D Velocity, Vector3D Force) Fall(KerrSpace hole, Vector3D at, Vector3D p, double mass)
    {
        var a = hole.Spin;
        var r = hole.Radius(at);
        var (f, l) = hole.Pull(at, r);
        var s = Vector3D.Dot(l, p);
        var q = Whole(p, mass, f, s) + s;
        var time = q - s + f * q;
        var slope = hole.Slope(at, r);
        var d = r * r * r * r + a * a * at.Z * at.Z;
        var deep = slope * (6 * r * r / d - 8 * Math.Pow(r, 6) / (d * d)) - new Vector3D(0, 0, 4 * r * r * r * a * a * at.Z / (d * d));
        var big = r * r + a * a;
        var turn = slope * ((at.X * p.X + at.Y * p.Y) / big - 2 * r / big * (l.X * p.X + l.Y * p.Y) - at.Z * p.Z / (r * r))
            + new Vector3D((r * p.X - a * p.Y) / big, (a * p.X + r * p.Y) / big, p.Z / r);
        return ((p - l * (f * q)) * (1 / time), (deep * (q * q / 2) + turn * (f * q)) * (1 / time));
    }

    /// <summary>圧力を除いた動き。ブラックホールの近くほど細かく分け、4次の Runge–Kutta 法で進める。</summary>
    private void Drift(int i, double dt)
    {
        var (at, p, mass) = (new Vector3D(x[i], y[i], z[i]), new Vector3D(px[i], py[i], pz[i]), w[i]);
        if (space is not { } hole)
            at += p * (dt / Math.Sqrt(mass * mass + Vector3D.Dot(p, p)));
        else
        {
            var r = hole.Radius(at);
            var parts = (int)Math.Clamp(Math.Ceiling(dt / (0.05 * r * Math.Sqrt(r))), 1, 200);
            var t = dt / parts;
            for (var n = 0; n < parts; n++)
            {
                var (a, b) = Fall(hole, at, p, mass);
                var (c, d) = Fall(hole, at + a * (t / 2), p + b * (t / 2), mass);
                var (e, f) = Fall(hole, at + c * (t / 2), p + d * (t / 2), mass);
                var (g, j) = Fall(hole, at + e * t, p + f * t, mass);
                at += (a + (c + e) * 2 + g) * (t / 6);
                p += (b + (d + f) * 2 + j) * (t / 6);
                if (hole.Radius(at) < 0.8 * hole.Horizon)
                    break;
            }
        }
        (x[i], y[i], z[i]) = (at.X, at.Y, at.Z);
        (px[i], py[i], pz[i]) = (p.X, p.Y, p.Z);
    }

    /// <summary>組にした粒に、近くの粒を渡して計算する。</summary>
    private sealed class Desk
    {
        public int[] Found = new int[256];
        /// <summary>近くの粒の値を、種類ごとに続けて並べたもの。命令の幅の倍数にそろえる。</summary>
        public float[] Near = [];

        public Span<Vector512<float>> Rows(int count, int kinds)
        {
            var size = (count + Vector512<float>.Count - 1) / Vector512<float>.Count * Vector512<float>.Count;
            if (Near.Length < size * kinds)
                Near = new float[2 * size * kinds];
            return MemoryMarshal.Cast<float, Vector512<float>>(Near.AsSpan(0, size * kinds));
        }
    }

    private void Groups(Action<int, Desk> action) => Parallel.For(0, tree.Leaves, at => action(at, desks.Value!));

    /// <summary>始めの、粒の広がりの見積もり。近くの粒の組の大きさから決める。</summary>
    private void Guess() => Groups((group, _) =>
    {
        var items = tree.Leaf(group);
        var middle = Vector3D.Zero;
        foreach (var i in items)
            middle += new Vector3D(x[i], y[i], z[i]) * (1.0 / items.Length);
        var reach = 0.0;
        foreach (var i in items)
            reach = Math.Max(reach, (new Vector3D(x[i], y[i], z[i]) - middle).Length);
        foreach (var i in items)
            h[i] = Math.Max(reach, 1e-12);
    });

    /// <summary>粒の形と、その傾き。1/π は掛けていない。q は 0 から 2 まで。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static (Vector512<float> Value, Vector512<float> Slope) Kernel(Vector512<float> q)
    {
        var outer = Vector512.Create(2f) - q;
        var inner = Vector512.MaxNative(Vector512<float>.One - q, Vector512<float>.Zero);
        var (far, near) = (outer * outer, inner * inner);
        // 0.25 (2 − q)³ − (1 − q)³
        return (Vector512.Create(0.25f) * far * outer - near * inner, Vector512.Create(3f) * near - Vector512.Create(0.75f) * far);
    }

    /// <summary>粒の数の密度と、粒の広がりを、互いに合うように求める。</summary>
    /// <remarks>FP32 で足すので、組の1つめの粒の位置と広がりを基準にした値で計算する。</remarks>
    private void Weigh() => Groups((group, desk) =>
    {
        var items = tree.Leaf(group);
        var head = items[0];
        var (x0, y0, z0, unit) = (x[head], y[head], z[head], h[head]);
        var per = 1 / unit;
        var reach = 0.0;
        foreach (var i in items)
            reach = Math.Max(reach, 2.05 * h[i]);
        var c = Gather();
        foreach (var i in items)
        {
            var own = h[i];
            for (var turn = 0; turn < 100; turn++)
            {
                if (2 * own > reach)
                {
                    reach = 2.2 * own;
                    c = Gather();
                }
                var (sum, change) = Nearby((float)((x[i] - x0) / unit), (float)((y[i] - y0) / unit), (float)((z[i] - z0) / unit), (float)(unit / own), desk.Rows(c, 3));
                var scale = 1 / (Math.PI * own * own * own);
                (sum, change) = (sum * scale, change * scale / own);
                // 望みの広がり: n = (width ÷ h)³。n × h³ は h とともに必ず増えるので、答えは1つに決まる。
                var want = width * width * width / (own * own * own);
                (n[i], omega[i]) = (sum, 1 + own / (3 * sum) * change);
                var next = Math.Clamp(own - (sum - want) / (change + 3 * sum / own + 1e-9 * want / own), 0.8 * own, 1.25 * own);
                // 粒が全部入っても足りない時（粒がごく少ない時）は、それ以上広げない。
                if (Math.Abs(next - own) < 1e-5 * own || c == count && next > own && sum * own * own * own > 0.9 * count / Math.PI)
                    break;
                own = next;
            }
            h[i] = own;
        }

        int Gather()
        {
            var found = tree.Find(group, reach, null, ref desk.Found);
            var rows = MemoryMarshal.Cast<Vector512<float>, float>(desk.Rows(found, 3));
            var size = rows.Length / 3;
            for (var a = 0; a < size; a++)
            {
                // 余った所には、届かない遠くの点を置く。
                var j = a < found ? desk.Found[a] : -1;
                (rows[a], rows[size + a], rows[2 * size + a]) = j < 0 ? (1e15f, 0, 0) : ((float)((x[j] - x0) * per), (float)((y[j] - y0) * per), (float)((z[j] - z0) * per));
            }
            return found;
        }
    });

    private static (double Sum, double Change) Nearby(float x, float y, float z, float inverse, ReadOnlySpan<Vector512<float>> rows)
    {
        var size = rows.Length / 3;
        var across = rows[..size];
        var along = rows.Slice(size, size);
        var above = rows.Slice(2 * size, size);
        var (ox, oy, oz, shrink) = (Vector512.Create(x), Vector512.Create(y), Vector512.Create(z), Vector512.Create(inverse));
        var (sum, change, two, three) = (Vector512<float>.Zero, Vector512<float>.Zero, Vector512.Create(2f), Vector512.Create(3f));
        for (var a = 0; a < size; a++)
        {
            var (dx, dy, dz) = (across[a] - ox, along[a] - oy, above[a] - oz);
            var q = Vector512.MinNative(Vector512.Sqrt(dx * dx + dy * dy + dz * dz) * shrink, two);
            var (value, slope) = Kernel(q);
            sum += value;
            change -= three * value + q * slope;
        }
        return (Vector512.Sum(sum), Vector512.Sum(change));
    }

    private readonly ThreadLocal<Desk> desks = new(() => new());

    /// <summary>密度、圧力、エンタルピー、速度を、粒の数の密度と運動量から求める。</summary>
    private void Recover(int i)
    {
        var (at, p) = (new Vector3D(x[i], y[i], z[i]), new Vector3D(px[i], py[i], pz[i]));
        var (f, l) = space is { } hole ? hole.Pull(at, hole.Radius(at)) : (0, Vector3D.Zero);
        var s = Vector3D.Dot(l, p);
        var (mass, time, dense, press) = (w[i], 1.0, 0.0, 0.0);
        for (var turn = 0; turn < 100; turn++)
        {
            time = (1 + f) * Whole(p, mass, f, s) + f * s;
            // Kerr–Schild 座標では、体積の歪み √−g は 1。
            dense = m[i] * n[i] * mass / time;
            press = k[i] * Math.Pow(dense, gamma);
            var next = 1 + gamma / (gamma - 1) * press / dense;
            var off = Math.Abs(next - mass);
            mass = off < 1e-3 * mass ? next : (next + mass) / 2;
            if (off < 1e-15 * mass)
                break;
        }
        var q = Whole(p, mass, f, s) + s;
        (w[i], rate[i], rho[i]) = (mass, time / mass, dense);
        (vx[i], vy[i], vz[i]) = ((p.X - f * q * l.X) / time, (p.Y - f * q * l.Y) / time, (p.Z - f * q * l.Z) / time);
        sound[i] = Math.Sqrt(gamma * press / (dense * mass));
        push[i] = press / (omega[i] * n[i] * n[i]);
    }

    /// <summary>今の位置と運動量での、力と熱。</summary>
    private void Evaluate()
    {
        if (count == 0)
            return;
        tree.Build(x, y, z, count);
        Weigh();
        for (var i = 0; i < count; i++)
            reaches[i] = 2 * h[i];
        tree.Reach(reaches);
        Each(Recover);
        Groups(Press);
        if (weight)
            Attract();
    }

    /// <summary>圧力の力と、近づき合う粒の間の粘り。</summary>
    private void Press(int group, Desk desk)
    {
        const int kinds = 14;
        var items = tree.Leaf(group);
        var head = items[0];
        var reach = 0.0;
        foreach (var i in items)
            reach = Math.Max(reach, reaches[i]);
        var found = tree.Find(group, reach, reaches, ref desk.Found);
        // FP32 で足すので、組の1つめの粒の位置、速度、広がり、質量を基準にした値にする。
        var speed = 0.0;
        foreach (var j in desk.Found.AsSpan(0, found))
            speed = Math.Max(speed, Math.Abs(vx[j] - vx[head]) + Math.Abs(vy[j] - vy[head]) + Math.Abs(vz[j] - vz[head]));
        var unit = new Units(x[head], y[head], z[head], vx[head], vy[head], vz[head], px[head], py[head], pz[head], h[head], sound[head] + 1e-3 * speed + 1e-30, m[head]);
        var rows = desk.Rows(found, kinds);
        var size = rows.Length / kinds;
        var flat = MemoryMarshal.Cast<Vector512<float>, float>(rows);
        var wide = flat.Length / kinds;
        for (var a = 0; a < found; a++)
            Pack(desk.Found[a], unit, flat[a..], wide);
        for (var a = found; a < wide; a++)
        {
            // 余った所には、届かない遠くの点を置く。
            for (var k = 0; k < kinds; k++)
                flat[k * wide + a] = 0;
            (flat[a], flat[6 * wide + a]) = (1e15f, 1);
        }
        foreach (var i in items)
            Press(i, unit, rows, size);
    }

    /// <summary>組の中で使う、値の基準。</summary>
    private readonly record struct Units(double X, double Y, double Z, double VX, double VY, double VZ, double PX, double PY, double PZ, double Length, double Speed, double Mass)
    {
        public double PerLength { get; } = 1 / Length;
        public double PerSpeed { get; } = 1 / Speed;
        public double PerPush { get; } = 1 / (Mass * Speed * Speed * Length * Length * Length);
        public double PerBulk { get; } = 0.5 / (Mass * Length * Length * Length);
        /// <summary>圧力 ÷ (粒の数の密度)² の基準。</summary>
        public double Push => Mass * Speed * Speed * Length * Length * Length;
    }

    /// <summary>位置、速度、1 ÷ 広がり、傾きの係数、圧力の項、粘りの項、粘り × 音速、運動量。</summary>
    /// <param name="wide">値の種類ごとの間隔。</param>
    private void Pack(int j, in Units u, Span<float> to, int wide)
    {
        var (inverse, length, speed, count) = (u.Length / h[j], u.PerLength, u.PerSpeed, 1 / n[j]);
        to[13 * wide] = (float)((pz[j] - u.PZ) * speed);
        (to[0], to[wide], to[2 * wide]) = ((float)((x[j] - u.X) * length), (float)((y[j] - u.Y) * length), (float)((z[j] - u.Z) * length));
        (to[3 * wide], to[4 * wide], to[5 * wide]) = ((float)((vx[j] - u.VX) * speed), (float)((vy[j] - u.VY) * speed), (float)((vz[j] - u.VZ) * speed));
        (to[6 * wide], to[7 * wide]) = ((float)inverse, (float)(inverse * inverse * inverse * inverse));
        (to[8 * wide], to[9 * wide], to[10 * wide]) = ((float)(push[j] * u.PerPush), (float)(m[j] * count * u.PerBulk), (float)(thick[j] * sound[j] * speed));
        (to[11 * wide], to[12 * wide]) = ((float)((px[j] - u.PX) * speed), (float)((py[j] - u.PY) * speed));
    }

    private void Press(int i, in Units u, ReadOnlySpan<Vector512<float>> rows, int size)
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector512<float> All(float v) => Vector512.Create(v);
        Span<float> self = stackalloc float[14];
        Pack(i, u, self, 1);
        var (zero, two) = (Vector512<float>.Zero, All(2));
        var (ox, oy, oz) = (All(self[0]), All(self[1]), All(self[2]));
        var (sx, sy, sz) = (All(self[3]), All(self[4]), All(self[5]));
        var (inverse, factor, pressed, stiff, own) = (All(self[6]), All(self[7]), All(self[8]), All(self[9]), All(self[10]));
        var (mx, my, mz) = (All(self[11]), All(self[12]), All(self[13]));
        var speed = All((float)(sound[i] / u.Speed));
        var (ax, ay, az, hot, spread) = (zero, zero, zero, zero, zero);
        var (cx, cy, cz, fastest) = (zero, zero, zero, speed);
        for (var a = 0; a < size; a++)
        {
            var (dx, dy, dz) = (ox - rows[a], oy - rows[size + a], oz - rows[2 * size + a]);
            var d2 = dx * dx + dy * dy + dz * dz;
            var d = Vector512.Sqrt(d2);
            var (q, other) = (Vector512.MinNative(d * inverse, two), Vector512.MinNative(d * rows[6 * size + a], two));
            var near = Vector512.LessThan(Vector512.MinNative(q, other), two);
            if (near == zero)
                continue;
            // 自分自身とは向きが 0 なので、力を受けない。
            var one = Vector512<float>.One / Vector512.MaxNative(d, All(1e-20f));
            var (ux, uy, uz) = (dx * one, dy * one, dz * one);
            var here = Kernel(q).Slope * factor;
            var there = Kernel(other).Slope * rows[7 * size + a];
            var force = pressed * here + rows[8 * size + a] * there;
            var (gx, gy, gz) = (sx - rows[3 * size + a], sy - rows[4 * size + a], sz - rows[5 * size + a]);
            var along = gx * ux + gy * uy + gz * uz;
            var close = Vector512.MinNative(along, zero);
            // 近づく速さと運動量の差の、両方が縮む向きの時だけ働くので、必ず熱が増える。
            var jump = Vector512.MaxNative((rows[11 * size + a] - mx) * ux + (rows[12 * size + a] - my) * uy + (rows[13 * size + a] - mz) * uz, zero);
            jump = Vector512.ConditionalSelect(Vector512.LessThan(close, zero), jump, zero);
            var stop = (own + two * jump) * jump * stiff * here;
            force += stop + (rows[10 * size + a] + two * jump) * jump * rows[9 * size + a] * there;
            hot += stop * close;
            fastest = Vector512.MaxNative(fastest, speed - (near & (All(1.5f) * close)));
            (ax, ay, az) = (ax - force * ux, ay - force * uy, az - force * uz);
            spread -= along * here;
            (cx, cy, cz) = (cx + (gy * uz - gz * uy) * here, cy + (gz * ux - gx * uz) * here, cz + (gx * uy - gy * ux) * here);
        }
        // 傾きの和を、元の単位に戻す。
        var turn = 1 / (Math.PI * Math.Pow(u.Length, 4));
        var strength = u.Push * turn / m[i];
        (fx[i], fy[i], fz[i]) = (Vector512.Sum(ax) * strength, Vector512.Sum(ay) * strength, Vector512.Sum(az) * strength);
        // 熱は、密度を変えずに圧力の係数を増やす。
        heat[i] = (gamma - 1) * Math.Pow(rho[i], 1 - gamma) * Vector512.Sum(hot) * strength * u.Speed * rate[i];
        var norm = turn * u.Speed / (n[i] * omega[i]);
        var (tx, ty, tz) = (Vector512.Sum(cx), Vector512.Sum(cy), Vector512.Sum(cz));
        var (gather, twist) = (Vector512.Sum(spread) * norm, Math.Sqrt(tx * tx + ty * ty + tz * tz) * norm);
        // ずれるだけの流れ（円盤など）では、粘りを増やさない。
        squeeze[i] = gather;
        if (gather > 0)
            squeeze[i] *= gather / (gather + twist + 1e-4 * sound[i] / h[i]);
        var top = 0f;
        for (var a = 0; a < Vector512<float>.Count; a++)
            top = Math.Max(top, fastest[a]);
        scratch[i] = top * u.Speed;
    }

    /// <summary>
    /// 4元速度（下付き）flow で動く人が、同時と見る位置のずれを測る物差し L（上三角行列）。長さは |L·dx|。
    /// </summary>
    /// <remarks>その人の空間の測り方 h_ij = δ_ij + f l_i l_j + u_i u_j を、h = LᵀL と分ける。</remarks>
    internal static (double XX, double XY, double XZ, double YY, double YZ, double ZZ) Ruler(double f, Vector3D l, Vector3D flow)
    {
        double H(double a, double b, double c, double d, double same) => same + f * a * b + c * d;
        var (h00, h01, h02) = (H(l.X, l.X, flow.X, flow.X, 1), H(l.X, l.Y, flow.X, flow.Y, 0), H(l.X, l.Z, flow.X, flow.Z, 0));
        var (h11, h12, h22) = (H(l.Y, l.Y, flow.Y, flow.Y, 1), H(l.Y, l.Z, flow.Y, flow.Z, 0), H(l.Z, l.Z, flow.Z, flow.Z, 1));
        var xx = Math.Sqrt(h00);
        var (xy, xz) = (h01 / xx, h02 / xx);
        var yy = Math.Sqrt(h11 - xy * xy);
        var yz = (h12 - xy * xz) / yy;
        return (xx, xy, xz, yy, yz, Math.Sqrt(h22 - xz * xz - yz * yz));
    }

    /// <summary>粒どうしの引力。最も濃い所と一緒に動く人から見た距離で、ニュートンの引力を足す。</summary>
    private void Attract()
    {
        var (sum, at, flow) = (0.0, Vector3D.Zero, Vector3D.Zero);
        for (var i = 0; i < count; i++)
        {
            var s = m[i] * rho[i];
            sum += s;
            at += new Vector3D(x[i], y[i], z[i]) * s;
            flow += new Vector3D(px[i], py[i], pz[i]) * (s / w[i]);
        }
        (at, flow) = (at * (1 / sum), flow * (1 / sum));
        var (f, l) = space is { } hole ? hole.Pull(at, hole.Radius(at)) : (0, Vector3D.Zero);
        var (a00, a01, a02, a11, a12, a22) = Ruler(f, l, flow);
        // FP32 で足すので、丸める長さを 1 とする単位に直す。
        var unit = 1 / softening;
        var size = PairPull.Padded(count);
        if (pull.Length < count)
            (lanes, pull) = (new float[4 * size], new StarPoint[count]);
        Array.Clear(lanes);
        Each(i =>
        {
            var (dx, dy, dz) = (x[i] - at.X, y[i] - at.Y, z[i] - at.Z);
            lanes[i] = (float)((a00 * dx + a01 * dy + a02 * dz) * unit);
            lanes[size + i] = (float)((a11 * dy + a12 * dz) * unit);
            lanes[2 * size + i] = (float)(a22 * dz * unit);
            lanes[3 * size + i] = (float)(m[i] / m[0]);
        });
        PairPull.Sum(lanes, count, 1, pull);
        var strength = m[0] * unit * unit;
        Each(i =>
        {
            var g = pull[i];
            var s = strength / rate[i];
            fx[i] += a00 * g.X * s;
            fy[i] += (a01 * g.X + a11 * g.Y) * s;
            fz[i] += (a02 * g.X + a12 * g.Y + a22 * g.Z) * s;
            pull[i] = g with { W = (float)(g.W * m[0] * unit) };
        });
    }
}
