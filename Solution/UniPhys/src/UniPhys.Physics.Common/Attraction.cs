using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>他の物体を引き寄せる物体（SI 単位）。</summary>
/// <param name="Body">剛体では、力積を渡す物体の番号。</param>
/// <param name="Inertia">重心のまわりの、今の向きでの慣性モーメント。</param>
/// <param name="Radius">重心から見た、物体を囲む球の半径。</param>
public readonly record struct Attractor(int Body, double Mass, Vector3D Center, Vector3D Velocity, Matrix Inertia, double Radius)
{
    /// <summary>慣性モーメントが同じ広がりを持つ球の、半径の2乗。</summary>
    public double Spread => 5 * Inertia.Trace / (6 * Mass);
    /// <summary>初めの向きからの回転と、角速度。</summary>
    public QuaternionD Turn { get; init; } = QuaternionD.Identity;
    public Vector3D Angular { get; init; }
}

/// <summary>ニュートンの万有引力。質点の項に、形からくる四重極の項（慣性モーメントで決まる）を加える。</summary>
/// <remarks>力もモーメントも1つの位置エネルギーの傾きなので、運動量、角運動量、エネルギーが保たれる。</remarks>
public static class Newton
{
    /// <summary>万有引力定数 [m³/(kg s²)]（CODATA 2022）。</summary>
    public const double Constant = 6.67430e-11;

    /// <summary>b が受ける力（a が受ける力はその逆向き）、それぞれの重心のまわりのモーメント、位置エネルギー。</summary>
    /// <param name="strength">逆2乗の力の強さ。正なら引き合う。電気の力では、質量の代わりに電荷を入れ、−1/(4πε₀) とする。</param>
    public static (Vector3D Force, Vector3D MomentA, Vector3D MomentB, double Energy) Pull(in Attractor a, in Attractor b, double strength = Constant)
    {
        var line = b.Center - a.Center;
        var r = line.Length;
        var n = line * (1 / r);
        var pull = n * (-strength * a.Mass * b.Mass / (r * r));
        var energy = -strength * a.Mass * b.Mass / r;
        Vector3D Shape(in Attractor own, double other)
        {
            var gradient = strength * other / (r * r * r);
            var along = own.Inertia * n;
            var (trace, project) = (own.Inertia.Trace, Vector3D.Dot(n, along));
            energy -= gradient / 2 * (trace - 3 * project);
            pull += (n * (15 * project - 3 * trace) - along * 6) * (gradient / (2 * r));
            return Vector3D.Cross(n, along) * (3 * gradient);
        }
        var (first, second) = (Shape(a, b.Mass), Shape(b, a.Mass));
        return (pull, first, second, energy);
    }

    /// <summary>物体の表面での、重力ポテンシャルの深さ [m²/s²]。</summary>
    public static double Depth(in Attractor a) => Constant * a.Mass / a.Radius;

    /// <summary>同じ体積の球が、自分の引力を受けた時の中心の圧力 (2π/3)Gρ²R² [Pa]。</summary>
    public static double Squeeze(double mass, double density)
    {
        var radius = Math.Cbrt(3 * mass / (4 * Math.PI * density));
        return 2 * Math.PI / 3 * Constant * density * density * radius * radius;
    }

    /// <summary>場所による引力の違い（潮汐力）[1/s²]。own の重心から x だけ離れた所の加速度は、重心より T·x だけ大きい。</summary>
    public static Matrix Tide(in Attractor own, in Attractor other)
    {
        var line = other.Center - own.Center;
        var strength = Constant * other.Mass / Math.Pow(line.Length, 3);
        return Matrix.Square(line.Normalized(), 3 * strength) + new Matrix(-strength, -strength, -strength, 0, 0, 0);
    }
}

/// <summary>弾性体が、他の弾性体と剛体から受ける引力。剛体には、逆向きの力積を返す。</summary>
/// <remarks>
/// 力は、続く数ステップの真ん中の時刻の位置で1度だけ求め、その間は変えない。両方に同じ力を同じ時間だけ加えるので、運動量の和は変わらない。
/// 弾性体の中では、重心での加速度に、場所による違い（潮汐力）を1次まで加える。向きを変えるモーメントと、物体を引き伸ばす力はここから生じる。
/// </remarks>
public sealed class MutualPull(IObstacles? obstacles, Vector3D gravity)
{
    private (int Body, Vector3D Force, Vector3D Moment, Vector3D At, Vector3D Velocity)[] solids = [];
    private Attractor[] bodies = [];
    private IReadOnlyList<Attractor> hard = [];
    private Vector3D[] gained = [], moment = [];
    private Matrix[] tide = [];
    private double elapsed;

    /// <summary>自分の引力による中心の圧力 ÷ ヤング率 がこれを超える物体は、変形させる力を数えない。</summary>
    /// <remarks>
    /// 物体は、自分の引力とつり合った形で置かれたとみなし、その引力は計算しない。重くて柔らかい物体では、潮汐力に逆らって形を保つのも自分の引力なので、
    /// 片方だけを数えると、実際には保たれる形が崩れてしまう。重心の動きと回転は変わらない。
    /// </remarks>
    public const double Held = 0.01;

    private bool pulled;

    /// <summary>離れた相手から力を受けるか。</summary>
    public bool Active => pulled || pushing || obstacles?.Reaches == true;

    /// <summary>周りの媒質などが各弾性体の重心に加える、力とモーメント。次に決め直すまで働く。</summary>
    private readonly Dictionary<int, (Vector3D Force, Vector3D Moment)> pushed = [];
    private bool pushing;

    public void Push(int body, Vector3D force, Vector3D moment)
    {
        pushed[body] = (force, moment);
        pushing |= force != Vector3D.Zero || moment != Vector3D.Zero;
    }

    /// <summary>今の状態から、これから period の間の力を求める。</summary>
    public void Update(IReadOnlyList<Attractor> soft, double period)
    {
        hard = obstacles?.Attractors() ?? [];
        pulled = soft.Count + hard.Count > 1;
        (bodies, elapsed) = ([.. soft], 0);
        (gained, moment, tide) = (new Vector3D[bodies.Length], new Vector3D[bodies.Length], new Matrix[bodies.Length]);
        Attractor Later(Attractor a) => a with { Center = a.Center + a.Velocity * (period / 2) };
        Attractor[] all = [.. bodies.Select(Later), .. hard.Select(Later)];
        var (force, turning) = (new Vector3D[all.Length], new Vector3D[all.Length]);
        // 質量が 0 の相手は、今は無い物体。
        for (var a = 0; a < bodies.Length; a++)
        for (var b = a + 1; b < all.Length; b++)
        {
            if (all[a].Mass == 0 || all[b].Mass == 0)
                continue;
            var (push, first, second, _) = Newton.Pull(all[a], all[b]);
            (force[a], force[b]) = (force[a] - push, force[b] + push);
            (turning[a], turning[b]) = (turning[a] + first, turning[b] + second);
            tide[a] += Newton.Tide(all[a], all[b]);
            if (b < bodies.Length)
                tide[b] += Newton.Tide(all[b], all[a]);
        }
        for (var i = 0; i < bodies.Length; i++)
            (gained[i], moment[i]) = (bodies[i].Mass == 0 ? default : force[i] * (1 / bodies[i].Mass), turning[i]);
        solids = [.. hard.Select((h, i) => (h.Body, force[bodies.Length + i], turning[bodies.Length + i], h.Center, h.Velocity))];
    }

    private (Vector3D Force, Vector3D Moment) Remote(int body)
    {
        var (force, turn) = obstacles?.Remote(body) ?? default;
        var (air, spin) = pushed.GetValueOrDefault(body);
        return (force + air, turn + spin);
    }
    private bool Holds(int body, ElasticMaterial material) => Newton.Squeeze(bodies[body].Mass, material.Density) > Held * material.Young;

    /// <summary>弾性体の重心の加速度。一様な重力は含まない。</summary>
    public Vector3D Acceleration(int body) => bodies[body].Mass == 0 ? default : gained[body] + Remote(body).Force * (1 / bodies[body].Mass);
    /// <summary>弾性体の重心のまわりのモーメント。</summary>
    public Vector3D Moment(int body) => moment[body] + Remote(body).Moment;

    /// <summary>格子や粒子で解く弾性体の、各点の加速度。電気と磁気の力は、物体の各部に、合計の力とモーメントが合うように分ける。</summary>
    /// <param name="gravity">一様な重力加速度。</param>
    /// <param name="origin">領域の座標の原点。</param>
    public PullField<T> Field<T, TReal>(int body, ElasticMaterial material, ContinuumUnits units, Vector3D origin, double time) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var held = Holds(body, material);
        var turning = Remote(body).Moment + (held ? moment[body] : Vector3D.Zero);
        return PullField<T>.From<TReal>(units, gravity + Acceleration(body), Center(body, time) - origin, held ? default : tide[body],
            turning == Vector3D.Zero ? turning : bodies[body].Inertia.Inverse() * turning);
    }

    /// <summary>自分の引力を計算していない物体が、ぶつかって平均で 1 割ほど変形したか。その先の形は、自分の引力なしでは決まらない。</summary>
    public bool Crushed(int body, ElasticMaterial material, in ConservedTotals now) =>
        Holds(body, material) && (now.ElasticEnergy > 0.005 * material.Young * now.Mass / material.Density + 1e-3 * now.KineticEnergy || Struck(body, material.LongitudinalSpeed));

    /// <summary>弾性波より速くぶつかったか。押される前に相手がめり込むので、変形の大きさを待たずに調べる。形は、同じ広がりの球とみなす。</summary>
    private bool Struck(int body, double wave)
    {
        var own = bodies[body];
        return bodies.Where((b, i) => i != body && b.Mass != 0).Concat(hard).Any(b =>
            (b.Velocity - own.Velocity).Length > wave && (b.Center - own.Center).Length < Math.Sqrt(b.Spread) + Math.Sqrt(own.Spread));
    }

    /// <summary>潮汐力による変形（ひずみ）の見積もり。</summary>
    public double Strain(int body, ElasticMaterial material)
    {
        if (Holds(body, material))
            return 0;
        var t = tide[body];
        var strongest = Math.Sqrt(t.XX * t.XX + t.YY * t.YY + t.ZZ * t.ZZ + 2 * (t.XY * t.XY + t.YZ * t.YZ + t.ZX * t.ZX));
        return material.Density * strongest * bodies[body].Spread / material.Young;
    }

    /// <summary>これから time だけ進める間の真ん中での、弾性体の重心。</summary>
    public Vector3D Center(int body, double time)
    {
        var t = elapsed + time / 2;
        return bodies[body].Center + bodies[body].Velocity * t + (Acceleration(body) + gravity) * (t * t / 2);
    }

    /// <summary>触れる相手の剛体を、引力を加えながら time だけ進める。</summary>
    public void Advance(double time)
    {
        Push(time / 2);
        if (obstacles?.Reaches == true)
            for (var i = 0; i < bodies.Length; i++)
            {
                var (b, t) = (bodies[i], elapsed + time);
                var turn = b.Angular * t;
                obstacles.Place(i, Center(i, 2 * time), turn.Length < 1e-300 ? b.Turn : (QuaternionD.FromAxisAngle(turn, turn.Length) * b.Turn).Normalized(), b.Velocity + (Acceleration(i) + gravity) * t, b.Angular);
            }
        obstacles?.Advance(time);
        elapsed += time;
        Push(time / 2);
    }

    private void Push(double time)
    {
        if (!pulled)
            return;
        foreach (var (body, force, turn, at, velocity) in solids)
            obstacles!.Push(body, force * time, at + velocity * elapsed, turn * time);
    }

    /// <summary>今の配置での、弾性体が関わる引力の位置エネルギーと、最も深い重力ポテンシャルの大きさ [m²/s²]。</summary>
    public static (double Energy, double Depth) Look(IReadOnlyList<Attractor> soft, IObstacles? obstacles)
    {
        Attractor[] present = [.. soft.Where(a => a.Mass != 0)];
        Attractor[] all = [.. present, .. obstacles?.Attractors() ?? []];
        if (all.Length < 2)
            return default;
        var energy = 0.0;
        for (var a = 0; a < present.Length; a++)
        for (var b = a + 1; b < all.Length; b++)
            energy += Newton.Pull(all[a], all[b]).Energy;
        return (energy, all.Max(a => Newton.Depth(a)));
    }
}

/// <summary>変形せずに飛んでいる弾性体の動き。重心は放物線に、引力による分を FP64 で積み重ねて加える。</summary>
/// <param name="start">時刻0の速度。</param>
public sealed class Coasting(Vector3D start, Vector3D gravity)
{
    private Vector3D gained, drift;

    /// <summary>引力のモーメントで付いた角速度と、それで回った角。</summary>
    public Vector3D Spin { get; private set; }
    public Vector3D Twist { get; private set; }

    /// <summary>時刻0からの移動、速度の変化、時刻 time での速度。</summary>
    public Vector3D Shift(double time) => start * time + gravity * (time * time / 2) + drift;
    public Vector3D Gained(double time) => gravity * time + gained;
    public Vector3D Speed(double time) => start + Gained(time);

    public void Step(Vector3D acceleration, Vector3D turning, double time)
    {
        drift += gained * time + acceleration * (time * time / 2);
        gained += acceleration * time;
        Twist += Spin * time + turning * (time * time / 2);
        Spin += turning * time;
    }
}

/// <summary>カーネルに渡す、物体の各点の加速度。長さは格子の幅、速さは ContinuumUnits を1とする。</summary>
/// <param name="Uniform">Center での加速度。</param>
/// <param name="Tide">Center から離れた分だけ変わる加速度。</param>
public readonly record struct PullField<T>(Vec3<T> Uniform, Vec3<T> Center, Mat3<T> Tide) where T : unmanaged, INumber<T>
{
    public Vec3<T> At(Vec3<T> p) => Uniform + Tide * (p - Center);

    /// <param name="center">領域の座標での重心 [m]。</param>
    /// <param name="turning">重心のまわりに、形を変えずに回す角加速度 [rad/s²]。</param>
    public static PullField<T> From<TReal>(ContinuumUnits units, Vector3D acceleration, Vector3D center = default, Matrix tide = default, Vector3D turning = default) where TReal : struct, IReal<T>
    {
        Vec3<T> To(Vector3D v) => new(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z));
        var t = tide * (units.Time * units.Time);
        var a = turning * (units.Time * units.Time);
        return new(To(acceleration * (units.Time / units.Speed)), To(center * (1 / units.Length)), new()
        {
            M00 = TReal.From(t.XX), M11 = TReal.From(t.YY), M22 = TReal.From(t.ZZ), 
            M01 = TReal.From(t.XY - a.Z), M10 = TReal.From(t.XY + a.Z), M12 = TReal.From(t.YZ - a.X), M21 = TReal.From(t.YZ + a.X), M02 = TReal.From(t.ZX + a.Y), M20 = TReal.From(t.ZX - a.Y),
        });
    }
}
