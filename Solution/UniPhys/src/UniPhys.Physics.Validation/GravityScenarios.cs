using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>弱い重力の検証に使う場面。天体の値は IAU と JPL の公表値。</summary>
public static class GravityScenarios
{
    private const double c = Electromagnetism.LightSpeed;
    private const double sun = 1.32712440018e20 / PostNewtonianSolver.Gravity, earth = 3.986004418e14 / PostNewtonianSolver.Gravity;
    private const double sunRadius = 6.957e8, earthRadius = 6.378137e6;
    private const double arcsecond = Math.PI / 180 / 3600, year = 365.25 * 86400;

    /// <summary>近点から出発して、a と離心率 e の楕円を回る2つの物体。重心は動かない。</summary>
    private static GravityBody[] Pair(double first, double second, double a, double e)
    {
        var mass = first + second;
        var (r, v) = (a * (1 - e), Math.Sqrt(PostNewtonianSolver.Gravity * mass / a * (1 + e) / (1 - e)));
        return [new(first, new(r * second / mass, 0, 0), new(0, v * second / mass, 0)), new(second, new(-r * first / mass, 0, 0), new(0, -v * first / mass, 0))];
    }

    /// <summary>軌道が1周する間に、近点の向きが回る角 [rad]。離心率ベクトルの、近点を通った時どうしの向きの差から求める。</summary>
    private static double Precession(PostNewtonianSolver solver, double period, int turns, int steps)
    {
        // 近点の向きは1周の中でも揺れるので、動径の速さが負から正に変わる時刻に、相手の向きを測る。
        double Radial() => Vector3D.Dot(solver.Bodies[0].Position - solver.Bodies[1].Position, solver.Bodies[0].Velocity - solver.Bodies[1].Velocity);
        var dt = period / steps;
        for (var i = 0; i < turns * steps - steps / 4; i++)
            solver.Step(dt);
        while (Radial() < 0)
            solver.Step(dt / 16);
        // 近点の時刻を、ニュートン法で合わせる。
        for (var i = 0; i < 8; i++)
        {
            var (r, v) = (solver.Bodies[0].Position - solver.Bodies[1].Position, solver.Bodies[0].Velocity - solver.Bodies[1].Velocity);
            var mass = PostNewtonianSolver.Gravity * (solver.Bodies[0].Mass + solver.Bodies[1].Mass);
            solver.Step(-Radial() / (Vector3D.Dot(v, v) - mass / r.Length));
        }
        var at = solver.Bodies[0].Position - solver.Bodies[1].Position;
        return Math.Atan2(at.Y, at.X) / turns;
    }

    /// <summary>水星の近日点が、太陽の重力だけで100年に回る角 [秒角]。厳密な値は 42.98。</summary>
    public static double Mercury(int turns = 10)
    {
        const double a = 5.7909050e10, e = 0.205630;
        var solver = new PostNewtonianSolver(Pair(3.3011e23, sun, a, e));
        var period = 2 * Math.PI * Math.Sqrt(a * a * a / (PostNewtonianSolver.Gravity * (sun + 3.3011e23)));
        return Precession(solver, period, turns, 400) / arcsecond * 100 * year / period;
    }

    /// <summary>質量の近い連星の、1周あたりの近点の移動 ÷ 理論値 6πGM/(a(1−e²)c²)。</summary>
    public static double BinaryPrecession()
    {
        const double a = 1.95e9, e = 0.617, mass = 1.989e30;
        var solver = new PostNewtonianSolver(Pair(1.441 * mass, 1.387 * mass, a, e));
        var all = PostNewtonianSolver.Gravity * 2.828 * mass;
        return Precession(solver, 2 * Math.PI * Math.Sqrt(a * a * a / all), 4, 600) / (6 * Math.PI * all / (a * (1 - e * e) * c * c));
    }

    /// <summary>太陽の縁をかすめる星の光が曲がる角 [秒角]。厳密な値は 1.7512。</summary>
    public static double SunDeflection()
    {
        var far = 1000 * sunRadius;
        var solver = new PostNewtonianSolver([new(sun, Vector3D.Zero, Vector3D.Zero)]);
        var direction = solver.Light(new(-far, sunRadius, 0), Vector3D.UnitX, 2 * far).Direction;
        return -Math.Atan2(direction.Y, direction.X) / arcsecond;
    }

    /// <summary>太陽の近くを通る電波の、往復の遅れ ÷ 理論値（Shapiro 遅延）。地球と、太陽の向こう側の火星の間。</summary>
    public static double Shapiro()
    {
        const double near = 1.496e11, beyond = 2.279e11, b = 5 * sunRadius;
        var solver = new PostNewtonianSolver([new(sun, Vector3D.Zero, Vector3D.Zero)]);
        var delay = 2 * solver.Light(new(-near, b, 0), Vector3D.UnitX, near + beyond).Delay;
        var gm = PostNewtonianSolver.Gravity * sun;
        return delay / (4 * gm / (c * c * c) * (Math.Asinh(near / b) + Math.Asinh(beyond / b)));
    }

    /// <summary>GPS 衛星の時計が、赤道の地面の時計より1日に進む時間 [μs]。</summary>
    public static double Navigation()
    {
        const double a = 2.65618e7;
        var solver = new PostNewtonianSolver(Pair(1000, earth, a, 0));
        var period = 2 * Math.PI * Math.Sqrt(a * a * a / (PostNewtonianSolver.Gravity * earth));
        for (var i = 0; i < 100; i++)
            solver.Step(period / 100);
        // 地面の時計は、地球の自転とともに動く。
        var ground = solver.ClockDelay(solver.Bodies[1].Position + new Vector3D(earthRadius, 0, 0), solver.Bodies[1].Velocity + new Vector3D(0, 7.2921159e-5 * earthRadius, 0));
        return (ground - solver.ClockDelays[0] / solver.Time) * 86400 * 1e6;
    }

    /// <summary>極を通る軌道（高さ 649 km）を回るジャイロの軸が、1年に傾く角 [ミリ秒角]。軌道の面の中（測地歳差）と、地球の自転の向き（慣性系の引きずり）。理論値は、地球を球とみなした時の (3/2)(GM)^{3/2}/(c²r^{5/2}) = 6604 と GJ/(2c²r³) = 40.8。</summary>
    public static (double Geodetic, double Dragging) GravityProbe()
    {
        const double r = 7.0274e6;
        var v = Math.Sqrt(PostNewtonianSolver.Gravity * earth / r);
        // ジャイロは、遠くの星の向き（赤道の上）を指して回り始める。
        var solver = new PostNewtonianSolver([new(1, new(r, 0, 0), new(0, 0, v), new(1e-3, 0, 0)), new(earth, Vector3D.Zero, Vector3D.Zero, new(0, 0, 5.86e33))]);
        var period = 2 * Math.PI * r / v;
        const int turns = 20, steps = 100;
        for (var i = 0; i < turns * steps; i++)
            solver.Step(period / steps);
        var spin = solver.Bodies[0].Spin * 1e3;
        var scale = year / solver.Time / arcsecond * 1000;
        return (spin.Z * scale, spin.Y * scale);
    }

    /// <summary>自転する天体のまわりを極を通って回る軌道の面が、1周に回る角 ÷ 理論値（Lense–Thirring 効果）。</summary>
    public static double PlaneDragging()
    {
        const double r = 1.2e7, spin = 5.86e33;
        var v = Math.Sqrt(PostNewtonianSolver.Gravity * earth / r);
        var solver = new PostNewtonianSolver([new(1, new(r, 0, 0), new(0, 0, v)), new(earth, Vector3D.Zero, Vector3D.Zero, new(0, 0, spin))]);
        var period = 2 * Math.PI * r / v;
        for (var i = 0; i < 2000; i++)
            solver.Step(period / 200);
        var normal = Vector3D.Cross(solver.Bodies[0].Position - solver.Bodies[1].Position, solver.Bodies[0].Velocity - solver.Bodies[1].Velocity).Normalized();
        // 軌道の面の法線は、初め −Y を向く。
        return Math.Atan2(normal.X, -normal.Y) / solver.Time / (2 * PostNewtonianSolver.Gravity * spin / (c * c * r * r * r));
    }

    /// <summary>離心率 0.6 の連星が1周の間に出す重力波のエネルギー ÷ 理論値（Peters–Mathews）と、同じ間に軌道が失うエネルギー ÷ 重力波のエネルギー。</summary>
    public static (double Power, double Loss) Waves(double e = 0.6, double a = 1e9)
    {
        const double m = 1.989e30;
        const int steps = 2000;
        var solver = new PostNewtonianSolver(Pair(1.4 * m, 1.2 * m, a, e), radiation: true);
        var still = new PostNewtonianSolver(Pair(1.4 * m, 1.2 * m, a, e));
        var g = PostNewtonianSolver.Gravity;
        var period = 2 * Math.PI * Math.Sqrt(a * a * a / (g * 2.6 * m));
        var sent = 0.0;
        for (var i = 0; i < steps; i++)
        {
            sent += solver.WavePower() * period / steps;
            solver.Step(period / steps);
            still.Step(period / steps);
        }
        var shape = (1 + 73.0 / 24 * e * e + 37.0 / 96 * e * e * e * e) / Math.Pow(1 - e * e, 3.5);
        var exact = 32.0 / 5 * Math.Pow(g, 4) * Math.Pow(1.4 * 1.2 * m * m, 2) * 2.6 * m / (Math.Pow(c, 5) * Math.Pow(a, 5)) * shape * period;
        return (sent / exact, (still.Totals().Energy - solver.Totals().Energy) / sent);
    }

    /// <summary>円を描いて回る連星の間隔が、重力波を出して縮む速さ ÷ 理論値（Peters）。</summary>
    public static double Inspiral()
    {
        const double a = 1e6, mass = 0.03 * 1.989e30;
        var g = PostNewtonianSolver.Gravity;
        var solver = new PostNewtonianSolver(Pair(mass, mass, a, 0), radiation: true);
        // 間隔が 0 になるまでの時間。間隔の4乗は、時間に比例して減る。
        var whole = 5.0 / 256 * Math.Pow(c, 5) * Math.Pow(a, 4) / (Math.Pow(g, 3) * 2 * mass * mass * mass);
        var before = solver.Totals().Energy;
        for (var i = 0; i < 20000; i++)
            solver.Step(solver.ShortestTime / 10);
        return (1 - Math.Pow(before / solver.Totals().Energy, 4)) / (solver.Time / whole);
    }
}
