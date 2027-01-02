using System.Diagnostics;
using System.Globalization;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Bench;

/// <summary>
/// 圧力の波を分けて解く網目（<see cref="FemSolver{T, TReal}"/>）と、分けない格子（GPR）を、同じ題材で比べる。
/// 題材: せん断の波（立方体の体積を変えない固有振動）、圧力の波（球の膨らみ縮み）、梁、柱、球どうしの衝突。
/// </summary>
internal static class SplitStudy
{
    private sealed record Result(double Error, double Damping, double Step, long Steps, double Simulated, double Seconds, string Note = "");

    private readonly record struct Point(Vector3D Position, Vector3D Velocity, double Mass);

    /// <summary>1つの物体の解き手。</summary>
    private sealed record Body(Action Step, Func<double> Time, Func<double> TimeStep, Func<IEnumerable<Point>> Points, Func<long> Steps, IDisposable Owner);

    private static Accelerator accelerator = null!;

    public static void Run(int levels, string only)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        (string Name, int Coarsest, Func<bool, ElasticMaterial, int, Result> Test)[] cases =
        [
            ("せん断の波（立方体の固有振動）", 8, Shear),
            ("圧力の波（球の膨らみ縮み）", 8, Breathing),
            ("梁の固有振動数", 4, Beam),
            ("柱の自重の縮み", 4, Column),
            ("球どうしの衝突の接触時間", 8, Collision),
        ];
        Console.WriteLine("| 比べるもの | ν | 解き方 | 格子 | 理論との差 | 振幅の変化 | 刻み s | 刻みの回数 | 計算した時間 s | CPU 秒 | 1秒ぶんの CPU 秒 | 備考 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |");
        foreach (var c in cases.Where(c => c.Name.Contains(only, StringComparison.Ordinal)))
            foreach (var poisson in new[] { 0.3, 0.4999 })
                for (var level = 0; level < levels; level++)
                    foreach (var mesh in Environment.GetEnvironmentVariable("MESH") == "1" ? [true] : new[] { true, false })
                    {
                        var cells = c.Coarsest << level;
                        var material = Scenarios.Rubber with { Poisson = poisson };
                        string line;
                        try
                        {
                            var r = c.Test(mesh, material, cells);
                            line = string.Create(CultureInfo.InvariantCulture,
                                $"{r.Error:P2} | {(double.IsNaN(r.Damping) ? "—" : r.Damping.ToString("P1", CultureInfo.InvariantCulture))} | {r.Step:G3} | {r.Steps} | {r.Simulated:G3} | {r.Seconds:F1} | {r.Seconds / r.Simulated:G3} | {r.Note}");
                        }
                        catch (Exception e)
                        {
                            Console.Error.WriteLine(e);
                            line = $"解けない | | | | | | | {e.GetType().Name}: {e.Message.Split('\n')[0]}";
                        }
                        Console.WriteLine($"| {c.Name} | {poisson.ToString(CultureInfo.InvariantCulture)} | {(mesh ? "網目（分ける）" : "格子（分けない）")} | {cells} | {line} |");
                    }
    }

    private static Body Mesh(ElasticMaterial material, Func<Vector3D, (double, Vector3D)> shape, Vector3D low, Vector3D high, double h, Func<Vector3D, Vector3D> initial)
    {
        var mesh = FemMesh.From(shape, low, high, h);
        var solver = new FemSolver<float, Fp32>(accelerator, mesh.Points, mesh.Cells, material, initial);
        var masses = solver.Masses();
        return new(() => solver.Step(solver.TimeStep), () => solver.Time, () => solver.TimeStep,
            () => solver.Displacements().Select((d, i) => (d, i)).Zip(solver.Velocities(), (a, v) => new Point(mesh.Points[a.i] + a.d, v, masses[a.i])).ToArray(), () => solver.Steps, solver);
    }

    private static Body Grid(ElasticMaterial material, Func<Vector3D, bool> inside, Vector3D low, Vector3D high, double h, Func<Vector3D, Vector3D> initial)
    {
        const int margin = 5;
        var shift = Vector3D.One * (margin * h) - low;
        var size = high - low;
        int N(double d) => (int)Math.Ceiling(d / h - 1e-9) + 2 * margin;
        var body = new ContinuumBody(material, p => inside(p - shift), low + shift, high + shift, p => initial(p - shift));
        var solver = new GprSolver<float, Fp32>(accelerator, new ContinuumGrid(N(size.X), N(size.Y), N(size.Z), h), [body]);
        return new(() => solver.Step(), () => solver.Time, () => solver.TimeStep,
            () => solver.Samples().Select(s => new Point(s.Position - shift, s.Velocity, s.Mass)).ToArray(), () => solver.Steps, solver);
    }

    private static (Func<Vector3D, (double, Vector3D)> Look, Func<Vector3D, bool> Inside) Box(Vector3D half) =>
        (SolidShape.Box(half).Look, p => Math.Abs(p.X) < half.X && Math.Abs(p.Y) < half.Y && Math.Abs(p.Z) < half.Z);

    /// <summary>
    /// 固有の形 mode を初速にして振動させ、速度をその形に射影した値の周期と、振幅の変化を測る。
    /// theory は角振動数 [rad/s]。
    /// </summary>
    private static Result Vibrate(Body body, Func<Vector3D, Vector3D> mode, double theory, int periods)
    {
        using var owner = body.Owner;
        var period = 2 * Math.PI / theory;
        // 揺れは格子よりずっと小さいので、射影の重みは今の位置の形でよい。格子の解き方は、点の数が変わる。
        double Project() => body.Points().Sum(p => p.Mass * Vector3D.Dot(p.Velocity, mode(p.Position)));
        var history = new List<(double T, double Q)> { (0, Project()) };
        var clock = Stopwatch.StartNew();
        var measuring = 0.0;
        var every = Math.Max(1, (int)(period / 60 / body.TimeStep()));
        while (body.Time() < (periods + 0.3) * period)
        {
            for (var k = 0; k < every; k++)
                body.Step();
            var at = clock.Elapsed.TotalSeconds;
            history.Add((body.Time(), Project()));
            measuring += clock.Elapsed.TotalSeconds - at;
        }
        var seconds = clock.Elapsed.TotalSeconds - measuring;
        var crossings = new List<double>();
        for (var i = 1; i < history.Count; i++)
            if (history[i - 1].Q * history[i].Q < 0)
                crossings.Add(history[i - 1].T + (history[i].T - history[i - 1].T) * history[i - 1].Q / (history[i - 1].Q - history[i].Q));
        if (crossings.Count < 2)
            throw new InvalidOperationException("振動が見えない");
        var measured = Math.PI * (crossings.Count - 1) / (crossings[^1] - crossings[0]);
        var first = history.Where(s => s.T < period).Max(s => Math.Abs(s.Q));
        var last = history.Where(s => s.T > (periods - 1) * period && s.T <= periods * period).Max(s => Math.Abs(s.Q));
        return new(measured / theory - 1, last / first - 1, body.TimeStep(), body.Steps(), body.Time(), seconds, $"周期あたり {period / body.TimeStep():F1} 刻み");
    }

    /// <summary>自由な立方体の固有振動（Lamé の形）。体積を変えず、角振動数は √2 π c_s / L。</summary>
    private static Result Shear(bool mesh, ElasticMaterial material, int cells)
    {
        const double side = 0.2;
        var h = side / cells;
        var speed = 1e-3 * material.ShearSpeed;
        Vector3D Mode(Vector3D p) => new Vector3D(Math.Sin(Math.PI * p.X / side) * Math.Cos(Math.PI * p.Y / side), -Math.Cos(Math.PI * p.X / side) * Math.Sin(Math.PI * p.Y / side), 0);
        var (look, inside) = Box(Vector3D.One * (side / 2));
        var (low, high) = (Vector3D.One * (-side / 2), Vector3D.One * (side / 2));
        var body = mesh ? Mesh(material, look, low, high, h, p => Mode(p) * speed) : Grid(material, inside, low, high, h, p => Mode(p) * speed);
        return Vibrate(body, Mode, Math.Sqrt(2) * Math.PI * material.ShearSpeed / side, 3);
    }

    /// <summary>自由な球の、半径の向きだけの固有振動。ξ cot ξ = 1 − ξ² c_p² / (4 c_s²)、角振動数 ξ c_p / R。</summary>
    private static Result Breathing(bool mesh, ElasticMaterial material, int cells)
    {
        const double radius = 0.1;
        var h = radius / cells;
        var ratio = material.LongitudinalSpeed * material.LongitudinalSpeed / (4 * material.ShearSpeed * material.ShearSpeed);
        double F(double x) => x * Math.Cos(x) - (1 - ratio * x * x) * Math.Sin(x);
        // 最も低い根。
        double low0 = 0.5;
        while (F(low0) * F(low0 + 0.01) > 0)
            low0 += 0.01;
        double a = low0, b = low0 + 0.01;
        for (var i = 0; i < 60; i++)
        {
            var m = (a + b) / 2;
            if (F(a) * F(m) <= 0) b = m; else a = m;
        }
        var k = a / radius;
        Vector3D Mode(Vector3D p)
        {
            var r = p.Length;
            if (r < 1e-9)
                return Vector3D.Zero;
            var x = k * r;
            return p * ((Math.Sin(x) / (x * x) - Math.Cos(x) / x) / r);
        }
        var speed = 1e-4 * material.ShearSpeed;
        var shape = SolidShape.Sphere(radius);
        var (low, high) = (Vector3D.One * -radius, Vector3D.One * radius);
        var body = mesh ? Mesh(material, shape.Look, low, high, h, p => Mode(p) * speed) : Grid(material, p => p.Length < radius, low, high, h, p => Mode(p) * speed);
        return Vibrate(body, Mode, a * material.LongitudinalSpeed / radius, 3);
    }

    /// <summary>両端が自由な、断面が正方形の梁（長さは厚さの10倍）の曲げの最も低い固有振動。ティモシェンコの理論。</summary>
    private static Result Beam(bool mesh, ElasticMaterial material, int cells)
    {
        const double thickness = 0.05, length = 10 * thickness, k = Theory.FreeBeamWaveNumber / length;
        var h = thickness / cells;
        // 幅の向きも自由なので、曲げの弾性率は E。
        var nu = material.Poisson;
        var theory = Timoshenko(material.Density, material.Young, material.Shear, 10 * (1 + nu) / (12 + 11 * nu), length, thickness);
        double Shape(double x) => Math.Cos(k * x) / Math.Cos(k * length / 2) + Math.Cosh(k * x) / Math.Cosh(k * length / 2);
        Vector3D Mode(Vector3D p) => new(0, 0, Shape(p.X));
        var speed = 1e-4 * material.ShearSpeed;
        var half = new Vector3D(length / 2, thickness / 2, thickness / 2);
        var (look, inside) = Box(half);
        var (low, high) = (half * -1, half);
        var body = mesh ? Mesh(material, look, low, high, h, p => Mode(p) * speed) : Grid(material, inside, low, high, h, p => Mode(p) * speed);
        return Vibrate(body, Mode, theory, 2);
    }

    private static double Timoshenko(double density, double young, double shear, double factor, double length, double thickness)
    {
        var radius2 = thickness * thickness / 12;
        double Condition(double w)
        {
            var (a, b) = (w * w * density / young, w * w * density / (factor * shear));
            var sum = a + b;
            var product = a * (b - 1 / radius2);
            var root = Math.Sqrt(sum * sum - 4 * product);
            var (alpha, beta) = (Math.Sqrt((root - sum) / 2), Math.Sqrt((root + sum) / 2));
            var (gammaA, gammaB) = ((alpha * alpha + b) / alpha, (beta * beta - b) / beta);
            var half = length / 2;
            var (m11, m12) = (gammaA * alpha * Math.Cosh(alpha * half), -gammaB * beta * Math.Cos(beta * half));
            var (m21, m22) = ((alpha - gammaA) * Math.Sinh(alpha * half), (-beta + gammaB) * Math.Sin(beta * half));
            return m11 * m22 - m12 * m21;
        }
        var slender = Theory.FreeBeamWaveNumber * Theory.FreeBeamWaveNumber / (length * length) * Math.Sqrt(young * radius2 / density);
        var (low, high) = (slender * 0.7, slender * 1.02);
        for (var i = 0; i < 60; i++)
        {
            var middle = (low + high) / 2;
            if (Condition(low) * Condition(middle) <= 0) high = middle; else low = middle;
        }
        return low;
    }

    private sealed class Floor : IObstacles
    {
        public IReadOnlyList<ObstacleForm> Forms { get; } = [new(SolidKind.Box, new(5, 5, 0.5), 8, new(0))];
        public ObstacleState State(int index) => new(new(new(0, 0, -0.5), QuaternionD.Identity), Vector3D.Zero, Vector3D.Zero);
        public void Push(int index, Vector3D impulse, Vector3D at, Vector3D turn) { }
        public void Advance(double time) { }
    }

    /// <summary>床に立つ柱の、自重の縮み（棒の理論 ρgL²/(3E) は重心の下がり）。</summary>
    private static Result Column(bool mesh, ElasticMaterial material, int cells)
    {
        const double half = 0.025, length = 8 * half, pull = 20;
        var h = half / cells;
        var theory = material.Density * pull * length * length / (3 * material.Young);
        var clock = Stopwatch.StartNew();
        if (!mesh)
        {
            GprSolver<float, Fp32> used = null!;
            var (shrink, _) = Scenarios.StandingColumn((d, b, g, o) => used = new(accelerator, d, b, 0.25, g, o), cells, material);
            using (used)
                return new(shrink - 1, double.NaN, used.TimeStep, used.Steps, used.Time, clock.Elapsed.TotalSeconds);
        }
        var shape = FemMesh.From(Box(new(half, half, length / 2)).Look, new(-half, -half, -length / 2), new(half, half, length / 2), h);
        Vector3D[] points = [.. shape.Points.Select(p => p + new Vector3D(0, 0, length / 2))];
        using var solver = new FemSolver<float, Fp32>(accelerator, points, shape.Cells, material, _ => Vector3D.Zero, new(0, 0, -pull), new Floor(), new ContactRule(0),
            (new(-0.5, -0.5, -0.5), new(0.5, 0.5, 0.5)));
        var masses = solver.Masses();
        var mass = masses.Sum();
        double Moved() => solver.Displacements().Zip(masses, (d, m) => d.Z * m).Sum() / mass;
        double Momentum() => solver.Velocities().Zip(masses, (v, m) => v.Z * m).Sum();
        var period = 4 * length / Math.Sqrt(material.Young / material.Density);
        var (sum, last, lastSpeed) = (0.0, 0.0, 0.0);
        while (true)
        {
            var before = solver.Time;
            for (var i = 0; i < 10; i++)
                solver.Step(solver.TimeStep);
            var now = Moved();
            sum += (last + now) / 2 * (solver.Time - before);
            last = now;
            var speed = Momentum();
            if (solver.Time > period / 2 && lastSpeed > 0 && speed <= 0 || solver.Time > 2 * period)
                break;
            lastSpeed = speed;
        }
        return new(-sum / solver.Time / theory - 1, double.NaN, solver.TimeStep, solver.Steps, solver.Time, clock.Elapsed.TotalSeconds);
    }

    /// <summary>ゴム球の正面衝突。接触時間は運動量の受け渡しの 10〜90% からヘルツの理論の割合で換算する。</summary>
    private static Result Collision(bool mesh, ElasticMaterial material, int cells)
    {
        const double radius = 0.05, approach = 0.3;
        var theory = Theory.HertzContactTime(material, radius, approach);
        var h = radius / cells;
        var clock = Stopwatch.StartNew();
        if (!mesh)
        {
            GprSolver<float, Fp32> used = null!;
            var r = Scenarios.Collision((d, b) => used = new(accelerator, d, b), cells, material);
            using (used)
                return new(r.ContactTime / theory - 1, double.NaN, used.TimeStep, used.Steps, used.Time, clock.Elapsed.TotalSeconds, $"反発係数 {r.Restitution:F3}");
        }
        var second = 2 * radius + h;
        ContinuumBody Ball(double z, double speed) => new(material, p => (p - new Vector3D(0, 0, z)).Length < radius,
            new(-radius, -radius, z - radius), new(radius, radius, z + radius), _ => new(0, 0, speed))
        { Exact = (SolidShape.Sphere(radius), new Pose(new(0, 0, z), QuaternionD.Identity)) };
        using var field = FemField.TryCreate(accelerator, [Ball(0, approach / 2), Ball(second, -approach / 2)], h, null, Vector3D.Zero, null)!;
        var history = new List<(double Time, double Momentum)>();
        var start = field.Look();
        history.Add((0, start[0].Totals.Momentum.Z));
        var end = h / approach + 1.6 * theory;
        double time = 0;
        long steps = 0;
        while (time < end)
        {
            for (var i = 0; i < 2; i++)
            {
                var dt = field.TimeStep;
                field.Step();
                time += dt;
                steps++;
            }
            history.Add((time, field.Look()[0].Totals.Momentum.Z));
        }
        var after = field.Look();
        double When(double share)
        {
            var target = history[0].Momentum + (history[^1].Momentum - history[0].Momentum) * share;
            var i = history.FindIndex(p => p.Momentum <= target);
            var (a, b) = (history[i - 1], history[i]);
            return a.Time + (b.Time - a.Time) * (target - a.Momentum) / (b.Momentum - a.Momentum);
        }
        double Speed(ElasticBodyState[] s) => s[1].Totals.Momentum.Z / s[1].Totals.Mass - s[0].Totals.Momentum.Z / s[0].Totals.Mass;
        return new((When(0.9) - When(0.1)) / Theory.HertzMiddleShare / theory - 1, double.NaN, field.TimeStep, steps, time, clock.Elapsed.TotalSeconds,
            $"反発係数 {-Speed(after) / Speed(start):F3}");
    }
}
