using UniPhys.Core;
using UniPhys.Physics.Continuum;
using Xunit.Abstractions;

namespace UniPhys.Physics.Tests;

/// <summary>答えのわかる量の確かめ（見本のシーン ck-*）。</summary>
public sealed class CheckTests(ITestOutputHelper output) : IDisposable
{
    private readonly UniPhys.Compute.ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private static Scene Sample(string name)
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!Directory.Exists(Path.Combine(folder.FullName, "scenes")))
            folder = folder.Parent!;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", name + ".uniphys.json"), out _);
    }

    private IReadOnlyList<CheckPoint> Run(Scene scene, double time, double drive = 0)
    {
        var cpu = devices.AcceleratorFor(UniPhys.Compute.DeviceRole.Physics);
        SceneWorld? world = null;
        var session = new SimulationSession(scene, s => world = new SceneWorld(s, cpu, _ => null, new WorldDetail(5, 60_000)));
        Assert.Null(session.Play());
        session.Operate(new(drive, 0, 0));
        while (session.Time < time)
            session.Tick();
        var points = session.CheckPoints.ToList();
        var first = new SceneWorld(scene, cpu, _ => null, new WorldDetail(5, 60_000));
        output.WriteLine($"energy start {first.Look().Total}");
        output.WriteLine($"energy end {world!.Look().Total}");
        foreach (var (check, p) in scene.Checks.Zip(points))
            output.WriteLine($"{check.Name}: {p.Computed:G6} / {p.Expected:G6}");
        session.Reset();
        return points;
    }

    /// <summary>水の底に沈んだ球を底が支える力は、重さから水の浮力を引いた値。格子の切り方で 2.5% までずれる。</summary>
    [Fact]
    public void A_sunk_ball_is_supported_by_its_weight_less_buoyancy() => Assert.InRange(Run(Sample("ck-sunk"), 1.6)[0].Error!.Value, -0.03, 0.03);

    /// <summary>卓球の球の落ちる速さは、抗力と重さのつり合いの速さになる。</summary>
    [Fact]
    public void A_falling_ball_meets_the_terminal_speed_line() => Assert.InRange(Run(Sample("ck-fall-air"), 3.5)[0].Error!.Value, -0.02, 0.02);

    /// <summary>立っている体を地面が支える力は、重さから浮力を引いた値。摩擦は上限の中。</summary>
    [Fact]
    public void The_ground_carries_the_weight_of_a_standing_robot()
    {
        var points = Run(Sample("m2-quadruped"), 6);
        Assert.InRange(points[0].Error!.Value, -0.001, 0.001);
        Assert.InRange(points[1].Computed!.Value, 0, 0.9);
    }

    /// <summary>歩いている間の支える力の平均も重さに近く、摩擦の力はクーロンの上限を超えない。</summary>
    [Fact]
    public void A_walking_robot_keeps_the_weight_and_friction_laws()
    {
        var points = Run(Sample("m2-quadruped"), 6, drive: 1);
        Assert.InRange(points[0].Error!.Value, -0.05, 0.05);
        Assert.InRange(points[1].Computed!.Value, 0.05, 0.9);
        Assert.InRange(points[2].Computed!.Value, 0.001, 0.2);
    }

    /// <summary>車の加速と制動、斜面、振り子、衝突、ゴム球の見本は、理論の線に合う。</summary>
    [Theory]
    [InlineData("ck-drive", 2.0, 0.005)]
    [InlineData("ck-brake", 0.75, 0.005)]
    [InlineData("ck-slope", 2.0, 0.001)]
    [InlineData("ck-pendulum", 4.0, 0.001)]
    [InlineData("ck-collide", 1.5, 0.001)]
    [InlineData("ck-rocking", 3.0, 0.02)]
    [InlineData("ck-elastic", 0.6, 0.01)]
    public void Experiment_samples_follow_the_theory(string name, double time, double tolerance)
    {
        var scene = Sample(name);
        var points = Run(scene, time);
        // 輪（トーラス）は、転がりながら次の点が床に着くので、理論より最大 0.2% 遅い。
        Assert.All(scene.Checks.Zip(points), c => Assert.InRange(c.Second.Error!.Value, -Limit(c.First), Limit(c.First)));
        double Limit(Check c) => c.Name.StartsWith("輪", StringComparison.Ordinal) ? 0.002 : tolerance;
    }

    /// <summary>平均する時間のある高さの確かめは、揺れ続ける物のつり合いの高さを示す。</summary>
    [Fact]
    public void A_height_check_with_a_window_averages_out_bobbing()
    {
        var scene = Sample("ck-float");
        var averaged = scene.Checks[2];
        var runner = new CheckRunner(scene);
        for (var step = 0; step <= 300; step++)
        {
            var time = step * 0.01;
            var pose = new Pose(new(0, 0, 0.2 + 0.01 * Math.Sin(2 * Math.PI * time / 0.5)), QuaternionD.Identity);
            runner.Add(time, new WorldView(System.Collections.Immutable.ImmutableDictionary<Guid, Pose>.Empty.Add(averaged.Target, pose),
                System.Collections.Immutable.ImmutableDictionary<Guid, BodyReport>.Empty, new WorldReport(0, 0, 0, 0, 0, 0, 0)));
        }
        Assert.Equal(2, averaged.Window);
        Assert.Equal(0.2, runner.Points[2].Computed!.Value, 1e-4);
    }

    /// <summary>確かめは保存して読み直せる。浮く高さの基準は、アルキメデスの原理の値。</summary>
    [Fact]
    public void Checks_round_trip_and_the_floating_height_follows_Archimedes()
    {
        var scene = Sample("ck-float");
        var back = SceneSerializer.Deserialize(SceneSerializer.Serialize(scene));
        Assert.Equal(scene.Checks.ToArray(), back.Checks.ToArray());
        var runner = new CheckRunner(back);
        runner.Add(0, new WorldView(System.Collections.Immutable.ImmutableDictionary<Guid, Pose>.Empty, System.Collections.Immutable.ImmutableDictionary<Guid, BodyReport>.Empty, new WorldReport(0, 0, 0, 0, 0, 0, 0)));
        // 密度が水の約半分の球は、中心がほぼ水面に来る。水面は、押しのけた水の分だけ上がる。
        var (radius, area) = (0.06, 0.6 * 0.36);
        var pushed = (500 * 4.0 / 3 * Math.PI * radius * radius * radius + 200 * 0.16 * 0.16 * 0.09) / 998.2;
        Assert.InRange(runner.Points[0].Expected!.Value, 0.22 + pushed / area - 0.001, 0.22 + pushed / area + 0.001);
        Assert.Equal(0.22 + pushed / area - 0.09 * 200 / 998.2 + 0.045, runner.Points[1].Expected!.Value, 1e-9);
    }
}
