using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>学習設定のばらつき（雑音、遅れ、刻み、欠け、モーターの特性）。</summary>
public sealed class VariationTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private const string code = """
        static void Actions(ActionSpace actions) => actions.Torque("Hinge1", maxTorque: 1);
        static void Observe(Unit unit, ref Observation observation)
        {
            var hinge = unit.Joint("Hinge1");
            observation.Group("angle");
            observation.Add(hinge.Angle);
            observation.Group("rate");
            observation.Add(hinge.Rate);
            observation.AddLastActions(unit);
        }
        static float Reward(Unit unit) => 0;
        """;

    private static LearningSetup Pendulum()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "pendulum.uniphys-learn.json"), out _).Learning!;
    }

    private static Variation Fixed(string quantity, double value, string target = "") => new(quantity, target, Spread.Uniform, value, value);

    /// <summary>決まった行動を続けて、判断ごとの観測（角度、速さ、前の行動）を返す。</summary>
    private float[][] Seen(IReadOnlyList<Variation> variations, int decisions = 12, int worlds = 1, Func<int, float>? action = null, int seed = 1)
    {
        var setup = Pendulum();
        using var world = new UserWorld(Accelerator, setup.Unit, code, setup.Properties with { Units = worlds, TrialTime = 100, Seed = seed }, _ => null, _ => null, worlds, variations: variations);
        using var observed = Accelerator.Allocate1D<float>(worlds * world.Observations);
        using var states = Accelerator.Allocate1D<float>(worlds * world.States);
        using var chosen = Accelerator.Allocate1D<float>(worlds);
        using var rewards = Accelerator.Allocate1D<float>(worlds);
        using var ends = Accelerator.Allocate1D<int>(worlds);
        var all = new List<float[]>();
        for (var i = 0; i < decisions; i++)
        {
            world.Observe(observed.View, states.View);
            // 同じ判断で2回読んでも、同じ値になる。
            var first = observed.GetAsArray1D();
            world.Observe(observed.View, states.View);
            Assert.Equal(first, observed.GetAsArray1D());
            all.Add(first);
            chosen.CopyFromCPU(Enumerable.Repeat(action?.Invoke(i) ?? 0.5f, worlds).ToArray());
            world.Act(chosen.View, rewards.View, ends.View);
            Accelerator.Synchronize();
        }
        return [.. all];
    }

    [Fact]
    public void 値が0のばらつきは_何も変えない()
    {
        var plain = Seen([]);
        var zero = Seen([Fixed("sensorNoise", 0), Fixed("sensorDelay", 0), Fixed("actionDelay", 0), Fixed("actionNoise", 0), Fixed("motorLag", 0), Fixed("motorStrength", 1)]);
        for (var i = 0; i < plain.Length; i++)
            Assert.Equal(plain[i], zero[i]);
    }

    [Fact]
    public void 観測の遅れは_判断の回数の分だけ前の値を見せ_前の行動は遅らせない()
    {
        var plain = Seen([]);
        var step = Pendulum().Properties.Every / 240.0;
        var late = Seen([Fixed("sensorDelay", 2 * step)]);
        for (var i = 0; i < plain.Length; i++)
        {
            Assert.Equal(plain[Math.Max(0, i - 2)][0], late[i][0]);
            Assert.Equal(plain[i][2], late[i][2]);
        }
    }

    [Fact]
    public void 指令の遅れは_物の動きを遅らせる()
    {
        var plain = Seen([]);
        var step = Pendulum().Properties.Every / 240.0;
        var late = Seen([Fixed("actionDelay", 3 * step)]);
        for (var i = 3; i < plain.Length; i++)
            Assert.Equal(plain[i - 3][1], late[i][1], 1e-4f);
        Assert.Equal(0, late[3][1], 1e-5f);
    }

    [Fact]
    public void 応答の遅れと強さは_1次遅れと倍率になる()
    {
        // 短い間は、重力の回す力がほぼ 0（真下）なので、速さはトルクの時間の積分に比例する。
        var plain = Seen([], 3)[2][1];
        var step = Pendulum().Properties.Every / 240.0;
        var strong = Seen([Fixed("motorStrength", 1.5)], 3)[2][1];
        Assert.InRange(strong / plain, 1.48, 1.52);
        var lag = 2 * step;
        var slow = Seen([Fixed("motorLag", lag)], 3)[2][1];
        // 物理のステップごとに、指数関数で追いつく。
        var (y, sum) = (0.0, 0.0);
        for (var i = 0; i < 2 * Pendulum().Properties.Every; i++)
            sum += y += (1 - y) * (1 - Math.Exp(-1 / 240.0 / lag));
        Assert.InRange(slow / plain, sum / (2 * Pendulum().Properties.Every) - 0.02, sum / (2 * Pendulum().Properties.Every) + 0.02);
    }

    [Fact]
    public void 雑音は指定の大きさで_刻みは値を丸め_同じ種からは同じ値が出る()
    {
        var clean = Seen([], 40, 200, _ => 0);
        IReadOnlyList<Variation> noisy = [Fixed("sensorNoise", 0.1, "angle")];
        var seen = Seen(noisy, 40, 200, _ => 0);
        var errors = seen.SelectMany((s, i) => Enumerable.Range(0, 200).Select(w => (double)(s[w * 3] - clean[i][w * 3]))).ToArray();
        Assert.InRange(errors.Average(), -0.005, 0.005);
        Assert.InRange(Math.Sqrt(errors.Average(e => e * e)), 0.095, 0.105);
        // 指定していないまとまりには、雑音が入らない。
        Assert.Equal(clean[5][1], seen[5][1]);
        var again = Seen(noisy, 40, 200, _ => 0);
        Assert.Equal(seen[30], again[30]);
        Assert.NotEqual(seen[30], Seen(noisy, 40, 200, _ => 0, seed: 2)[30]);
        var rounded = Seen([Fixed("sensorStep", 0.25)], 20);
        Assert.All(rounded, s => Assert.Equal(0, Math.IEEERemainder(s[1], 0.25), 1e-6));
    }

    [Fact]
    public void 欠けた指令は_前の指令が続く()
    {
        // 行動を毎回反転させる。すべて欠けなければ速さは行き来し、欠けると前の指令が残る。
        static float Flip(int i) => i % 2 == 0 ? 0.5f : -0.5f;
        var plain = Seen([], 40, 1, Flip);
        var lossy = Seen([Fixed("actionLoss", 0.5)], 40, 1, Flip);
        Assert.Contains(plain.Zip(lossy), p => Math.Abs(p.First[1] - p.Second[1]) > 0.05f);
    }

    [Fact]
    public void ばらつきは学習設定と学習結果に保存して読み戻せる()
    {
        var setup = Pendulum() with { Variations = [new("sensorNoise", "angle", Spread.Normal, 0.02, 0.01), new("motorStrength", "", Spread.LogUniform, 0.5, 2)] };
        var loaded = SceneSerializer.Deserialize(SceneSerializer.Serialize(setup.Unit with { Learning = setup })).Learning!;
        Assert.Equal(setup.Variations.ToArray(), loaded.Variations.ToArray());
        var policy = LearnedPolicy.Parse(new LearnedPolicy(setup, [1], [2]).ToJson());
        Assert.Equal(setup.Variations.ToArray(), policy.Setup.Variations.ToArray());
        Assert.DoesNotContain("variations", SceneSerializer.Serialize(setup.Unit with { Learning = setup with { Variations = [] } }));
    }

    /// <summary>重力の無い振り子を、一定のトルクで回した時の速さ [rad/s]。</summary>
    private float Spin(IReadOnlyList<Variation> variations, float torque, int decisions = 6, double friction = 0, double noLoad = 0)
    {
        var setup = Pendulum();
        var unit = setup.Unit with { Gravity = default };
        var joint = unit.InTreeOrder().OfType<SceneObject>().Single(o => o.Trait(TraitKeys.Joint) is not null);
        foreach (var (property, value) in new[] { ("dryFriction", friction), ("noLoadSpeed", noLoad) })
            unit = SceneEditor.Apply(unit, new SceneEdit.SetProperty(joint.Id, TraitKeys.Joint, property, new PropertyValue.Real(value))).Scene;
        using var world = new UserWorld(Accelerator, unit, code, setup.Properties with { Units = 1, TrialTime = 100 }, _ => null, _ => null, 1, variations: variations);
        using var observed = Accelerator.Allocate1D<float>(world.Observations);
        using var states = Accelerator.Allocate1D<float>(world.States);
        using var chosen = Accelerator.Allocate1D(new[] { torque });
        using var rewards = Accelerator.Allocate1D<float>(1);
        using var ends = Accelerator.Allocate1D<int>(1);
        for (var i = 0; i < decisions; i++)
            world.Act(chosen.View, rewards.View, ends.View);
        world.Observe(observed.View, states.View);
        Accelerator.Synchronize();
        return observed.GetAsArray1D()[1];
    }

    [Fact]
    public void 質量の倍率は_同じトルクの回り方を反比例で変える()
    {
        var plain = Spin([], 0.5f);
        Assert.InRange(Spin([Fixed("bodyMass", 2)], 0.5f) / plain, 0.499, 0.501);
        Assert.Equal(plain, Spin([Fixed("bodyMass", 1)], 0.5f));
    }

    [Fact]
    public void 乾いた摩擦は_その分だけトルクを減らし_足りなければ回らない()
    {
        var plain = Spin([], 0.5f);
        Assert.InRange(Spin([Fixed("jointFriction", 0.2)], 0.5f) / plain, 0.598, 0.602);
        Assert.InRange(Spin([], 0.5f, friction: 0.2) / plain, 0.598, 0.602);
        Assert.Equal(0, Spin([Fixed("jointFriction", 0.6)], 0.5f), 1e-5f);
    }

    [Fact]
    public void 無負荷の速さに向けて_出せるトルクが直線で減る()
    {
        // I dω/dt = τ (1 − ω/ω0) の解は、ω = ω0 (1 − exp(−τ t / (I ω0)))。
        const double noLoad = 2;
        var step = Pendulum().Properties.Every / 240.0;
        var inertia = 1 * 6 * step / Spin([], 1, 6);
        foreach (var limited in new[] { Spin([Fixed("motorSpeed", noLoad)], 1, 48), Spin([], 1, 48, noLoad: noLoad) })
        {
            var expected = noLoad * (1 - Math.Exp(-48 * step / (inertia * noLoad)));
            Assert.InRange(limited, expected * 0.99, expected * 1.01);
        }
    }

    [Fact]
    public void 摩擦の倍率は_滑り出す力と加速を変える()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        var setup = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "push-ball.uniphys-learn.json"), out _).Learning!;
        // 球を、床の上の一辺 0.2 m の箱に替え、摩擦係数を 0.5 にする。
        var unit = setup.Unit;
        var box = unit.InTreeOrder().OfType<SceneObject>().Single(o => o.Code == "Ball");
        void Change(Guid id, string trait, string property, PropertyValue value) => unit = SceneEditor.Apply(unit, new SceneEdit.SetProperty(id, trait, property, value)).Scene;
        foreach (var o in unit.InTreeOrder().OfType<SceneObject>().Where(o => o.Trait(TraitKeys.Dynamics) is not null).ToList())
        {
            Change(o.Id, TraitKeys.Dynamics, "friction", new PropertyValue.Real(0.5));
            Change(o.Id, TraitKeys.Dynamics, "staticFriction", new PropertyValue.Real(0.5));
        }
        Change(box.Id, TraitKeys.Shape, "kind", new PropertyValue.Text("box"));
        Change(box.Id, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.2, 0.2, 0.2)));
        var mass = 0.008 * box.Trait(TraitKeys.Dynamics)!.Real("density");
        var push = 0.3 * mass * 9.80665;
        var source = string.Create(System.Globalization.CultureInfo.InvariantCulture, $$"""
            static void Actions(ActionSpace actions) => actions.Push("Ball", maxForce: {{push}}f, world: true);
            static void Observe(Unit unit, ref Observation observation) => observation.Add(unit.Body("Ball").Velocity.X);
            static float Reward(Unit unit) => 0;
            """);
        float Speed(double grip)
        {
            using var world = new UserWorld(Accelerator, unit, source, setup.Properties with { Units = 1, TrialTime = 100 }, _ => null, _ => null, 1, variations: [Fixed("bodyFriction", grip)]);
            using var observed = Accelerator.Allocate1D<float>(1);
            using var states = Accelerator.Allocate1D<float>(world.States);
            using var chosen = Accelerator.Allocate1D(new[] { 1f });
            using var rewards = Accelerator.Allocate1D<float>(1);
            using var ends = Accelerator.Allocate1D<int>(1);
            for (var i = 0; i < 24; i++)
                world.Act(chosen.View, rewards.View, ends.View);
            world.Observe(observed.View, states.View);
            Accelerator.Synchronize();
            return observed.GetAsArray1D()[0];
        }
        var time = 24 * setup.Properties.Every / 240.0;
        // 押す力は 0.3 mg。摩擦係数 0.5 では動かず、0.2 倍（0.1）では (0.3 − 0.1) g で加速する。
        Assert.InRange(Speed(1), -0.01, 0.01);
        var expected = 0.2 * 9.80665 * time;
        Assert.InRange(Speed(0.2), expected * 0.97, expected * 1.03);
    }

    [Theory]
    [InlineData("sensorNoise", "none", 0.1, "まとまり")]
    [InlineData("actionNoise", "none", 0.1, "行動")]
    [InlineData("sensorDelay", "", 3, "値")]
    public void 使えない指定は理由を示して断る(string quantity, string target, double value, string reason) =>
        Assert.Contains(reason, Assert.Throws<UserCodeException>(() => Seen([Fixed(quantity, value, target)], 1)).Message);
}
