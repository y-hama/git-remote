using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>学んだ動きを体が持ち、保存して別の所に置くと付いていく（D-268）。</summary>
public sealed class SkillTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static LearningSetup Walk()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return LearningPlan.Load(Path.Combine(folder.FullName, "scenes", "learning", "apply-quadruped.uniphys-plan.json")).Setups[0];
    }

    private UserWorld World(Scene unit, LearningSetup setup) => new(Accelerator, unit, setup.Code, setup.Properties, _ => null, _ => null, 1);

    private PpoTrainer Trainer(UserWorld world, int seed) => new(Accelerator, world, new(Steps: 4, Seed: seed) { Policy = [16], Critic = [16] });

    private float[] Act(PpoTrainer trainer, float[] observation, int actions)
    {
        using var seen = Accelerator.Allocate1D(observation);
        using var to = Accelerator.Allocate1D<float>(actions);
        trainer.Decide(seen.View, to.View, 1);
        Accelerator.Synchronize();
        return to.GetAsArray1D();
    }

    private static Scene Edit(Scene scene, SceneEdit edit) => SceneEditor.Apply(scene, edit).Scene;

    /// <summary>学んだ体を保存し、同じシーンに2体置くと、どちらも名前が変わっても自分の体を指して、同じように動く。</summary>
    [Fact]
    public void 学んだ動きは保存した体に付いていき置いた先で複数でも動く()
    {
        var setup = Walk();
        using var world = World(setup.Unit, setup);
        using var teacher = Trainers.Follower(Accelerator, world, LearningMethods.Ppo, 1);
        var (weights, statistics) = teacher.Export();
        var policy = new LearnedPolicy(setup, weights, statistics);

        var (body, skill) = Assert.Single(Skills.Attach(Accelerator, policy, setup.Unit, _ => null));
        var held = Edit(setup.Unit, new SceneEdit.SetSkill(body, skill));

        // グループのファイルにして、読み直す。
        var part = SceneSerializer.DeserializeGroup(SceneSerializer.SerializeGroup(SceneEditor.Extract(held, body)));
        Assert.Equal(skill.Parts.AsEnumerable(), part.Nodes[part.Roots[0]].Skill!.Parts.AsEnumerable());
        var second = Guid.NewGuid();
        var both = Edit(held, new SceneEdit.InsertGroup(second, part, new(0, 3, 0)));
        Assert.NotEqual(both.Nodes[body].Code, both.Nodes[second].Code);

        var minds = Skills.Minds(both);
        Assert.Equal(2, minds.Count);
        using var one = new UserWorld(Accelerator, both, setup.Code, setup.Properties, _ => null, _ => null, 1, free: true, own: minds[0].Own);
        using var other = new UserWorld(Accelerator, both, setup.Code, setup.Properties, _ => null, _ => null, 1, free: true, own: minds[1].Own, host: one);
        Assert.Equal(world.ActionJoints, one.ActionJoints);
        Assert.Equal(world.ActionJoints, other.ActionJoints);
        Assert.Equal(world.Observations, other.Observations);

        using var run = new PolicyRun(devices, both, _ => null, () => { });
        Assert.True(SpinWait.SpinUntil(() => run.Placed is not null, TimeSpan.FromSeconds(20)), run.Error);
        Assert.Equal("", run.Error);
    }

    /// <summary>置いた先の学習は、体が持つ動きから始まる。名前が変わった体でも、同じ行動になる。</summary>
    [Fact]
    public void 置いた先の学習は体が持つ動きから始まる()
    {
        var setup = Walk();
        using var first = World(setup.Unit, setup);
        using var teacher = Trainer(first, 1);
        teacher.Learn();
        var (weights, statistics) = teacher.Export();
        var (body, skill) = Assert.Single(Skills.Attach(Accelerator, new(setup, weights, statistics), setup.Unit, _ => null));

        // 別のユニット: 元の体を消して、保存した体を置く。
        var part = SceneEditor.Extract(Edit(setup.Unit, new SceneEdit.SetSkill(body, skill)), body);
        var placed = Guid.NewGuid();
        var unit = Edit(Edit(setup.Unit, new SceneEdit.InsertGroup(placed, part, Vector3D.Zero)), new SceneEdit.Delete([body]));

        var inherited = Skills.Inherit(Accelerator, unit, setup.Code, _ => null);
        Assert.NotNull(inherited);
        using var second = World(unit, setup);
        using var student = Trainer(second, 2);
        Transfer.Continue(student, second, Accelerator, inherited.Policy, _ => null, trained: inherited.Trained);
        var seen = Enumerable.Range(0, first.Observations).Select(i => 0.1f * (i % 7)).ToArray();
        Assert.Equal(Act(teacher, seen, first.Actions), Act(student, seen, second.Actions));

        Assert.Null(Skills.Inherit(Accelerator, setup.Unit, setup.Code, _ => null));
    }

    /// <summary>学んだ動きで動かしている間も、シーンの確かめ（床が支える力など）が出る。</summary>
    [Fact]
    public void 学んだ動きで動かしている間も確かめの値が出る()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        var setup = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "follow-command-quadruped.uniphys-learn.json"), out _).Learning!;
        var scene = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "m2-quadruped.uniphys.json"), out _);
        using var world = World(setup.Unit, setup);
        using var teacher = Trainers.Follower(Accelerator, world, LearningMethods.Ppo, 1);
        var (weights, statistics) = teacher.Export();
        var (body, skill) = Assert.Single(Skills.Attach(Accelerator, new(setup, weights, statistics), scene, _ => null));

        using var run = new PolicyRun(devices, Edit(scene, new SceneEdit.SetSkill(body, skill)), _ => null, () => { });
        Assert.True(SpinWait.SpinUntil(() => run.Checks.Points is [{ Computed: not null }, ..], TimeSpan.FromSeconds(25)), run.Error);
        Assert.InRange(run.Checks.Points[0].Error!.Value, -0.05, 0.05);
    }
}
