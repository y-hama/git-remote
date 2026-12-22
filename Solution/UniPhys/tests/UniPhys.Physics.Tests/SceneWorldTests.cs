using System.Collections.Immutable;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>シーンの物体を物理で動かす。</summary>
public sealed class SceneWorldTests : IDisposable
{
    private static readonly WorldDetail Coarse = new(4, 60_000);
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Scene scene = Scene.Create(SceneScale.Normal);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);
    private SceneWorld World() => new(scene, Accelerator, _ => null, Coarse);

    private void Edit(params SceneEdit[] edits) => scene = SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;

    private Guid Add(string kind, Vector3D position, string model, Vector3D velocity = default, Vector3D spin = default, double size = 0.05)
    {
        var id = Guid.NewGuid();
        void Set(string trait, string key, PropertyValue value) => Edit(new SceneEdit.SetProperty(id, trait, key, value));
        Edit(new SceneEdit.AddObject(id, kind + scene.Nodes.Count, null, [TraitKeys.Shape, TraitKeys.Dynamics]), new SceneEdit.SetPose(id, new(position, QuaternionD.Identity)));
        Set(TraitKeys.Shape, "kind", new PropertyValue.Text(kind));
        Set(TraitKeys.Shape, "radius", new PropertyValue.Real(size));
        Set(TraitKeys.Shape, "height", new PropertyValue.Real(2 * size));
        Set(TraitKeys.Shape, "size", new PropertyValue.Vector(Vector3D.One * (2 * size)));
        Set(TraitKeys.Dynamics, "model", new PropertyValue.Text(model));
        Set(TraitKeys.Dynamics, "velocity", new PropertyValue.Vector(velocity));
        Set(TraitKeys.Dynamics, "angularVelocity", new PropertyValue.Vector(spin));
        return id;
    }

    private static void Near(Vector3D expected, Vector3D actual, double tolerance) => Assert.True((expected - actual).Length <= tolerance, $"{expected} と {actual}");

    /// <summary>離れた所から飛んできたゴム球が、ぶつかって離れる。領域の作成、統合、移動、分割をすべて通る。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Rubber_balls_fly_collide_and_separate(bool mpm)
    {
        var a = Add("sphere", new(-0.5, 0, 0), "elastic", new(5, 0, 0));
        var b = Add("sphere", new(0.5, 0, 0), "elastic", new(-5, 0, 0));
        using var world = mpm ? new(scene, Accelerator, _ => null, Coarse, (a, bodies, spins, h, outlines, g, solids) => new MpmField(a, bodies, spins, h, outlines, g, solids)) : World();
        Assert.Equal((0, 0), (world.Look().Total.Cells, world.Look().Total.Particles));
        var middle = 0.0;
        while (world.Look() is var v && (middle == 0 || v.Total.Cells > 0 && v.Poses[b].Position.X - v.Poses[a].Position.X < 0.18))
        {
            for (var i = 0; i < 4; i++)
                world.Step();
            middle = Math.Max(middle, world.Look().Total.ElasticEnergy);
        }
        var end = world.Look();
        Assert.Null(world.Halt);
        Assert.True(middle > 0.3 * (end.Total.KineticEnergy + end.Total.ElasticEnergy), "衝突の途中で、運動エネルギーが弾性エネルギーに変わる");
        Assert.InRange(end.Bodies[a].Velocity.X, -5, -3.3);
        Assert.InRange(end.Bodies[b].Velocity.X, 3.3, 5);
        Near(Vector3D.Zero, end.Poses[a].Position + end.Poses[b].Position, 1e-3);
        Assert.InRange(end.Total.MassError, -5e-5, 5e-5);
        Assert.InRange(end.Total.MomentumError, 0, 5e-5);
        // MPM は、触れる面の格子で近づく速さを打ち消すので、格子が粗いほど運動エネルギーを失う（半径6格子の反発係数は約 0.9）。
        Assert.InRange(end.Total.EnergyError, mpm ? -0.35 : -5e-3, 5e-3);
    }

    /// <summary>物体とともに領域を移しても、広い1つの領域で解いた結果と変わらない。</summary>
    [Fact]
    public void Moving_the_grid_with_the_body_does_not_change_the_result()
    {
        const double h = 0.01, radius = 0.03;
        var center = new Vector3D(0.1, 0.1, 0.1);
        var velocity = new Vector3D(12, 6, 0);
        var spin = new Vector3D(0, 0, 60);
        var body = new ContinuumBody(Scenarios.Rubber, p => (p - center).Length < radius, center - Vector3D.One * radius, center + Vector3D.One * radius,
            p => velocity + Vector3D.Cross(spin, p - center));
        using var field = new ElasticField(Accelerator, [body], [true], h);
        var grid = new ContinuumGrid(36, 28, 20, h);
        var units = ContinuumUnits.For(grid, [body]);
        using var whole = new GprSolver<float, Fp32>(Accelerator, grid, [body.Material], units, GprSolver<float, Fp32>.Fill(body, grid, units), field.TimeStep / units.Time, [0], Vector3D.Zero, new(Accelerator, units, null, Vector3D.Zero, Vector3D.Zero));
        var steps = (int)(0.15 / velocity.X / field.TimeStep);
        for (var i = 0; i < steps; i++)
            field.Step();
        whole.Step(steps);
        var (moved, still) = (field.Look()[0], whole.Totals()[0]);
        Assert.True(moved.Center.X > 0.2, "領域の幅より遠くまで動く");
        Assert.Equal(still.Mass, moved.Totals.Mass, still.Mass * 1e-9);
        Near(still.Momentum, moved.Totals.Momentum, still.Momentum.Length * 1e-9);
        Near(still.AngularMomentum, moved.Totals.AngularMomentum, still.AngularMomentum.Length * 1e-9);
        Assert.Equal(still.Energy, moved.Totals.Energy, still.Energy * 1e-9);
        // 回転は剛体のように進む。
        Assert.InRange(2 * Math.Atan2(moved.Turn.Z, moved.Turn.W) / (spin.Z * steps * field.TimeStep), 0.97, 1.01);
    }

    [Fact]
    public void Unified_group_moves_as_one_and_other_objects_stay()
    {
        var a = Add("box", new(0, 0, 0), "elastic", new(0, 0, 1));
        var b = Add("cylinder", new(0.1, 0, 0), "rigid");
        var still = Add("sphere", new(0, 0, 1), "rigid");
        Edit(new SceneEdit.RemoveTrait(still, TraitKeys.Dynamics));
        var group = Guid.NewGuid();
        Edit(new SceneEdit.AddGroup(group, "組", null), new SceneEdit.Move([a, b], group, 0), new SceneEdit.SetUnified(group, true));
        using var world = World();
        for (var i = 0; i < 48; i++)
            world.Step();
        var placed = world.Look().Place(scene);
        var (pa, pb) = (placed.WorldPose(a), placed.WorldPose(b));
        Assert.Equal(0.1, (pa.Position - pb.Position).Length, 1e-9);
        Assert.True(pa.Position.Z > pb.Position.Z + 0.01, "速い側が先に進み、組は回る");
        Assert.Equal(scene.WorldPose(still), placed.WorldPose(still));
        Assert.Equal(0, world.Look().Total.EnergyError, 1e-9);
        Assert.Equal(world.Look().Bodies[a].Mass + world.Look().Bodies[b].Mass, world.Look().Bodies[group].Mass, 1e-9);
    }

    /// <summary>重力で床に落ちて弾み、支点で留めた物体は揺れる。床は動かない。</summary>
    [Fact]
    public void Gravity_floor_and_pivot_act_on_scene_objects()
    {
        var floor = Add("box", new(0, 0, -0.5), "fixed", size: 0.5);
        var ball = Add("sphere", new(0, 0, 0.3), "rigid");
        var swing = Add("box", new(2, 0, 0), "rigid");
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)), new SceneEdit.SetProperty(swing, TraitKeys.Dynamics, "support", new PropertyValue.Text("pivot")),
            new SceneEdit.SetProperty(swing, TraitKeys.Dynamics, "pivot", new PropertyValue.Vector(new(0.3, 0, 0))));
        using var world = World();
        for (var i = 0; i < 240 * 3; i++)
            world.Step();
        var view = world.Look();
        Assert.Equal(scene.WorldPose(floor), view.Poses[floor]);
        Assert.InRange(view.Poses[ball].Position.Z, 0.0499, 0.15);
        Assert.Equal(0.3, (view.Poses[swing].Position - new Vector3D(2.3, 0, 0)).Length, 1e-9);
        Assert.True(view.Bodies[swing].AngularVelocity.Length > 0);
        Assert.True(view.Total.Heat > 0);
        Assert.InRange(view.Total.EnergyError, -5e-3, 5e-3);
        Assert.InRange(view.Total.MomentumError, 0, 1e-6);
        Assert.InRange(view.Total.AngularMomentumError, 0, 1e-3);
    }

    private SceneWorld World(bool mpm) => mpm ? new(scene, Accelerator, _ => null, Coarse, (a, bodies, spins, h, outlines, g, solids) => new MpmField(a, bodies, spins, h, outlines, g, solids)) : World();

    /// <summary>自由な剛体がゴム球の中心を外して当たる。押す力も摩擦も、両方に逆向きに働く。つぶれた球は、式ではなく距離の格子で触れる。</summary>
    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    public void Rigid_body_hits_an_elastic_ball(bool mpm, bool squashed)
    {
        var hard = Add("sphere", new(-0.13, 0, 0.03), "rigid", new(3, 0, 0));
        var soft = Add("sphere", Vector3D.Zero, "elastic");
        if (squashed)
            Edit(new SceneEdit.SetScale(hard, new(1, 1.2, 0.9)));
        using var world = World(mpm);
        for (var i = 0; i * world.TimeStep < 0.09; i++)
            world.Step();
        var end = world.Look();
        Assert.Null(world.Halt);
        Assert.True(end.Bodies[soft].Velocity.X > 1.5, $"押されて動く: {end.Bodies[soft].Velocity}");
        Assert.True(end.Bodies[hard].Velocity.X < 2);
        // 当たった所の摩擦で、両方が同じ向きに回る。
        Assert.True(end.Bodies[soft].AngularVelocity.Y * end.Bodies[hard].AngularVelocity.Y > 0, $"{end.Bodies[soft].AngularVelocity} と {end.Bodies[hard].AngularVelocity}");
        Assert.True(end.Total.Heat > 0);
        Assert.InRange(end.Total.MomentumError, 0, 5e-5);
        // 半径4格子の粗い格子での確認。角運動量の合格基準（半径32格子で 0.5%）は UniPhys.Bench で測る。
        Assert.InRange(end.Total.AngularMomentumError, 0, mpm ? 2e-2 : 1e-2);
        Assert.InRange(end.Total.EnergyError, mpm ? -0.35 : -1e-4, mpm ? 5e-3 : 1e-4);
    }

    /// <summary>床の上を滑るゴムの箱は、摩擦係数 × 重力で遅くなり、失った分が熱になる。</summary>
    [Fact]
    public void Elastic_box_slides_with_friction_under_gravity()
    {
        var floor = Add("box", new(0, 0, -0.5), "fixed", size: 0.5);
        var box = Add("box", new(0, 0, 0.05), "elastic", new(1, 0, 0));
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        using var world = World();
        var steps = (int)(0.2 / world.TimeStep);
        for (var i = 0; i < steps; i++)
            world.Step();
        var end = world.Look();
        var time = steps * world.TimeStep;
        Assert.InRange((1 - end.Bodies[box].Velocity.X) / (0.3 * 9.80665 * time), 0.95, 1.05);
        Assert.InRange(end.Total.Heat / (0.5 * end.Bodies[box].Mass * (1 - end.Bodies[box].Velocity.X * end.Bodies[box].Velocity.X)), 0.9, 1.1);
        Assert.InRange(end.Total.EnergyError, -5e-3, 5e-3);
        Assert.InRange(end.Total.MomentumError, 0, 1e-3);
        Assert.InRange(end.Poses[box].Position.Z, 0.048, 0.0505);
        Assert.Equal(scene.WorldPose(floor), end.Poses[floor]);
    }

    private void Material(Guid id, double density, double young) => Edit(new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "density", new PropertyValue.Real(density)),
        new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "young", new PropertyValue.Real(young)));

    /// <summary>「自動」の物体は、見込まれる変形が大きさの 1% より小さければ剛体、そうでなければ弾性体になる。</summary>
    [Theory]
    [InlineData(7800, 2e11, 0.5, true)]
    [InlineData(1000, 1e6, 0.5, false)]
    [InlineData(1000, 1e7, 0, true)]
    public void Automatic_bodies_are_rigid_only_when_they_barely_deform(double density, double young, double height, bool expected)
    {
        Add("box", new(0, 0, -0.5), "fixed", size: 0.5);
        var ball = Add("sphere", new(0, 0, 0.05 + height), "auto");
        Material(ball, density, young);
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        using var world = World();
        Assert.Equal(expected, !world.Look().Approximations.Any(a => a.Target.En.StartsWith("Elastic bodies (")));
    }

    /// <summary>重力が無ければ、すれ違うだけの相手の速さでは弾性体にしない。</summary>
    [Theory]
    [InlineData(0, false)]
    [InlineData(0.5, true)]
    public void Automatic_bodies_ignore_what_only_passes_by(double aside, bool expected)
    {
        Add("sphere", Vector3D.Zero, "auto");
        Material(Add("sphere", new(-1, aside, 0), "auto", new(5, 0, 0)), 1000, 1e6);
        using var world = World();
        Assert.Equal(expected, !world.Look().Approximations.Any(a => a.Target.En.StartsWith("Elastic bodies (")));
    }

    /// <summary>剛体と決めた柔らかい物体が強くぶつかったら、合わないことを知らせる。</summary>
    [Theory]
    [InlineData(1e6, true)]
    [InlineData(2e11, false)]
    public void Rigid_choice_is_questioned_after_a_hard_impact(double young, bool expected)
    {
        Add("box", new(0, 0, -0.5), "fixed", size: 0.5);
        Material(Add("sphere", new(0, 0, 0.06), "rigid", new(0, 0, -2)), 1000, young);
        using var world = World();
        bool Questioned() => world.Look().Approximations.Any(a => a.Value >= a.Bound && a.Advice is not null);
        Assert.False(Questioned());
        for (var i = 0; i * world.TimeStep < 0.02; i++)
            world.Step();
        Assert.Equal(expected, Questioned());
        // ヘルツの理論で縮みの大きさを確かめる。球の柔らかさだけで決まる。
        var ratio = Math.Pow(1.25 * Math.PI * 1000 * 4 * (1 - 0.09) / young, 0.4);
        Assert.Contains(world.Look().Approximations, a => a.Value is { } v && Math.Abs(v / ratio - 1) < 1e-6);
    }

    [Fact]
    public void Overlapping_and_too_thin_bodies_are_refused()
    {
        Add("box", Vector3D.Zero, "rigid");
        Add("box", new(0.1, 0, 0), "rigid");
        World().Dispose();
        var c = Add("sphere", new(0.05, 0.05, 0), "elastic");
        Assert.Equal(c, Assert.Throws<WorldException>(World).Error.Node);

        scene = Scene.Create(SceneScale.Normal);
        var thin = Add("box", Vector3D.Zero, "rigid");
        Edit(new SceneEdit.SetScale(thin, new(1, 1, 1e-4)));
        Assert.Equal(thin, Assert.Throws<WorldException>(World).Error.Node);
    }

    [Theory]
    [InlineData("sphere", 4.0 / 3 * Math.PI)]
    [InlineData("box", 8)]
    [InlineData("cylinder", 2 * Math.PI)]
    [InlineData("cone", 2.0 / 3 * Math.PI)]
    [InlineData("torus", 0.32 * Math.PI * Math.PI)]
    [InlineData("mesh", 4.0 / 3)]
    public void Shape_and_its_center_match_the_scene(string kind, double volume)
    {
        var id = Add(kind, Vector3D.Zero, "rigid", size: 1);
        // 正八面体。
        Vector3D[] corners = [new(1, 0, 0), new(-1, 0, 0), new(0, 1, 0), new(0, -1, 0), new(0, 0, 1), new(0, 0, -1)];
        var mesh = new Mesh([.. corners.Select(c => c + new Vector3D(0.5, 0, 0))], [(0, 2, 4), (2, 1, 4), (1, 3, 4), (3, 0, 4), (2, 0, 5), (1, 2, 5), (3, 1, 5), (0, 3, 5)]);
        Edit(new SceneEdit.SetScale(id, new(1, 2, 0.5)), new SceneEdit.SetProperty(id, TraitKeys.Shape, "majorRadius", new PropertyValue.Real(1)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "minorRadius", new PropertyValue.Real(0.4)));
        var pose = new Pose(new(3, -1, 2), QuaternionD.FromEuler(new(0.3, 0.5, 0.7)));
        var shape = BodyShape.Of((SceneObject)scene.Nodes[id], pose, _ => mesh)!;
        const int n = 60;
        var side = shape.Max - shape.Min;
        var (count, sum) = (0, Vector3D.Zero);
        for (var i = 0; i < n * n * n; i++)
        {
            var p = shape.Min + new Vector3D(side.X * (i % n + 0.5) / n, side.Y * (i / n % n + 0.5) / n, side.Z * (i / (n * n) + 0.5) / n);
            if (!shape.Contains(p))
                continue;
            (count, sum) = (count + 1, sum + p);
        }
        Assert.InRange(count * side.X * side.Y * side.Z / (n * n * n) / volume, 0.98, 1.02);
        Near(sum * (1.0 / count), shape.Center, 0.02);
    }
}
