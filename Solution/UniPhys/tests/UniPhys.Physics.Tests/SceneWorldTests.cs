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
    private Scene scene = Scene.Create();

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

    private void Timed(Guid id, double appear, double? disappear = null)
    {
        Edit(new SceneEdit.AddTrait(id, TraitKeys.Lifetime), new SceneEdit.SetProperty(id, TraitKeys.Lifetime, "appear", new PropertyValue.Real(appear)));
        if (disappear is { } end)
            Edit(new SceneEdit.SetProperty(id, TraitKeys.Lifetime, "end", new PropertyValue.Text("at")), new SceneEdit.SetProperty(id, TraitKeys.Lifetime, "disappear", new PropertyValue.Real(end)));
    }

    /// <summary>途中で現れる物と消える物があるシーンの時系列は、すべての物の列を持ち、無い時刻の欄は空になる。</summary>
    [Fact]
    public void The_series_leaves_cells_empty_while_a_body_is_absent()
    {
        var leaving = Add("sphere", new(-1, 0, 0), "rigid");
        var coming = Add("sphere", new(1, 0, 0), "rigid");
        Timed(leaving, 0, 0.05);
        Timed(coming, 0.05);
        using var world = World();
        var text = new StringWriter();
        var first = world.Look();
        using (var series = new UniPhys.Recording.SeriesWriter(text, scene, first, true))
        {
            series.Add(new(0, 0, first));
            for (var i = 1; i <= 30; i++)
            {
                world.Step();
                series.Add(new(i, i * world.TimeStep, world.Look()));
            }
        }

        var lines = text.ToString().Split("\r\n", StringSplitOptions.RemoveEmptyEntries);
        var heads = lines[0].Split(',');
        string Cell(string line, Guid id) => line.Split(',')[Array.FindIndex(heads, h => h.Contains($"({id}) position X"))];
        Assert.All(lines, line => Assert.Equal(heads.Length, line.Split(',').Length));
        Assert.NotEqual("", Cell(lines[1], leaving));
        Assert.Equal("", Cell(lines[1], coming));
        Assert.Equal("", Cell(lines[^1], leaving));
        Assert.NotEqual("", Cell(lines[^1], coming));
    }

    /// <summary>細かさを上げると、弾性体の格子の幅は 1/√2 になり、数が増える。下げるとその逆。</summary>
    [Fact]
    public void The_level_of_detail_changes_the_width_of_the_grid()
    {
        scene = scene with { Gravity = Vector3D.Zero };
        Add("sphere", new(-0.102, 0, 0), "elastic", new(3, 0, 0), size: 0.1);
        Add("sphere", new(0.102, 0, 0), "elastic", new(-3, 0, 0), size: 0.1);
        GridUse Grid(int level)
        {
            using var world = new SceneWorld(scene, Accelerator, _ => null, new WorldDetail(5, 60_000).At(level));
            // 弾性体の格子は、変形し始めてから用意する。
            while (world.Grids[0].Cells == 0)
                world.Step();
            return Assert.Single(world.Grids);
        }

        var (coarse, standard, fine) = (Grid(-1), Grid(0), Grid(1));

        Assert.Equal(0.1 / 4, coarse.Size, 1e-9);
        Assert.Equal(0.1 / 5, standard.Size, 1e-9);
        Assert.Equal(0.1 / 7, fine.Size, 1e-9);
        Assert.True(coarse.Cells < standard.Cells && standard.Cells < fine.Cells, $"{coarse.Cells} {standard.Cells} {fine.Cells}");
    }

    /// <summary>
    /// 静かな水は、固体の長さに比べて格子が細かくても、静かなままでいる。固体の距離の表が粗いと、壁と床の角に実際には無いすき間ができ、
    /// そこにたまった水が勢いよく噴き出して、時間の刻みが短くなる。
    /// </summary>
    [Fact]
    public void Water_at_rest_stays_at_rest_when_the_grid_is_fine_compared_with_the_solids()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder.FullName, "UniPhys.slnx")))
            folder = folder.Parent!;
        var sample = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "m4-convection.uniphys.json"), out _);
        using var world = new SceneWorld(sample, Accelerator, _ => null, Coarse with { WaterCells = 250_000, HeatCells = 20_000 });

        world.Step();

        var moving = world.Look().Total.KineticEnergy;
        Assert.True(moving < 1e-9, $"{moving:G3} J");
    }

    /// <summary>向かい合う2つの球の片方が、ぶつかる前に消えれば、素通りする。現れる前の球は、動かない。</summary>
    [Fact]
    public void A_body_collides_only_while_it_exists()
    {
        scene = scene with { Gravity = Vector3D.Zero };
        var a = Add("sphere", new(-0.5, 0, 0), "rigid", new(5, 0, 0));
        var b = Add("sphere", new(0.5, 0, 0), "rigid");
        var c = Add("sphere", new(0, 1, 0), "rigid", new(1, 0, 0));
        Timed(b, 0, 0.05);
        Timed(c, 0.2);
        using var world = World();
        while (world.Look().Poses[a].Position.X < 0.8)
        {
            world.Step();
            var view = world.Look();
            Assert.True(Math.Abs(view.Total.MomentumError) < 1e-6 && Math.Abs(view.Total.EnergyError) < 1e-6, $"{view.Total}");
        }
        var end = world.Look();
        Assert.Equal(5, end.Bodies[a].Velocity.X, 6);
        Assert.False(end.Bodies.ContainsKey(b));
        // c は 0.2 秒より後の分だけ進む。
        var elapsed = (0.8 + 0.5) / 5;
        Assert.InRange(end.Poses[c].Position.X, elapsed - 0.2 - 0.05, elapsed - 0.2 + 0.05);
    }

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

    /// <summary>落ちる速さが速すぎて止まった時の状態は、途中で状態を読んだ回数によらない。</summary>
    [Fact]
    public void Halted_state_does_not_depend_on_how_often_it_is_read()
    {
        var ball = Add("sphere", Vector3D.Zero, "elastic");
        Add("sphere", new(5, 0, 0), "elastic");
        Edit(new SceneEdit.SetGravity(new(0, 0, -1e5)));
        (long, Vector3D) End(int every)
        {
            using var world = World();
            world.Look();
            var steps = 0L;
            while (world.Halt is null)
            {
                world.Step();
                if (++steps % every == 0)
                    world.Look();
            }
            return (steps, world.Look().Poses[ball].Position);
        }
        var often = End(1);
        Assert.InRange(often.Item1, 2, 9999);
        Assert.True(often.Item2.Z < 0);
        Assert.Equal(often, End(10_000));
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
        using var whole = new GprSolver<float, Fp32>(Accelerator, grid, [body.Material], units, GprSolver<float, Fp32>.Fill(body, grid, units), field.TimeStep / units.Time, [new()], Vector3D.Zero, new(Accelerator, units, null, Vector3D.Zero, Vector3D.Zero));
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

    /// <summary>弾性体の箱も、材質の組の値で減速する。</summary>
    [Fact]
    public void Elastic_box_slides_with_the_friction_of_the_material_pair()
    {
        var floor = Add("box", new(0, 0, -0.5), "fixed", size: 0.5);
        var box = Add("box", new(0, 0, 0.05), "elastic", new(1, 0, 0));
        foreach (var (id, material) in new[] { (floor, "steel"), (box, "oak") })
            Edit(new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "material", new PropertyValue.Text(material)));
        // 木の硬さでは時間刻みがごく短くなるので、硬さだけ弾性体の値に戻す。
        Material(box, 1000, 1e6);
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)), new SceneEdit.SetFriction("oak", "steel", 0.15));
        using var world = World();
        var steps = (int)(0.2 / world.TimeStep);
        for (var i = 0; i < steps; i++)
            world.Step();
        Assert.InRange((1 - world.Look().Bodies[box].Velocity.X) / (0.15 * 9.80665 * steps * world.TimeStep), 0.95, 1.05);
    }

    /// <summary>傾きが静止摩擦の角度より小さければ、滑る時の摩擦の角度より大きくても、止まっている弾性体は滑り出さない。</summary>
    /// <remarks>
    /// 重力は急にかかるので、弾性体は揺れ、横向きの力は一時的に釣り合いの約2倍になる。
    /// 静止摩擦の限界は、その揺れより十分に大きく取る。
    /// </remarks>
    [Theory]
    [InlineData(0.6)]
    [InlineData(0.0)]
    public void Resting_elastic_box_is_held_by_static_friction(double still)
    {
        const double angle = 8 * Math.PI / 180, sliding = 0.1;
        var floor = Add("box", new(0, 0, -0.5), "fixed", size: 0.5);
        var box = Add("box", new(0, 0, 0.05), "elastic");
        foreach (var id in new[] { floor, box })
            Edit(new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "friction", new PropertyValue.Real(sliding)),
                new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "staticFriction", new PropertyValue.Real(still)));
        Material(box, 1000, 1e6);
        Edit(new SceneEdit.SetGravity(new(9.80665 * Math.Sin(angle), 0, -9.80665 * Math.Cos(angle))));
        using var world = World();
        var steps = (int)(0.25 / world.TimeStep);
        for (var i = 0; i < steps; i++)
            world.Step();
        var speed = world.Look().Bodies[box].Velocity.X;
        var free = 9.80665 * (Math.Sin(angle) - sliding * Math.Cos(angle)) * steps * world.TimeStep;
        if (still > 0)
            Assert.InRange(speed / free, -0.1, 0.1);
        else
            Assert.InRange(speed / free, 0.85, 1.15);
    }

    /// <summary>水と同じ密度で全体が沈んだ物は、浮きも沈みもしない（アルキメデス）。一辺が格子5個分ほどの粗い格子でも保つ。</summary>
    [Fact]
    public void A_submerged_body_as_dense_as_water_stays_where_it_is()
    {
        scene = Scene.Create();
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        Guid Box(string model, Vector3D at, Vector3D size, double density)
        {
            var id = Add("box", at, model);
            Edit(new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(size)),
                new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "density", new PropertyValue.Real(density)));
            return id;
        }
        Box("fixed", new(0, 0, -0.05), new(1.2, 0.8, 0.1), 2000);
        foreach (var side in new[] { -1, 1 })
        {
            // 壁は水面より高くする。ふちまで満たすと、わずかな波で水がこぼれる。
            Box("fixed", new(side * 0.55, 0, 0.25), new(0.1, 0.6, 0.5), 2000);
            Box("fixed", new(0, side * 0.35, 0.25), new(1.2, 0.1, 0.5), 2000);
        }
        Box("fluid", new(0, 0, 0.2), new(1, 0.6, 0.4), 998);
        var body = Box("rigid", new(0.013, -0.007, 0.2), new(0.18, 0.15, 0.18), 998);
        using var world = new SceneWorld(scene, Accelerator, _ => null, Coarse with { WaterCells = 8000 });
        for (var t = 0.0; t < 0.5; t += world.TimeStep)
            world.Step();
        // 浮力が 1% 足りないと、0.5 秒で約 1 cm 沈む。
        Near(new(0.013, -0.007, 0.2), world.Motion(body).Center, 0.002);
    }

    /// <summary>
    /// 床の端より広がった水は、見えない壁で止まらずに落ち、下に何も無ければ場面の外へ出る。2つ置いた水は1つになり、
    /// 外へ出た分を含めた水の量は変わらない。
    /// </summary>
    [Fact]
    public void Water_spreads_past_the_edge_of_a_floor_and_keeps_its_amount()
    {
        scene = Scene.Create();
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        Guid Box(string model, Vector3D at, Vector3D size)
        {
            var id = Add("box", at, model);
            Edit(new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(size)));
            return id;
        }
        Box("fixed", new(0, 0, -0.03), new(0.3, 0.3, 0.06));
        var water = Box("fluid", new(-0.04, 0, 0.06), new(0.08, 0.08, 0.12));
        var raised = Box("fluid", new(0.05, 0, 0.16), new(0.08, 0.08, 0.08));
        using var world = new SceneWorld(scene, Accelerator, _ => null, Coarse with { WaterCells = 3000 });
        var first = world.Look();
        var mass = first.Bodies[water].Mass;
        Assert.Equal(998.2 * (0.08 * 0.08 * 0.12 + 0.08 * 0.08 * 0.08), mass, mass * 0.03);
        // 2つ目の水は1つ目の表面に含まれるので、元の形は描かない。
        Assert.Contains(raised, first.Absent);
        Assert.DoesNotContain(((SceneObject)first.Place(scene).Nodes[raised]).Traits, t => t.Key == TraitKeys.Shape);
        for (var t = 0.0; t < 0.45; t += world.TimeStep)
            world.Step();
        var view = world.Look();
        Assert.Null(world.Halt);
        Assert.Equal(mass, view.Bodies[water].Mass, mass * 0.01);
        // 床の幅は 0.3 m。水は端を越えて、床の下まで落ちている。
        var surface = view.Surfaces[water].Vertices;
        Assert.Contains(surface, p => Math.Abs(p.X) > 0.15 || Math.Abs(p.Y) > 0.15);
        Assert.Contains(surface, p => p.Z < -0.01);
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

        scene = Scene.Create();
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

    /// <summary>内側の幅が 0.4 m の水槽と、深さ 0.3 m の水を置く。底は z = 0。</summary>
    private Guid Pool(double thickness = 0.06)
    {
        void Box(Vector3D position, Vector3D size) => Edit(new SceneEdit.SetProperty(Add("box", position, "fixed"), TraitKeys.Shape, "size", new PropertyValue.Vector(size)));
        var (t, side) = (thickness, 0.2 + thickness / 2);
        Box(new(0, 0, -t / 2), new(0.4 + 2 * t, 0.4 + 2 * t, t));
        foreach (var sign in new[] { -1, 1 })
        {
            Box(new(sign * side, 0, 0.25), new(t, 0.4 + 2 * t, 0.5));
            Box(new(0, sign * side, 0.25), new(0.4, t, 0.5));
        }
        var water = Add("box", new(0, 0, 0.15), "fluid");
        Edit(new SceneEdit.SetProperty(water, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.4, 0.4, 0.3))),
            new SceneEdit.SetProperty(water, TraitKeys.Dynamics, "density", new PropertyValue.Real(1000)));
        return water;
    }

    /// <summary>
    /// 水の中で、モーターで角度を保った2つの箱は、「一体」にした2つの箱と同じように浮き上がる。
    /// 関節のある体と水を一緒に解いていれば、水を押しのけて動かす重さも、体の全体にかかる。
    /// </summary>
    [Fact]
    public void Jointed_bodies_move_in_water_as_one_when_the_joint_holds()
    {
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        Pool();
        var pool = scene;
        (Guid, Guid) Pair()
        {
            // 左は軽く、右は水より重いので、浮力と重さが、体を回そうとする。
            var (left, right) = (Add("box", new(-0.07, 0, 0.1), "rigid"), Add("box", new(0.07, 0, 0.1), "rigid"));
            foreach (var (id, density) in new[] { (left, 400.0), (right, 1200.0) })
            {
                Edit(new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.08, 0.07, 0.07))));
                Material(id, density, 1e10);
            }
            return (left, right);
        }
        (Vector3D, Vector3D, double) Run(Guid left, Guid right)
        {
            using var world = new SceneWorld(scene, Accelerator, _ => null, Coarse with { WaterCells = 12_000 });
            var steps = (int)Math.Ceiling(0.4 / world.TimeStep);
            for (var k = 0; k < steps; k++)
                world.Step();
            var view = world.Look();
            Assert.Null(world.Halt);
            Assert.True(Math.Abs(view.Total.MassError) < 1e-5, $"mass {view.Total.MassError}");
            // 「一体」の中の物は、グループの姿勢から求める。
            Pose Of(Guid id) => view.Poses.TryGetValue(id, out var own) ? own : view.Poses[scene.TopGroup(id)!.Value] * scene.Nodes[id].Pose;
            var (a, b) = (Of(left), Of(right));
            return (a.Position, b.Position, (b.Position - a.Position).Length);
        }

        var (l, r) = Pair();
        var (edit, made) = JointPlanner.Connect(scene, [l, r], "hinge", "関節", _ => null);
        Edit(edit);
        var joint = made.Single();
        Edit(new SceneEdit.SetProperty(joint, TraitKeys.Joint, "turnMotor", new PropertyValue.Text("place")),
            new SceneEdit.SetProperty(joint, TraitKeys.Joint, "torque", new PropertyValue.Real(100)));
        var jointed = Run(l, r);
        // 関節は離れない。
        Assert.InRange(jointed.Item3, 0.09, 0.141);

        scene = pool;
        (l, r) = Pair();
        var group = Guid.NewGuid();
        Edit(new SceneEdit.AddGroup(group, "一体", null), new SceneEdit.SetUnified(group, true), new SceneEdit.Move([l, r], group, 0));
        var whole = Run(l, r);
        Assert.InRange(Math.Max((jointed.Item1 - whole.Item1).Length, (jointed.Item2 - whole.Item2).Length), 0, 0.004);
    }

    /// <summary>辺 0.1 m の立方体を1つ、水面が z = level の大きな式の水に置いて、time の間動かした後の高さと、下向きでない速さを返す。</summary>
    private (double Height, double Speed) Immersed(double density, double level, double time)
    {
        scene = Scene.Create();
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        var water = Add("box", new(0, 0, level - 50), "fluid");
        Edit(new SceneEdit.SetProperty(water, TraitKeys.Shape, "size", new PropertyValue.Vector(new(20, 20, 100))),
            new SceneEdit.SetProperty(water, TraitKeys.Dynamics, "density", new PropertyValue.Real(1000)));
        var body = Add("box", Vector3D.Zero, "rigid");
        Material(body, density, 1e10);
        using var batch = new SceneBatch(scene, Accelerator, _ => null, 1);
        var steps = (int)Math.Round(time / batch.TimeStep);
        for (var k = 0; k < steps - 1; k++)
            batch.Step();
        var before = batch.Poses(0).Single(p => p.Id == body).Pose.Position.Z;
        batch.Step();
        var after = batch.Poses(0).Single(p => p.Id == body).Pose.Position.Z;
        Assert.Equal(BatchFailure.None, batch.Failure);
        return (after, (after - before) / batch.TimeStep);
    }

    /// <summary>たくさんの世界の式の水（仕様08）。浮力、付加質量、抵抗が理論の値になる。</summary>
    [Fact]
    public void Formula_water_of_many_worlds_matches_theory()
    {
        const double g = 9.80665;
        // 深い所の、水と同じ密度の物は、止まったまま。
        Assert.InRange(Immersed(1000, 10, 1).Height, -1e-4, 1e-4);
        // 動き始めは、(浮力 − 重さ) ÷ (質量 + 付加質量)。水の半分の密度では g/2。
        var (rise, _) = Immersed(500, 10, 0.05);
        Assert.InRange(rise / (0.5 * g / 2 * 0.05 * 0.05), 0.95, 1.05);
        // 沈み続けると、重さと浮力の差が抵抗とつり合う速さになる。抵抗は前の面の ½ρv² と、横の4面の摩擦。
        var terminal = Math.Sqrt((2000 - 1000) * 0.001 * g / (0.5 * 1000 * (BatchWater.Drag * 0.01 + BatchWater.Friction * 0.04)));
        Assert.InRange(-Immersed(2000, 10, 3).Speed / terminal, 0.98, 1.02);
        // 水の半分の密度の物は、中心を水面にして浮かぶ。
        Assert.InRange(Immersed(500, 0, 8).Height, -0.008, 0.008);
    }

    /// <summary>水に浸かった床に置いた軽い箱は浮き上がり、重い球は床に残る。質量は変わらず、エネルギーは増えない。</summary>
    [Fact]
    public void A_light_box_on_the_floor_of_a_pool_floats_up()
    {
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        var water = Pool();
        var (wood, steel) = (Add("box", new(-0.08, 0, 0.06), "rigid", size: 0.06), Add("sphere", new(0.12, 0.05, 0.04), "rigid", size: 0.04));
        Material(wood, 500, 1e10);
        Material(steel, 7800, 2e11);
        using var world = new SceneWorld(scene, Accelerator, _ => null, Coarse with { WaterCells = 6200 });
        var (sum, count, highest) = (0.0, 0, 0.0);
        for (var k = 1; k * world.TimeStep < 1; k++)
        {
            world.Step();
            if (k % 5 != 0)
                continue;
            var now = world.Look();
            var (at, total) = (now.Poses[wood].Position.Z, now.Total);
            // 誤差は動いたエネルギーとの比なので、動き始めてから比べる。
            if (k * world.TimeStep > 0.25)
                highest = Math.Max(highest, total.EnergyError);
            if (k * world.TimeStep > 0.5)
                (sum, count) = (sum + at, count + 1);
        }
        Assert.Null(world.Halt);
        // 箱の分だけ押しのけられた水面の高さ。密度が水の半分なので、箱の中心が水面に来る。
        var level = (0.4 * 0.4 * 0.3 - Math.Pow(0.12, 3) / 2) / 0.16;
        Assert.InRange(sum / count - level, -0.03, 0.03);
        var end = world.Look();
        Assert.InRange(end.Poses[steel].Position.Z, 0.035, 0.05);
        Assert.InRange(end.Total.MassError, -1e-5, 1e-5);
        Assert.InRange(highest, 0, 5e-3);
        Assert.InRange(end.Total.MomentumError, 0, 1e-6);
        Assert.NotEmpty(end.Surfaces[water].Layout.Triangles);
    }

    /// <summary>条件で消える固定の仕切りは、消えるまで水を通さない。床や壁との継ぎ目も閉じる。</summary>
    [Fact]
    public void Partition_that_vanishes_holds_the_water_until_then()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder.FullName, "UniPhys.slnx")))
            folder = folder.Parent!;
        var sample = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "mb-time-water.uniphys.json"), out _);
        using var world = new SceneWorld(sample, Accelerator, _ => null, Coarse with { WaterCells = 12_000 });
        var water = sample.Nodes.Values.Single(n => n.Name == "水").Id;
        // 仕切りの右の面は x = -0.14。水面の三角形の頂点がこれより右に出れば、漏れている。
        double Right() => world.Look().Surfaces[water].Vertices.Max(v => v.X);
        for (var k = 1; k * world.TimeStep < 0.95; k++)
            world.Step();
        Assert.InRange(Right(), -0.6, -0.13);
        for (var k = 0; k * world.TimeStep < 0.5; k++)
            world.Step();
        // 右の壁は x = 0.60〜0.66、高さ 0.6。ぶつかった水はこの時刻に壁の上まで跳ね上がり、水面の頂点は 0.64〜0.65 に出る。0.66 を超えれば、漏れか越えた量の増えすぎ。
        Assert.InRange(Right(), 0, 0.66);
        Assert.Null(world.Halt);
    }

    /// <summary>省いた表面張力、縮み、粗い格子が結果に効く時だけ、警告が出る。</summary>
    [Fact]
    public void Limits_of_the_fluid_are_questioned_when_they_do_not_hold()
    {
        var water = Pool();
        var ball = Add("sphere", new(0, 0, 0.36), "rigid", size: 0.05);
        Material(ball, 1000, 1e12);
        // 表面張力を省いた水で確かめる。
        Edit(new SceneEdit.SetProperty(water, TraitKeys.Dynamics, "surfaceTension", new PropertyValue.Real(0)));
        var still = scene;
        string[] Questioned(double gravity, long cells, double speed = 0)
        {
            scene = still;
            Edit(new SceneEdit.SetGravity(new(0, 0, -gravity)), new SceneEdit.SetProperty(ball, TraitKeys.Dynamics, "velocity", new PropertyValue.Vector(new(0, 0, speed))));
            using var world = new SceneWorld(scene, Accelerator, _ => null, Coarse with { WaterCells = cells });
            return [.. world.Look().Approximations.Where(a => a.Value >= a.Bound && a.Advice is not null).Select(a => a.Target.En)];
        }
        const string flow = "Flow around bodies";
        Assert.Empty(Questioned(9.80665, 120_000));
        Assert.Equal([flow], Questioned(9.80665, 6200));
        // 直径 0.1 m の球で、表面張力が重さの圧力の 1% になる重力は 0.728 m/s²。
        Assert.Equal([flow], Questioned(0.74, 6200));
        Assert.Equal(["Surface tension of the fluid", flow], Questioned(0.72, 6200));
        // 音速 1482 m/s の 1/10。
        Assert.Equal([flow], Questioned(9.80665, 6200, 148));
        Assert.Equal(["Fluid", flow], Questioned(9.80665, 6200, 149));
    }

    [Fact]
    public void Water_scenes_that_cannot_be_solved_are_refused_with_a_reason()
    {
        var empty = scene;
        string Refusal() => Assert.ThrowsAny<Exception>(() => World().Dispose()).Message;
        Pool();
        var held = scene;
        // 水の格子より薄い弾性体は、水がすり抜けるので断る。
        Edit(new SceneEdit.SetProperty(Add("sphere", new(0, 0, 0.4), "elastic"), TraitKeys.Shape, "radius", new PropertyValue.Real(0.005)));
        Assert.ThrowsAny<Exception>(() => World().Dispose());
        scene = held;
        var oil = Add("box", new(0, 0, 0.4), "fluid");
        Edit(new SceneEdit.SetProperty(oil, TraitKeys.Dynamics, "density", new PropertyValue.Real(800)));
        Assert.Contains("cannot be combined yet", Refusal());
        scene = empty;
        Pool(0.002);
        Assert.Contains("too thin", Refusal());
        // 「自動」の物体は、流体があっても、硬さに応じて剛体か弾性体になる。
        scene = held;
        Add("sphere", new(0, 0, 0.4), "auto");
        World().Dispose();
    }

    /// <summary>熱の特性を加える。外へは熱を出さない。</summary>
    private void Warm(Guid id, double temperature, double conductivity = 400, double capacity = 400)
    {
        Edit(new SceneEdit.AddTrait(id, TraitKeys.Heat));
        foreach (var (key, value) in new[] { ("temperature", temperature), ("conductivity", conductivity), ("capacity", capacity), ("emissivity", 0) })
            Edit(new SceneEdit.SetProperty(id, TraitKeys.Heat, key, new PropertyValue.Real(value)));
    }

    /// <summary>床を滑って止まった箱の運動エネルギーは、すべて箱と床の熱になる。</summary>
    [Fact]
    public void Friction_warms_both_bodies_by_the_lost_energy()
    {
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        var floor = Add("box", new(0, 0, -0.1), "fixed", size: 0.1);
        Edit(new SceneEdit.SetProperty(floor, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.8, 0.4, 0.2))));
        var box = Add("box", new(-0.2, 0, 0.05), "rigid", new(1, 0, 0), size: 0.05);
        Material(box, 1000, 1e9);
        Material(floor, 1000, 1e9);
        Warm(box, 300);
        Warm(floor, 300);
        using var world = World();
        while (world.Look().Total.KineticEnergy > 1e-9 && world.Halt is null && world.Look().Poses[box].Position.X < 0.4)
            world.Step();
        // 熱は 1/60 秒ごとに加わるので、少し待つ。
        for (var n = 0; n < 10; n++)
            world.Step();
        var end = world.Look();
        double Gain(Guid id, double volume) => (end.Bodies[id].Temperature!.Value.Mean - 300) * volume * 1000 * 400;
        var (a, b) = (Gain(box, 0.001), Gain(floor, 0.8 * 0.4 * 0.2));
        Assert.InRange((a + b) / end.Total.Heat, 0.999, 1.001);
        Assert.InRange(end.Total.Heat, 0.49, 0.51);
        Assert.True(a > 0.1 && b > 0.1);
        Assert.True(end.Bodies[box].Temperature!.Value.Highest > end.Bodies[box].Temperature!.Value.Mean);
    }

    /// <summary>断熱した物が一様に温まりきると、線膨張率の分だけ伸び、応力は消える。途中では、温度のむらで応力がかかる。</summary>
    [Fact]
    public void Heated_body_is_stressed_until_its_temperature_is_even()
    {
        var floor = Add("box", new(0, 0, -0.1), "fixed", size: 0.1);
        var box = Add("box", new(0, 0, 0.1), "fixed", size: 0.1);
        Material(floor, 1000, 1e9);
        Material(box, 1000, 1e9);
        Warm(floor, 400, 3000);
        Warm(box, 300, 3000);
        Edit(new SceneEdit.SetProperty(box, TraitKeys.Heat, "linearExpansion", new PropertyValue.Real(1e-5)));
        using var world = World();
        Assert.Null(world.Look().Bodies[floor].Strain);
        Assert.InRange(world.Look().Bodies[box].Strain!.Value.Stress, 0, 1);
        double Stress() => world.Look().Bodies[box].Strain!.Value.Stress / (1e9 * 1e-5 * 50);
        while (world.Look().Bodies[box].Temperature!.Value.Mean < 320)
            world.Step();
        Assert.InRange(Stress(), 0.05, 1);
        while (world.Look().Bodies[box].Temperature!.Value.Mean < 349.9)
            world.Step();
        Assert.InRange(Stress(), 0, 0.02);
        // 角が、中心から離れる向きに動く距離。
        Assert.Equal(1e-5 * 50 * 0.1 * Math.Sqrt(3), world.Look().Bodies[box].Strain!.Value.Move, 2e-6);
    }

    /// <summary>
    /// 気体に載せたピストンは、気体をばねにして揺れる。小さな揺れの周期は 2π√(mV/(γpA²)) になる（リュッヒャルトの実験）。
    /// 大きく押し縮めても、温度は T V^(γ−1) が一定の関係に従い（基準 J-9）、エネルギーは失われない。
    /// </summary>
    [Theory]
    [InlineData(1.4, 1)]
    [InlineData(1.667, 1)]
    [InlineData(1.4, 2)]
    public void Piston_bounces_on_a_gas_that_heats_as_in_theory(double ratio, double weight)
    {
        const double g = 9.80665, side = 0.1, height = 0.3, outside = 1e5;
        Edit(new SceneEdit.SetGravity(new(0, 0, -g)));
        var gas = Add("box", new(0, 0, 0.25), "fixed");
        Edit(new SceneEdit.RemoveTrait(gas, TraitKeys.Dynamics));
        Edit(new SceneEdit.SetProperty(gas, TraitKeys.Shape, "size", new PropertyValue.Vector(new(side, side, 0.5))));
        Edit(new SceneEdit.AddTrait(gas, TraitKeys.Gas));
        // 領域の上の端を越えて伸びる柱を、ピストンとする。
        var piston = Add("box", new(0, 0, height + 0.3), "rigid");
        Edit(new SceneEdit.SetProperty(piston, TraitKeys.Shape, "size", new PropertyValue.Vector(new(side - 0.002, side - 0.002, 0.6))));
        var (area, mass) = ((side - 0.002) * (side - 0.002), 0.0);
        const double density = 5000;
        Material(piston, density, 1e11);
        mass = density * area * 0.6;
        // 軽いつり合いからのずれでは小さな揺れ、重い時は大きく沈む。
        var rest = outside + mass * g / area;
        foreach (var (key, value) in new[] { ("ratio", ratio), ("temperature", 300), ("outside", outside), ("pressure", weight == 1 ? rest * 1.002 : outside / weight) })
            Edit(new SceneEdit.SetProperty(gas, TraitKeys.Gas, key, new PropertyValue.Real(value)));
        using var world = World();
        double Volume(WorldView v) => side * side * 0.5 - area * (0.5 - (v.Poses[piston].Position.Z - 0.3));
        var start = Volume(world.Look());
        Assert.Equal(start, world.Look().Bodies[gas].Gas!.Value.Volume, start * 2e-3);
        var (rising, turns, least, last) = (false, new List<double>(), double.MaxValue, 0.0);
        for (var n = 1; n <= 240; n++)
        {
            world.Step();
            var v = world.Look();
            least = Math.Min(least, Volume(v) / start);
            Assert.InRange(v.Bodies[gas].Temperature!.Value.Mean / (300 * Math.Pow(start / Volume(v), ratio - 1)), 0.99, 1.01);
            Assert.InRange(v.Total.EnergyError, -5e-3, 5e-3);
            Assert.InRange(v.Total.MomentumError, 0, 1e-3);
            // 下がる速さが 0 になる時刻。
            var speed = v.Bodies[piston].Velocity.Z;
            if (last < 0 && speed >= 0)
                turns.Add((n - speed / (speed - last)) * world.TimeStep);
            last = speed;
        }
        if (weight == 1)
            Assert.InRange((turns[^1] - turns[0]) / (turns.Count - 1) / (2 * Math.PI * Math.Sqrt(mass * start / (ratio * rest * area * area))), 0.99, 1.01);
        else
            Assert.InRange(least, 0, 0.6);
    }

    /// <summary>
    /// 気体の領域の上の面をまたぐ板は、剛体でも弾性体でも、領域の断面積 A に差圧がかかった力で押し出され、
    /// 押し出された分だけ気体は広がる。運動量は差圧 × A × 時間になり、気体と物体のエネルギーの合計は保たれる。
    /// </summary>
    [Theory]
    [InlineData("rigid", false)]
    [InlineData("elastic", false)]
    // 離れた所に水があっても（気体、流体、弾性体の3つ）、同じ値になる。
    [InlineData("elastic", true)]
    public void Gas_pushes_a_plate_by_pressure_times_area(string model, bool wet)
    {
        const double side = 0.1, over = 2000, density = 1000, time = 0.004;
        Edit(new SceneEdit.SetGravity(default));
        var gas = Add("box", new(0, 0, -0.4), "fixed");
        Edit(new SceneEdit.RemoveTrait(gas, TraitKeys.Dynamics));
        Edit(new SceneEdit.SetProperty(gas, TraitKeys.Shape, "size", new PropertyValue.Vector(new(side, side, 1.0))));
        Edit(new SceneEdit.AddTrait(gas, TraitKeys.Gas));
        foreach (var (key, value) in new[] { ("ratio", 1.4), ("temperature", 300), ("outside", 1e5), ("pressure", 1e5 + over) })
            Edit(new SceneEdit.SetProperty(gas, TraitKeys.Gas, key, new PropertyValue.Real(value)));
        var plate = Add("box", new(0, 0, 0.1), model);
        Edit(new SceneEdit.SetProperty(plate, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.16, 0.16, 0.04))));
        Material(plate, density, 1e7);
        if (wet)
        {
            var water = Add("box", new(0.3, 0, 0), "fluid");
            Edit(new SceneEdit.SetProperty(water, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.1, 0.1, 0.1))));
        }
        using var world = World();
        var steps = (int)Math.Round(time / world.TimeStep);
        for (var n = 0; n < steps; n++)
            world.Step();
        var view = world.Look();
        var momentum = density * 0.16 * 0.16 * 0.04 * view.Bodies[plate].Velocity.Z;
        Console.WriteLine($"{model}: p={momentum} theory={over * side * side * steps * world.TimeStep} energy={view.Total.EnergyError} momentum={view.Total.MomentumError} V={view.Bodies[gas].Gas!.Value.Volume}");
        Assert.Equal(over * side * side * steps * world.TimeStep, momentum, momentum * 0.05);
        Assert.InRange(view.Total.MomentumError, 0, 0.01);
        Assert.InRange(view.Total.EnergyError, -0.01, 0.01);
    }

    /// <summary>
    /// ふさいでいた物が抜けた面は口になる。音速で流れ出る間の圧力は、断熱で空になる容器の理論
    /// p(t) = p₁(1 + (γ−1)/2 · A/V · c₁Γ (t−t₁))^(−2γ/(γ−1))、Γ = (2/(γ+1))^((γ+1)/(2(γ−1))) に従い、外の圧力で止まる。
    /// </summary>
    [Fact]
    public void Gas_blows_out_through_the_face_a_body_left()
    {
        const double side = 0.1, height = 10.0, outside = 1e5, ratio = 1.4;
        Edit(new SceneEdit.SetGravity(default));
        var gas = Add("box", new(0, 0, height / 2), "fixed");
        Edit(new SceneEdit.RemoveTrait(gas, TraitKeys.Dynamics));
        Edit(new SceneEdit.SetProperty(gas, TraitKeys.Shape, "size", new PropertyValue.Vector(new(side, side, height))));
        Edit(new SceneEdit.AddTrait(gas, TraitKeys.Gas));
        foreach (var (key, value) in new[] { ("ratio", ratio), ("temperature", 300), ("outside", outside), ("pressure", 8 * outside) })
            Edit(new SceneEdit.SetProperty(gas, TraitKeys.Gas, key, new PropertyValue.Real(value)));
        var lid = Add("box", new(0, 0, height), "rigid", new(0, 0, 100));
        Edit(new SceneEdit.SetProperty(lid, TraitKeys.Shape, "size", new PropertyValue.Vector(new(side + 0.02, side + 0.02, 0.01))));
        Material(lid, 500, 1e11);
        using var world = World();
        (double Time, double Pressure, double Temperature) At(double time)
        {
            while (world.Look() is var _ && Now() < time)
                Step();
            var v = world.Look().Bodies[gas];
            return (Now(), v.Gas!.Value.Pressure, v.Temperature!.Value.Mean);
        }
        var n = 0;
        double Now() => n * world.TimeStep;
        void Step()
        {
            world.Step();
            n++;
        }
        var first = At(8e-3);
        var second = At(0.04);
        var c = Math.Sqrt(ratio * 287 * first.Temperature);
        var gamma = Math.Pow(2 / (ratio + 1), (ratio + 1) / (2 * (ratio - 1)));
        var expected = first.Pressure * Math.Pow(1 + (ratio - 1) / 2 / height * c * gamma * (second.Time - first.Time), -2 * ratio / (ratio - 1));
        Console.WriteLine($"p1={first.Pressure} p2={second.Pressure} theory={expected} T={second.Temperature} energy={world.Look().Total.EnergyError}");
        Assert.InRange(first.Pressure, 4 * outside, 8 * outside);
        Assert.Equal(expected, second.Pressure, expected * 0.03);
        // 抜ける瞬間の1ステップは、面を出た後の動きの分も体積に数えるので、わずかに合わない。
        Assert.InRange(world.Look().Total.EnergyError, -0.03, 0.03);
        At(0.4);
        Assert.Equal(outside, world.Look().Bodies[gas].Gas!.Value.Pressure, outside * 0.02);
    }

    /// <summary>
    /// 閉じた水槽の気体の圧力は、どの面にも同じにかかるので、水に浮く弾性体の動きを変えない。
    /// 気体と水と弾性体が触れ合う所で圧力の扱いがそろっていないと、浮いた物は差圧で撃ち出される。
    /// </summary>
    [Fact]
    public void Gas_pressure_does_not_move_a_floating_elastic_body()
    {
        const double depth = 0.06, level = 0.1;
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.81)));
        Guid Box(string model, Vector3D at, Vector3D size)
        {
            var id = Add("box", at, model);
            Edit(new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(size)));
            return id;
        }
        Box("fixed", new(0, 0, -0.02), new(0.16, depth + 0.04, 0.04));
        Box("fixed", new(-0.07, 0, 0.1), new(0.02, depth + 0.04, 0.2));
        Box("fixed", new(0.07, 0, 0.1), new(0.02, depth + 0.04, 0.2));
        Box("fixed", new(0, depth / 2 + 0.01, 0.1), new(0.12, 0.02, 0.2));
        Box("fixed", new(0, -depth / 2 - 0.01, 0.1), new(0.12, 0.02, 0.2));
        Box("fixed", new(0, 0, 0.21), new(0.16, depth + 0.04, 0.02));
        Box("fluid", new(0, 0, level / 2), new(0.12, depth, level));
        var block = Box("elastic", new(0, 0, level), new(0.04, 0.03, 0.04));
        Material(block, 500, 2e6);
        var gas = Box("fixed", new(0, 0, 0.1), new(0.12, depth, 0.2));
        Edit(new SceneEdit.RemoveTrait(gas, TraitKeys.Dynamics));
        Edit(new SceneEdit.AddTrait(gas, TraitKeys.Gas));

        (double Height, double Volume) After(double over)
        {
            foreach (var (key, value) in new[] { ("ratio", 1.4), ("temperature", 300), ("outside", 1e5), ("pressure", 1e5 + over) })
                Edit(new SceneEdit.SetProperty(gas, TraitKeys.Gas, key, new PropertyValue.Real(value)));
            using var world = World();
            for (var time = 0.0; time < 0.016; time += world.TimeStep)
                world.Step();
            Assert.Null(world.Halt);
            var view = world.Look();
            return (view.Poses[block].Position.Z, view.Bodies[gas].Gas!.Value.Volume);
        }

        var (still, pressed) = (After(0), After(20000));
        Console.WriteLine($"z={still.Height} / {pressed.Height} V={still.Volume} / {pressed.Volume}");
        Assert.Equal(still.Height, pressed.Height, 1e-4);
        Assert.Equal(still.Volume, pressed.Volume, still.Volume * 1e-3);
        Assert.Equal(level, pressed.Height, 1e-3);
    }

    /// <summary>
    /// 下がつながった仕切りのある水槽で、片側の水面を圧縮した気体が押すと、水はもう一方へ移り、
    /// 気体の膨らみで圧力が下がる所と水位の差が釣り合う x = Δp ÷ (2ρg + γpA/V) のまわりで揺れる（A は片側の断面積）。
    /// </summary>
    [Fact]
    public void Compressed_gas_pushes_water_to_the_other_side()
    {
        const double over = 5000, outside = 1e5, density = 998.2, side = 0.095, depth = 0.05, level = 0.1, tall = 1.0;
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.81)));
        Guid Wall(double x, double z, double width, double height)
        {
            var id = Add("box", new(x, 0, z), "fixed");
            Edit(new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(new(width, depth, height))));
            return id;
        }
        Wall(0, -0.02, 0.24, 0.04);
        Wall(-0.11, 0.1, 0.02, 0.2);
        Wall(0.11, 0.1, 0.02, 0.2);
        Wall(0, 0.14, 0.01, 0.22);
        // 手前と奥の壁。
        foreach (var sign in new[] { -1, 1 })
        {
            var side2 = Add("box", new(0, sign * (depth / 2 + 0.01), 0.11), "fixed");
            Edit(new SceneEdit.SetProperty(side2, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.24, 0.02, 0.3))));
        }
        var water = Add("box", new(0, 0, level / 2), "fluid");
        Edit(new SceneEdit.SetProperty(water, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.2, depth, level))));
        var gas = Add("box", new(-0.0525, 0, tall / 2), "fixed");
        Edit(new SceneEdit.RemoveTrait(gas, TraitKeys.Dynamics));
        Edit(new SceneEdit.SetProperty(gas, TraitKeys.Shape, "size", new PropertyValue.Vector(new(side, depth, tall))));
        Edit(new SceneEdit.AddTrait(gas, TraitKeys.Gas));
        foreach (var (key, value) in new[] { ("ratio", 1.4), ("temperature", 300), ("outside", outside), ("pressure", outside + over) })
            Edit(new SceneEdit.SetProperty(gas, TraitKeys.Gas, key, new PropertyValue.Real(value)));
        using var world = World();
        var area = side * depth;
        var start = world.Look().Bodies[gas].Gas!.Value.Volume;
        var expected = over / (2 * density * 9.81 + 1.4 * (outside + over) * area / start);
        var moved = new List<double>();
        var time = 0.0;
        while (time < 0.3)
        {
            world.Step();
            time += world.TimeStep;
            moved.Add((world.Look().Bodies[gas].Gas!.Value.Volume - start) / area);
        }
        var peak = moved.TakeWhile((x, i) => i < 2 || x >= moved[i - 1] - 1e-4).Last();
        Console.WriteLine($"expected={expected} mean={moved.Average()} energy={world.Look().Total.EnergyError}");
        Assert.Null(world.Halt);
        // 揺れの途中で気体のばねが変わるので、中心は式より少し下にある。
        Assert.Equal(expected, moved.Average(), expected * 0.1);
    }

    /// <summary>熱い台に載せた物は、融けている間は融ける温度のままで、台が失った熱は、温度と融解に使われた熱に等しい。</summary>
    [Fact]
    public void Body_on_a_hot_floor_melts_at_its_melting_point()
    {
        const double latent = 2000;
        var floor = Add("box", new(0, 0, -0.1), "fixed", size: 0.1);
        var box = Add("box", new(0, 0, 0.1), "fixed", size: 0.1);
        Material(floor, 1000, 1e9);
        Material(box, 1000, 1e9);
        Warm(floor, 320, 4000);
        Warm(box, 300, 4000);
        foreach (var (key, value) in new[] { ("latent", latent), ("melting", 300) })
            Edit(new SceneEdit.SetProperty(box, TraitKeys.Heat, key, new PropertyValue.Real(value)));
        using var world = World();
        Assert.Equal(0, world.Look().Bodies[box].Melted);
        Assert.Null(world.Look().Bodies[floor].Melted);
        while (world.Look() is { Bodies: var b } && b[box].Melted < 0.5)
        {
            Assert.InRange(b[box].Temperature!.Value.Mean, 299.99, 310);
            Assert.InRange((320 - b[floor].Temperature!.Value.Mean) * 400 - (b[box].Temperature!.Value.Mean - 300) * 400 - b[box].Melted!.Value * latent, -5, 5);
            for (var n = 0; n < 10; n++)
                world.Step();
        }
        Assert.Contains(world.Look().Approximations, a => a.Target.En == "Shape of melted bodies" && a.Advice is not null);
    }

    /// <summary>床を滑る弾性体の箱は、摩擦の熱を底から受け取る。床と箱の熱の合計は、摩擦で失われたエネルギーに等しい。</summary>
    [Fact]
    public void Sliding_elastic_box_is_warmed_from_below_by_friction()
    {
        Edit(new SceneEdit.SetGravity(new(0, 0, -10)));
        var (floor, box) = (Add("box", new(0, 0, -0.1), "fixed", size: 0.1), Add("box", new(0, 0, 0.05), "elastic", new(1, 0, 0)));
        Material(box, 1000, 1e6);
        // 熱が底に残るように、伝わりにくくする。
        Warm(floor, 300, 0.2);
        Warm(box, 300, 0.2);
        using var world = World();
        for (var n = 0; n * world.TimeStep < 3 / 60.0 + 4e-4; n++)
            world.Step();
        var end = world.Look();
        double Gained(Guid id, double mass) => mass * 400 * (end.Bodies[id].Temperature!.Value.Mean - 300);
        var (a, b) = (Gained(box, end.Bodies[box].Mass), Gained(floor, 0.2 * 0.2 * 0.2 * 1000));
        var map = end.Heat!.Bodies[box];
        double Layer(int z) => Enumerable.Range(0, map.X * map.Y).Average(i => map.Kelvin[z * map.X * map.Y + i]) - 300;
        Assert.InRange(a / b, 0.9, 1.1);
        Assert.InRange((a + b) / end.Total.Heat, 0.95, 1.05);
        Assert.True(Layer(0) > 100 * Math.Abs(Layer(map.Z / 2)));
    }

    /// <summary>熱い床に載せた弾性体の箱は、同じ大きさの剛体の箱と同じように温まる。離れている球は温まらない。</summary>
    [Fact]
    public void Elastic_box_on_a_hot_floor_warms_like_a_rigid_one()
    {
        Edit(new SceneEdit.SetGravity(new(0, 0, -10)));
        var floor = Add("box", new(0, 0, -0.1), "fixed", size: 0.1);
        var box = Add("box", new(0, 0, 0.05), "elastic");
        Material(box, 1000, 1e6);
        Warm(floor, 400, 400);
        Warm(box, 300, 400);
        double Mean()
        {
            using var world = World();
            // 熱は 1/60 秒ごとに進むので、同じ回数だけ進んだ後で比べる。
            for (var n = 0; n * world.TimeStep < 0.1 + 4e-4; n++)
                world.Step();
            var end = world.Look();
            return end.Bodies[box].Temperature!.Value.Mean - 300;
        }
        var soft = Mean();
        Edit(new SceneEdit.SetProperty(box, TraitKeys.Dynamics, "model", new PropertyValue.Text("rigid")));
        Assert.InRange(soft / Mean(), 0.95, 1.05);
    }

    /// <summary>熱い箱を冷たい箱に載せると、触れた面を通って同じ温度に近づく。離れていれば変わらない。</summary>
    [Theory]
    [InlineData(0, true)]
    [InlineData(0.02, false)]
    public void Heat_passes_only_between_touching_bodies(double gap, bool expected)
    {
        var (lower, upper) = (Add("box", new(0, 0, 0), "fixed", size: 0.01), Add("box", new(0, 0, 0.02 + gap), "fixed", size: 0.01));
        Warm(lower, 300);
        Warm(upper, 400);
        using var world = World();
        // 熱が全体に広がる時間 L²/α は、4 cm で 1.6 秒。
        for (var n = 0; n * world.TimeStep < 2.5; n++)
            world.Step();
        var (low, high) = (world.Look().Bodies[lower].Temperature!.Value.Mean, world.Look().Bodies[upper].Temperature!.Value.Mean);
        Assert.Equal(700, low + high, 0.01);
        if (expected)
            Assert.InRange(high - low, 0, 5);
        else
            Assert.Equal(100, high - low, 0.001);
    }

    /// <summary>画面に渡す温度の分布は、触れ合う面の温度と、そこからの広がり方の、解析解と合う。</summary>
    [Fact]
    public void Heat_map_follows_the_spread_from_the_contact()
    {
        var (left, right) = (Add("box", new(-0.05, 0, 0), "fixed", size: 0.05), Add("box", new(0.05, 0, 0), "fixed", size: 0.05));
        Material(left, 1000, 1e9);
        Material(right, 1000, 1e9);
        Warm(left, 400);
        Warm(right, 300);
        using var world = World();
        // 熱が 2.4 cm ほど広がった所。箱の奥 10 cm までは届いていない。熱は 1/60 秒ごとに進む。
        const double diffusivity = 400 / (1000.0 * 400), time = 9 / 60.0;
        var steps = (int)Math.Round(time / world.TimeStep);
        Assert.Equal(time, steps * world.TimeStep, 1e-9);
        for (var n = 0; n < steps; n++)
            world.Step();
        var heat = world.Look().Heat!;
        Assert.Equal((300, 400), (heat.Low, heat.High));
        var spread = Math.Sqrt(4 * diffusivity * time);
        foreach (var (id, center) in new[] { (left, -0.05), (right, 0.05) })
        {
            var map = heat.Bodies[id];
            for (var i = 0; i < map.Kelvin.Length; i++)
            {
                var x = center + map.Corner.X + (i % map.X + 0.5) * map.Cell.X;
                Assert.InRange(map.Kelvin[i] - (350 - 50 * Erf(x / spread)), -1, 1);
            }
        }

        static double Erf(double x)
        {
            const int n = 2000;
            return 2 / Math.Sqrt(Math.PI) * Enumerable.Range(0, n).Sum(i => Math.Exp(-Math.Pow((i + 0.5) / n * x, 2))) * x / n;
        }
    }

    /// <summary>
    /// 水に沈めた熱い鉄の球は、水に熱を渡す。渡した熱は水の温まりと一致し、温まった水は、膨張すれば昇り、しなければその場に留まる。
    /// </summary>
    [Fact]
    public void Hot_ball_warms_the_water_and_the_warm_water_rises()
    {
        // 短い時間で差が出るように、水の10倍ほど膨張する液体とする。
        var (still, flowing) = (Cool(0), Cool(3e-3));
        Assert.InRange(still.Error, 0, 1e-3);
        Assert.InRange(flowing.Error, 0, 1e-3);
        Assert.InRange(still.Height, 0.028, 0.032);
        Assert.True(flowing.Height > still.Height + 0.002, $"流れあり {flowing.Height} 流れなし {still.Height}");

        (double Height, double Error) Cool(double expansion)
        {
            scene = Scene.Create();
            Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
            void Wall(Vector3D at, Vector3D size) => Edit(new SceneEdit.SetProperty(Add("box", at, "fixed"), TraitKeys.Shape, "size", new PropertyValue.Vector(size)));
            Wall(new(0, 0, -0.01), new(0.12, 0.12, 0.02));
            foreach (var side in new[] { -1, 1 })
            {
                Wall(new(0.05 * side, 0, 0.05), new(0.02, 0.12, 0.1));
                Wall(new(0, 0.05 * side, 0.05), new(0.08, 0.02, 0.1));
            }
            var ball = Add("sphere", new(0, 0, 0.03), "fixed", size: 0.015);
            Material(ball, 7870, 1e9);
            Warm(ball, 353.15, 80, 450);
            var water = Add("box", new(0, 0, 0.04), "fluid");
            Edit(new SceneEdit.SetProperty(water, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.08, 0.08, 0.08))),
                new SceneEdit.SetProperty(water, TraitKeys.Dynamics, "density", new PropertyValue.Real(998)), new SceneEdit.SetProperty(water, TraitKeys.Dynamics, "expansion", new PropertyValue.Real(expansion)));
            Warm(water, 293.15, 0.6, 4180);
            using var world = new SceneWorld(scene, Accelerator, _ => null, Coarse with { WaterCells = 1500, HeatCells = 500 });
            double Mean(Guid id) => world.Look().Bodies[id].Temperature!.Value.Mean;
            for (var n = 0; n * world.TimeStep < 2.5; n++)
                world.Step();
            Assert.Null(world.Halt);
            var volume = 4 * Math.PI / 3 * Math.Pow(0.015, 3);
            var (lost, gained) = ((353.15 - Mean(ball)) * 7870 * 450 * volume, (Mean(water) - 293.15) * 4180 * world.Look().Bodies[water].Mass);
            var map = world.Look().Heat!.Bodies[water];
            // 温まった分で重みを付けた、水の高さの平均。
            var warm = map.Kelvin.Select((t, k) => (Rise: t - 293.15, Z: map.Corner.Z + (k / (map.X * map.Y) + 0.5) * map.Cell.Z)).Where(c => c.Z < 0.08 && c.Rise > 0.001).ToArray();
            return (warm.Sum(c => c.Rise * c.Z) / warm.Sum(c => c.Rise), Math.Abs(gained / lost - 1));
        }
    }

    /// <summary>箱を組み合わせた水槽の、静かな水は動き出さない。床と壁の継ぎ目に水が残ると、そこで速く流れ続ける。</summary>
    [Fact]
    public void Water_in_a_tank_of_joined_boxes_stays_still()
    {
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        void Wall(Vector3D at, Vector3D size) => Edit(new SceneEdit.SetProperty(Add("box", at, "fixed"), TraitKeys.Shape, "size", new PropertyValue.Vector(size)));
        Wall(new(0, 0, -0.006), new(0.144, 0.048, 0.012));
        foreach (var side in new[] { -1, 1 })
        {
            Wall(new(0.066 * side, 0, 0.03), new(0.012, 0.048, 0.06));
            Wall(new(0, 0.018 * side, 0.03), new(0.12, 0.012, 0.06));
        }
        var water = Add("box", new(0, 0, 0.025), "fluid");
        Edit(new SceneEdit.SetProperty(water, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.12, 0.024, 0.05))));
        using var world = new SceneWorld(scene, Accelerator, _ => null, Coarse with { WaterCells = 12_000 });
        for (var n = 0; n * world.TimeStep < 0.3; n++)
            world.Step();
        var end = world.Look();
        // 平均の速さで 0.1 mm/s 未満。
        Assert.InRange(end.Total.KineticEnergy, 0, 0.5 * end.Bodies[water].Mass * 1e-8);
    }
}
