using System.Diagnostics;
using Grpc.Core;
using SkiaSharp;
using UniPhys.Contracts;
using Status = UniPhys.Contracts.Status;

namespace UniPhys.Api.Tests;

public sealed class ApiTests : IDisposable
{
    private readonly Backend backend = new();
    private readonly CancellationTokenSource timeout = new(TimeSpan.FromSeconds(28));

    public void Dispose()
    {
        timeout.Dispose();
        backend.Dispose();
    }

    private static EditItem MoveTo(string id, double x) => new() { SetTransform = new() { Id = id, Position = new() { X = x } } };

    private async Task<Frame> ReadFrame(Func<Frame, bool> condition)
    {
        using var call = backend.Stream.Frames(new(), cancellationToken: timeout.Token);
        await foreach (var frame in call.ResponseStream.ReadAllAsync(timeout.Token))
            if (condition(frame))
                return frame;
        throw new InvalidOperationException("配信が終わった");
    }

    private static bool Any(Frame frame, Func<SKColor, bool> condition)
    {
        using var image = SKBitmap.Decode(frame.Image.ToByteArray());
        return image.Pixels.Any(condition);
    }

    /// <summary>ハンドルの X 軸の赤。</summary>
    private static bool IsHandle(SKColor c) => c.Red > 170 && c.Green < 110 && c.Blue < 110;

    /// <summary>起動した直後の、何も無いシーンの画面は、黒いだけではなく、グリッドと軸が出る。</summary>
    [Fact]
    public async Task First_frame_of_an_empty_scene_shows_the_grid()
    {
        var frame = await ReadFrame(_ => true);
        Assert.True(Any(frame, c => c.Red > 40));
    }

    /// <summary>「追加」で加えた形は、ほかの物と重ならず、視点が近いほど小さい。元に戻すと消える。</summary>
    [Fact]
    public async Task Added_shapes_do_not_overlap_and_can_be_undone()
    {
        EditItem Sphere(string id, string name) => new() { AddNode = new() { Id = id, Name = name, Traits = { "shape" }, Place = true } };
        var (a, b) = (Guid.NewGuid().ToString(), Guid.NewGuid().ToString());
        Assert.Equal(Status.Applied, (await backend.Edit(false, Sphere(a, "a"))).Status);
        Assert.Equal(Status.Applied, (await backend.Edit(false, Sphere(b, "b"))).Status);
        var nodes = (await backend.Scene.GetSceneAsync(new())).Nodes;
        var (first, second) = (nodes.Single(n => n.Id == a), nodes.Single(n => n.Id == b));
        Assert.Equal(0, first.Position.X);
        Assert.True(second.Position.X >= first.Scale.X);

        Assert.Equal(Status.Applied, (await backend.Scene.UndoAsync(new())).Status);
        Assert.Equal([a], (await backend.Scene.GetSceneAsync(new())).Nodes.Select(n => n.Id));
        Assert.Equal(Status.Applied, (await backend.Scene.UndoAsync(new() { Redo = true })).Status);
        Assert.Equal(2, (await backend.Scene.GetSceneAsync(new())).Nodes.Count);
    }

    /// <summary>「映像を並べる」にしたカメラの映像が、画面と一緒に届き、付いている物と一緒に動く。実行中でも切り替えられる。</summary>
    [Fact]
    public async Task Pictures_from_mounted_cameras_come_with_the_frame()
    {
        await backend.View.SetViewAsync(new() { Width = 64, Height = 48 });
        Assert.Equal(Status.Applied, (await backend.Scene.LoadSceneAsync(new() { Path = Path.Combine(Backend.Scenes, "m2-car.uniphys.json") })).Status);
        var before = await ReadFrame(f => f.Cameras.Count > 0);
        Assert.Equal(["車-前のカメラ", "車-後ろのカメラ"], before.Cameras.Select(c => c.Name));
        using (var image = SKBitmap.Decode(before.Cameras[0].Image.ToByteArray()))
            Assert.Equal((320, 240, 320, 240), (image.Width, image.Height, before.Cameras[0].Width, before.Cameras[0].Height));

        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        await backend.View.SetViewAsync(new() { Selection = (await backend.Scene.GetSceneAsync(new())).Nodes.Single(n => n.Name == "車体の板").Id });
        await backend.Simulation.OperateAsync(new() { Drive = 1, Steer = 1 });
        await ReadFrame(f => f.Time > 0.5 && f.Cameras.Count == 2 && f.Cameras.Zip(before.Cameras).All(c => !c.First.Image.Equals(c.Second.Image)));

        var hide = new EditItem { SetProperty = new() { Id = before.Cameras[0].Id, Trait = "camera", Property = "monitor", Value = new() { Text = "off" } } };
        Assert.Equal(Status.Applied, (await backend.Edit(false, hide)).Status);
        var after = await ReadFrame(f => f.Cameras.Count == 1);
        Assert.Equal(before.Cameras[1].Id, after.Cameras[0].Id);
    }

    [Fact]
    public async Task Selected_frame_rate_is_kept_under_heavy_load()
    {
        await backend.AddShape();
        // CPU では 60fps に間に合わない大きさ。
        await backend.View.SetViewAsync(new() { Width = 1280, Height = 720, Fps = 60 });
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        // 最初の1枚は描画の準備を含むため、負荷に数えない。準備にかかる時間は機械によって違うので、警告が出るまで待ち、その後も fps が変わらないことを見る。
        var end = DateTime.UtcNow.AddSeconds(20);
        var overloaded = false;
        while (DateTime.UtcNow < end && await call.ResponseStream.MoveNext(timeout.Token))
        {
            Assert.Equal(60, call.ResponseStream.Current.Fps);
            if (!overloaded && call.ResponseStream.Current.Overloaded)
                (overloaded, end) = (true, DateTime.UtcNow.AddSeconds(2));
        }
        Assert.True(overloaded);
    }

    [Fact]
    public async Task Schema_is_localized()
    {
        var schema = await backend.Scene.GetSchemaAsync(new());
        var radius = schema.Traits.Single(t => t.Key == "shape").Properties.Single(p => p.Key == "radius");
        Assert.Equal(("半径", "Radius", "m"), (radius.Name.Ja, radius.Name.En, radius.Unit.Symbol));
        Assert.True(radius.HasMin);
        Assert.False(radius.HasMax);
    }

    [Fact]
    public async Task Edited_scene_is_rendered_at_the_requested_size()
    {
        var id = await backend.AddShape();
        await backend.View.SetViewAsync(new() { Width = 200, Height = 120, Selection = id, AmbientLight = true, Surroundings = UniPhys.Contracts.Surroundings.None });
        var revision = (await backend.Scene.GetSceneAsync(new())).Revision;
        var frame = await ReadFrame(f => f.Width == 200 && f.Revision >= revision);

        using var image = SKBitmap.Decode(frame.Image.ToByteArray());
        Assert.Equal((200, 120), (image.Width, image.Height));
        Assert.True(image.GetPixel(100, 60).Green > 60);
        Assert.Contains(image.Pixels, p => p.Green < 20);
    }

    [Fact]
    public async Task Glow_is_set_shown_in_the_scene_and_checked()
    {
        Assert.Equal(Status.Applied, (await backend.View.SetViewAsync(new() { Glow = 1500 })).Status);
        Assert.Equal(Status.Invalid, (await backend.View.SetViewAsync(new() { Glow = 10 })).Status);
        Assert.Equal(1500, (await backend.Scene.GetSceneAsync(new())).Glow);
        await backend.View.SetViewAsync(new() { Glow = 0 });
        Assert.Equal(0, (await backend.Scene.GetSceneAsync(new())).Glow);
    }

    [Fact]
    public async Task Draws_at_the_selected_rate_while_running()
    {
        await backend.View.SetViewAsync(new() { Width = 160, Height = 90, Fps = 60 });
        // 最初の1枚は、描画のプログラムを組み立てる時間がかかるので、描き終わるのを待ってから測る。
        await ReadFrame(f => f.Width == 160);
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        var end = DateTime.UtcNow.AddSeconds(4);
        while (DateTime.UtcNow < end && await call.ResponseStream.MoveNext(timeout.Token)) { }
        // 混んだ環境でも通るよう、下側に幅を持たせる。
        Assert.InRange(call.ResponseStream.Current.ActualFps, 45, 62);
    }

    [Fact]
    public async Task Nothing_is_drawn_while_nothing_changes()
    {
        await backend.View.SetViewAsync(new() { Width = 160, Height = 120 });
        await ReadFrame(f => f.Width == 160);
        // 止まった画面は、しばらくの間だけ光線を足して滑らかにする。その後は描かない。
        await Task.Delay(3000);
        var before = await ReadFrame(_ => true);
        await Task.Delay(500);
        Assert.Equal(before.Number, (await ReadFrame(_ => true)).Number);
    }

    [Fact]
    public async Task Pick_selects_the_object_under_the_pixel()
    {
        var id = await backend.AddShape("box");
        await backend.View.SetViewAsync(new() { Width = 160, Height = 120 });
        var revision = (await backend.Scene.GetSceneAsync(new())).Revision;
        var frame = await ReadFrame(f => f.Width == 160 && f.Revision >= revision);
        Assert.Equal(id, (await backend.View.PickAsync(new() { Frame = frame.Number, X = 80, Y = 60 })).Node);
        Assert.Equal("", (await backend.View.PickAsync(new() { Frame = frame.Number, X = 2, Y = 2 })).Node);
        Assert.Equal(Status.Ignored, (await backend.View.PickAsync(new() { Frame = frame.Number + 1000, X = 80, Y = 60 })).Status);
    }

    [Fact]
    public async Task Gizmo_drag_moves_the_object_and_cancel_restores_it()
    {
        var id = await backend.AddShape();
        await backend.View.SetViewAsync(new() { Width = 200, Height = 200, Selection = id });
        var frame = await ReadFrame(f => f.Width == 200 && Any(f, IsHandle));
        // Z 軸のハンドルは、中心から真上に伸びる。
        var begin = await backend.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Begin, Frame = frame.Number, X = 100, Y = 85 });
        Assert.Equal(Status.Applied, begin.Status);
        await backend.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Move, X = 100, Y = 60 });
        var moved = (await backend.Scene.GetSceneAsync(new())).Nodes[0].Position;
        Assert.True(moved.Z > 0.3 && Math.Abs(moved.X) < 1e-9, moved.ToString());
        await backend.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Cancel });
        Assert.Equal(0, (await backend.Scene.GetSceneAsync(new())).Nodes[0].Position.Z);
        Assert.Equal(Status.Ignored, (await backend.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Begin, Frame = frame.Number, X = 3, Y = 3 })).Status);
    }

    [Fact]
    public async Task Paused_edit_needs_consent_to_reset()
    {
        var id = await backend.AddShape();
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        Assert.Equal(Status.NotEditable, (await backend.Edit(true, MoveTo(id, 1))).Status);
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Pause });
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Step });
        Assert.Equal(Status.ResetRequired, (await backend.Edit(false, MoveTo(id, 1))).Status);
        Assert.Equal(Status.Applied, (await backend.Edit(true, MoveTo(id, 1))).Status);

        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        Assert.True(await call.ResponseStream.MoveNext(timeout.Token));
        Assert.Equal((RunStateData.RunStopped, 0L), (call.ResponseStream.Current.State, call.ResponseStream.Current.Step));
    }

    private Task<Result> Control(ControlRequest.Types.Action action) => backend.Simulation.ControlAsync(new() { Action = action }).ResponseAsync;

    private async Task<StatusData> ReadStatus(Func<StatusData, bool> condition)
    {
        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        await foreach (var status in call.ResponseStream.ReadAllAsync(timeout.Token))
            if (condition(status))
                return status;
        throw new InvalidOperationException("配信が終わった");
    }

    private async Task<string> AddBall(string model, double x, double speed)
    {
        var id = await backend.AddShape();
        EditItem Set(string trait, string property, Value value) => new() { SetProperty = new() { Id = id, Trait = trait, Property = property, Value = value } };
        var result = await backend.Edit(false, MoveTo(id, x), new EditItem { AddTrait = new() { Id = id, Trait = "dynamics" } }, Set("shape", "radius", new() { Real = 0.1 }),
            Set("dynamics", "model", new() { Text = model }), Set("dynamics", "restitution", new() { Real = 1 }), Set("dynamics", "velocity", new() { Vector = new() { X = speed } }));
        Assert.Equal(Status.Applied, result.Status);
        return id;
    }

    [Fact]
    public async Task Replay_plays_back_the_record_without_advancing_and_stops_at_its_end()
    {
        var id = await AddBall("rigid", -0.3, 1);
        await backend.View.SetViewAsync(new() { Width = 160, Height = 90, Selection = id });
        await Control(ControlRequest.Types.Action.Play);
        await ReadStatus(s => s.Time > 0.5);
        await Control(ControlRequest.Types.Action.Pause);
        var paused = await ReadStatus(s => s.State == RunStateData.RunPaused);

        await backend.View.SetViewAsync(new() { Replay = true });
        var replaying = await ReadStatus(s => s.Replaying && s.HasViewTime);
        Assert.True(replaying.ViewTime < paused.Time);
        var ended = await ReadStatus(s => !s.Replaying);
        Assert.False(ended.HasViewTime);
        Assert.Equal(paused.Step, ended.Step);

        // 時刻を指定すると、見返すのをやめる。
        await backend.View.SetViewAsync(new() { Replay = true });
        await ReadStatus(s => s.Replaying);
        await backend.View.SetViewAsync(new() { ViewTime = 0.1 });
        var chosen = await ReadStatus(s => !s.Replaying && s.HasViewTime);
        Assert.Equal(0.1, chosen.ViewTime, 6);
    }

    [Fact]
    public async Task Playing_moves_objects_and_reset_puts_them_back()
    {
        var id = await AddBall("rigid", -0.3, 2);
        await AddBall("rigid", 0.3, 0);
        await backend.View.SetViewAsync(new() { Width = 160, Height = 90, Selection = id });
        var before = await ReadStatus(s => s.Selection == id);
        Assert.Null(before.Physics);

        Assert.Equal(Status.Applied, (await Control(ControlRequest.Types.Action.Play)).Status);
        // 0.2 秒でぶつかり、同じ質量なので、当たった側はほぼ止まる。
        var after = await ReadStatus(s => s.Time > 0.4);
        Assert.Equal(before.SelectionState.Count, after.SelectionState.Count);
        Assert.InRange(after.SelectionState.Single(i => i.Name.En == "Position (world)").Values[0], 0.05, 0.15);
        Assert.InRange(after.SelectionState.Single(i => i.Name.En == "Velocity").Values[0], -0.1, 0.1);
        Assert.InRange(after.Physics.EnergyError, -0.01, 0.01);
        Assert.InRange(after.Physics.MomentumError, 0, 1e-6);
        // 保存する設定は、時刻0のままである。
        Assert.Equal(-0.3, (await backend.Scene.GetSceneAsync(new())).Nodes.Single(n => n.Id == id).Position.X);

        await Control(ControlRequest.Types.Action.Reset);
        var reset = await ReadStatus(s => s.State == RunStateData.RunStopped);
        Assert.Equal((-0.3, 0.0), (reset.SelectionState[0].Values[0], reset.Time));
        Assert.Null(reset.Physics);
    }

    /// <summary>他の物体があるシーンで、落ちる速さが弾性波よりずっと速くなると、近づいたことを見落とすおそれがあるので止まる。止まる時刻と位置は、描画の速さによらない。</summary>
    [Fact]
    public async Task Too_fast_motion_halts_at_the_same_state_at_any_frame_rate()
    {
        var id = await AddBall("elastic", 0, 0);
        await AddBall("elastic", 5, 0);
        await backend.Edit(false, new EditItem { SetGravity = new() { Z = -1e5 } });
        var ends = new List<(long, double, long)>();
        foreach (var fps in (int[])[15, 60])
        {
            await backend.View.SetViewAsync(new() { Width = 160, Height = 90, Fps = fps, Selection = id });
            await Control(ControlRequest.Types.Action.Play);
            var end = await ReadStatus(s => s.Halt is not null);
            Assert.Equal(RunStateData.RunPaused, end.State);
            ends.Add((end.Step, end.SelectionState[0].Values[0], end.Physics.Cells));
            Assert.Equal(end.Halt.Ja, (await Control(ControlRequest.Types.Action.Play)).Message.Ja);
            await Control(ControlRequest.Types.Action.Reset);
            Assert.Null((await ReadStatus(s => s.State == RunStateData.RunStopped)).Halt);
        }
        Assert.Equal(ends[0], ends[1]);
    }

    private static string SceneFolder()
    {
        var root = AppContext.BaseDirectory;
        while (!File.Exists(Path.Combine(root, "UniPhys.slnx")))
            root = Path.GetDirectoryName(root)!;
        return Path.Combine(root, "scenes");
    }

    public static TheoryData<string> DemoScenes() => [.. Directory.GetFiles(SceneFolder(), "*.uniphys.json")];

    [Theory]
    [MemberData(nameof(DemoScenes))]
    public async Task Demo_scenes_open_and_run(string path)
    {
        // 開いて動くことを確かめる試験なので、画面は小さくする。大きい画面では、描画の時間が大半を占める。
        await backend.View.SetViewAsync(new() { Width = 64, Height = 48 });
        Assert.Null((await backend.Scene.LoadSceneAsync(new() { Path = path })).Message);
        var play = await Control(ControlRequest.Types.Action.Play);
        Assert.True(play.Status == Status.Applied, play.Message?.Ja);
        // 学んだ動きを持つ体のあるシーンは、再生すると時刻は進めず、体が自分で動く。
        var status = await ReadStatus(s => (s.Step >= 5 && s.Physics is not null) || s.Learning is { Autonomous: true } l && (l.AutonomyError.Length > 0 || l.Check is { Time: > 0 } || s.Time > 0));
        Assert.Null(status.Halt);
        if (status.Learning is { Autonomous: true } moving)
        {
            Assert.Empty(moving.AutonomyError);
            await Control(ControlRequest.Types.Action.Reset);
        }
    }

    [Fact]
    public void Speed_is_measured_for_a_demo()
    {
        using var devices = new UniPhys.Compute.ComputeDevices(cpuOnly: true);
        var lines = new List<string>();
        UniPhys.Backend.SpeedTest.Run(devices, Backend.Scenes, "ck-collide", lines.Add);
        var cells = Assert.Single(lines, l => l.StartsWith("| ck-collide |", StringComparison.Ordinal)).Split('|', StringSplitOptions.TrimEntries | StringSplitOptions.RemoveEmptyEntries);
        Assert.Equal(7, cells.Length);
        Assert.All(cells[3..], c => Assert.True(double.Parse(c, System.Globalization.CultureInfo.InvariantCulture) > 0));
        // 内訳は、物理と描画の1行ずつ。描画はカーネルで計算する。
        var drawing = Assert.Single(lines, l => l.StartsWith("| 描画 | ck-collide |", StringComparison.Ordinal)).Split('|', StringSplitOptions.TrimEntries | StringSplitOptions.RemoveEmptyEntries);
        Assert.True(double.Parse(drawing[5], System.Globalization.CultureInfo.InvariantCulture) >= 1);
        Assert.Contains("RayTracer.", drawing[6]);
        Assert.Single(lines, l => l.StartsWith("| 物理 | ck-collide |", StringComparison.Ordinal));
    }

    [Fact]
    public void Speed_of_many_worlds_is_measured_and_other_physics_is_named()
    {
        using var devices = new UniPhys.Compute.ComputeDevices(cpuOnly: true);
        var lines = new List<string>();
        UniPhys.Backend.SpeedTest.RunMany(devices, Backend.Scenes, "m2-quadruped", lines.Add, 0.3, 4);
        var rows = lines.Where(l => l.StartsWith("| m2-quadruped |", StringComparison.Ordinal)).Select(l => l.Split('|', StringSplitOptions.TrimEntries | StringSplitOptions.RemoveEmptyEntries)).ToArray();
        Assert.Equal(["1", "4"], rows.Select(r => r[1]));
        Assert.All(rows, r => Assert.All(r[2..], c => Assert.True(double.Parse(c, System.Globalization.CultureInfo.InvariantCulture) >= 0)));
        UniPhys.Backend.SpeedTest.RunMany(devices, Backend.Scenes, "m4-gas", lines.Add, 0.3, 4);
        Assert.Contains("対象外", lines[^1]);
    }

    [Fact]
    public void Quick_measurement_covers_every_kind_of_computation_in_the_samples()
    {
        var folder = SceneFolder();
        var all = UniPhys.Backend.Measurement.Files(folder, "", false);
        var quick = UniPhys.Backend.Measurement.Files(folder, "", true);
        Assert.True(quick.Count < all.Count / 2);
        Assert.Subset(Kinds(all), Kinds(quick));
        Assert.Subset(Kinds(quick), Kinds(all));

        static HashSet<string> Kinds(IEnumerable<string> files)
        {
            var found = new HashSet<string>();
            foreach (var file in files)
            {
                var scene = UniPhys.Core.SceneSerializer.Load(file, out _);
                if (UniPhys.Physics.Continuum.AntennaWorld.Fits(scene)) found.Add("antenna");
                else if (UniPhys.Physics.Continuum.RadioWorld.Fits(scene)) found.Add("radio");
                if (UniPhys.Physics.Continuum.ChargeWorld.Fits(scene)) found.Add("particle");
                var here = new HashSet<string>();
                foreach (var node in scene.Nodes.Values.OfType<UniPhys.Core.SceneObject>())
                {
                    foreach (var key in new[] { "joint", "heat", "gas", "electromagnetism", "presence", "lifetime", "motion" })
                        if (node.Trait(key) is not null) here.Add(key);
                    if (node.Trait("dynamics")?.Text("model") is { Length: > 0 } model) here.Add(model);
                }
                found.UnionWith(here);
                // 一緒に解く組み合わせも、代表に入れる。
                foreach (var (a, b) in new[] { ("fluid", "gas"), ("fluid", "heat"), ("fluid", "elastic"), ("elastic", "gas"), ("elastic", "heat") })
                    if (here.Contains(a) && here.Contains(b)) found.Add($"{a}+{b}");
            }
            return found;
        }
    }

    [Fact]
    public void Quick_measurement_stops_at_the_total_limit_and_reports_what_was_skipped()
    {
        var output = Path.Combine(Path.GetTempPath(), "uniphys-measure-test-" + Guid.NewGuid().ToString("N"), "now");
        try
        {
            UniPhys.Backend.Measurement.Run(SceneFolder(), "", output, cpuOnly: true, DateTimeOffset.UtcNow - UniPhys.Backend.Measurement.QuickTotal);
            var report = File.ReadAllText(Path.Combine(output, "report.html"));
            Assert.Contains("10 分の上限で、測れなかったシーン", report);
            Assert.Contains("m2-car", report);
        }
        finally
        {
            Directory.Delete(Path.GetDirectoryName(output)!, true);
        }
    }

    [Fact]
    public void Measurement_compares_two_devices_and_reports_the_change_from_before()
    {
        var id = Guid.NewGuid();
        UniPhys.Core.WorldView View(double x, double kinetic) => new(
            System.Collections.Immutable.ImmutableDictionary<Guid, UniPhys.Core.Pose>.Empty.Add(id, new(new(x, 0, 0), UniPhys.Core.QuaternionD.Identity)),
            System.Collections.Immutable.ImmutableDictionary<Guid, UniPhys.Core.BodyReport>.Empty, new(kinetic, 0, 0, 0, 0, 0, 0));
        var agreement = UniPhys.Backend.Measurement.Compare(60, View(1, 2), View(1.002, 2.01));
        Assert.Equal(0.002, agreement.Position!.Value, 1e-12);
        Assert.Equal(0.005, agreement.Energy!.Value, 1e-12);
        Assert.Null(agreement.Problem);
        Assert.NotNull(UniPhys.Backend.Measurement.Compare(60, View(1, 2), View(double.NaN, 2)).Problem);

        // 水面のように、並列に作る表面は、同じ形でも点の並ぶ順がデバイスで変わる。順番の違いは、差に数えない。
        UniPhys.Core.WorldView Surface(params double[] x) => View(1, 2) with
        {
            Surfaces = System.Collections.Immutable.ImmutableDictionary<Guid, UniPhys.Core.Surface>.Empty.Add(id,
                new(new([], [], 0), [.. x.Select(v => new UniPhys.Core.Vector3D(v, 0, 0))])),
        };
        Assert.Equal(0, UniPhys.Backend.Measurement.Compare(60, Surface(0, 1, 2), Surface(2, 0, 1)).Position!.Value, 1e-12);
        Assert.Equal(0.25, UniPhys.Backend.Measurement.Compare(60, Surface(0, 1, 2), Surface(2.25, 0, 1)).Position!.Value, 1e-12);

        UniPhys.Backend.Measurement.Result Run(double step) => new("2026-01-01 00:00", "abc", "gpu", "pc", "", 1,
            [new("scene", new(1, step, 0.01, 1, 0.1), Agreement: agreement)]);
        var page = UniPhys.Backend.MeasurementPage.Make(Run(0.001), [Run(0.002)]);
        Assert.Contains("前回 -50%", page);
        Assert.Contains("違いが大きいもの 1", page);
    }

    [Fact]
    public async Task Overlapping_objects_are_refused_with_the_reason()
    {
        await AddBall("rigid", 0, 0);
        await AddBall("rigid", 0.1, 0);
        var result = await Control(ControlRequest.Types.Action.Play);
        Assert.Equal(Status.Invalid, result.Status);
        Assert.NotEmpty(result.Message.Ja);
        Assert.Equal(RunStateData.RunStopped, (await ReadStatus(_ => true)).State);
    }

    [Fact]
    public async Task Running_time_follows_the_wall_clock_and_time_scale()
    {
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.TimeScale, TimeScale = 2 });
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        // 再生の準備にかかる時間を除くため、動き出してからの進みを測る。
        var first = await ReadStatus(s => s.Time > 0);
        var clock = Stopwatch.StartNew();
        await Task.Delay(1500);
        var last = await ReadStatus(_ => true);
        // 混んだ環境でも通るよう、幅を持たせる。
        Assert.InRange((last.Time - first.Time) / clock.Elapsed.TotalSeconds, 1, 3);
    }

    [Fact]
    public async Task Free_camera_moves_only_when_active()
    {
        var id = Guid.NewGuid().ToString();
        await backend.Edit(false, new EditItem { AddNode = new() { Id = id, Name = "カメラ", Traits = { "camera" } } });
        Assert.Equal(Status.Applied, (await backend.View.MoveCameraAsync(new() { Kind = CameraInput.Types.Kind.Orbit, Dx = 10 })).Status);
        await backend.View.SetViewAsync(new() { ActiveCamera = id });
        Assert.Equal(Status.Ignored, (await backend.View.MoveCameraAsync(new() { Kind = CameraInput.Types.Kind.Orbit, Dx = 10 })).Status);
    }

    /// <summary>初めの視点は、新しいシーンの視点か、最後に保存した時の視点。実行中でも戻り、時刻と補助線は変わらない。</summary>
    [Fact]
    public async Task Home_returns_to_the_view_of_the_saved_scene()
    {
        var folder = Directory.CreateTempSubdirectory();
        try
        {
            var id = Guid.NewGuid().ToString();
            await backend.Edit(false, new EditItem { AddNode = new() { Id = id, Name = "カメラ", Traits = { "camera" } } });
            async Task Move(CameraInput.Types.Kind kind, double dx = 0) => Assert.Equal(Status.Applied, (await backend.View.MoveCameraAsync(new() { Kind = kind, Dx = dx })).Status);
            async Task<CameraKey> Camera() => await backend.Output.GetCameraAsync(new());
            async Task<string> Active() => (await backend.Scene.GetSceneAsync(new())).ActiveCamera;
            var first = await Camera();
            await Move(CameraInput.Types.Kind.Orbit, 50);
            await Move(CameraInput.Types.Kind.Pan, 30);
            await Move(CameraInput.Types.Kind.Zoom, 3);
            Assert.NotEqual(first, await Camera());
            await backend.View.SetViewAsync(new() { ActiveCamera = id, ShowGrid = false });
            await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
            await Move(CameraInput.Types.Kind.Home);
            Assert.Equal((first, ""), (await Camera(), await Active()));
            Assert.False((await backend.Scene.GetSceneAsync(new())).ShowGrid);
            await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Reset });

            await Move(CameraInput.Types.Kind.Orbit, 50);
            var second = await Camera();
            await backend.View.SetViewAsync(new() { ActiveCamera = id });
            await backend.Scene.SaveSceneAsync(new() { Path = Path.Combine(folder.FullName, "a") });
            await backend.View.SetViewAsync(new() { ActiveCamera = "" });
            await Move(CameraInput.Types.Kind.Orbit, 50);
            await Move(CameraInput.Types.Kind.Home);
            Assert.Equal((second, id), (await Camera(), await Active()));
            // 保存した時のカメラを消した後は、自由カメラに戻る。
            await backend.Edit(false, new EditItem { Delete = new() { Ids = { id } } });
            await Move(CameraInput.Types.Kind.Home);
            Assert.Equal("", await Active());
        }
        finally
        {
            folder.Delete(true);
        }
    }

    /// <summary>グループから作ったメッシュは一覧に並び、何個でも置けて、再生できる。</summary>
    [Fact]
    public async Task Meshes_made_from_a_group_are_listed_placed_and_run()
    {
        string group = Guid.NewGuid().ToString(), left = Guid.NewGuid().ToString(), right = Guid.NewGuid().ToString();
        EditItem Ball(string id) => new() { AddNode = new() { Id = id, Name = "球", Parent = group, Traits = { "shape", "dynamics" } } };
        Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { AddNode = new() { Id = group, Name = "ダンベル", IsGroup = true } },
            Ball(left), Ball(right), MoveTo(right, 1.5), new EditItem { SetCode = new() { Id = group, Name = "Dumbbell" } })).Status);
        var made = await backend.Scene.MakeMeshAsync(new() { Id = group, Kind = MeshKind.MeshHull, Name = "包み", BaseRevision = (await backend.Scene.GetSceneAsync(new())).Revision });
        Assert.Equal(Status.Applied, made.Status);
        var mesh = Assert.Single((await backend.Scene.GetSceneAsync(new())).Meshes);
        Assert.Equal(("包み", "DumbbellHull"), (mesh.Name, mesh.Code));
        for (var i = 0; i < 2; i++)
            Assert.Equal(Status.Applied, (await backend.Scene.PlaceMeshAsync(new() { Mesh = mesh.Id, Id = Guid.NewGuid().ToString(), BaseRevision = (await backend.Scene.GetSceneAsync(new())).Revision })).Status);
        var scene = await backend.Scene.GetSceneAsync(new());
        Assert.Equal(["DumbbellHull", "DumbbellHull2"], scene.Nodes.Where(n => n.Name.StartsWith("包み", StringComparison.Ordinal)).Select(n => n.Code));
        Assert.Equal(Status.Applied, (await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Step })).Status);
    }

    [Fact]
    public async Task Saved_groups_and_hulls_are_added_to_another_scene_and_run()
    {
        var folder = Directory.CreateTempSubdirectory();
        try
        {
            string group = Guid.NewGuid().ToString(), left = Guid.NewGuid().ToString(), right = Guid.NewGuid().ToString();
            EditItem Ball(string id) => new() { AddNode = new() { Id = id, Name = "球", Parent = group, Traits = { "shape", "dynamics" } } };
            Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { AddNode = new() { Id = group, Name = "ダンベル", IsGroup = true } },
                Ball(left), Ball(right), MoveTo(right, 1.5), new EditItem { SetUnified = new() { Id = group, Value = true } })).Status);
            string saved = Path.Combine(folder.FullName, "ダンベル"), hull = Path.Combine(folder.FullName, "包.obj");
            Assert.Equal(Status.Applied, (await backend.Scene.SaveGroupAsync(new() { Id = group, Path = saved })).Status);
            Assert.Equal(Status.Applied, (await backend.Scene.SaveHullAsync(new() { Id = group, Path = hull })).Status);
            Assert.Equal(Status.Invalid, (await backend.Scene.SaveGroupAsync(new() { Id = left, Path = saved })).Status);
            Assert.Equal(["ダンベル.uniphys-group.json", "包.obj"], folder.GetFiles().Select(f => f.Name).Order(StringComparer.Ordinal));

            await backend.Scene.NewSceneAsync(new());
            async Task<Result> Insert(string id, bool reset) => await backend.Scene.InsertGroupAsync(new() { Path = saved + ".uniphys-group.json", Id = id, BaseRevision = (await backend.Scene.GetSceneAsync(new())).Revision, AllowReset = reset });
            for (var i = 0; i < 3; i++)
                Assert.Equal(Status.Applied, (await Insert(Guid.NewGuid().ToString(), false)).Status);
            var wrapped = Guid.NewGuid().ToString();
            Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { AddNode = new() { Id = wrapped, Name = "包", Traits = { "shape", "dynamics" } } },
                new EditItem { SetProperty = new() { Id = wrapped, Trait = "shape", Property = "file", Value = new() { Text = hull } } },
                new EditItem { SetProperty = new() { Id = wrapped, Trait = "shape", Property = "kind", Value = new() { Text = "mesh" } } },
                new EditItem { SetTransform = new() { Id = wrapped, Position = new() { Z = 5 } } })).Status);
            await backend.View.SetViewAsync(new() { Selection = wrapped });

            // 並べて置いたので、重なっていると言われずに動き始める。
            var step = await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Step });
            Assert.True(step.Status == Status.Applied, step.Message?.Ja);
            using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
            Assert.True(await call.ResponseStream.MoveNext(timeout.Token));
            var mass = call.ResponseStream.Current.SelectionState.Single(i => i.Name.En == "Mass").Values.Single();
            Assert.Equal(1000 * (Math.PI * 0.25 * 1.5 + Math.PI / 6), mass, 0.03 * mass);

            Assert.Equal(Status.ResetRequired, (await Insert(Guid.NewGuid().ToString(), false)).Status);
            Assert.Equal(Status.Applied, (await Insert(Guid.NewGuid().ToString(), true)).Status);
            Assert.Equal(4 * 3 + 1, (await backend.Scene.GetSceneAsync(new())).Nodes.Count);
        }
        finally
        {
            folder.Delete(true);
        }
    }

    /// <summary>フィックスすると、数値でもハンドルでも、つないだ物が一緒に動き、取り消すと全部が元に戻る。</summary>
    [Fact]
    public async Task Fixed_joints_move_joined_objects_together()
    {
        string post = Guid.NewGuid().ToString(), arm = Guid.NewGuid().ToString();
        EditItem Set(string id, string trait, string property, Value value) => new() { SetProperty = new() { Id = id, Trait = trait, Property = property, Value = value } };
        EditItem Box(string id) => new() { AddNode = new() { Id = id, Name = "箱", Traits = { "shape", "dynamics" } } };
        await backend.Edit(false, Box(post), Set(post, "shape", "kind", new() { Text = "box" }), Set(post, "dynamics", "density", new() { Real = 5000 }), Box(arm), Set(arm, "shape", "kind", new() { Text = "box" }), MoveTo(arm, 1));
        async Task<NodeData> Node(string id) => (await backend.Scene.GetSceneAsync(new())).Nodes.Single(n => n.Id == id);
        EditItem Fix(string id, bool value) => new() { FixJoints = new() { Ids = { id }, Value = value } };
        Assert.Contains("関節がありません", (await backend.Edit(false, Fix(arm, true))).Message.Ja);
        var made = await backend.Scene.ConnectAsync(new() { Ids = { arm, post }, Kind = "hinge", Name = "関節", BaseRevision = (await backend.Scene.GetSceneAsync(new())).Revision });
        var joint = Assert.Single(made.Joints);
        Assert.Equal(Status.Applied, (await backend.Edit(false, Fix(arm, true), Set(joint, "joint", "turnRange", new() { Text = "limited" }))).Status);

        EditItem Turn(string id, double y) => new() { SetTransform = new() { Id = id, Euler = new() { Y = y } } };
        await backend.Edit(false, Turn(arm, 1.2));
        var bent = await Node(arm);
        Assert.Equal((0.5 + 0.5 * Math.Cos(Math.PI / 4), Math.PI / 4), (bent.Position.X, bent.Euler.Y), (a, b) => Math.Abs(a.Item1 - b.Item1) + Math.Abs(a.Item2 - b.Item2) < 1e-3);
        await backend.Edit(false, MoveTo(post, 2));
        Assert.Equal(bent.Position.X + 2, (await Node(arm)).Position.X, 1e-9);
        await backend.Edit(false, MoveTo(post, 0));

        // 支えの箱のハンドルを引く。
        var before = (await backend.Scene.GetSceneAsync(new())).Nodes;
        await backend.View.SetViewAsync(new() { Width = 200, Height = 200, Selection = post });
        var frame = await ReadFrame(f => f.Width == 200 && Any(f, IsHandle));
        for (var y = 85; ; y--)
        {
            Assert.True(y > 20);
            if ((await backend.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Begin, Frame = frame.Number, X = 100, Y = y })).Status == Status.Applied)
                break;
        }
        await backend.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Move, X = 100, Y = 40 });
        var (movedPost, movedArm) = (await Node(post), await Node(arm));
        Assert.True(movedPost.Position.Z > 0.2);
        Assert.Equal(before.Single(n => n.Id == arm).Position.Z + movedPost.Position.Z, movedArm.Position.Z, 1e-9);
        await backend.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Cancel });
        Assert.Equal(before, (await backend.Scene.GetSceneAsync(new())).Nodes);

        await backend.Edit(false, Fix(joint, false), MoveTo(arm, 5));
        Assert.Equal(before.Single(n => n.Id == post), await Node(post));
    }

    [Fact]
    public async Task Objects_are_joined_in_one_call_and_swing()
    {
        string bar = Guid.NewGuid().ToString(), arm = Guid.NewGuid().ToString();
        EditItem Set(string id, string trait, string property, Value value) => new() { SetProperty = new() { Id = id, Trait = trait, Property = property, Value = value } };
        EditItem Box(string id) => new() { AddNode = new() { Id = id, Name = "棒", Traits = { "shape", "dynamics" } } };
        await backend.Edit(false, Box(bar), Set(bar, "shape", "kind", new() { Text = "box" }), Set(bar, "dynamics", "model", new() { Text = "fixed" }),
            Box(arm), Set(arm, "shape", "kind", new() { Text = "box" }), MoveTo(arm, 1), new EditItem { SetGravity = new() { Z = -9.8 } });
        async Task<ConnectResult> Connect(params string[] ids) => await backend.Scene.ConnectAsync(new() { Ids = { ids }, Kind = "hinge", Name = "関節", BaseRevision = (await backend.Scene.GetSceneAsync(new())).Revision });
        var made = await Connect(arm);
        Assert.True(made.Result.Status == Status.Applied, made.Result.Message?.Ja);
        var joint = Assert.Single(made.Joints);
        var node = (await backend.Scene.GetSceneAsync(new())).Nodes.Single(n => n.Id == joint);
        Assert.Equal(("関節01", 0.5), (node.Name, Math.Round(node.Position.X, 2)));
        Assert.Contains("ありません", (await Connect(arm)).Result.Message.Ja);
        Assert.Equal(Status.Invalid, (await Connect(arm, bar)).Result.Status);

        await backend.View.SetViewAsync(new() { Selection = joint });
        var play = await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        Assert.True(play.Status == Status.Applied, play.Message?.Ja);
        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        while (await call.ResponseStream.MoveNext(timeout.Token) && call.ResponseStream.Current is var now)
        {
            Assert.Null(now.Halt);
            if (now.SelectionState.SingleOrDefault(i => i.Name.Ja == "回った角度") is { Values.Count: 1 } turned && Math.Abs(turned.Values[0]) > 0.3)
                return;
        }
    }

    [Fact]
    public async Task Width_of_the_joins_is_chosen_when_saving()
    {
        var folder = Directory.CreateTempSubdirectory();
        try
        {
            string group = Guid.NewGuid().ToString(), other = Guid.NewGuid().ToString();
            EditItem[] Box(string id) => [new() { AddNode = new() { Id = id, Name = "箱", Parent = group, Traits = { "shape" } } }, new() { SetProperty = new() { Id = id, Trait = "shape", Property = "kind", Value = new() { Text = "box" } } }];
            await backend.Edit(false, [new EditItem { AddNode = new() { Id = group, Name = "組", IsGroup = true } }, .. Box(Guid.NewGuid().ToString()), .. Box(other), MoveTo(other, 1.6)]);
            async Task<double> Volume(JoinWidth width)
            {
                var path = Path.Combine(folder.FullName, $"{width}.stl");
                Assert.Equal(Status.Applied, (await backend.Scene.SaveJoinedAsync(new() { Id = group, Path = path, Width = width })).Status);
                return Core.MeshFile.Load(path).Fill().Volume;
            }
            var (thin, normal, thick) = (await Volume(JoinWidth.Thin), await Volume(JoinWidth.Normal), await Volume(JoinWidth.Thick));
            // 2つを包む凸包の体積は 2.6。
            Assert.True(2 < thin && 1.005 * thin < normal && 1.005 * normal < thick && thick < 2.6, $"{thin} {normal} {thick}");
        }
        finally
        {
            folder.Delete(true);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public async Task Jointed_group_is_meshed_part_by_part_and_moves_in_another_scene(bool hull)
    {
        var folder = Directory.CreateTempSubdirectory();
        try
        {
            string group = Guid.NewGuid().ToString(), bar = Guid.NewGuid().ToString(), arm = Guid.NewGuid().ToString();
            EditItem Set(string id, string trait, string property, Value value) => new() { SetProperty = new() { Id = id, Trait = trait, Property = property, Value = value } };
            // 同じ名前の部品も、別のファイルになる。
            EditItem Box(string id) => new() { AddNode = new() { Id = id, Name = "棒", Parent = group, Traits = { "shape", "dynamics" } } };
            await backend.Edit(false, new EditItem { AddNode = new() { Id = group, Name = "腕", IsGroup = true } }, Box(bar), Set(bar, "shape", "kind", new() { Text = "box" }), Set(bar, "dynamics", "model", new() { Text = "fixed" }),
                Box(arm), Set(arm, "shape", "kind", new() { Text = "box" }), MoveTo(arm, 1));
            var made = await backend.Scene.ConnectAsync(new() { Ids = { group }, Kind = "hinge", Name = "関節", BaseRevision = (await backend.Scene.GetSceneAsync(new())).Revision });
            Assert.Single(made.Joints);
            var request = new SaveNodeRequest { Id = group, Path = Path.Combine(folder.FullName, "腕.stl") };
            async Task<Result> Save() => hull ? await backend.Scene.SaveHullAsync(request) : await backend.Scene.SaveOutlineAsync(request);
            var saved = await Save();
            Assert.Equal((Status.Applied, "腕"), (saved.Status, saved.GroupFile));
            // 前に保存した物は、黙って書き換えない。
            Assert.Equal("腕 2", (await Save()).GroupFile);
            Assert.Equal(["棒 2.stl", "棒.stl"], Directory.GetFiles(Path.Combine(folder.FullName, "腕.parts")).Select(Path.GetFileName).Order(StringComparer.Ordinal));

            // なめらかにつなぐ時は、関節があっても1つのメッシュになる。
            var joined = await backend.Scene.SaveJoinedAsync(new() { Id = group, Path = Path.Combine(folder.FullName, "つなぎ") });
            Assert.Equal((Status.Applied, ""), (joined.Status, joined.GroupFile));
            Assert.Equal(2, Core.MeshFile.Load(Path.Combine(folder.FullName, "つなぎ.stl")).Fill().Volume, 1);

            await backend.Scene.NewSceneAsync(new());
            var inserted = await backend.Scene.InsertGroupAsync(new() { Path = Path.Combine(folder.FullName, "腕.uniphys-group.json"), Id = Guid.NewGuid().ToString(), BaseRevision = (await backend.Scene.GetSceneAsync(new())).Revision });
            Assert.True(inserted.Status == Status.Applied, inserted.Message?.Ja);
            await backend.Edit(false, new EditItem { SetGravity = new() { Z = -9.8 } });
            var nodes = (await backend.Scene.GetSceneAsync(new())).Nodes;
            Assert.Equal(4, nodes.Count);
            await backend.View.SetViewAsync(new() { Selection = nodes.Single(n => n.Name == "関節01").Id });
            var play = await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
            Assert.True(play.Status == Status.Applied, play.Message?.Ja);
            using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
            while (await call.ResponseStream.MoveNext(timeout.Token) && call.ResponseStream.Current is var now)
            {
                Assert.Null(now.Halt);
                if (now.SelectionState.SingleOrDefault(i => i.Name.Ja == "回った角度") is { Values.Count: 1 } turned && Math.Abs(turned.Values[0]) > 0.3)
                    return;
            }
        }
        finally
        {
            folder.Delete(true);
        }
    }

    [Fact]
    public async Task A_ball_falls_through_the_hole_of_a_saved_outline()
    {
        var file = Path.Combine(Path.GetTempPath(), $"{Guid.NewGuid():N}.stl");
        try
        {
            string group = Guid.NewGuid().ToString(), torus = Guid.NewGuid().ToString(), ring = Guid.NewGuid().ToString(), ball = Guid.NewGuid().ToString();
            EditItem Set(string id, string trait, string property, Value value) => new() { SetProperty = new() { Id = id, Trait = trait, Property = property, Value = value } };
            EditItem Body(string id, string parent) => new() { AddNode = new() { Id = id, Name = "物体", Parent = parent, Traits = { "shape", "dynamics" } } };
            Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { AddNode = new() { Id = group, Name = "輪", IsGroup = true } }, Body(torus, group),
                Set(torus, "shape", "kind", new() { Text = "torus" }), Set(torus, "shape", "majorRadius", new() { Real = 0.8 }))).Status);
            Assert.Equal(Status.Applied, (await backend.Scene.SaveOutlineAsync(new() { Id = group, Path = file })).Status);

            await backend.Scene.NewSceneAsync(new());
            Assert.Equal(Status.Applied, (await backend.Edit(false, Body(ring, ""), Set(ring, "shape", "file", new() { Text = file }), Set(ring, "shape", "kind", new() { Text = "mesh" }), Set(ring, "dynamics", "model", new() { Text = "fixed" }),
                Body(ball, ""), Set(ball, "shape", "radius", new() { Real = 0.3 }), Set(ball, "dynamics", "model", new() { Text = "rigid" }),
                new EditItem { SetTransform = new() { Id = ball, Position = new() { Z = 0.8 } } }, new EditItem { SetGravity = new() { Z = -9.8 } })).Status);
            await backend.View.SetViewAsync(new() { Selection = ball });
            var play = await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
            Assert.True(play.Status == Status.Applied, play.Message?.Ja);
            using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
            // 凸包なら、穴がふさがっていて上で止まる。
            while (await call.ResponseStream.MoveNext(timeout.Token) && call.ResponseStream.Current is var now)
            {
                Assert.Null(now.Halt);
                if (now.SelectionState.Single(i => i.Name.En == "Position (world)").Values[2] < -1)
                    return;
            }
        }
        finally
        {
            File.Delete(file);
        }
    }

    [Fact]
    public async Task Save_list_and_load()
    {
        var directory = Directory.CreateTempSubdirectory();
        try
        {
            await backend.AddShape("cone");
            var path = Path.Combine(directory.FullName, "試験");
            Assert.Equal(Status.Applied, (await backend.Scene.SaveSceneAsync(new() { Path = path })).Status);
            await backend.Scene.NewSceneAsync(new());
            Assert.Empty((await backend.Scene.GetSceneAsync(new())).Nodes);

            var list = await backend.Scene.ListFilesAsync(new() { Directory = directory.FullName, Extensions = { ".uniphys.json" } });
            var entry = Assert.Single(list.Entries);
            Assert.Equal("試験.uniphys.json", entry.Name);
            Assert.Equal(Status.Applied, (await backend.Scene.LoadSceneAsync(new() { Path = entry.Path })).Status);
            var scene = await backend.Scene.GetSceneAsync(new());
            Assert.Equal(("cone", entry.Path), (Assert.Single(scene.Nodes).Name, scene.Path));
            Assert.Equal(Status.Invalid, (await backend.Scene.LoadSceneAsync(new() { Path = path + ".none" })).Status);
        }
        finally
        {
            directory.Delete(true);
        }
    }

    [Fact]
    public async Task Bad_requests_are_reported_without_stopping_the_backend()
    {
        var error = await Assert.ThrowsAsync<RpcException>(async () => await backend.Edit(false, MoveTo("not-a-guid", 1)));
        Assert.Equal(StatusCode.InvalidArgument, error.StatusCode);
        await Assert.ThrowsAsync<RpcException>(async () => await backend.View.SetViewAsync(new() { ActiveCamera = Guid.NewGuid().ToString() }));
        var id = await backend.AddShape();
        var invalid = await backend.Edit(false, new EditItem { SetTransform = new() { Id = id, Scale = new() { X = 1 } } });
        Assert.Equal((Status.Invalid, "scale", id), (invalid.Status, invalid.Property, invalid.Node));
    }

    [Fact]
    public async Task Devices_are_listed_and_assigned()
    {
        var list = await backend.Devices.GetDevicesAsync(new());
        Assert.Equal(3, list.Roles.Count);
        Assert.Equal(Status.Applied, (await backend.Devices.AssignDeviceAsync(new() { Role = 0, Device = list.Devices[0].Id })).Status);
        Assert.Equal(Status.Invalid, (await backend.Devices.AssignDeviceAsync(new() { Role = 0, Device = "none" })).Status);
    }

    /// <summary>見本は、どれもシーンに加えられる。車に送った操作は状態に出て、時刻0に戻すと無くなる。</summary>
    [Fact]
    public async Task Sample_groups_are_added_and_operated()
    {
        var samples = (await backend.Scene.ListSamplesAsync(new())).Samples;
        Assert.Equal(["Mannequin", "Car", "Four-legged robot", "Drone", "Ground"], samples.Select(s => s.Name.En));
        // 地面のほかは、車やロボットと同じ Structure。
        Assert.All(samples, s => Assert.Equal(s.Name.En != "Ground", s.Structure));
        foreach (var sample in samples)
        {
            Assert.Equal(Status.Applied, (await backend.Scene.NewSceneAsync(new())).Status);
            Assert.False((await backend.Scene.GetSceneAsync(new())).Operable);
            Assert.Equal(Status.Applied, (await backend.Scene.InsertGroupAsync(new() { Path = sample.Path, Id = Guid.NewGuid().ToString(), BaseRevision = (await backend.Scene.GetSceneAsync(new())).Revision })).Status);
            Assert.Equal(sample.Name.En is "Car" or "Four-legged robot", (await backend.Scene.GetSceneAsync(new())).Operable);
        }

        await Assert.ThrowsAsync<RpcException>(async () => await backend.Simulation.OperateAsync(new() { Drive = double.NaN }));
        await backend.Simulation.OperateAsync(new() { Drive = 1, Steer = -3 });
        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        async Task Wait(Func<OperateRequest, bool> condition)
        {
            while (await call.ResponseStream.MoveNext(timeout.Token) && !condition(call.ResponseStream.Current.Controls))
            {
            }
            Assert.True(condition(call.ResponseStream.Current.Controls));
        }
        await Wait(c => c.Drive == 1 && c.Steer == -1);
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Reset });
        await Wait(c => c.Drive == 0 && c.Steer == 0);
    }

    /// <summary>共通のフォルダに保存したストラクチャーは、一覧に並び、読み込める。普通のグループは並ばない。</summary>
    [Fact]
    public async Task Saved_structures_are_listed()
    {
        var parts = (await backend.Scene.ListFilesAsync(new() { Parts = true })).Directory;
        var name = "試し" + Guid.NewGuid().ToString("N");
        string group = Guid.NewGuid().ToString(), path = Path.Combine(parts, name);
        Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { AddNode = new() { Id = group, Name = name, IsGroup = true } },
            new EditItem { AddNode = new() { Id = Guid.NewGuid().ToString(), Name = "球", Parent = group, Traits = { "shape", "dynamics" } } })).Status);
        try
        {
            async Task<bool> Listed() => (await backend.Scene.ListSamplesAsync(new())).Samples.Any(s => s.Name.Ja == name && s.Structure);
            Assert.Equal(Status.Applied, (await backend.Scene.SaveGroupAsync(new() { Id = group, Path = path })).Status);
            Assert.False(await Listed());
            Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { SetStructure = new() { Id = group, Value = true } })).Status);
            Assert.Equal(Status.Applied, (await backend.Scene.SaveGroupAsync(new() { Id = group, Path = path })).Status);
            Assert.True(await Listed());
        }
        finally
        {
            File.Delete(path + ".uniphys-group.json");
        }
    }

    /// <summary>車を2台置くと、操作は選んでいる方だけが従う。</summary>
    [Fact]
    public async Task Only_the_chosen_group_is_operated()
    {
        var samples = (await backend.Scene.ListSamplesAsync(new())).Samples;
        foreach (var name in new[] { "Ground", "Car", "Car" })
            Assert.Equal(Status.Applied, (await backend.Scene.InsertGroupAsync(new() { Path = samples.Single(s => s.Name.En == name).Path, Id = Guid.NewGuid().ToString(), BaseRevision = (await backend.Scene.GetSceneAsync(new())).Revision })).Status);
        var bodies = (await backend.Scene.GetSceneAsync(new())).Nodes.Where(n => n.Name == "車体").Select(n => n.Id).ToArray();
        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        async Task<(double X, double Y)> Place(string id, double after)
        {
            await backend.View.SetViewAsync(new() { Selection = id });
            while (await call.ResponseStream.MoveNext(timeout.Token) && !(call.ResponseStream.Current.Selection == id && call.ResponseStream.Current.Time >= after))
            {
            }
            var at = call.ResponseStream.Current.SelectionState[0].Values;
            return (at[0], at[1]);
        }
        var (still, moved) = (await Place(bodies[0], 0), await Place(bodies[1], 0));
        await backend.View.SetViewAsync(new() { Width = 64, Height = 48 });
        await backend.Simulation.OperateAsync(new() { Drive = 1 });
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        var driven = await Place(bodies[1], 1.5);
        var other = await Place(bodies[0], 1.5);
        Assert.True(double.Hypot(driven.X - moved.X, driven.Y - moved.Y) > 0.3, $"{moved} → {driven}");
        Assert.True(double.Hypot(other.X - still.X, other.Y - still.Y) < 0.05, $"{still} → {other}");
    }
}
