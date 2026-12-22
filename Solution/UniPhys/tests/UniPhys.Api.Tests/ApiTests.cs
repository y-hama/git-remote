using Grpc.Core;
using SkiaSharp;
using UniPhys.Contracts;
using Status = UniPhys.Contracts.Status;

namespace UniPhys.Api.Tests;

public sealed class ApiTests : IDisposable
{
    private readonly Backend backend = new();
    private readonly CancellationTokenSource timeout = new(TimeSpan.FromSeconds(20));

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

    [Fact]
    public async Task Selected_frame_rate_is_kept_under_heavy_load()
    {
        await backend.AddShape();
        // CPU では 60fps に間に合わない大きさ。
        await backend.View.SetViewAsync(new() { Width = 1280, Height = 720, Fps = 60 });
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        var end = DateTime.UtcNow.AddSeconds(4);
        var overloaded = false;
        while (DateTime.UtcNow < end && await call.ResponseStream.MoveNext(timeout.Token))
        {
            Assert.Equal(60, call.ResponseStream.Current.Fps);
            overloaded |= call.ResponseStream.Current.Overloaded;
        }
        Assert.True(overloaded);
    }

    [Fact]
    public async Task Schema_is_localized_and_filtered_by_scale()
    {
        var schema = await backend.Scene.GetSchemaAsync(new() { Scale = Scale.Micro });
        var radius = schema.Traits.Single(t => t.Key == "shape").Properties.Single(p => p.Key == "radius");
        Assert.Equal(("半径", "Radius", "nm"), (radius.Name.Ja, radius.Name.En, radius.Unit.Symbol));
        Assert.True(radius.HasMin);
        Assert.False(radius.HasMax);
    }

    [Fact]
    public async Task Edited_scene_is_rendered_at_the_requested_size()
    {
        var id = await backend.AddShape();
        await backend.View.SetViewAsync(new() { Width = 200, Height = 120, Selection = id, AmbientLight = true });
        var revision = (await backend.Scene.GetSceneAsync(new())).Revision;
        var frame = await ReadFrame(f => f.Width == 200 && f.Revision >= revision);

        using var image = SKBitmap.Decode(frame.Image.ToByteArray());
        Assert.Equal((200, 120), (image.Width, image.Height));
        Assert.True(image.GetPixel(100, 60).Green > 60);
        Assert.Contains(image.Pixels, p => p.Green < 20);
    }

    [Fact]
    public async Task Draws_at_the_selected_rate_while_running()
    {
        await backend.View.SetViewAsync(new() { Width = 160, Height = 90, Fps = 60 });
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
        var before = await ReadFrame(f => f.Width == 160);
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

    [Fact]
    public async Task Running_time_follows_the_wall_clock_and_time_scale()
    {
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.TimeScale, TimeScale = 2 });
        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        await Task.Delay(1500);
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Pause });
        while (await call.ResponseStream.MoveNext(timeout.Token) && call.ResponseStream.Current.State != RunStateData.RunPaused) { }
        // 混んだ環境でも通るよう、幅を持たせる。
        Assert.InRange(call.ResponseStream.Current.Time, 1.5, 4.5);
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

    [Fact]
    public async Task Save_list_and_load()
    {
        var directory = Directory.CreateTempSubdirectory();
        try
        {
            await backend.AddShape("cone");
            var path = Path.Combine(directory.FullName, "試験");
            Assert.Equal(Status.Applied, (await backend.Scene.SaveSceneAsync(new() { Path = path })).Status);
            await backend.Scene.NewSceneAsync(new() { Scale = Scale.Macro });
            Assert.Empty((await backend.Scene.GetSceneAsync(new())).Nodes);

            var list = await backend.Scene.ListFilesAsync(new() { Directory = directory.FullName, Extensions = { ".uniphys.json" } });
            var entry = Assert.Single(list.Entries);
            Assert.Equal("試験.uniphys.json", entry.Name);
            Assert.Equal(Status.Applied, (await backend.Scene.LoadSceneAsync(new() { Path = entry.Path })).Status);
            var scene = await backend.Scene.GetSceneAsync(new());
            Assert.Equal((Scale.Normal, "cone", entry.Path), (scene.Scale, Assert.Single(scene.Nodes).Name, scene.Path));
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
}
