using Grpc.Core;
using Grpc.Core.Interceptors;
using UniPhys.Compute;
using UniPhys.Contracts;
using UniPhys.Core;
using UniPhys.Rendering;
using P = UniPhys.Contracts;

namespace UniPhys.Backend;

/// <summary>形の正しくない要求を、内部エラーではなく「引数の誤り」として返す。</summary>
public sealed class ArgumentInterceptor : Interceptor
{
    public override async Task<TResponse> UnaryServerHandler<TRequest, TResponse>(TRequest request, ServerCallContext context, UnaryServerMethod<TRequest, TResponse> continuation)
    {
        try
        {
            return await continuation(request, context);
        }
        catch (Exception e) when (e is FormatException or ArgumentException)
        {
            throw new RpcException(new Grpc.Core.Status(StatusCode.InvalidArgument, e.Message));
        }
    }
}

public sealed class SceneApi(Engine engine, IConfiguration configuration) : SceneService.SceneServiceBase
{
    private static readonly Result Applied = new();

    public override Task<Schema> GetSchema(SchemaRequest request, ServerCallContext context) => Task.FromResult(Mapping.ToSchema(request.Scale.ToCore()));

    public override Task<SceneData> GetScene(Empty request, ServerCallContext context) => Task.FromResult(Mapping.ToProto(engine.State));

    public override Task<Result> NewScene(NewSceneRequest request, ServerCallContext context) => engine.Invoke(e =>
    {
        e.Replace(Scene.Create(request.Scale.ToCore()), null);
        return Applied;
    });

    public override Task<Result> LoadScene(PathRequest request, ServerCallContext context) => Load(engine, request.Path);

    public static async Task<Result> Load(Engine engine, string file)
    {
        try
        {
            var path = Path.GetFullPath(file);
            var scene = SceneSerializer.Load(path, out var changed);
            foreach (var node in scene.Nodes.Values.OfType<SceneObject>())
                if (node.Trait(TraitKeys.Shape) is { } shape && shape.Text("kind") == "mesh" && shape.Text("file") is { Length: > 0 } mesh)
                    engine.Meshes.Load(mesh);
            await engine.Invoke(e =>
            {
                e.Replace(scene, path);
                return true;
            });
            if (changed.Count == 0)
                return Applied;
            var names = string.Join(", ", changed);
            return new() { Message = new() { Ja = $"保存した後に変更されたメッシュがあります: {names}", En = $"Meshes changed since the scene was saved: {names}" } };
        }
        catch (SceneFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (MeshFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Mapping.Invalid(new("ファイルを開けません", "Cannot open the file"));
        }
    }

    public override async Task<Result> SaveScene(PathRequest request, ServerCallContext context)
    {
        const string extension = ".uniphys.json";
        var path = Path.GetFullPath(request.Path);
        if (!path.EndsWith(extension, StringComparison.OrdinalIgnoreCase))
            path += extension;
        try
        {
            var scene = engine.State.Scene;
            SceneSerializer.Save(scene, path);
            await engine.Invoke(e =>
            {
                e.MarkSaved(scene, path);
                return true;
            });
            return Applied;
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Mapping.Invalid(new("ファイルに保存できません", "Cannot save the file"));
        }
    }

    public override Task<Result> Edit(EditRequest request, ServerCallContext context)
    {
        // 時間のかかるメッシュの読込は、シミュレーションを止めないようここで済ませる。
        foreach (var p in request.Edits.Where(e => e.KindCase == EditItem.KindOneofCase.SetProperty).Select(e => e.SetProperty))
            if (p is { Trait: TraitKeys.Shape, Property: "file", Value.Text.Length: > 0 })
                try
                {
                    p.Value.Text = Path.GetFullPath(p.Value.Text);
                    engine.Meshes.Load(p.Value.Text);
                }
                catch (MeshFormatException e)
                {
                    return Task.FromResult(Mapping.Invalid(e.Text, "shape.file"));
                }
        return engine.Invoke(e =>
        {
            var edits = request.Edits.SelectMany(i => Mapping.ToCore(i, e.Session.Scene));
            return e.Session.Edit(new SceneEdit.Batch([.. edits]), request.BaseRevision, request.AllowReset).ToProto();
        });
    }

    public override Task<FileList> ListFiles(ListFilesRequest request, ServerCallContext context)
    {
        var directory = request.Directory.Length > 0 ? Path.GetFullPath(request.Directory)
            : engine.State.Path is { } current ? Path.GetDirectoryName(current)!
            : configuration["folder"] is { Length: > 0 } folder && Directory.Exists(folder) ? Path.GetFullPath(folder)
            : Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
        var list = new FileList { Directory = directory, Parent = Path.GetDirectoryName(directory) ?? "" };
        try
        {
            var info = new DirectoryInfo(directory);
            list.Entries.Add(info.EnumerateDirectories().Where(d => !d.Name.StartsWith('.') && !d.Attributes.HasFlag(FileAttributes.Hidden))
                .OrderBy(d => d.Name, StringComparer.CurrentCultureIgnoreCase)
                .Select(d => new FileEntry { Name = d.Name, Path = d.FullName, IsDirectory = true }));
            list.Entries.Add(info.EnumerateFiles().Where(f => request.Extensions.Any(x => f.Name.EndsWith(x, StringComparison.OrdinalIgnoreCase)))
                .OrderBy(f => f.Name, StringComparer.CurrentCultureIgnoreCase)
                .Select(f => new FileEntry { Name = f.Name, Path = f.FullName }));
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            list.Error = new() { Ja = "フォルダを開けません", En = "Cannot open the folder" };
        }
        return Task.FromResult(list);
    }
}

public sealed class SimulationApi(Engine engine) : SimulationService.SimulationServiceBase
{
    public override Task<Result> Control(ControlRequest request, ServerCallContext context) => engine.Invoke(e =>
    {
        e.EndDrag();
        switch (request.Action)
        {
            case ControlRequest.Types.Action.Play: e.Session.Play(); break;
            case ControlRequest.Types.Action.Pause: e.Session.Pause(); break;
            case ControlRequest.Types.Action.Step: e.Session.StepOnce(); break;
            case ControlRequest.Types.Action.Reset: e.Session.Reset(); break;
            case ControlRequest.Types.Action.TimeScale: e.Session.SetTimeScale(request.TimeScale); break;
        }
        return new Result();
    });
}

public sealed class ViewApi(Engine engine) : ViewService.ViewServiceBase
{
    private static Result Ignored => new() { Status = P.Status.Ignored };

    public override Task<Result> SetView(ViewRequest r, ServerCallContext context)
    {
        if (r.HasFps || r.HasOccupancyLimit)
            engine.ConfigureRendering(r.HasFps ? r.Fps : null, r.HasOccupancyLimit ? r.OccupancyLimit : null);
        return engine.Invoke(e =>
        {
            var view = e.Session.Scene.View;
            if (r.HasActiveCamera) view = view with { ActiveCamera = Mapping.ParseOptionalId(r.ActiveCamera) };
            if (r.HasShowGrid) view = view with { ShowGrid = r.ShowGrid };
            if (r.HasShowAxes) view = view with { ShowAxes = r.ShowAxes };
            e.Session.SetView(view);
            if (r.HasSelection)
                e.View = e.View with { Selection = Mapping.ParseOptionalId(r.Selection) };
            if (r.HasGizmo)
                e.View = e.View with { GizmoMode = (GizmoMode)r.Gizmo };
            if (r.HasWidth && r.HasHeight)
                e.View = e.View with { Width = Math.Clamp(r.Width, 16, 7680), Height = Math.Clamp(r.Height, 16, 7680) };
            return new Result();
        });
    }

    public override Task<Result> MoveCamera(CameraInput input, ServerCallContext context) => engine.Invoke(e =>
    {
        var view = e.Session.Scene.View;
        if (view.ActiveCamera is not null || !double.IsFinite(input.Dx) || !double.IsFinite(input.Dy))
            return Ignored;
        var side = Math.Min(e.View.Width, e.View.Height);
        var camera = input.Kind switch
        {
            CameraInput.Types.Kind.Orbit => FreeCameraControl.Orbit(view.FreeCamera, input.Dx, input.Dy, side),
            CameraInput.Types.Kind.Pan => FreeCameraControl.Pan(view.FreeCamera, input.Dx, input.Dy, side),
            _ => FreeCameraControl.Zoom(view.FreeCamera, input.Dx, e.Session.Scene.Scale),
        };
        e.Session.SetView(view with { FreeCamera = camera });
        return new Result();
    });

    public override async Task<Result> Pick(PickRequest request, ServerCallContext context)
    {
        var id = engine.Pick(request.Frame, request.X, request.Y, out var expired);
        if (expired)
            return Ignored;
        await engine.Invoke(e => e.View = e.View with { Selection = id });
        return new() { Node = id.ToProto() };
    }

    public override Task<Result> DragGizmo(GizmoInput input, ServerCallContext context) => engine.Invoke(e =>
    {
        switch (input.Phase)
        {
            case GizmoInput.Types.Phase.Begin:
                return e.BeginDrag(input.Frame, input.X, input.Y)?.ToProto() ?? Ignored;
            case GizmoInput.Types.Phase.Move:
                return e.ContinueDrag(input.X, input.Y)?.ToProto() ?? Ignored;
            case GizmoInput.Types.Phase.Cancel:
                e.CancelDrag();
                return new();
            default:
                e.EndDrag();
                return new();
        }
    });
}

public sealed class StreamApi(Engine engine, ComputeDevices devices, IHostApplicationLifetime lifetime) : StreamService.StreamServiceBase
{
    public override async Task Frames(Empty request, IServerStreamWriter<Frame> stream, ServerCallContext context)
    {
        using var stop = CancellationTokenSource.CreateLinkedTokenSource(context.CancellationToken, lifetime.ApplicationStopping);
        long number = 0, image = 0, guides = 0, gizmo = 0;
        try
        {
            while (true)
            {
                // 送信が遅れた間のフレームは飛ばす。レイヤーは版で比べるので、飛ばした分の変化も次に含まれる。
                var f = await engine.WaitFrameAsync(number, stop.Token);
                Layer? Pick(EncodedLayer layer, ref long sent)
                {
                    if (layer.Version == sent)
                        return null;
                    sent = layer.Version;
                    return new() { Version = layer.Version, Data = Google.Protobuf.UnsafeByteOperations.UnsafeWrap(layer.Data) };
                }
                number = f.Number;
                await stream.WriteAsync(new()
                {
                    Number = f.Number, Width = f.Width, Height = f.Height, Revision = f.Revision, Time = f.Time,
                    Image = Pick(f.Image, ref image), Guides = Pick(f.Guides, ref guides), Gizmo = Pick(f.Gizmo, ref gizmo),
                }, stop.Token);
            }
        }
        catch (OperationCanceledException) when (stop.IsCancellationRequested)
        {
        }
    }

    public override async Task Status(Empty request, IServerStreamWriter<StatusData> stream, ServerCallContext context)
    {
        using var stop = CancellationTokenSource.CreateLinkedTokenSource(context.CancellationToken, lifetime.ApplicationStopping);
        StatusData? last = null;
        try
        {
            while (true)
            {
                var status = Create();
                if (!status.Equals(last))
                    await stream.WriteAsync(last = status, stop.Token);
                await Task.Delay(100, stop.Token);
            }
        }
        catch (OperationCanceledException) when (stop.IsCancellationRequested)
        {
        }
    }

    private StatusData Create()
    {
        var s = engine.State;
        var r = engine.Stats;
        var status = new StatusData
        {
            State = (RunStateData)s.Run, Revision = s.Revision, Time = s.Time, Step = s.Step, TimeStep = s.TimeStep, TimeScale = s.TimeScale, Dirty = s.Dirty,
            Selection = s.Selection.ToProto(), Gizmo = (GizmoKind)s.GizmoMode, StepsPerSecond = s.StepsPerSecond,
            SelectedFps = r.SelectedFps, CurrentFps = r.CurrentFps, ActualFps = r.ActualFps, Occupancy = r.Occupancy, OccupancyLimit = r.Limit, Overloaded = r.Overloaded,
            PhysicsDevice = devices.DeviceFor(DeviceRole.Physics).Name, RenderingDevice = devices.DeviceFor(DeviceRole.Rendering).Name,
            ObjectCount = s.Scene.Nodes.Values.Count(n => n is SceneObject),
        };
        if (s.Selection is { } id && s.Scene.Nodes.ContainsKey(id))
        {
            var pose = s.Scene.WorldPose(id);
            StateItem Item(string ja, string en, Vector3D v, Dimension dimension) =>
                new() { Name = new() { Ja = ja, En = en }, Values = { v.X, v.Y, v.Z }, Unit = Units.Display(dimension, s.Scene.Scale).ToProto() };
            status.SelectionState.Add(Item("位置（ワールド）", "Position (world)", pose.Position, Dimension.Length));
            status.SelectionState.Add(Item("回転（ワールド）", "Rotation (world)", pose.Rotation.ToEuler(), Dimension.Angle));
        }
        return status;
    }
}

public sealed class DeviceApi(Engine engine, ComputeDevices devices, DeviceSettings settings) : DeviceService.DeviceServiceBase
{
    public override Task<DeviceList> GetDevices(Empty request, ServerCallContext context)
    {
        var list = new DeviceList();
        list.Devices.Add(devices.Devices.Select(d => new DeviceData { Id = d.Id, Name = d.Name, Kind = d.Kind.ToString(), MemoryBytes = d.MemoryBytes, Failure = d.Failure ?? "" }));
        list.Roles.Add(Enum.GetValues<DeviceRole>().Select(r => devices.DeviceFor(r).Id));
        return Task.FromResult(list);
    }

    public override Task<Result> AssignDevice(AssignRequest request, ServerCallContext context)
    {
        if (!Enum.IsDefined((DeviceRole)request.Role))
            throw new ArgumentOutOfRangeException(nameof(request));
        return engine.Invoke(e =>
        {
            if (e.Session.State != RunState.Stopped)
                return new Result { Status = P.Status.ResetRequired };
            if (!devices.Assign((DeviceRole)request.Role, request.Device))
                return Mapping.Invalid(new("このデバイスは使えません", "This device is not available"));
            settings.Save(devices);
            engine.SetRenderDevice(devices.DeviceFor(DeviceRole.Rendering).Id);
            return new();
        });
    }
}
