using System.Text.Json;
using Env3D.Protocol;
using Microsoft.JSInterop;

namespace Env3D.UI.Services;

/// <summary>
/// 画面 (1 つの Blazor 回線) ごとの状態とサーバ操作。サーバとはプロセス内の ILocalLink で同じ JSON メッセージをやり取りする。
/// 状態の変化は Changed で通知する (コンポーネントは UI スレッドへ InvokeAsync して再描画する)。
/// </summary>
public sealed class Env3DClient : IAsyncDisposable
{
    private readonly ILocalLinkFactory _factory;
    private readonly IJSRuntime _js;
    private readonly SemaphoreSlim _startLock = new(1, 1);
    private ILocalLink? _link;
    private DotNetObjectReference<Env3DClient>? _self;

    public Env3DClient(ILocalLinkFactory factory, IJSRuntime js) { _factory = factory; _js = js; }

    public event Action<Change>? Changed;
    private void Raise(Change c) => Changed?.Invoke(c);

    // ---- 状態 ----
    public ConnectionState Connection { get; private set; } = ConnectionState.Connecting;
    public SessionWelcome? Welcome { get; private set; }
    public SimStatus? Status { get; private set; }
    public string? LastError { get; private set; }
    public CameraMessage? ServerCamera { get; private set; }
    public ExportStatus? Export { get; private set; }
    public SequenceStatus? Sequence { get; private set; }
    public SimSnapshots? Snapshots { get; private set; }
    public SimCsvStatus? Csv { get; private set; }
    public SimRecomputeStatus? Recompute { get; private set; }
    public ViewQuantity? Quantity { get; private set; }

    public List<DiagEvent> Events { get; } = [];
    public IReadOnlyList<InvariantSeries> Series { get; private set; } = [];
    /// <summary>粒子の速さの分布 (粒子がないときは null)。</summary>
    public DiagSpeedDistribution? SpeedDistribution { get; private set; }
    /// <summary>処理時間の内訳 (S13-T01)。</summary>
    public DiagTimings? Timings { get; private set; }
    public double NoticeThreshold { get; private set; } = 1e-6;
    public double WarningThreshold { get; private set; } = 1e-3;
    public IReadOnlyList<ApproximationInfo> Approximations { get; private set; } = [];

    public SceneDoc? Scene { get; private set; }
    public long Version { get; private set; }
    public bool CanUndo { get; private set; }
    public bool CanRedo { get; private set; }
    public string? UndoLabel { get; private set; }
    public string? RedoLabel { get; private set; }
    public bool Dirty { get; private set; }
    public string? Path { get; private set; }
    public string? SceneName { get; private set; }
    public IReadOnlyList<SceneFileInfo> Files { get; private set; } = [];
    public List<string> Recent { get; private set; } = [];
    public List<long> Selection { get; private set; } = [];
    public List<long> Clipboard { get; private set; } = [];
    public IReadOnlyList<ComponentSchemaInfo> Schemas { get; private set; } = [];
    public IReadOnlyList<MaterialPresetInfo> Presets { get; private set; } = [];
    public string PresetSource { get; private set; } = "";
    /// <summary>ブラウザ用のファイルダイアログ。</summary>
    public string? Dialog { get; private set; }

    /// <summary>描画解像度の倍率 (auto または 0.25〜1)。</summary>
    public string ResolutionMode { get; private set; } = "1";
    public double? AutoReducedTo { get; private set; }

    public bool IsRunning => Status?.Status == SimStatusKind.Running;

    // ---- 接続 ----
    public async Task EnsureStartedAsync()
    {
        await _startLock.WaitAsync();
        try
        {
            if (_link is not null) return;
            _self = DotNetObjectReference.Create(this);
            try
            {
                var recent = await _js.InvokeAsync<string?>("localStorage.getItem", "env3d.recent.v1");
                if (recent is not null) Recent = (JsonSerializer.Deserialize<List<string>>(recent) ?? []).Take(8).ToList();
                var m = await _js.InvokeAsync<string?>("localStorage.getItem", "env3d.resolutionMode");
                if (m is not null) ResolutionMode = m;
            }
            catch { /* プリレンダ中など */ }
            _link = await _factory.OpenAsync(OnMessageAsync);
            await SendAsync("session.hello", new SessionHello("blazor", FrameTransport.WebSocket));
            Connection = ConnectionState.Open;
            Raise(Change.Connection);
        }
        finally { _startLock.Release(); }
    }

    private Task OnMessageAsync(string json)
    {
        try { Handle(ProtocolJson.ParseEnvelope(json)); }
        catch (Exception e) { LastError = e.Message; Raise(Change.Sim); }
        return Task.CompletedTask;
    }

    private void Handle(Envelope e)
    {
        switch (e.Type)
        {
            case "session.welcome": Welcome = e.PayloadAsRecord<SessionWelcome>(); Raise(Change.Connection); break;
            case "sim.status": Status = e.PayloadAsRecord<SimStatus>(); Raise(Change.Status); break;
            case "export.status": Export = e.PayloadAsRecord<ExportStatus>(); Raise(Change.Sim); break;
            case "sequence.status": Sequence = e.PayloadAsRecord<SequenceStatus>(); Raise(Change.Sim); break;
            case "sim.snapshots": Snapshots = e.PayloadAsRecord<SimSnapshots>(); Raise(Change.Sim); break;
            case "sim.csv": Csv = e.PayloadAsRecord<SimCsvStatus>(); Raise(Change.Sim); break;
            case "sim.recompute": Recompute = e.PayloadAsRecord<SimRecomputeStatus>(); Raise(Change.Sim); break;
            case "view.quantity": Quantity = e.PayloadAsRecord<ViewQuantity>(); Raise(Change.Sim); break;
            case "camera.state": ServerCamera = e.PayloadAsRecord<CameraMessage>(); Raise(Change.Camera); break;
            case "error": LastError = e.PayloadAsRecord<ErrorMessage>().Message; Raise(Change.Sim); break;
            case "ack": if (LastError is not null) { LastError = null; Raise(Change.Sim); } break;
            case "diag.event":
                Events.Add(e.PayloadAsRecord<DiagEvent>());
                if (Events.Count > 500) Events.RemoveRange(0, Events.Count - 500);
                Raise(Change.Diag); break;
            case "diag.timings": Timings = e.PayloadAsRecord<DiagTimings>(); Raise(Change.Series); break;
            case "diag.speedDistribution": SpeedDistribution = e.PayloadAsRecord<DiagSpeedDistribution>(); Raise(Change.Series); break;
            case "diag.series":
                var ds = e.PayloadAsRecord<DiagSeries>();
                Series = ds.Series; NoticeThreshold = ds.NoticeThreshold; WarningThreshold = ds.WarningThreshold;
                Raise(Change.Series); break;
            case "diag.approximations": Approximations = e.PayloadAsRecord<DiagApproximations>().Items; Raise(Change.Diag); break;
            case "scene.state": ApplySceneState(e.PayloadAsRecord<SceneState>()); break;
            case "scene.schemas":
                var sc = e.PayloadAsRecord<SceneSchemas>();
                Schemas = sc.Components; Presets = sc.MaterialPresets; PresetSource = sc.PresetSource; Raise(Change.Scene); break;
            case "scene.files": Files = e.PayloadAsRecord<SceneFileList>().Files; Raise(Change.Scene); break;
            case "scene.picked":
                var p = e.PayloadAsRecord<ScenePicked>(); ApplyPick(p.Entity, p.Additive); break;
        }
    }

    private void ApplySceneState(SceneState s)
    {
        var scene = SceneDoc.FromJson(s.Scene);
        var exists = scene.Entities.Select(x => x.Id).ToHashSet();
        var selection = s.Created.Count > 0 ? s.Created.ToList() : Selection.Where(exists.Contains).ToList();
        Selection = (s.Path ?? null) != Path ? s.Created.ToList() : selection;
        Scene = scene; Version = s.Version; CanUndo = s.CanUndo; CanRedo = s.CanRedo;
        UndoLabel = s.UndoLabel; RedoLabel = s.RedoLabel; Dirty = s.Dirty; Path = s.Path; SceneName = s.Name;
        if (s.Path is not null && (Recent.Count == 0 || Recent[0] != s.Path))
        {
            Recent = [s.Path, .. Recent.Where(x => x != s.Path)];
            if (Recent.Count > 8) Recent = Recent.Take(8).ToList();
            _ = SetStorageAsync("env3d.recent.v1", JsonSerializer.Serialize(Recent));
        }
        Raise(Change.Scene | Change.Selection);
    }

    private async Task SetStorageAsync(string key, string value)
    {
        try { await _js.InvokeVoidAsync("localStorage.setItem", key, value); } catch { }
    }

    // ---- 選択 ----
    public void Select(IEnumerable<long> ids) { Selection = ids.ToList(); Raise(Change.Selection); }

    public void ApplyPick(long? entity, bool additive)
    {
        if (entity is null) { if (!additive) Selection = []; }
        else if (!additive) Selection = [entity.Value];
        else Selection = Selection.Contains(entity.Value) ? Selection.Where(x => x != entity.Value).ToList() : [.. Selection, entity.Value];
        Raise(Change.Selection);
    }

    public void SetClipboard(IEnumerable<long> ids) => Clipboard = ids.ToList();
    public void SetDialog(string? d) { Dialog = d; Raise(Change.Scene); }

    // ---- 送信 ----
    public Task SendAsync<T>(string type, T payload) => _link is null ? Task.CompletedTask : _link.SendAsync(ProtocolJson.Serialize(type, payload));
    private void Send<T>(string type, T payload) => _ = SendAsync(type, payload);

    public void Play() => Send("sim.play", new Empty());
    public void Pause() => Send("sim.pause", new Empty());
    public void Step(int count = 1) => Send("sim.step", new SimStep(count));
    public void Reset() => Send("sim.reset", new Empty());
    public void SetTimeScale(double s) => Send("sim.setTimeScale", new SimSetTimeScale(s));
    public void SetCamera(CameraMessage c) => Send("camera.set", c);
    public void SetResolution(int w, int h) => Send("render.setResolution", new RenderSetResolution(w, h));
    public void Pick(ScenePick p) => Send("scene.pick", p);
    public void Drag(SimDrag p) => Send("sim.drag", p);
    public void SetQuantity(string? q) => Send("view.setQuantity", new ViewSetQuantity(q));
    public void NewScene() => Send("scene.new", new Empty());
    public void OpenScene(string path) => Send("scene.open", new SceneOpen(path));
    public void SaveScene(string? path = null) => Send("scene.save", new SceneSave(path));
    public void ListScenes() => Send("scene.list", new Empty());
    public void OpenDialog() => Send("scene.openDialog", new Empty());
    public void SaveAsDialog() => Send("scene.saveAsDialog", new Empty());
    public void ExportStart(ExportStart p) { Export = null; Send("export.start", p); }
    public void ExportCancel() => Send("export.cancel", new ExportCancel());
    public void SequenceStart(SequenceStart p) { Sequence = null; Send("sequence.start", p); }
    public void SequenceStop() => Send("sequence.stop", new SequenceStop());
    public void SnapshotSave() => Send("sim.snapshotSave", new Empty());
    public void SnapshotList() => Send("sim.snapshotList", new Empty());
    public void SnapshotLoad(string name) => Send("sim.snapshotLoad", new SimSnapshotLoad(name));
    public void CsvStart(int every) => Send("sim.csvStart", new SimCsvStart(every));
    public void CsvStop() => Send("sim.csvStop", new Empty());
    public void RecomputeEstimate(int t, int s) => Send("sim.recomputeEstimate", new SimRecomputeEstimate(t, s));
    public void RecomputeStart(int t, int s, double tol) => Send("sim.recomputeStart", new SimRecomputeStart(t, s, tol));
    public void RecomputeCancel() => Send("sim.recomputeCancel", new Empty());
    public void RecomputeView(bool result) => Send("sim.recomputeView", new SimRecomputeView(result));

    /// <summary>一時停止中の編集は確認する (設計 03 §5)。</summary>
    public async Task<bool> ConfirmEditIfPausedAsync()
        => Status?.Status != SimStatusKind.Paused || await ConfirmAsync(I18n.T("edit.confirmPaused"));

    public async Task<bool> ConfirmDiscardAsync()
        => !Dirty || await ConfirmAsync(I18n.T("file.confirmDiscard"));

    public async Task<bool> ConfirmAsync(string msg) { try { return await _js.InvokeAsync<bool>("confirm", msg); } catch { return false; } }

    public async Task EditAsync(IReadOnlyList<SceneEditOp> ops, string? label = null)
    {
        if (await ConfirmEditIfPausedAsync()) Send("scene.edit", new SceneEditRequest(ops, label));
    }
    public async Task UndoAsync() { if (await ConfirmEditIfPausedAsync()) Send("scene.undo", new Empty()); }
    public async Task RedoAsync() { if (await ConfirmEditIfPausedAsync()) Send("scene.redo", new Empty()); }

    public void SetResolutionMode(string mode)
    {
        ResolutionMode = mode; AutoReducedTo = null;
        _ = SetStorageAsync("env3d.resolutionMode", mode);
        Raise(Change.Render);
    }

    // ---- 表示した画像の統計 (JS から 0.25 秒ごと) ----
    public FrameStats Frame { get; private set; } = new();
    public bool GlError { get; private set; }

    [JSInvokable]
    public void OnFrameStats(long sequence, int width, int height, double renderMs, double fps, double latencyMs, int[]? center)
    {
        Frame = new FrameStats(sequence, width, height, renderMs, fps, latencyMs, center);
        Raise(Change.Render);
    }

    [JSInvokable] public void SetAutoReduced(double? scale) { AutoReducedTo = scale; Raise(Change.Render); }

    public async ValueTask DisposeAsync()
    {
        if (_link is not null) await _link.DisposeAsync();
        _link = null; _self?.Dispose();
    }
}

public sealed record FrameStats(long Sequence = 0, int Width = 0, int Height = 0, double RenderMs = 0, double DisplayFps = 0, double LatencyMs = 0, int[]? CenterSample = null);
