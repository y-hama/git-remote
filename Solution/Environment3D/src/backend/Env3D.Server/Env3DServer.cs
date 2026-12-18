using Env3D.UI.Hosting;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Net;
using System.Net.WebSockets;
using System.Text;
using System.Text.Json;
using Env3D.Core.Mathematics;
using Env3D.Protocol;
using Env3D.Rendering;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Persistence;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Hosting.Server;
using Microsoft.AspNetCore.Hosting.Server.Features;
using Microsoft.AspNetCore.Http;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.FileProviders;
using Microsoft.Extensions.Logging;

namespace Env3D.Server;

public sealed class ServerOptions
{
    /// <summary>待ち受けポート。0 なら空きポートを選ぶ。</summary>
    public int Port { get; set; } = 5170;
    public string ServerVersion { get; set; } = "0.1.0";
    /// <summary>高解像度出力の置き場 (null なら 書類/Environment3D/exports)。</summary>
    public string? ExportsRoot { get; set; }
    /// <summary>画面 (Blazor) の組み込みなど、ビルダ・アプリへの追加設定 (S12)。</summary>
    /// <summary>画面 (Blazor Server、Env3D.UI) を同じプロセス・同じポートで配信する。</summary>
    public bool EnableUi { get; set; }
    public Action<WebApplicationBuilder>? ConfigureBuilder { get; set; }
    public Action<WebApplication>? ConfigureApp { get; set; }
    /// <summary>sim.status を送る間隔 (既定 10Hz)。</summary>
    public TimeSpan StatusInterval { get; set; } = TimeSpan.FromMilliseconds(100);
    /// <summary>diag.series を送る間隔 (既定 2Hz)。</summary>
    public TimeSpan SeriesInterval { get; set; } = TimeSpan.FromMilliseconds(500);
}

/// <summary>
/// Kestrel 上の WebSocket サーバ (設計 01 §9)。127.0.0.1 のみで待ち受け、フロントの静的ファイルも配信する。
/// </summary>
public sealed class Env3DServer : IAsyncDisposable, ILocalLinkFactory
{
    private CommandFactory? _commandFactory;
    private readonly SimulationHost _host;
    private readonly DiagnosticsHub _hub;
    private readonly InvariantMonitor? _monitor;
    private readonly ServerOptions _options;
    private readonly ConcurrentDictionary<Guid, ClientSession> _sessions = new();
    private readonly CancellationTokenSource _cts = new();
    private WebApplication? _app;
    private Task? _statusLoop;
    private long _stepsCounted;

    private readonly RenderLoop? _render;
    private string _lastApproximations = "";
    private readonly ApproximationRegistry? _approximations;
    private IFrameSink? _wsSink;

    public Env3DServer(SimulationHost host, DiagnosticsHub hub, InvariantMonitor? monitor, ServerOptions options, RenderLoop? render = null,
        ApproximationRegistry? approximations = null)
    {
        _host = host; _hub = hub; _monitor = monitor; _options = options; _render = render; _approximations = approximations;
        _hub.Raised += OnDiag;
        _host.AfterStep += _ => Interlocked.Increment(ref _stepsCounted);
    }

    public int Port { get; private set; }

    /// <summary>共有メモリの実体 (Windows ホストが StartAsync の前に設定する)。null なら WebSocket 転送路のみ。</summary>
    public ISharedBufferPlatform? SharedPlatform { get; set; }

    /// <summary>描画の元 (物理量の色分け表示の切り替えに使う)。</summary>
    public SceneRenderSource? SceneSource { get; set; }
    private string? _lastQuantity;
    private Simulation.Grids.SpeedHistogram? _lastSpeed;

    private string QuantityMessage()
    {
        var src = SceneSource;
        var legend = src?.Legend;
        return ProtocolJson.Serialize("view.quantity", new ViewQuantity(
            src?.Available.Select(q => new QuantityChoice(q.Key, q.DisplayName, q.Unit)).ToList() ?? [],
            src?.Quantity, legend is null ? null : Round3(legend.Max), legend?.Unit, legend?.DisplayName));
    }

    /// <summary>有効数字 3 桁 (凡例の上限が細かく変わるたびに送らないため)。</summary>
    private static double Round3(double v) => v > 0 ? Math.Round(v / Math.Pow(10, Math.Floor(Math.Log10(v)) - 2)) * Math.Pow(10, Math.Floor(Math.Log10(v)) - 2) : v;
    private SharedFrameSink? _sharedSink;
    public int SessionCount => _sessions.Count;

    public async Task StartAsync()
    {
        var builder = WebApplication.CreateSlimBuilder();
        if (_options.EnableUi)
        {
            builder.Services.AddEnv3DUi(this);
        }
        _options.ConfigureBuilder?.Invoke(builder);
        builder.Logging.ClearProviders();
        if (Environment.GetEnvironmentVariable("ENV3D_LOG") is { Length: > 0 } lv)   // 調査用: 画面 (Blazor) の回線のログを標準エラーへ
        {
            builder.Logging.AddConsole();
            builder.Logging.SetMinimumLevel(Enum.Parse<LogLevel>(lv));
        }
        builder.WebHost.ConfigureKestrel(k => k.Listen(IPAddress.Loopback, _options.Port));
        var app = builder.Build();
        app.UseWebSockets();
        app.Map("/ws", async ctx =>
        {
            if (!ctx.WebSockets.IsWebSocketRequest) { ctx.Response.StatusCode = 400; return; }
            using var ws = await ctx.WebSockets.AcceptWebSocketAsync();
            await RunSessionAsync(ws, ctx.RequestAborted);
        });
        // 画像の専用経路 (S12): フレームのバイナリと frame.ready / frame.done だけを流す。状態の放送は受け取らない
        app.Map("/ws/frames", async ctx =>
        {
            if (!ctx.WebSockets.IsWebSocketRequest) { ctx.Response.StatusCode = 400; return; }
            using var ws = await ctx.WebSockets.AcceptWebSocketAsync();
            await RunSessionAsync(ws, ctx.RequestAborted, framesOnly: true);
        });
        if (_options.EnableUi) app.MapEnv3DUi();
        _options.ConfigureApp?.Invoke(app);
        await app.StartAsync();
        _app = app;
        var addr = app.Services.GetRequiredService<IServer>().Features.Get<IServerAddressesFeature>()!.Addresses.First();
        Port = new Uri(addr).Port;
        _statusLoop = Task.Run(() => StatusLoopAsync(_cts.Token));
        if (_render is not null)
        {
            _wsSink = CreateWebSocketFrameSink();
            _render.AddSink(_wsSink);
            if (SharedPlatform is not null)
            {
                _sharedSink = new SharedFrameSink(SharedPlatform,
                    async r =>
                    {
                        var msg = ProtocolJson.Serialize("frame.ready", r);
                        foreach (var s in _sessions.Values)
                            if (s.Transport == FrameTransport.Shared) await s.SendTextAsync(msg);
                    },
                    () => _sessions.Values.Any(s => s.Transport == FrameTransport.Shared));
                _render.AddSink(_sharedSink);
            }
        }
    }

    /// <summary>同一プロセスの画面 (Blazor) 用の接続を開く。WebSocket と同じメッセージを、文字列のまま受け渡す (S12)。</summary>
    Task<ILocalLink> ILocalLinkFactory.OpenAsync(Func<string, Task> onMessage) => OpenLocalAsync(onMessage);

    public async Task<ILocalLink> OpenLocalAsync(Func<string, Task> onMessage)
    {
        var session = new LocalSession(onMessage);
        _sessions[session.Id] = session;
        await SendInitialAsync(session, framesOnly: false);
        return new LocalLink(this, session);
    }

    private sealed class LocalLink(Env3DServer server, ClientSession session) : ILocalLink
    {
        public Task SendAsync(string json) => server.HandleAsync(session, json);
        public ValueTask DisposeAsync() { server._sessions.TryRemove(session.Id, out _); return ValueTask.CompletedTask; }
    }

    /// <summary>接続直後に送る現在の状態。画像専用の接続には送らない。</summary>
    private async Task SendInitialAsync(ClientSession session, bool framesOnly)
    {
        _render?.Invalidate();   // 新しい接続にも最新の画像を送る
        if (framesOnly) return;
        await session.SendTextAsync(ProtocolJson.Serialize("sim.status", BuildStatus(0)));
        if (_render is not null) await session.SendTextAsync(ProtocolJson.Serialize("camera.state", ToMessage(_render.Camera)));
        if (_approximations is not null) await session.SendTextAsync(ApproximationsMessage());
        if (SceneSource is not null) await session.SendTextAsync(QuantityMessage());
    }

    private async Task RunSessionAsync(WebSocket ws, CancellationToken ct, bool framesOnly = false)
    {
        var session = new WebSocketSession(ws) { FramesOnly = framesOnly };
        _sessions[session.Id] = session;
        try
        {
            await SendInitialAsync(session, framesOnly);
            var buf = new byte[64 * 1024];
            var sb = new MemoryStream();
            while (ws.State == WebSocketState.Open && !ct.IsCancellationRequested)
            {
                var r = await ws.ReceiveAsync(buf, ct);
                if (r.MessageType == WebSocketMessageType.Close) break;
                sb.Write(buf, 0, r.Count);
                if (!r.EndOfMessage) continue;
                if (r.MessageType == WebSocketMessageType.Text && framesOnly && sb.Length == 1 && sb.GetBuffer()[0] == (byte)'a')
                {
                    // 画像専用の接続: 表示した 1 枚ごとの応答 (流量制御)。見送った分があれば最新を送り直す
                    Interlocked.Decrement(ref session.InFlight);
                    if (Interlocked.Exchange(ref session.Skipped, 0) == 1) _render?.Invalidate();
                }
                else if (r.MessageType == WebSocketMessageType.Text)
                    await HandleAsync(session, Encoding.UTF8.GetString(sb.GetBuffer(), 0, (int)sb.Length));
                sb.SetLength(0);
            }
        }
        catch (Exception ex) when (ex is WebSocketException or OperationCanceledException) { }
        finally
        {
            _sessions.TryRemove(session.Id, out _);
            if (ws.State == WebSocketState.Open)
            {
                try { await ws.CloseAsync(WebSocketCloseStatus.NormalClosure, null, CancellationToken.None); } catch (WebSocketException) { }
            }
        }
    }

    private async Task HandleAsync(ClientSession s, string json)
    {
        Envelope env;
        try { env = ProtocolJson.ParseEnvelope(json); }
        catch (JsonException ex)
        {
            await s.SendTextAsync(ProtocolJson.Serialize("error", new ErrorMessage("bad_json", ex.Message)));
            return;
        }
        try
        {
            switch (env.Type)
            {
                case "session.hello":
                    var hello = env.PayloadAsRecord<SessionHello>();
                    s.Transport = hello.PreferredTransport == FrameTransport.Shared && _sharedSink is not null
                        ? FrameTransport.Shared : FrameTransport.WebSocket;
                    if (s.Transport == FrameTransport.Shared) _sharedSink!.Repost();
                    _render?.Invalidate();
                    await s.SendTextAsync(ProtocolJson.Serialize("session.welcome", new SessionWelcome(
                        _options.ServerVersion, Envelope.CurrentVersion,
                        _host.Device?.Kind.ToString() ?? "None", _host.Device?.Name ?? "",
                        _host.Modules.Select(m => new ModuleInfo(m.Id.Value, m.DisplayName)).ToList(),
                        _sharedSink is null ? [FrameTransport.WebSocket] : [FrameTransport.WebSocket, FrameTransport.Shared],
                        FileDialogs is not null), env.Id));
                    if (_editor is not null && !s.FramesOnly)
                    {
                        await s.SendTextAsync(ProtocolJson.Serialize("scene.schemas", Schemas()));
                        await s.SendTextAsync(ProtocolJson.Serialize("scene.state", _editor.State()));
                    }
                    return;
                case "camera.set":
                    if (_render is null) return;
                    var cm = env.PayloadAsRecord<CameraMessage>();
                    if (cm.Position.Count != 3 || cm.Rotation.Count != 4 || !(cm.FovYDeg > 0 && cm.FovYDeg < 180)
                        || cm.Position.Concat(cm.Rotation).Any(v => !double.IsFinite(v)))
                        throw new ArgumentException("カメラの値が不正です");
                    _render.SetCamera(CameraState.FromPose(new Vec3d(cm.Position[0], cm.Position[1], cm.Position[2]),
                        new Quatd(cm.Rotation[0], cm.Rotation[1], cm.Rotation[2], cm.Rotation[3]), cm.FovYDeg, cm.PivotDistance));
                    return;   // 高頻度なので ack は返さない
                case "frame.done":
                    var fd = env.PayloadAsRecord<FrameDone>();
                    _sharedSink?.Done(fd.Plane, fd.Generation);
                    return;
                case "render.setResolution":
                    if (_render is null) return;
                    var rs = env.PayloadAsRecord<RenderSetResolution>();
                    // 上限は FullHD の画素数 (設計 02 §5)。少し余裕を見て 4K 相当までは受け付けない
                    if (rs.Width < 8 || rs.Height < 8 || (long)rs.Width * rs.Height > 1920L * 1080 + 8 * 4096)
                        throw new ArgumentException($"解像度 {rs.Width}×{rs.Height} は範囲外です");
                    _render.SetResolution(rs.Width, rs.Height);
                    return;
                case "sim.play": _host.Play(); break;
                case "sim.pause": _host.Pause(); break;
                case "sim.step": _host.StepFrames(Math.Max(1, env.PayloadAsRecord<SimStep>().Count)); break;
                case "sim.reset": _host.Reset(); break;
                case "sim.setTimeScale": _host.TimeScale.Requested = env.PayloadAsRecord<SimSetTimeScale>().Scale; break;
                case "scene.pick":
                {
                    var pk = env.PayloadAsRecord<ScenePick>();
                    if (pk.Position.Count != 3 || pk.Rotation.Count != 4 || !(pk.FovYDeg > 0 && pk.FovYDeg < 180) || !(pk.Aspect > 0)
                        || pk.Position.Concat(pk.Rotation).Append(pk.U).Append(pk.V).Any(v => !double.IsFinite(v)))
                        throw new ArgumentException("選択の値が不正です");
                    var cam = CameraState.FromPose(new Vec3d(pk.Position[0], pk.Position[1], pk.Position[2]),
                        new Quatd(pk.Rotation[0], pk.Rotation[1], pk.Rotation[2], pk.Rotation[3]).Normalized(), pk.FovYDeg, 1);
                    var hit = Editor().Pick(new Geometry.Shapes.Ray(cam.Position, cam.RayDirection(pk.U, pk.V, pk.Aspect)));
                    await s.SendTextAsync(ProtocolJson.Serialize("scene.picked", hit is { } h
                        ? new ScenePicked(h.Entity.Value, [h.Point.X, h.Point.Y, h.Point.Z], pk.Additive)
                        : new ScenePicked(null, null, pk.Additive), env.Id));
                    return;
                }
                case "sim.drag":
                {
                    var dg = env.PayloadAsRecord<SimDrag>();
                    if (dg.Position.Count != 3 || dg.Rotation.Count != 4 || !(dg.FovYDeg > 0 && dg.FovYDeg < 180) || !(dg.Aspect > 0)
                        || dg.Position.Concat(dg.Rotation).Append(dg.U).Append(dg.V).Any(v => !double.IsFinite(v)))
                        throw new ArgumentException("引っ張りの値が不正です");
                    var cam = CameraState.FromPose(new Vec3d(dg.Position[0], dg.Position[1], dg.Position[2]),
                        new Quatd(dg.Rotation[0], dg.Rotation[1], dg.Rotation[2], dg.Rotation[3]).Normalized(), dg.FovYDeg, 1);
                    // 引っ張りは物体モジュールのコマンド。サーバーはモジュールを知らないので、登録されたコマンドから作る
                    string type = dg.Phase switch { "begin" or "move" or "end" => "cmd.drag." + dg.Phase, _ => throw new ArgumentException("引っ張りの段階が不正です") };
                    var factory = _commandFactory ??= CommandFactory.FromModules(_host.Modules);
                    if (!factory.Has(type)) return;   // 物体モジュールがない
                    var o = cam.Position; var d = cam.RayDirection(dg.U, dg.V, dg.Aspect); var f = cam.Forward;
                    _host.Enqueue(factory.Create(type, System.Text.Json.JsonSerializer.SerializeToElement(new
                    {
                        Origin = new[] { o.X, o.Y, o.Z }, Direction = new[] { d.X, d.Y, d.Z }, Forward = new[] { f.X, f.Y, f.Z }, Stiffness = 0.0,
                    })));
                    return;
                }
                case "view.setQuantity":
                {
                    var vq = env.PayloadAsRecord<ViewSetQuantity>();
                    if (SceneSource is not { } src) return;
                    if (vq.Quantity is not null && src.Available.All(q => q.Key != vq.Quantity)) throw new ArgumentException($"色分けできない量です ({vq.Quantity})");
                    if (vq.Max is { } mx && !(mx > 0 && double.IsFinite(mx))) throw new ArgumentException("上限は正の数にしてください");
                    src.FixedMax = vq.Max;
                    src.Quantity = vq.Quantity;
                    _render?.Invalidate();
                    return;
                }
                case "scene.edit": Editor().ApplyRequest(env.PayloadAsRecord<SceneEditRequest>()); break;
                case "scene.undo": Editor().Undo(); break;
                case "scene.new":
                {
                    var blank = new Core.Scene.SceneDocument();
                    Editor().Load(blank);
                    ApplySceneCamera(blank);
                    break;
                }
                case "export.start":
                    StartExport(env.PayloadAsRecord<ExportStart>());
                    await s.SendTextAsync(ProtocolJson.Serialize("ack", new Ack(env.Type), env.Id));
                    return;
                case "sequence.start":
                    StartSequence(env.PayloadAsRecord<SequenceStart>());
                    await s.SendTextAsync(ProtocolJson.Serialize("ack", new Ack(env.Type), env.Id));
                    return;
                case "sequence.stop":
                    await StopSequence();
                    await s.SendTextAsync(ProtocolJson.Serialize("ack", new Ack(env.Type), env.Id));
                    return;
                case "export.cancel":
                    _exportCancel?.Cancel();
                    await s.SendTextAsync(ProtocolJson.Serialize("ack", new Ack(env.Type), env.Id));
                    return;
                case "sim.snapshotSave":
                {
                    if (_host.Status == Simulation.Control.SimStatus.Running) throw new InvalidOperationException("スナップショットは一時停止中に保存してください");
                    var dir = Path.Combine(ExportsFolder(), "snapshots");
                    Directory.CreateDirectory(dir);
                    string name = Rendering.Export.ImageExporter.SafeName(_editor?.State().Name ?? "scene");
                    string file = Path.Combine(dir, $"{name}_step{_host.Step.Value}{SnapshotExtension}");
                    for (int k = 2; File.Exists(file); k++) file = Path.Combine(dir, $"{name}_step{_host.Step.Value}_{k}{SnapshotExtension}");
                    Snapshot.Save(_host, file);
                    _hub.Raise(Severity.Info, "snapshot", $"スナップショットを保存しました: {file}", _host.Step);
                    break;
                }
                case "sim.snapshotList":
                {
                    var dir = Path.Combine(ExportsFolder(), "snapshots");
                    var list = Directory.Exists(dir)
                        ? Directory.GetFiles(dir, "*" + SnapshotExtension).OrderByDescending(File.GetLastWriteTimeUtc).Select(Path.GetFileName).OfType<string>().ToList()
                        : [];
                    await s.SendTextAsync(ProtocolJson.Serialize("sim.snapshots", new SimSnapshots(dir, list), env.Id));
                    return;
                }
                case "sim.snapshotLoad":
                {
                    if (_host.Status == Simulation.Control.SimStatus.Running) throw new InvalidOperationException("スナップショットは一時停止中に読み込んでください");
                    var n = env.PayloadAsRecord<SimSnapshotLoad>().Name;
                    if (string.IsNullOrEmpty(n) || n != Path.GetFileName(n) || !n.EndsWith(SnapshotExtension, StringComparison.OrdinalIgnoreCase))
                        throw new ArgumentException("スナップショットの名前が正しくありません");
                    var file = Path.Combine(ExportsFolder(), "snapshots", n);
                    Snapshot.Load(_host, file);
                    if (_editor is not null && _host.CurrentScene is { } sc) _editor.Adopt(sc);
                    _hub.Raise(Severity.Info, "snapshot", $"スナップショットを読み込みました: {n} (ステップ {_host.Step.Value})", _host.Step);
                    break;
                }
                case "sim.csvStart":
                {
                    var req = env.PayloadAsRecord<SimCsvStart>();
                    if (req.EverySteps < 1 || req.EverySteps > 1_000_000) throw new ArgumentException("記録の間隔は 1 以上のステップ数です");
                    if (_host.State is null) throw new InvalidOperationException("シーンがありません");
                    StopCsv();
                    var dir = Path.Combine(ExportsFolder(), "csv");
                    string name = Rendering.Export.ImageExporter.SafeName(_editor?.State().Name ?? "scene");
                    _csv = new CsvRecorder(_host, _monitor, Path.Combine(dir, $"{name}_{DateTime.Now:yyyyMMdd-HHmmss}.csv"), req.EverySteps);
                    await BroadcastAsync(ProtocolJson.Serialize("sim.csv", new SimCsvStatus(true, _csv.Path, _csv.Rows)));
                    break;
                }
                case "sim.csvStop":
                {
                    var path = _csv?.Path; long rows = _csv?.Rows ?? 0;
                    StopCsv();
                    if (path is not null) _hub.Raise(Severity.Info, "csv", $"CSV を書き出しました ({rows} 行): {path}", _host.Step);
                    await BroadcastAsync(ProtocolJson.Serialize("sim.csv", new SimCsvStatus(false, path, rows)));
                    break;
                }
                case "sim.recomputeEstimate":
                {
                    var req = env.PayloadAsRecord<SimRecomputeEstimate>();
                    var r = new Simulation.Modules.Refinement(req.TimeFactor, req.SpaceFactor);
                    if (!r.IsValid) throw new ArgumentException("再計算の倍率が正しくありません");
                    await s.SendTextAsync(ProtocolJson.Serialize("sim.recompute", RecomputeStatus("estimate") with { EstimateSeconds = Recomputation.Estimate(_host, r) }, env.Id));
                    return;
                }
                case "sim.recomputeStart":
                    StartRecompute(env.PayloadAsRecord<SimRecomputeStart>());
                    break;
                case "sim.recomputeCancel":
                    _recomputeCancel?.Cancel();
                    break;
                case "sim.recomputeView":
                    await SwitchRecomputeViewAsync(env.PayloadAsRecord<SimRecomputeView>().Result);
                    break;
                case "scene.list":
                {
                    var f = Files();
                    await s.SendTextAsync(ProtocolJson.Serialize("scene.files", new SceneFileList(f.Root,
                        f.List().Select(x => new SceneFileInfo(x.Path, x.Name, x.Sample)).ToList()), env.Id));
                    return;
                }
                case "scene.open":
                {
                    var full = Files().Resolve(env.PayloadAsRecord<SceneOpen>().Path);
                    OpenFile(full);
                    break;
                }
                case "scene.save":
                {
                    var p = env.PayloadAsRecord<SceneSave>().Path;
                    var full = p is null ? Editor().FilePath ?? throw new InvalidOperationException("保存先がありません (名前を付けて保存してください)") : Files().Resolve(p);
                    StoreCamera();
                    Editor().Save(Files(), full);
                    break;
                }
                case "scene.openDialog":
                {
                    var d = FileDialogs ?? throw new InvalidOperationException("標準ダイアログは使えません");
                    var chosen = await d.OpenSceneAsync(Editor().SceneDirectory ?? Files().Root);
                    if (chosen is null) { await s.SendTextAsync(ProtocolJson.Serialize("ack", new Ack(env.Type), env.Id)); return; }
                    OpenFile(Files().Allow(chosen));
                    break;
                }
                case "scene.saveAsDialog":
                {
                    var d = FileDialogs ?? throw new InvalidOperationException("標準ダイアログは使えません");
                    var ed = Editor();
                    var chosen = await d.SaveSceneAsync(ed.SceneDirectory ?? Files().Root, ed.FilePath is null ? "新しいシーン" : Path.GetFileNameWithoutExtension(ed.FilePath));
                    if (chosen is null) { await s.SendTextAsync(ProtocolJson.Serialize("ack", new Ack(env.Type), env.Id)); return; }
                    StoreCamera();
                    ed.Save(Files(), Files().Resolve(Files().Allow(chosen.EndsWith(SceneFiles.Extension, StringComparison.OrdinalIgnoreCase) ? chosen : chosen + SceneFiles.Extension)));
                    break;
                }
                case "scene.redo": Editor().Redo(); break;
                default:
                    await s.SendTextAsync(ProtocolJson.Serialize("error", new ErrorMessage("unknown_type", $"未対応のメッセージ: {env.Type}"), env.Id));
                    return;
            }
            await s.SendTextAsync(ProtocolJson.Serialize("ack", new Ack(env.Type), env.Id));
            await BroadcastAsync(ProtocolJson.Serialize("sim.status", BuildStatus(0)));
        }
        catch (Exception ex) when (ex is InvalidOperationException or ArgumentException or JsonException or Core.Scene.SceneEditException
                                       or IOException or UnauthorizedAccessException)
        {
            await s.SendTextAsync(ProtocolJson.Serialize("error", new ErrorMessage("rejected", ex.Message), env.Id));
        }
    }

    /// <summary>シーンの編集窓口 (なければ編集は受け付けない)。設定すると変更のたびに scene.state を全員へ送る。</summary>
    public SceneEditor? SceneEditor
    {
        get => _editor;
        set
        {
            if (_editor is not null) _editor.Changed -= OnSceneChanged;
            _editor = value;
            if (value is not null) value.Changed += OnSceneChanged;
        }
    }
    private SceneEditor? _editor;

    /// <summary>シーンファイルの置き場 (なければ開く・保存は受け付けない)。</summary>
    public SceneFiles? SceneFiles { get; set; }
    /// <summary>ホストの標準ダイアログ (Windows ホストのみ)。</summary>
    public ISceneFileDialogs? FileDialogs { get; set; }

    private SceneFiles Files() => SceneFiles ?? throw new InvalidOperationException("シーンファイルは扱えません");

    private void OpenFile(string full)
    {
        if (!File.Exists(full)) throw new ArgumentException($"ファイルがありません: {Files().Display(full)}");
        var scene = Files().Load(full);
        Editor().Load(scene, full);
        ApplySceneCamera(scene);
    }

    /// <summary>シーンに記録されたカメラにする (開いたとき・新規のとき)。全員へ camera.state を送る。</summary>
    private void ApplySceneCamera(Core.Scene.SceneDocument scene)
    {
        if (_render is null) return;
        var c = scene.Camera;
        _render.SetCamera(CameraState.LookAt(c.Position, c.Target, c.FovYDeg));
        _ = BroadcastAsync(ProtocolJson.Serialize("camera.state", ToMessage(_render.Camera)));
    }

    /// <summary>今のカメラをシーンに書き込む (保存の前)。注視点はカメラ操作の基準距離の先。</summary>
    private void StoreCamera()
    {
        if (_render is null) return;
        var c = _render.Camera;
        Editor().SetCamera(new Core.Scene.CameraDocument { Position = c.Position, Target = c.Position + c.Forward * c.PivotDistance, FovYDeg = c.FovYDeg });
    }

    private SceneSchemas? _schemas;

    /// <summary>共通コンポーネントと各モジュールのコンポーネントの欄、物性値のプリセット。</summary>
    private SceneSchemas Schemas() => _schemas ??= BuildSchemas();

    private SceneSchemas BuildSchemas()
    {
        var schemas = Core.Scene.CommonSchemas.All.Cast<Core.Scene.IComponentSchema>()
            .Concat(_host.Modules.SelectMany(m => m.Components))
            .Append(Core.Scene.CommonSchemas.Render)   // シーンの描画設定 (コンポーネントではない。Inspector で物体を選んでいないときに使う)
            .GroupBy(c => c.Name).Select(g => g.First())
            .Select(c => new ComponentSchemaInfo(c.Name, c.DisplayName,
                c.Fields.Select(f => new FieldInfo(f.Key, f.DisplayName, f.Kind, f.Unit, f.Min, f.Max,
                    f.Default is null ? null : JsonSerializer.SerializeToElement(f.Default), f.EnumValues, f.Description)).ToList(),
                Core.Scene.CommonSchemas.DefaultValue(c)))
            .ToList();
        var presets = Core.Scene.MaterialPresetFile.LoadBuiltIn();
        return new SceneSchemas(schemas,
            presets.Presets.Select(p => new MaterialPresetInfo(p.Key, p.DisplayName, p.BaseColor, p.Physical, p.Note)).ToList(), presets.Source);
    }

    private SceneEditor Editor() => _editor ?? throw new InvalidOperationException("シーンの編集はできません");

    // ---- 高解像度出力 (設計 04 §7) ----

    /// <summary>出力に使う描画器 (GPU を共有する)。null なら出力できない。</summary>
    public Rendering.Export.ImageExporter? Exporter { get; set; }
    private CancellationTokenSource? _exportCancel;
    private Task? _exportTask;

    /// <summary>出力中の処理 (テストで終わりを待つ)。</summary>
    public Task? ExportTask => _exportTask;

    public const string SnapshotExtension = ".e3snap";
    private CsvRecorder? _csv;

    private void StopCsv()
    {
        _csv?.Dispose();
        _csv = null;
    }

    private string ExportsFolder() => _options.ExportsRoot
        ?? Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "Environment3D", "exports");

    private void StartExport(ExportStart req)
    {
        var exporter = Exporter ?? throw new InvalidOperationException("高解像度出力は使えません");
        if (_render is null) throw new InvalidOperationException("描画がありません");
        if (req.Width < 16 || req.Height < 16 || req.Width > 8192 || req.Height > 8192) throw new ArgumentException("出力の大きさは 16〜8192 画素です");
        if (req.SamplesPerPixel < 1 || req.SamplesPerPixel > 65536 || req.MaxBounces < 1 || req.MaxBounces > 64) throw new ArgumentException("光線数・反射回数が正しくありません");
        if (_exportTask is { IsCompleted: false }) throw new InvalidOperationException("出力中です");
        _host.EnterExclusive(Simulation.Control.SimStatus.Exporting);   // Paused 以外なら例外 (要件 §5.1)
        var view = _render.CurrentView();
        var suspended = _render.Suspend();   // 同じ GPU を使うので、出力の間は画面の描画を止める
        var camera = _render.Camera;
        var set = new Rendering.Export.ExportSettings(req.Width, req.Height, req.SamplesPerPixel, req.MaxBounces, req.Png16);
        var cts = new CancellationTokenSource();
        _exportCancel = cts;
        long step = _host.Step.Value;
        double time = _host.Time;
        string name = _editor?.State().Name ?? "scene";
        var render = _host.CurrentScene?.Render ?? new Core.Scene.RenderSettingsDocument();
        _exportTask = Task.Run(async () =>
        {
            var last = System.Diagnostics.Stopwatch.StartNew();
            var progress = new Progress(p =>
            {
                if (last.ElapsedMilliseconds < 200 && p.Fraction < 1) return;   // 送りすぎない
                last.Restart();
                _ = BroadcastAsync(ProtocolJson.Serialize("export.status", new ExportStatus("running", p.Fraction, p.Remaining?.TotalSeconds, Width: req.Width, Height: req.Height)));
            });
            try
            {
                var r = exporter.Render(view, camera, set, progress, cts.Token);
                string path = Rendering.Export.ImageExporter.Save(r, ExportsFolder(), name, step, time, camera, set, render, DateTime.Now);
                _hub.Raise(Severity.Info, "export", $"画像を書き出しました: {path}", _host.Step);
                await BroadcastAsync(ProtocolJson.Serialize("export.status", new ExportStatus("done", 1, 0, path, Width: req.Width, Height: req.Height)));
            }
            catch (OperationCanceledException)
            {
                await BroadcastAsync(ProtocolJson.Serialize("export.status", new ExportStatus("cancelled", 0, Width: req.Width, Height: req.Height)));
            }
            catch (Exception ex)
            {
                _hub.Raise(Severity.Error, "export", $"画像を書き出せません: {ex.Message}", _host.Step);
                await BroadcastAsync(ProtocolJson.Serialize("export.status", new ExportStatus("failed", 0, Error: ex.Message, Width: req.Width, Height: req.Height)));
            }
            finally
            {
                suspended.Dispose();
                _host.ExitExclusive();
                cts.Dispose();
            }
        });
    }

    // ---- 精密再計算 (設計 06 §6.3) ----

    /// <summary>操作履歴 (再計算は記録を頭から再生する)。null なら再計算できない。</summary>
    public RunLog? RunLog { get; set; }
    private CancellationTokenSource? _recomputeCancel;
    private Task? _recomputeTask;
    private Recomputation? _recompute;
    private MemoryStream? _recomputeOriginal;   // 結果を表示している間の元の状態
    private SimRecomputeStatus _recomputeStatus = new("idle");

    /// <summary>再計算の処理 (テストで終わりを待つ)。</summary>
    public Task? RecomputeTask => _recomputeTask;

    private SimRecomputeStatus RecomputeStatus(string state) =>
        _recomputeStatus with { State = state, ViewingResult = _recomputeOriginal is not null, Error = null };

    private readonly object _recomputeGate = new();
    private Task _recomputeSends = Task.CompletedTask;

    /// <summary>再計算の状態を送る。送った順に届くよう、前の送信の後につなぐ。</summary>
    private Task SendRecomputeAsync(SimRecomputeStatus st)
    {
        string json = ProtocolJson.Serialize("sim.recompute", st);
        lock (_recomputeGate)
        {
            _recomputeStatus = st;
            return _recomputeSends = _recomputeSends.ContinueWith(_ => BroadcastAsync(json), TaskScheduler.Default).Unwrap();
        }
    }

    private void StartRecompute(SimRecomputeStart req)
    {
        var log = RunLog ?? throw new InvalidOperationException("精密再計算は使えません (操作履歴がありません)");
        var r = new Simulation.Modules.Refinement(req.TimeFactor, req.SpaceFactor);
        if (!r.IsValid) throw new ArgumentException("再計算の倍率は時間 1/2, 1/4, 1/8、空間 ×1, ×2 です");
        if (!(req.Tolerance > 0) || !double.IsFinite(req.Tolerance)) throw new ArgumentException("許容値は正の数です");
        if (_recomputeTask is { IsCompleted: false }) throw new InvalidOperationException("再計算中です");
        if (_recomputeOriginal is not null) throw new InvalidOperationException("再計算の結果を表示中です。元の状態に戻してから始めてください");
        var run = log.Snapshot() ?? throw new InvalidOperationException("操作履歴がありません");
        _host.EnterExclusive(Simulation.Control.SimStatus.Recomputing);   // Paused 以外なら例外 (要件 §5.2)
        _recompute?.Dispose();
        _recompute = null;
        var cts = new CancellationTokenSource();
        _recomputeCancel = cts;
        long step = _host.Step.Value;
        double time = _host.Time;
        double? estimate = Recomputation.Estimate(_host, r);
        var names = (_host.CurrentScene?.Entities ?? []).ToDictionary(e => e.Id, e => e.Name);
        var baseStatus = new SimRecomputeStatus("running", EstimateSeconds: estimate, TargetStep: step, TargetTime: time);
        _ = SendRecomputeAsync(baseStatus);
        _recomputeTask = Task.Run(async () =>
        {
            try
            {
                // 画面の状態 (_host) は Recomputing で止まったまま。再計算は別のホストで CPU 上で行う
                // (画面の描画と GPU を取り合わないため。GPU を使うモジュールが増えたら別ストリームを使う)
                // 進捗は計算のスレッドで同期的に送る (Progress<T> は後から届き、終了の知らせを上書きすることがある)
                var progress = new InlineProgress<RecomputeProgress>(p =>
                {
                    if (p.Fraction < 1)
                        _ = SendRecomputeAsync(baseStatus with { Fraction = p.Fraction, ElapsedSeconds = p.ElapsedSeconds, RemainingSeconds = p.RemainingSeconds });
                });
                var re = Recomputation.Run(run, _host.Modules, null, r, _host, req.Tolerance, progress, cts.Token);
                var x = re.Result;
                _recompute = re;
                var sum = new RecomputeSummary(r.TimeFactor, r.SpaceFactor, x.TargetTime, x.Steps, x.MaxPositionDiff, x.MaxVelocityDiff,
                    x.SystemSize, x.RelativeDiff, x.Tolerance, x.Warning, x.Worst is { } w && names.TryGetValue(w, out var n) ? n : null,
                    x.Compared, x.ElapsedSeconds);
                string msg = $"精密再計算 (刻み 1/{r.TimeFactor}{(r.SpaceFactor > 1 ? $"・分割 ×{r.SpaceFactor}" : "")}): 位置の差の最大 {x.MaxPositionDiff:G3} m (系の大きさの {x.RelativeDiff:E2})";
                _hub.Raise(x.Warning ? Severity.Warning : Severity.Info, "recompute",
                    x.Warning ? msg + $"。許容値 {x.Tolerance:G3} を超えています。画面の結果は刻みに敏感です" : msg, _host.Step);
                _host.ExitExclusive();   // 知らせる前に一時停止へ戻す (受け取ってすぐ表示を切り替えられるように)
                await SendRecomputeAsync(baseStatus with { State = "done", Fraction = 1, ElapsedSeconds = x.ElapsedSeconds, RemainingSeconds = 0, Result = sum });
            }
            catch (OperationCanceledException)
            {
                _host.ExitExclusive();
                await SendRecomputeAsync(baseStatus with { State = "cancelled" });
            }
            catch (Exception ex)
            {
                _hub.Raise(Severity.Error, "recompute", $"精密再計算ができません: {ex.Message}", _host.Step);
                _host.ExitExclusive();
                await SendRecomputeAsync(baseStatus with { State = "failed", Error = ex.Message });
            }
            finally
            {
                _host.ExitExclusive();
                cts.Dispose();
            }
        });
    }

    /// <summary>表示を再計算の結果 / 元の状態に切り替える (スナップショットとして入れ替える)。</summary>
    private async Task SwitchRecomputeViewAsync(bool result)
    {
        if (_host.Status is not (Simulation.Control.SimStatus.Paused or Simulation.Control.SimStatus.Ready))
            throw new InvalidOperationException("表示の切り替えは一時停止中に行ってください");
        if (result)
        {
            var re = _recompute ?? throw new InvalidOperationException("再計算の結果がありません");
            if (_recomputeOriginal is not null) return;
            var original = new MemoryStream();
            Snapshot.Save(_host, original, RunLog);
            using var fine = new MemoryStream();
            Snapshot.Save(re.Host, fine);
            fine.Position = 0;
            Snapshot.Load(_host, fine);
            _recomputeOriginal = original;
            _hub.Raise(Severity.Info, "recompute", "再計算の結果を表示しています (時間刻みも再計算のものです)", _host.Step);
        }
        else
        {
            var original = _recomputeOriginal;
            if (original is null) return;
            original.Position = 0;
            Snapshot.Load(_host, original, RunLog);
            _recomputeOriginal = null;
            original.Dispose();
            _hub.Raise(Severity.Info, "recompute", "元の状態に戻しました", _host.Step);
        }
        if (_editor is not null && _host.CurrentScene is { } sc) _editor.Adopt(sc);
        await SendRecomputeAsync(_recomputeStatus with { ViewingResult = _recomputeOriginal is not null });
    }

    private sealed class InlineProgress<T>(Action<T> report) : IProgress<T>
    {
        public void Report(T value) => report(value);
    }

    // ---- 連番画像 (設計 04 §8) ----

    private SequenceSink? _seqSink;
    private string _seqFolder = "";
    private int _seqTotal;

    /// <summary>連番の処理 (高画質の連番。テストで終わりを待つ)。</summary>
    public Task? SequenceTask { get; private set; }

    /// <summary>実時間の連番の受け口 (テスト用)。</summary>
    public SequenceSink? RealtimeSequence => _seqSink;

    private string NewSequenceFolder(string mode)
    {
        string name = Rendering.Export.ImageExporter.SafeName(_editor?.State().Name ?? "scene");
        string dir = Path.Combine(ExportsFolder(), $"{name}_{DateTime.Now:yyyyMMdd-HHmmss}_{mode}");
        for (int k = 2; Directory.Exists(dir); k++) dir = Path.Combine(ExportsFolder(), $"{name}_{DateTime.Now:yyyyMMdd-HHmmss}_{mode}_{k}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    private void StartSequence(SequenceStart req)
    {
        if (_render is null) throw new InvalidOperationException("描画がありません");
        if (req.Every < 1 || req.Every > 1_000_000) throw new ArgumentException("間隔は 1 以上のステップ数です");
        if (req.Frames < 0 || req.Frames > 1_000_000) throw new ArgumentException("枚数が正しくありません");
        if (_seqSink is not null || SequenceTask is { IsCompleted: false }) throw new InvalidOperationException("連番を保存中です");
        if (req.Mode == "realtime") StartRealtimeSequence(req);
        else if (req.Mode == "offline") StartOfflineSequence(req);
        else throw new ArgumentException($"連番の種類が正しくありません: {req.Mode}");
    }

    private void StartRealtimeSequence(SequenceStart req)
    {
        _seqFolder = NewSequenceFolder("realtime");
        _seqTotal = req.Frames;
        string folder = _seqFolder;
        SequenceSink? sink = null;
        sink = new SequenceSink(folder, _host.Step.Value, req.Every, req.Frames,
            (n, step) =>
            {
                bool end = req.Frames > 0 && n >= req.Frames;
                _ = BroadcastAsync(ProtocolJson.Serialize("sequence.status", new SequenceStatus(end ? "done" : "running", "realtime", n, req.Frames, folder, step,
                    req.Frames > 0 ? (double)n / req.Frames : 0)));
                if (end) { _render!.RemoveSink(sink!); if (ReferenceEquals(_seqSink, sink)) _seqSink = null; }
            },
            err =>
            {
                _hub.Raise(Severity.Error, "export", $"連番を書き出せません: {err}", _host.Step);
                _ = BroadcastAsync(ProtocolJson.Serialize("sequence.status", new SequenceStatus("failed", "realtime", sink!.Count, req.Frames, folder, Error: err)));
                _render!.RemoveSink(sink!);
                if (ReferenceEquals(_seqSink, sink)) _seqSink = null;
            });
        _seqSink = sink;
        _render!.AddSink(sink);
        _render!.Invalidate();   // 今のステップを 1 枚目にする
        _ = BroadcastAsync(ProtocolJson.Serialize("sequence.status", new SequenceStatus("running", "realtime", 0, req.Frames, folder, _host.Step.Value)));
    }

    private async Task StopSequence()
    {
        if (_seqSink is { } sink)
        {
            _render?.RemoveSink(sink);
            _seqSink = null;
            await sink.Flush();
            _hub.Raise(Severity.Info, "export", $"連番を {sink.Count} 枚書き出しました: {_seqFolder}", _host.Step);
            await BroadcastAsync(ProtocolJson.Serialize("sequence.status", new SequenceStatus("stopped", "realtime", sink.Count, _seqTotal, _seqFolder, _host.Step.Value)));
        }
        _exportCancel?.Cancel();   // 高画質の連番は書き出しの中止で止める
    }

    private void StartOfflineSequence(SequenceStart req)
    {
        var exporter = Exporter ?? throw new InvalidOperationException("高解像度出力は使えません");
        if (req.Frames < 1) throw new ArgumentException("高画質の連番は枚数を指定してください");
        if (req.Width < 16 || req.Height < 16 || req.Width > 8192 || req.Height > 8192) throw new ArgumentException("出力の大きさは 16〜8192 画素です");
        if (req.SamplesPerPixel < 1 || req.SamplesPerPixel > 65536 || req.MaxBounces < 1 || req.MaxBounces > 64) throw new ArgumentException("光線数・反射回数が正しくありません");
        if (_exportTask is { IsCompleted: false }) throw new InvalidOperationException("出力中です");
        _host.EnterExclusive(Simulation.Control.SimStatus.Exporting);   // Paused 以外なら例外
        string folder;
        try { folder = NewSequenceFolder("offline"); }
        catch { _host.ExitExclusive(); throw; }
        var rl = _render!;
        var suspended = rl.Suspend();
        var camera = rl.Camera;
        var set = new Rendering.Export.ExportSettings(req.Width, req.Height, req.SamplesPerPixel, req.MaxBounces, req.Png16);
        var cts = new CancellationTokenSource();
        _exportCancel = cts;
        string name = _editor?.State().Name ?? "scene";
        var render = _host.CurrentScene?.Render ?? new Core.Scene.RenderSettingsDocument();
        var status = (string state, int saved, double frac, string? err) =>
            BroadcastAsync(ProtocolJson.Serialize("sequence.status", new SequenceStatus(state, "offline", saved, req.Frames, folder, _host.Step.Value, frac, err)));
        _exportTask = SequenceTask = Task.Run(async () =>
        {
            int saved = 0;
            try
            {
                await status("running", 0, 0, null);
                for (int i = 0; i < req.Frames; i++)
                {
                    if (i > 0) _host.StepWhileExclusive(req.Every);   // 通常の実行と同じ進め方
                    var view = rl.CurrentView();
                    var last = System.Diagnostics.Stopwatch.StartNew();
                    int k = i;
                    var progress = new Progress(p =>
                    {
                        if (last.ElapsedMilliseconds < 500) return;
                        last.Restart();
                        _ = status("running", k, (k + p.Fraction) / req.Frames, null);
                    });
                    var r = exporter.Render(view, camera, set, progress, cts.Token);
                    string png = Path.Combine(folder, SequenceSink.FrameName(i, view.Step));
                    Rendering.Export.ImageExporter.WriteTo(png, r, name, view.Step, view.Time, camera, set, render, DateTime.Now);
                    saved = i + 1;
                    await status("running", saved, (double)saved / req.Frames, null);
                }
                _hub.Raise(Severity.Info, "export", $"連番を {saved} 枚書き出しました: {folder}", _host.Step);
                await status("done", saved, 1, null);
            }
            catch (OperationCanceledException)
            {
                await status("stopped", saved, (double)saved / req.Frames, null);
            }
            catch (Exception ex)
            {
                _hub.Raise(Severity.Error, "export", $"連番を書き出せません: {ex.Message}", _host.Step);
                await status("failed", saved, (double)saved / req.Frames, ex.Message);
            }
            finally
            {
                suspended.Dispose();
                _host.ExitExclusive();
                rl.Invalidate();
                cts.Dispose();
            }
        });
    }

    /// <summary>同期で呼ばれる進捗 (IProgress の既定は SynchronizationContext に送るため自前で持つ)。</summary>
    private sealed class Progress(Action<Rendering.Export.ExportProgress> a) : IProgress<Rendering.Export.ExportProgress>
    {
        public void Report(Rendering.Export.ExportProgress value) => a(value);
    }

    private void OnSceneChanged(SceneEditor e) => _ = BroadcastAsync(ProtocolJson.Serialize("scene.state", e.State()));

    // 近似の一覧はコンパイル時に作り直されるので、シミュレーションのロック内で読む
    private string? _lastTimings;

    /// <summary>処理時間の内訳 (S13-T01)。小数 2 桁に丸め、変わったときだけ送る。</summary>
    private string TimingsMessage()
    {
        var t = _host.Profiler.Current;
        static double R(double v) => Math.Round(v, 2);
        return ProtocolJson.Serialize("diag.timings", new DiagTimings(R(t.FrameMs), R(t.FrameMaxMs), R(t.PhysicsMs), R(t.MonitorMs), R(t.PublishMs), R(t.OtherMs),
            R(t.StepsPerFrame), [.. t.Modules.Select(m => new ModuleTimingInfo(m.Module, R(m.Ms)))], R(_render?.LastRenderMs ?? 0), R(_render?.LastViewMs ?? 0),
            Math.Max(1, _host.MonitorInterval) * (_monitor?.IntervalFactor ?? 1)));
    }

    private string ApproximationsMessage() => ProtocolJson.Serialize("diag.approximations", new DiagApproximations(
        _host.WithLock(_ => _approximations!.Active.ToList()).Select(e => new ApproximationInfo(e.Descriptor.Key, e.Owner, e.Descriptor.DisplayName, e.Descriptor.Description,
            e.Descriptor.ValidityText, e.LastResult.InRange, e.LastResult.Reason)).ToList()));

    private static CameraMessage ToMessage(CameraState c) => new(
        [c.Position.X, c.Position.Y, c.Position.Z], [c.Rotation.X, c.Rotation.Y, c.Rotation.Z, c.Rotation.W], c.FovYDeg, c.PivotDistance);

    private Protocol.SimStatus BuildStatus(double stepsPerSecond) => new(
        (SimStatusKind)(int)_host.Status, _host.Step.Value, _host.Time,
        _host.TimeScale.Requested, _host.TimeScale.Effective, _host.TimeScale.IsTooHeavy,
        stepsPerSecond, _render?.Fps ?? 0, _host.FaultMessage, _host.Status == Simulation.Control.SimStatus.Running ? _host.LastFrameCost * 1000 : 0);

    private async Task StatusLoopAsync(CancellationToken ct)
    {
        var sw = Stopwatch.StartNew();
        double lastSeries = 0, lastT = 0, lastTimings = 0;
        long lastSteps = 0;
        using var timer = new PeriodicTimer(_options.StatusInterval);
        try
        {
            while (await timer.WaitForNextTickAsync(ct))
            {
                if (_sessions.IsEmpty) continue;
                double now = sw.Elapsed.TotalSeconds;
                long steps = Interlocked.Read(ref _stepsCounted);
                double sps = now > lastT ? (steps - lastSteps) / (now - lastT) : 0;
                lastSteps = steps; lastT = now;
                await BroadcastAsync(ProtocolJson.Serialize("sim.status", BuildStatus(sps)));
                if (_monitor is not null && now - lastSeries >= _options.SeriesInterval.TotalSeconds)
                {
                    lastSeries = now;
                    var series = _monitor.Tracks.Select(t => new InvariantSeries(t.Invariant.Key, t.Invariant.DisplayName,
                        t.Baseline, t.LastValue, t.MaxError, t.History.Select(p => new SeriesPoint(p.Step, p.Error)).ToList(), t.Applicable)).ToList();
                    if (series.Count > 0)
                        await BroadcastAsync(ProtocolJson.Serialize("diag.series", new DiagSeries(series, _monitor.NoticeThreshold, _monitor.WarningThreshold)));
                }
                if (now - lastTimings >= _options.SeriesInterval.TotalSeconds)
                {
                    lastTimings = now;
                    var tmsg = TimingsMessage();
                    if (tmsg != _lastTimings) { _lastTimings = tmsg; await BroadcastAsync(tmsg); }
                }
                if (_approximations is not null)
                {
                    var msg = ApproximationsMessage();
                    if (msg != _lastApproximations) { _lastApproximations = msg; await BroadcastAsync(msg); }
                }
                if (SceneSource is not null)
                {
                    var qmsg = QuantityMessage();
                    if (qmsg != _lastQuantity) { _lastQuantity = qmsg; await BroadcastAsync(qmsg); }
                    var sd = SceneSource.SpeedDistribution;
                    if (!ReferenceEquals(sd, _lastSpeed))
                    {
                        _lastSpeed = sd;
                        if (sd is not null)
                            await BroadcastAsync(ProtocolJson.Serialize("diag.speedDistribution", new DiagSpeedDistribution(sd.BinWidth, sd.Measured, sd.Theory, sd.MeanSquare, sd.Count)));
                    }
                }
            }
        }
        catch (OperationCanceledException) { }
    }

    private void OnDiag(DiagnosticsEvent e)
    {
        var msg = ProtocolJson.Serialize("diag.event", new DiagEvent((SeverityKind)(int)e.Severity, e.Source, e.Message,
            e.EntityIds.Select(x => x.Value).ToList(), e.Step.Value));
        _ = BroadcastAsync(msg);
    }

    private async Task BroadcastAsync(string text)
    {
        foreach (var s in _sessions.Values) if (!s.FramesOnly) await s.SendTextAsync(text);
    }

    /// <summary>WebSocket 転送路を選んだ全セッションに送るフレームの転送路を作る。</summary>
    public IFrameSink CreateWebSocketFrameSink() => new WebSocketFrameSink(async data =>
    {
        foreach (var s in _sessions.Values)
        {
            if (!s.WantsFrames || s.Transport != FrameTransport.WebSocket) continue;
            if (s.FramesOnly)
            {
                // 表示が追いつかない接続には送らない (遅延が積み上がるため)。応答 ('a') が来たら最新を送り直す
                if (Volatile.Read(ref s.InFlight) >= 2) { Volatile.Write(ref s.Skipped, 1); continue; }
                Interlocked.Increment(ref s.InFlight);
            }
            await s.SendBinaryAsync(data);
        }
    });

    public async ValueTask DisposeAsync()
    {
        _hub.Raised -= OnDiag;
        if (_render is not null && _wsSink is not null) _render.RemoveSink(_wsSink);
        if (_render is not null && _sharedSink is not null) _render.RemoveSink(_sharedSink);
        await _cts.CancelAsync();
        if (_statusLoop is not null) await _statusLoop;
        if (_app is not null) { await _app.StopAsync(); await _app.DisposeAsync(); }
        _cts.Dispose();
    }

    private abstract class ClientSession
    {
        public Guid Id { get; } = Guid.NewGuid();
        public FrameTransport Transport { get; set; } = FrameTransport.WebSocket;
        /// <summary>画像専用の接続 (状態のメッセージは放送しない)。</summary>
        public bool FramesOnly { get; init; }
        /// <summary>送ったが応答 (表示した) が来ていないフレーム数。画像専用の接続のみ。</summary>
        public int InFlight;
        public int Skipped;
        /// <summary>フレームのバイナリを受け取る接続か (同一プロセスの画面は受け取らない)。</summary>
        public virtual bool WantsFrames => true;
        public abstract Task SendTextAsync(string text);
        public abstract Task SendBinaryAsync(ReadOnlyMemory<byte> data);
    }

    private sealed class LocalSession(Func<string, Task> onMessage) : ClientSession
    {
        public override bool WantsFrames => false;
        public override Task SendTextAsync(string text) => onMessage(text);
        public override Task SendBinaryAsync(ReadOnlyMemory<byte> data) => Task.CompletedTask;
    }

    private sealed class WebSocketSession(WebSocket ws) : ClientSession
    {
        private readonly SemaphoreSlim _sendLock = new(1, 1);

        public override Task SendTextAsync(string text) => SendAsync(Encoding.UTF8.GetBytes(text), WebSocketMessageType.Text);
        public override Task SendBinaryAsync(ReadOnlyMemory<byte> data) => SendAsync(data, WebSocketMessageType.Binary);

        private async Task SendAsync(ReadOnlyMemory<byte> data, WebSocketMessageType type)
        {
            await _sendLock.WaitAsync();
            try
            {
                if (ws.State == WebSocketState.Open) await ws.SendAsync(data, type, true, CancellationToken.None);
            }
            catch (WebSocketException) { }
            finally { _sendLock.Release(); }
        }
    }
}
