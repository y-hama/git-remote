using System.Net.WebSockets;
using System.Text;
using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Protocol;
using Env3D.Rendering;
using Env3D.Rendering.Export;
using Env3D.Server;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;

namespace Env3D.Integration.Tests;

/// <summary>高解像度出力の要求 (export.start / export.cancel / export.status)。設計 04 §7。</summary>
public sealed class ExportServerTests : IAsyncLifetime
{
    private readonly ComputeDevice _dev = ComputeDevice.Create(DevicePreference.Cpu);
    private SimulationHost _host = null!;
    private Env3DServer _server = null!;
    private RenderLoop _render = null!;
    private ClientWebSocket _ws = null!;
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "env3d-exp-" + Guid.NewGuid().ToString("N"));

    public async Task InitializeAsync()
    {
        _host = new SimulationHost([]);
        var hub = new DiagnosticsHub();
        var scene = new SceneDocument();
        var e = new EntityDocument { Id = new EntityId(1), Name = "球" };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere" });
        scene.Entities.Add(e);
        _host.Load(scene);
        var src = new SceneRenderSource(_host);
        _render = new RenderLoop(new RayTracer(_dev.Accelerator), src.View);
        _render.SetCamera(CameraState.LookAt(new Vec3d(0, 1, 4), Vec3d.Zero, 50));
        _server = new Env3DServer(_host, hub, new InvariantMonitor(_host, hub), new ServerOptions { Port = 0, ExportsRoot = _dir }, _render)
        {
            SceneEditor = new SceneEditor(_host),
            Exporter = new ImageExporter(_dev.Accelerator),
        };
        await _server.StartAsync();
        _ws = new ClientWebSocket();
        await _ws.ConnectAsync(new Uri($"ws://127.0.0.1:{_server.Port}/ws"), CancellationToken.None);
    }

    public async Task DisposeAsync()
    {
        _ws.Dispose();
        await _server.DisposeAsync();
        _render.Dispose();
        _host.Dispose();
        _dev.Dispose();
        if (Directory.Exists(_dir)) Directory.Delete(_dir, true);
    }

    private Task Send<T>(string type, T payload, string id) =>
        _ws.SendAsync(Encoding.UTF8.GetBytes(ProtocolJson.Serialize(type, payload, id)), WebSocketMessageType.Text, true, CancellationToken.None);

    private async Task<Envelope> Until(Func<Envelope, bool> pred)
    {
        var buf = new byte[1 << 16];
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(60));
        while (true)
        {
            using var ms = new MemoryStream();
            WebSocketReceiveResult r;
            do { r = await _ws.ReceiveAsync(buf, cts.Token); ms.Write(buf, 0, r.Count); } while (!r.EndOfMessage);
            if (r.MessageType != WebSocketMessageType.Text) continue;
            var env = ProtocolJson.ParseEnvelope(Encoding.UTF8.GetString(ms.ToArray()));
            if (pred(env)) return env;
        }
    }

    [Fact]
    public async Task Export_OnlyWhenPaused_WritesPngAndJson_AndCanCancel()
    {
        await Send("session.hello", new SessionHello("test", FrameTransport.WebSocket), "h");
        // Ready のままでは断る (要件 §5.1)
        await Send("export.start", new ExportStart(64, 36, 4), "x1");
        var err = await Until(e => e.Id == "x1");
        Assert.Equal("error", err.Type);

        _host.StepFrames(1);   // Paused にする
        await Send("export.start", new ExportStart(64, 36, 4, 4, Png16: true), "x2");
        Assert.Equal("ack", (await Until(e => e.Id == "x2")).Type);
        var done = await Until(e => e.Type == "export.status" && e.PayloadAsRecord<ExportStatus>().State is "done" or "failed");
        var st = done.PayloadAsRecord<ExportStatus>();
        Assert.Equal("done", st.State);
        Assert.True(File.Exists(st.Path));
        Assert.True(File.Exists(Path.ChangeExtension(st.Path!, ".json")));
        Assert.StartsWith(_dir, st.Path);
        await _server.ExportTask!;
        Assert.Equal(Env3D.Simulation.Control.SimStatus.Paused, _host.Status);   // 終われば Paused に戻る

        // 中止
        await Send("export.start", new ExportStart(512, 512, 4096), "x3");
        await Until(e => e.Id == "x3");
        await Until(e => e.Type == "export.status" && e.PayloadAsRecord<ExportStatus>().State == "running");
        await Send("export.cancel", new ExportCancel(), "x4");
        var c = await Until(e => e.Type == "export.status" && e.PayloadAsRecord<ExportStatus>().State is "cancelled" or "done" or "failed");
        Assert.Equal("cancelled", c.PayloadAsRecord<ExportStatus>().State);
        await _server.ExportTask!;
        Assert.Equal(Env3D.Simulation.Control.SimStatus.Paused, _host.Status);
        Assert.Single(Directory.GetFiles(_dir, "*.png"));
    }

    /// <summary>高画質の連番: Every ステップごとに Frames 枚。同じ StepIndex の画像は通常の出力と一致する (設計 04 §8)。</summary>
    [Fact]
    public async Task OfflineSequence_WritesFrames_AndMatchesSingleExport()
    {
        await Send("session.hello", new SessionHello("test", FrameTransport.WebSocket), "h");
        await Send("sequence.start", new SequenceStart("offline", Every: 2, Frames: 3, Width: 32, Height: 18, SamplesPerPixel: 4, MaxBounces: 3), "q0");
        Assert.Equal("error", (await Until(e => e.Id == "q0")).Type);   // Ready のままでは断る

        _host.StepFrames(1);
        await Send("sequence.start", new SequenceStart("offline", Every: 2, Frames: 3, Width: 32, Height: 18, SamplesPerPixel: 4, MaxBounces: 3), "q1");
        Assert.Equal("ack", (await Until(e => e.Id == "q1")).Type);
        var end = (await Until(e => e.Type == "sequence.status" && e.PayloadAsRecord<SequenceStatus>().State is "done" or "failed")).PayloadAsRecord<SequenceStatus>();
        Assert.Equal("done", end.State);
        Assert.Equal(3, end.Saved);
        await _server.SequenceTask!;
        Assert.Equal(Env3D.Simulation.Control.SimStatus.Paused, _host.Status);
        Assert.Equal(5, _host.Step.Value);   // 1 + 2 + 2
        var files = Directory.GetFiles(end.Folder!, "*.png").Select(f => Path.GetFileName(f)!).Order().ToArray();
        Assert.Equal(["frame00000_step1.png", "frame00001_step3.png", "frame00002_step5.png"], files);
        Assert.Equal(3, Directory.GetFiles(end.Folder!, "*.json").Length);

        // 同じ StepIndex (5) で通常の高解像度出力をすると同じ画像になる
        await Send("export.start", new ExportStart(32, 18, 4, 3), "x");
        await Until(e => e.Id == "x");
        var done = (await Until(e => e.Type == "export.status" && e.PayloadAsRecord<ExportStatus>().State is "done" or "failed")).PayloadAsRecord<ExportStatus>();
        Assert.Equal("done", done.State);
        Assert.Equal(File.ReadAllBytes(Path.Combine(end.Folder!, "frame00002_step5.png")), File.ReadAllBytes(done.Path!));
    }

    /// <summary>実時間の連番: 表示中のフレームを Every ステップごとに保存し、止めれば終わる。</summary>
    [Fact]
    public async Task RealtimeSequence_SavesEveryNthStep_UntilStopped()
    {
        await Send("session.hello", new SessionHello("test", FrameTransport.WebSocket), "h");
        _render.SetResolution(32, 18);
        await Send("sequence.start", new SequenceStart("realtime", Every: 2), "q1");
        Assert.Equal("ack", (await Until(e => e.Id == "q1")).Type);
        _render.Tick();
        for (int i = 0; i < 6; i++)
        {
            _host.StepFrames(1);
            _render.Tick();
        }
        await Send("sequence.stop", new SequenceStop(), "q2");
        var st = (await Until(e => e.Type == "sequence.status" && e.PayloadAsRecord<SequenceStatus>().State == "stopped")).PayloadAsRecord<SequenceStatus>();
        var files = Directory.GetFiles(st.Folder!, "*.png").Select(f => Path.GetFileName(f)!).Order().ToArray();
        Assert.Equal(st.Saved, files.Length);
        Assert.Contains("frame00000_step0.png", files);   // 開始時のステップが 1 枚目
        Assert.All(files, f => Assert.Equal(0, long.Parse(f.Split("_step")[1].Split('.')[0]) % 2));
        Assert.DoesNotContain(files, f => f.Contains("step1.png") || f.Contains("step3.png"));
        Assert.True(files.Length >= 2, string.Join(",", files));
    }
}
