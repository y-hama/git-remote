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
}
