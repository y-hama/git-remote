using System.Net.WebSockets;
using System.Text;
using System.Text.Json;
using Env3D.Core.Scene;
using Env3D.Protocol;
using Env3D.Rendering;
using Env3D.Server;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;

namespace Env3D.Integration.Tests;

public sealed class WebSocketTests : IAsyncLifetime
{
    private SimulationHost _host = null!;
    private DiagnosticsHub _hub = null!;
    private Env3DServer _server = null!;
    private ClientWebSocket _ws = null!;

    public async Task InitializeAsync()
    {
        _host = new SimulationHost([]);
        _hub = new DiagnosticsHub();
        var mon = new InvariantMonitor(_host, _hub);
        _host.Load(new SceneDocument());
        _server = new Env3DServer(_host, _hub, mon, new ServerOptions { Port = 0 });
        _server.SceneEditor = new SceneEditor(_host);
        await _server.StartAsync();
        _ws = new ClientWebSocket();
        await _ws.ConnectAsync(new Uri($"ws://127.0.0.1:{_server.Port}/ws"), CancellationToken.None);
    }

    public async Task DisposeAsync()
    {
        _ws.Dispose();
        await _server.DisposeAsync();
        _host.Dispose();
    }

    private Task Send<T>(string type, T payload, string id) =>
        _ws.SendAsync(Encoding.UTF8.GetBytes(ProtocolJson.Serialize(type, payload, id)), WebSocketMessageType.Text, true, CancellationToken.None);

    private async Task<Envelope> Receive()
    {
        var buf = new byte[1 << 16];
        using var ms = new MemoryStream();
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(10));
        while (true)
        {
            var r = await _ws.ReceiveAsync(buf, cts.Token);
            ms.Write(buf, 0, r.Count);
            if (r.EndOfMessage) break;
        }
        return ProtocolJson.ParseEnvelope(Encoding.UTF8.GetString(ms.ToArray()));
    }

    /// <summary>条件に合うメッセージが来るまで読む (sim.status などの定期送信を読み飛ばす)。</summary>
    private async Task<Envelope> Until(Func<Envelope, bool> pred)
    {
        for (int i = 0; i < 200; i++)
        {
            var e = await Receive();
            if (pred(e)) return e;
        }
        throw new TimeoutException();
    }

    [Fact]
    public async Task HelloPlayPauseStatus()
    {
        var first = await Receive();
        Assert.Equal("sim.status", first.Type);
        Assert.Equal(SimStatusKind.Ready, first.PayloadAsRecord<Protocol.SimStatus>().Status);

        await Send("session.hello", new SessionHello("test", FrameTransport.WebSocket), "c-1");
        var welcome = await Until(e => e.Type == "session.welcome");
        Assert.Equal("c-1", welcome.Id);
        var w = welcome.PayloadAsRecord<SessionWelcome>();
        Assert.Contains(w.Modules, m => m.Id == "environment");

        await Send("sim.play", new Empty(), "c-2");
        Assert.Equal("c-2", (await Until(e => e.Type is "ack" or "error")).Id);
        await Until(e => e.Type == "sim.status" && e.PayloadAsRecord<Protocol.SimStatus>().Status == SimStatusKind.Running);
        // 実行が進む
        await Until(e => e.Type == "sim.status" && e.PayloadAsRecord<Protocol.SimStatus>().Step > 10);

        await Send("sim.pause", new Empty(), "c-3");
        var ack = await Until(e => e.Type is "ack" or "error");
        Assert.Equal("ack", ack.Type);
        var paused = await Until(e => e.Type == "sim.status" && e.PayloadAsRecord<Protocol.SimStatus>().Status == SimStatusKind.Paused);
        long step = paused.PayloadAsRecord<Protocol.SimStatus>().Step;

        await Send("sim.step", new SimStep(5), "c-4");
        await Until(e => e.Type == "ack");
        var after = await Until(e => e.Type == "sim.status");
        Assert.Equal(step + 5, after.PayloadAsRecord<Protocol.SimStatus>().Step);

        await Send("sim.reset", new Empty(), "c-5");
        await Until(e => e.Type == "ack");
        var reset = await Until(e => e.Type == "sim.status");
        Assert.Equal(0, reset.PayloadAsRecord<Protocol.SimStatus>().Step);
    }

    [Fact]
    public async Task RejectsInvalidRequests()
    {
        await Send("sim.step", new SimStep(1), "x-1");      // Ready からの step は可
        Assert.Equal("ack", (await Until(e => e.Type is "ack" or "error")).Type);
        await Send("sim.setTimeScale", new SimSetTimeScale(-1), "x-2");
        var err = await Until(e => e.Type is "ack" or "error");
        Assert.Equal("error", err.Type);
        Assert.Equal("x-2", err.Id);
        await Send("no.such", new Empty(), "x-3");
        Assert.Equal("unknown_type", (await Until(e => e.Type == "error")).PayloadAsRecord<ErrorMessage>().Code);
    }

    [Fact]
    public async Task DiagnosticsAreForwarded()
    {
        _hub.Raise(Severity.Warning, "test", "テスト通知", Core.Ids.StepIndex.Zero, new Core.Ids.EntityId(3));
        var e = await Until(x => x.Type == "diag.event");
        var d = e.PayloadAsRecord<DiagEvent>();
        Assert.Equal(SeverityKind.Warning, d.Severity);
        Assert.Equal([3L], d.EntityIds);
    }

    [Fact]
    public async Task FramesOverWebSocket()
    {
        await Receive();
        var sink = _server.CreateWebSocketFrameSink();
        Assert.True(sink.TryAcquire(4, 2, out var buf));
        buf.Pixels.Fill(0x7f);
        sink.Publish(buf, new FrameMeta(42, 1.5f));
        var data = new byte[1 << 16];
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(10));
        while (true)
        {
            var r = await _ws.ReceiveAsync(data, cts.Token);
            if (r.MessageType != WebSocketMessageType.Binary) continue;
            Assert.Equal(FrameHeader.Size + 4 * 2 * 4, r.Count);
            var h = FrameHeader.Read(data);
            Assert.Equal(new FrameHeader(42, 4, 2, buf.Plane, 1.5f, h.PublishUnixMs), h);
            Assert.True(Math.Abs(FrameHeader.NowUnixMs() - h.PublishUnixMs) < 10_000);
            Assert.Equal(0x7f, data[FrameHeader.Size]);
            break;
        }
    }

    [Fact]
    public void FrameHeaderRoundTrip_AndEnvelopeJsonShape()
    {
        var h = new FrameHeader(long.MaxValue, 7680, 4320, 2, 12.25f, 1.7e12 + 0.25);
        var b = new byte[FrameHeader.Size];
        h.Write(b);
        Assert.Equal(h, FrameHeader.Read(b));
        Assert.Throws<FormatException>(() => FrameHeader.Read(new byte[FrameHeader.Size]));

        var json = ProtocolJson.Serialize("sim.status", new Protocol.SimStatus(SimStatusKind.Running, 1, 0.5, 1, 1, false, 60, 0, null), "a");
        using var doc = JsonDocument.Parse(json);
        Assert.Equal(1, doc.RootElement.GetProperty("v").GetInt32());
        Assert.Equal("running", doc.RootElement.GetProperty("payload").GetProperty("status").GetString());
    }

    private static List<(long Id, string Name, long? Parent)> Entities(Envelope e)
    {
        var scene = e.PayloadAsRecord<SceneState>().Scene;
        return scene.GetProperty("entities").EnumerateArray().Select(x => (
            x.GetProperty("id").GetInt64(), x.GetProperty("name").GetString()!,
            x.TryGetProperty("parent", out var p) && p.ValueKind == JsonValueKind.Number ? p.GetInt64() : (long?)null)).ToList();
    }

    [Fact]
    public async Task SceneEdit_AddDuplicateUndoRedo_BroadcastsState_AndRejectsWhileRunning()
    {
        await Send("session.hello", new SessionHello("test", FrameTransport.WebSocket), "h");
        var initial = await Until(e => e.Type == "scene.state");
        Assert.Empty(Entities(initial));

        var entity = JsonSerializer.SerializeToElement(new { name = "箱", components = new { Shape = new { kind = "box" } } });
        await Send("scene.edit", new SceneEditRequest([new SceneEditOp("add", Value: entity), new SceneEditOp("add", Name: "子", Parent: 1)]), "e1");
        var st = await Until(e => e.Type == "scene.state");
        Assert.Equal([(1L, "箱", (long?)null), (2L, "子", 1L)], Entities(st));
        var s1 = st.PayloadAsRecord<SceneState>();
        Assert.True(s1.CanUndo && s1.Dirty);
        Assert.Equal([1L, 2L], s1.Created);
        Assert.Equal("e1", (await Until(e => e.Type == "ack")).Id);

        await Send("scene.edit", new SceneEditRequest([new SceneEditOp("duplicate", Entity: 1)]), "e2");
        st = await Until(e => e.Type == "scene.state");
        Assert.Equal([(1L, "箱", (long?)null), (2L, "子", 1L), (3L, "箱 (複製)", (long?)null), (4L, "子", 3L)], Entities(st));
        Assert.Equal([3L], st.PayloadAsRecord<SceneState>().Created);

        await Send("scene.edit", new SceneEditRequest([new SceneEditOp("setTransform", Entity: 3, Position: [5, 0, 0])]), "e3");
        await Until(e => e.Type == "scene.state");
        Assert.Equal(5, _host.CurrentScene!.Find(new Core.Ids.EntityId(3))!.Transform.Position.X);   // シミュレーションへ確定済み

        await Send("scene.undo", new Empty(), "u1");
        await Until(e => e.Type == "scene.state");
        Assert.Equal(0, _host.CurrentScene!.Find(new Core.Ids.EntityId(3))!.Transform.Position.X);
        await Send("scene.undo", new Empty(), "u2");
        st = await Until(e => e.Type == "scene.state");
        Assert.Equal(2, Entities(st).Count);
        await Send("scene.redo", new Empty(), "r1");
        st = await Until(e => e.Type == "scene.state");
        Assert.Equal(4, Entities(st).Count);

        // 不正な編集は error、シーンは変わらない
        await Send("scene.edit", new SceneEditRequest([new SceneEditOp("reparent", Entity: 1, Parent: 2)]), "bad");
        var err = await Until(e => e.Type == "error" && e.Id == "bad");
        Assert.Contains("子孫", err.PayloadAsRecord<ErrorMessage>().Message);

        // 実行中は編集できない
        await Send("sim.play", new Empty(), "p");
        await Until(e => e.Type == "ack" && e.Id == "p");
        await Send("scene.edit", new SceneEditRequest([new SceneEditOp("rename", Entity: 1, Name: "x")]), "run");
        await Until(e => e.Type == "error" && e.Id == "run");
        await Send("sim.pause", new Empty(), "pa");
        await Until(e => e.Type == "ack" && e.Id == "pa");
        // 一時停止中の編集は時刻 0 の Ready に戻す
        await Send("scene.edit", new SceneEditRequest([new SceneEditOp("rename", Entity: 1, Name: "y")]), "ok");
        await Until(e => e.Type == "ack" && e.Id == "ok");
        Assert.Equal(Simulation.Control.SimStatus.Ready, _host.Status);
        Assert.Equal(0, _host.Step.Value);
    }

    [Fact]
    public async Task Hello_SendsSchemasAndMaterialPresets()
    {
        await Send("session.hello", new SessionHello("test", FrameTransport.WebSocket), "h");
        var sc = (await Until(e => e.Type == "scene.schemas")).PayloadAsRecord<SceneSchemas>();
        var pm = Assert.Single(sc.Components, c => c.Name == "PhysicalMaterial");
        var density = Assert.Single(pm.Fields, f => f.Key == "density");
        Assert.Equal("kg/m³", density.Unit);
        Assert.Equal(1000, pm.DefaultValue.GetProperty("density").GetDouble());
        Assert.False(pm.DefaultValue.TryGetProperty("mass", out _));   // 既定なし = 密度から計算
        Assert.Contains(sc.Components, c => c.Name == "Shape" && c.Fields.Any(f => f.Kind == Core.Scene.FieldKind.Enum && f.EnumValues!.Contains("capsule")));
        Assert.True(sc.MaterialPresets.Count >= 6);
        var iron = Assert.Single(sc.MaterialPresets, p => p.Key == "iron");
        Assert.Equal(7870, iron.Physical.GetProperty("density").GetDouble());
        // プリセットの欄はすべてスキーマにある
        foreach (var p in sc.MaterialPresets)
            foreach (var prop in p.Physical.EnumerateObject())
                Assert.Contains(pm.Fields, f => f.Key == prop.Name);
        Assert.False(string.IsNullOrWhiteSpace(sc.PresetSource));
    }
}
