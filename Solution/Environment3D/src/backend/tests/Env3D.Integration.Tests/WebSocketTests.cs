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
}
