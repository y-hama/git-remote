using System.Net.WebSockets;
using System.Text;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Protocol;
using Env3D.Server;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Persistence;

namespace Env3D.Integration.Tests;

/// <summary>S05-T07: 画面からの引っ張り (sim.drag) が物理コマンドになり、操作履歴に記録される。</summary>
public sealed class DragServerTests
{
    [Fact]
    public async Task SimDrag_BecomesRecordedPhysicsCommand()
    {
        using var host = new SimulationHost([new BodiesModule()]);
        var log = new RunLog(host);
        var hub = new DiagnosticsHub();
        var scene = new SceneDocument();
        var box = new EntityDocument { Id = new EntityId(1), Name = "箱", Transform = Transform.Identity };
        box.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.5, 0.5, 0.5) });
        box.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid" });
        scene.Entities.Add(box);
        host.Load(scene);
        await using var server = new Env3DServer(host, hub, new InvariantMonitor(host, hub), new ServerOptions { Port = 0 });
        await server.StartAsync();
        using var ws = new ClientWebSocket();
        await ws.ConnectAsync(new Uri($"ws://127.0.0.1:{server.Port}/ws"), CancellationToken.None);
        Task Send<T>(string type, T payload) =>
            ws.SendAsync(Encoding.UTF8.GetBytes(ProtocolJson.Serialize(type, payload, "c")), WebSocketMessageType.Text, true, CancellationToken.None);

        // 箱の正面 (z = 5 から -z 向き、画面の中央)
        double[] pos = [0, 0, 5], rot = [0, 0, 0, 1];
        await Send("sim.drag", new SimDrag("begin", pos, rot, 50, 1, 0.5, 0.5));
        await Send("sim.drag", new SimDrag("move", pos, rot, 50, 1, 0.5, 0.3));
        await Send("sim.step", new SimStep(3));
        for (int i = 0; i < 100 && host.Step.Value < 3; i++) await Task.Delay(50);
        var b = (BodiesState)host.State!.Modules[BodiesModule.ModuleIdValue];
        Assert.NotNull(b.Drag);
        Assert.Equal(0, b.Drag!.Rigid);
        Assert.True(b.Drag.Target.Y > 0.1, $"目標が上に動いていない {b.Drag.Target}");
        Assert.Equal([DragCommand.Begin, DragCommand.Move], log.Snapshot()!.Commands.Select(c => c.Type));

        await Send("sim.drag", new SimDrag("end", pos, rot, 50, 1, 0.5, 0.5));
        await Send("sim.step", new SimStep(1));
        for (int i = 0; i < 100 && host.Step.Value < 4; i++) await Task.Delay(50);
        Assert.Null(b.Drag);
    }
}
