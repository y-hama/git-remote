using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Server;
using Env3D.Simulation.Control;

namespace Env3D.Integration.Tests;

/// <summary>物理で動いた物体の姿勢が描画に届く (設計 05 §2、01 §3.3)。</summary>
public sealed class BodyPoseTests
{
    [Fact]
    public void FallingBody_MovesInRenderView_AndStaticsStay()
    {
        using var host = new SimulationHost([new BodiesModule()]);
        var scene = new SceneDocument();
        var ball = new EntityDocument { Id = new EntityId(1), Name = "球", Transform = new Transform(new Vec3d(0, 5, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere" });
        ball.SetComponent(BodyComponent.Name, new BodyComponent());
        var deco = new EntityDocument { Id = new EntityId(2), Name = "飾り", Transform = new Transform(new Vec3d(3, 1, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        deco.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box" });
        scene.Entities.AddRange([ball, deco]);
        host.Load(scene);
        using var src = new SceneRenderSource(host);
        var v0 = src.View();
        Assert.Equal(5, v0.Primitives.Single(p => p.Entity == new EntityId(1)).World.Position.Y, 12);
        host.StepFrames(100);
        var v1 = src.View();
        double y = v1.Primitives.Single(p => p.Entity == new EntityId(1)).World.Position.Y;
        Assert.Equal(5 - 0.5 * 9.80665 * host.Time * host.Time, y, 1e-9);
        Assert.Equal(1, v1.Primitives.Single(p => p.Entity == new EntityId(2)).World.Position.Y);
        Assert.NotEqual(v0.SceneVersion, v1.SceneVersion);
        Assert.Equal(v1.SceneVersion, src.View().SceneVersion);   // 同じ姿勢なら同じ版
    }
}
