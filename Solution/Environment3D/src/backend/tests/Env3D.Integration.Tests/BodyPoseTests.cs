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
    /// <summary>
    /// 高温の物体は黒体放射の色で光る (08 §5、S08-T04): 1500 K の球は温度 1500 K の黒体のスペクトル、放射輝度 ε σ T⁴ / π で光り、
    /// 300 K の球は光らない。色分けの表示中は色分けを優先する。
    /// </summary>
    [Fact]
    public void HotBody_GlowsAsBlackbody()
    {
        using var host = new SimulationHost([new BodiesModule()]);
        var scene = new SceneDocument();
        scene.Settings.Gravity = Vec3d.Zero;
        EntityDocument Ball(long id, double x, double t)
        {
            var e = new EntityDocument { Id = new EntityId(id), Name = $"球 {id}", Transform = new Transform(new Vec3d(x, 0, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
            e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.1 });
            e.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 7800, SpecificHeat = 500, InitialTemperature = t, Emissivity = 0.8 });
            e.SetComponent(BodyComponent.Name, new BodyComponent());
            return e;
        }
        scene.Entities.AddRange([Ball(1, -1, 1500), Ball(2, 1, 300)]);
        host.Load(scene);
        using var src = new SceneRenderSource(host);
        host.StepFrames(1);
        var b = (BodiesState)host.State!.Modules[BodiesModule.ModuleIdValue];
        var v = src.View();
        var hot = v.Primitives.Single(p => p.Entity == new EntityId(1)).Emission;
        Assert.NotNull(hot);
        Assert.Equal("blackbody", hot!.Spectrum);
        double t = b.Thermal.RigidT[0];
        Assert.Equal(t, hot.TemperatureK, 12);
        Assert.Equal(0.8 * 5.670374419e-8 * Math.Pow(t, 4) / Math.PI, hot.Radiance, hot.Radiance * 1e-12);
        Assert.Null(v.Primitives.Single(p => p.Entity == new EntityId(2)).Emission);
        src.Quantity = "temperature";
        Assert.Null(src.View().Primitives.Single(p => p.Entity == new EntityId(1)).Emission);
    }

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

    /// <summary>サンプル「落下と衝突」: 物体が落ちて地面の上で止まる (爆発しない・沈まない)。</summary>
    [Fact]
    public void Sample_FallAndCollide_Settles()
    {
        var scene = SceneSerializer.Load(Path.Combine(SceneFileTests.SamplesDir(), "落下と衝突.e3scene"));
        using var host = new SimulationHost([new BodiesModule()]);
        host.Load(scene);
        var b = (BodiesState)host.State!.Modules[BodiesModule.ModuleIdValue];
        Assert.True(b.Count >= 5);
        host.StepFrames((int)(6 / scene.Settings.BaseDt));
        for (int i = 0; i < b.Count; i++)
        {
            Assert.True(b.Position[i].Y > 0 && b.Position[i].Y < 5, $"{b.Ids[i]}: {b.Position[i]}");
            Assert.True(b.Velocity[i].Length < 0.1, $"{b.Ids[i]} が止まらない: {b.Velocity[i]}");
        }
    }

    /// <summary>変形体は変形した表面のメッシュとして描画に届く。</summary>
    [Fact]
    public void DeformableBody_RendersAsDeformedMesh()
    {
        using var host = new SimulationHost([new BodiesModule()]);
        var scene = new SceneDocument();
        var ball = new EntityDocument { Id = new EntityId(1), Name = "ゴム", Transform = new Transform(new Vec3d(0, 2, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.3 });
        ball.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { YoungModulus = 1e5 });
        ball.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "deformable", Resolution = 4 });
        scene.Entities.Add(ball);
        host.Load(scene);
        using var src = new SceneRenderSource(host);
        host.StepFrames(30);
        var prim = src.View().Primitives.Single();
        Assert.Equal(Env3D.Rendering.PrimitiveKind.Mesh, prim.Kind);
        Assert.NotNull(prim.Mesh);
        double cy = prim.Mesh!.Bounds.Center.Y;
        Assert.Equal(2 - 0.5 * 9.80665 * host.Time * host.Time, cy, 2e-3);
    }

    [Fact]
    public void Sample_RubberBalls_LandWithoutSinking()
    {
        var scene = SceneSerializer.Load(Path.Combine(SceneFileTests.SamplesDir(), "ゴムのボール.e3scene"));
        using var host = new SimulationHost([new BodiesModule()]);
        host.Load(scene);
        var b = (BodiesState)host.State!.Modules[BodiesModule.ModuleIdValue];
        Assert.Equal(2, b.Soft.Bodies.Length);
        host.StepFrames((int)(3 / scene.Settings.BaseDt));
        Assert.True(b.Soft.X.Min(p => p.Y) > -5e-3, "ボールが床にめり込んだ");
        Assert.True(b.Soft.X.All(p => double.IsFinite(p.Y) && p.Y < 3));
        Assert.True(b.Position[0].Y is > 0.1 and < 0.2, $"台: {b.Position[0]}");
    }

    /// <summary>S05-T08: 物理量の色分け。剛体は物体全体の色、変形体は値の段階ごとのメッシュに分かれる。</summary>
    [Fact]
    public void QuantityColoring_SpeedAndStress()
    {
        using var host = new SimulationHost([new BodiesModule()]);
        var scene = new SceneDocument();
        var box = new EntityDocument { Id = new EntityId(1), Name = "箱", Transform = new Transform(new Vec3d(0, 5, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        box.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.2, 0.2, 0.2) });
        box.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid" });
        scene.Entities.Add(box);
        var ball = new EntityDocument { Id = new EntityId(2), Name = "ゴム", Transform = new Transform(new Vec3d(2, 0.3, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.3 });
        ball.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { YoungModulus = 1e5 });
        ball.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "deformable", Resolution = 5 });
        scene.Entities.Add(ball);
        var ground = new EntityDocument { Id = new EntityId(3), Name = "床", Transform = Transform.Identity };
        ground.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "plane" });
        ground.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true });
        scene.Entities.Add(ground);
        host.Load(scene);
        using var src = new SceneRenderSource(host);
        Assert.Contains(src.Available, q => q.Key == "stress");
        var plain = src.View().Primitives;
        Assert.Equal(3, plain.Count);   // 色分けなし

        host.StepFrames(400);   // 箱は 4 m/s 近くで落ちていて、いちばん速い
        src.Quantity = "speed";
        var prims = src.View().Primitives;
        var legend = src.Legend!;
        Assert.Equal("m/s", legend.Unit);
        double speed = 9.80665 * host.Time;
        Assert.Equal(speed, legend.Max, 0.05);   // いちばん速いのは落ちている箱
        var boxPrim = prims.Single(p => p.Entity == new EntityId(1));
        Assert.Equal(SceneRenderSource.Colormap(1), boxPrim.Material!.BaseColor);

        src.Quantity = "stress";
        prims = src.View().Primitives;
        Assert.Equal("Pa", src.Legend!.Unit);
        Assert.True(src.Legend.Max > 0);
        var parts = prims.Where(p => p.Entity == new EntityId(2)).ToList();
        Assert.True(parts.Count > 1, "応力で段階に分かれていない");
        // 剛体は応力を持たないので、元の色のまま
        Assert.Equal(plain.Single(p => p.Entity == new EntityId(1)).Color, prims.Single(p => p.Entity == new EntityId(1)).Color);
    }

    /// <summary>粒子群は質点ごとの小さな球として描画に届き、動く。隠すと描かない。</summary>
    [Fact]
    public void ParticleCloud_RendersAsSpheres()
    {
        using var host = new SimulationHost([new BodiesModule()]);
        var scene = new SceneDocument();
        scene.Settings.Gravity = Vec3d.Zero;
        scene.Settings.MutualGravity = true;
        scene.Settings.GravitationalConstant = 1;
        var cloud = new EntityDocument { Id = new EntityId(1), Name = "星団", Transform = new Transform(new Vec3d(0, 2, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        cloud.SetComponent(ParticleCloudComponent.Name, new ParticleCloudComponent { Count = 50, DisplayRadius = 0.02 });
        cloud.SetComponent(CommonComponents.Material, new MaterialComponent { BaseColor = new Vec3d(1, 0.9, 0.5) });
        scene.Entities.Add(cloud);
        host.Load(scene);
        using var src = new SceneRenderSource(host);
        var v0 = src.View().Primitives.Where(p => p.Entity == new EntityId(1)).ToList();
        Assert.Equal(50, v0.Count);
        Assert.All(v0, p => { Assert.Equal(Env3D.Rendering.PrimitiveKind.Sphere, p.Kind); Assert.Equal(0.02, p.Radius); Assert.Equal(new Vec3d(1, 0.9, 0.5), p.Color); });
        host.StepFrames(20);
        var v1 = src.View().Primitives.Where(p => p.Entity == new EntityId(1)).ToList();
        Assert.Equal(50, v1.Count);
        Assert.NotEqual(v0[0].World.Position, v1[0].World.Position);

        cloud.Visible = false;
        host.Load(scene);
        Assert.DoesNotContain(src.View().Primitives, p => p.Entity == new EntityId(1));
    }

    /// <summary>荷電粒子群 (07 §2) も物体と同じ場で粒子ごとの球として描かれ、初速度で動く。</summary>
    [Fact]
    public void ParticleSet_RendersAndMoves_WithBodies()
    {
        using var host = new SimulationHost([new BodiesModule(), new Env3D.Physics.Electromagnetism.ElectromagnetismModule()]);
        var scene = new SceneDocument();
        var set = new EntityDocument { Id = new EntityId(1), Name = "電子", Transform = new Transform(new Vec3d(0, 1, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        set.SetComponent(Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent.Name,
            new Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent { Count = 30, Scale = 0.5, DisplayRadius = 0.01, Velocity = new Vec3d(1, 0, 0), Interacting = false });   // 試験粒子 (電子どうしの反発なし)
        scene.Entities.Add(set);
        var ball = new EntityDocument { Id = new EntityId(2), Name = "球", Transform = new Transform(new Vec3d(0, 3, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.2 });
        ball.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid" });
        scene.Entities.Add(ball);
        host.Load(scene);
        using var src = new SceneRenderSource(host);
        var v0 = src.View().Primitives.Where(p => p.Entity == new EntityId(1)).ToList();
        Assert.Equal(30, v0.Count);
        host.StepFrames(60);
        var v1 = src.View().Primitives.Where(p => p.Entity == new EntityId(1)).ToList();
        Assert.Equal(30, v1.Count);
        double t = host.Time;
        Assert.True(t > 0);
        Assert.Equal(v0[0].World.Position.X + t, v1[0].World.Position.X, 9);   // 1 m/s
        Assert.Equal(v0[0].World.Position.Y - 0.5 * 9.80665 * t * t, v1[0].World.Position.Y, 9);   // 物体と同じ一様重力で落ちる
    }

    /// <summary>物理量の色分け (速さ) は粒子ごとに色が付く (物体と同じ凡例)。</summary>
    [Fact]
    public void ParticleSet_ColoredBySpeedPerParticle()
    {
        using var host = new SimulationHost([new BodiesModule(), new Env3D.Physics.Electromagnetism.ElectromagnetismModule()]);
        var scene = new SceneDocument();
        scene.Settings.Gravity = Vec3d.Zero;
        var set = new EntityDocument { Id = new EntityId(1), Name = "陽子" };
        set.SetComponent(Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent.Name, new Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent
            { Species = "proton", Count = 50, Velocities = "thermal", Temperature = 1e6, Interacting = false });
        scene.Entities.Add(set);
        host.Load(scene);
        using var src = new SceneRenderSource(host) { Quantity = "speed" };
        host.StepFrames(1);
        Assert.Contains(src.Available, q => q.Key == "speed");
        Assert.Single(src.Available, q => q.Key == "speed");   // 物体と粒子の速さは 1 つの量
        var colors = src.View().Primitives.Where(p => p.Entity == new EntityId(1)).Select(p => p.Color).Distinct().ToList();
        Assert.True(colors.Count > 10, $"色の種類 {colors.Count}");
        Assert.NotNull(src.Legend);
        Assert.Equal("m/s", src.Legend!.Unit);
    }
}
