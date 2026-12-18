using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Fluid;
using Env3D.Rendering;
using Env3D.Rendering.Export;
using Env3D.Server;
using Env3D.Simulation.Control;
using Xunit.Abstractions;

namespace Env3D.Integration.Tests;

/// <summary>S09-T06 流体の描画: 液体は表面のメッシュ (透明・屈折) で、気体・粒子表示の液体は粒子で描かれる。</summary>
public sealed class FluidRenderingTests(ITestOutputHelper output)
{
    private static EntityDocument Fluid(long id, string name, string kind, Vec3d pos, double r, string fluid = "water", string display = "surface")
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = name, Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = kind, Radius = r, HalfExtents = new Vec3d(r, r, r) });
        e.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Fluid = fluid, Spacing = 0.01, Display = display, Density = 1, Pressure = 100 });
        return e;
    }

    private static SceneDocument Scene(params EntityDocument[] es)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Entities.AddRange(es);
        return s;
    }

    [Fact]
    public void Liquid_IsDrawnAsTransparentSurfaceMesh_GasAsParticles()
    {
        using var host = new SimulationHost([new FluidModule()]);
        host.Load(Scene(Fluid(1, "水", "sphere", Vec3d.Zero, 0.1), Fluid(2, "粒子の水", "box", new Vec3d(0.5, 0, 0), 0.03, display: "particles"),
            Fluid(3, "気体", "box", new Vec3d(-0.5, 0, 0), 0.03, fluid: "gas")));
        using var src = new SceneRenderSource(host);
        host.StepFrames(1);
        var v = src.View();
        var water = v.Primitives.Where(p => p.Entity == new EntityId(1)).ToList();
        var mesh = Assert.Single(water);
        Assert.Equal(PrimitiveKind.Mesh, mesh.Kind);
        Assert.True(mesh.Mesh!.TriangleCount > 1000);
        Assert.Equal(1, mesh.Material!.Transmission);
        Assert.Equal(1.333, mesh.Material.Ior);
        // 粒子で描く液体と気体: 置いたときの箱は描かず、粒子 (6 × 6 × 6 個の球) を描く
        Assert.All(v.Primitives.Where(p => p.Entity == new EntityId(2) || p.Entity == new EntityId(3)), p => Assert.Equal(PrimitiveKind.Sphere, p.Kind));
        Assert.Equal(216, v.Primitives.Count(p => p.Entity == new EntityId(2)));
        Assert.Equal(216, v.Primitives.Count(p => p.Entity == new EntityId(3)));
    }

    /// <summary>
    /// 水の層 (粒子 20 × 6 × 20 個、厚さ 6 cm) を斜め上から見ると、底の縞が屈折して見え、水面で空が反射する。
    /// 粒子の表面のメッシュで描いた像は、同じ大きさの水の直方体 (解析形状、屈折率 1.333) の像と、水面の中ほどで一致する (画素の差の平均が明るさの 3% 以下)。
    /// 画像は環境変数 E3D_FLUID_IMAGES のフォルダに保存する (目視の確認用)。
    /// </summary>
    [Fact]
    public void WaterLayer_RefractsAndReflectsLikeAnalyticWaterBox()
    {
        using var host = new SimulationHost([new FluidModule()]);
        const double d = 0.01;
        var layer = new EntityDocument { Id = new EntityId(1), Name = "水", Transform = Transform.Identity };
        layer.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.1, 0.03, 0.1) });
        layer.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Spacing = d });
        var scene = Scene(layer);
        // 底の縞 (水の下 1 cm の板。リアルタイムの影は透明な物も光を遮るので、縞は自ら光らせる)
        for (int k = 0; k < 10; k++)
        {
            var bar = new EntityDocument { Id = new EntityId(10 + k), Name = $"縞 {k}", Transform = new Transform(new Vec3d(-0.225 + 0.05 * k, -0.045, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
            bar.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.025, 0.005, 0.25) });
            var col = k % 2 == 0 ? new Vec3d(0.9, 0.2, 0.1) : new Vec3d(0.1, 0.3, 0.9);
            bar.SetComponent(CommonComponents.Material, new MaterialComponent { BaseColor = col, Roughness = 1 });
            // 自ら光る縞 (水の影に入っても見える)
            bar.SetComponent(CommonComponents.Emission, new EmissionComponent { Color = col, Radiance = 50 });
            scene.Entities.Add(bar);
        }
        host.Load(scene);
        using var src = new SceneRenderSource(host);
        var view = src.View();   // 進める前 (粒子は格子のまま)
        var mesh = view.Primitives.Single(p => p.Entity == new EntityId(1));
        Assert.Equal(PrimitiveKind.Mesh, mesh.Kind);
        // 比べる解析形状の水の直方体 (粒子の体積と同じ: 20d × 6d × 20d)
        var prims = view.Primitives.Where(p => p.Entity != new EntityId(1)).ToList();
        prims.Add(new RenderPrimitive(new EntityId(1), PrimitiveKind.Box, Transform.Identity, 0, 0, new Vec3d(0.1, 0.03, 0.1), new Vec3d(0.9, 0.96, 1),
            Material: ScenePrimitives.LiquidMaterial(layer.Components[FluidVolumeComponent.Name])));

        using var dev = ComputeDevice.Create(DevicePreference.Cpu);
        using var rt = new RayTracer(dev.Accelerator);
        const int w = 160, h = 160;
        var req = new RenderRequest(CameraState.LookAt(new Vec3d(0, 0.3, 0.3), Vec3d.Zero, 30), w, h);
        var b = rt.RenderLinear(req, new RenderView(0, 0, prims, 999, view.Environment));
        var a = rt.RenderLinear(req, view);
        // 太陽の鏡面の照り返し (角半径 0.27° の光源の像) は背景の明るさに切り詰めて比べる
        float cap = 1.5f * b.Order().ElementAt(b.Length * 99 / 100);
        for (int i = 0; i < a.Length; i++) { a[i] = Math.Min(a[i], cap); b[i] = Math.Min(b[i], cap); }
        // 水面の中ほど (画面の中央の 30% 四方) を比べる
        double diff = 0, bright = 0; int n = 0;
        for (int y = (int)(0.35 * h); y < (int)(0.65 * h); y++)
            for (int x = (int)(0.35 * w); x < (int)(0.65 * w); x++)
            {
                int i = 3 * (y * w + x);
                for (int c = 0; c < 3; c++) { diff += Math.Abs(a[i + c] - b[i + c]); bright += b[i + c]; }
                n++;
            }
        output.WriteLine($"メッシュ {mesh.Mesh!.TriangleCount} 三角形、画素の差の平均 / 明るさの平均 {diff / bright:P2} ({n} 画素)");
        if (Environment.GetEnvironmentVariable("E3D_FLUID_IMAGES") is { Length: > 0 } dir)
        {
            Directory.CreateDirectory(dir);
            Save(Path.Combine(dir, "water-layer-mesh.png"), a, w, h);
            Save(Path.Combine(dir, "water-layer-analytic.png"), b, w, h);
        }
        Assert.True(diff / bright < 0.03, $"{diff / bright:P2}");
    }

    private static void Save(string path, float[] linear, int w, int h)
    {
        var rgb = new float[linear.Length];
        float max = linear.Order().ElementAt(linear.Length * 99 / 100);
        for (int i = 0; i < rgb.Length; i++) rgb[i] = RayTracer.ToSrgb(linear[i] / max);
        using var fs = File.Create(path);
        PngWriter.Write(fs, w, h, rgb, 8);
    }
}
