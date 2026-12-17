using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Rendering;

namespace Env3D.Integration.Tests;

public sealed class ShapeRenderingTests : IDisposable
{
    private readonly ComputeDevice _dev = ComputeDevice.Create(DevicePreference.Cpu);
    private readonly RayTracer _r;
    private static readonly CameraState Cam = CameraState.LookAt(new Vec3d(0, 3, 10), new Vec3d(0, 0.5, 0), 50);
    private const int W = 320, H = 180;

    public ShapeRenderingTests() => _r = new RayTracer(_dev.Accelerator);

    public void Dispose()
    {
        _r.Dispose();
        _dev.Dispose();
    }

    private static EntityDocument Ent(long id, string kind, Vec3d pos, Vec3d color, Action<ShapeComponent>? cfg = null, Quatd? rot = null, Vec3d? scale = null)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = kind, Transform = new Transform(pos, rot ?? Quatd.Identity, scale ?? new Vec3d(1, 1, 1)) };
        var s = new ShapeComponent { Kind = kind };
        cfg?.Invoke(s);
        e.SetComponent(CommonComponents.Shape, s);
        e.SetComponent(CommonComponents.Material, new MaterialComponent { BaseColor = color });
        return e;
    }

    private static readonly Vec3d Red = new(0.9, 0.1, 0.1), Green = new(0.1, 0.9, 0.1), Blue = new(0.1, 0.1, 0.9), Yellow = new(0.9, 0.9, 0.1);

    private FrameBuffer Draw(SceneDocument scene, long version = 1, MeshLibrary? lib = null)
    {
        var prims = ScenePrimitives.Build(scene, lib);
        var buf = new FrameBuffer(W, H, 0);
        _r.Render(new RenderRequest(Cam, W, H), new RenderView(0, 0, prims, version), buf);
        return buf;
    }

    /// <summary>世界の点の画素位置。</summary>
    private static (int X, int Y) Project(Vec3d p)
    {
        var d = p - Cam.Position;
        double z = Vec3d.Dot(d, Cam.Forward);
        double tan = Math.Tan(Cam.FovYDeg * Math.PI / 360);
        double sx = Vec3d.Dot(d, Cam.Right) / z / (tan * W / H), sy = Vec3d.Dot(d, Cam.Up) / z / tan;
        return ((int)((sx + 1) / 2 * W), (int)((1 - sy) / 2 * H));
    }

    private static (int R, int G, int B) Px(FrameBuffer b, (int X, int Y) p)
    {
        int i = (p.Y * b.Width + p.X) * 4;
        return (b.Pixels[i], b.Pixels[i + 1], b.Pixels[i + 2]);
    }

    private static bool Dominant((int R, int G, int B) p, int ch)
    {
        int v = ch == 0 ? p.R : ch == 1 ? p.G : p.B;
        int o1 = ch == 0 ? p.G : p.R, o2 = ch == 2 ? p.G : p.B;
        return v > o1 + 40 && v > o2 + 40;
    }

    private static SceneDocument Sample()
    {
        var s = new SceneDocument();
        s.Entities.Add(Ent(1, "sphere", new Vec3d(-3, 0.5, 0), Red));
        s.Entities.Add(Ent(2, "box", new Vec3d(0, 0.5, 0), Blue, rot: Quatd.FromAxisAngle(new Vec3d(0, 1, 0), 0.5)));
        s.Entities.Add(Ent(3, "cylinder", new Vec3d(3, 0.5, 0), Green));
        s.Entities.Add(Ent(4, "capsule", new Vec3d(0, 0.5, -4), Yellow, c => { c.Radius = 0.4; c.HalfHeight = 0.6; }, scale: new Vec3d(2, 1, 2)));
        return s;
    }

    [Fact]
    public void DrawsEachShapeWithItsColor_AtProjectedCenter()
    {
        var b = Draw(Sample());
        Assert.True(Dominant(Px(b, Project(new Vec3d(-3, 0.5, 0))), 0), "球は赤");
        Assert.True(Dominant(Px(b, Project(new Vec3d(0, 0.5, 0))), 2), "箱は青");
        Assert.True(Dominant(Px(b, Project(new Vec3d(3, 0.5, 0))), 1), "円柱は緑");
        var cap = Px(b, Project(new Vec3d(0.5, 1.0, -4)));
        Assert.True(cap.R > cap.B + 40 && cap.G > cap.B + 40, $"カプセルは黄: {cap}");
        // 球の真上のすぐ外は形状ではない (空か床)
        Assert.False(Dominant(Px(b, Project(new Vec3d(-3, 1.2, 0))), 0));
    }

    [Fact]
    public void SameScene_SameImage_AndHiddenOrChangedSceneDiffers()
    {
        var a = Draw(Sample()).Pixels.ToArray();
        Assert.Equal(a, Draw(Sample()).Pixels.ToArray());
        var hidden = Sample();
        hidden.Entities[0].Visible = false;
        var h = Draw(hidden, 2);
        Assert.False(Dominant(Px(h, Project(new Vec3d(-3, 0.5, 0))), 0), "非表示の球は描かない");
    }

    [Fact]
    public void ChildFollowsParentTransform_AndHiddenParentHidesChild()
    {
        var s = new SceneDocument();
        var parent = new EntityDocument { Id = new EntityId(10), Transform = new Transform(new Vec3d(2, 0, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        var child = Ent(11, "sphere", new Vec3d(0, 0.5, 0), Red);
        child.Parent = parent.Id;
        s.Entities.Add(parent);
        s.Entities.Add(child);
        var b = Draw(s);
        Assert.True(Dominant(Px(b, Project(new Vec3d(2, 0.5, 0))), 0), "子は親の位置 (x=2) に描く");
        Assert.False(Dominant(Px(b, Project(new Vec3d(0, 0.5, 0))), 0));
        parent.Visible = false;
        Assert.False(Dominant(Px(Draw(s, 2), Project(new Vec3d(2, 0.5, 0))), 0));
    }

    [Fact]
    public void DrawsMeshFromObj()
    {
        var dir = Directory.CreateTempSubdirectory("env3d-mesh");
        try
        {
            // 1 辺 1 の立方体 (中心 0)
            File.WriteAllText(Path.Combine(dir.FullName, "cube.obj"), """
                v -0.5 -0.5 -0.5
                v 0.5 -0.5 -0.5
                v 0.5 0.5 -0.5
                v -0.5 0.5 -0.5
                v -0.5 -0.5 0.5
                v 0.5 -0.5 0.5
                v 0.5 0.5 0.5
                v -0.5 0.5 0.5
                f 1 2 3 4
                f 5 8 7 6
                f 1 5 6 2
                f 4 3 7 8
                f 1 4 8 5
                f 2 6 7 3
                """);
            var s = new SceneDocument();
            s.Entities.Add(Ent(1, "mesh", new Vec3d(0, 0.5, 0), Green, c => c.MeshPath = "cube.obj"));
            var b = Draw(s, 1, new MeshLibrary(dir.FullName));
            Assert.True(Dominant(Px(b, Project(new Vec3d(0, 0.5, 0))), 1));
        }
        finally { dir.Delete(true); }
    }

    [Fact]
    public void UnknownShapeOrMissingMesh_ReportsError_AndSkips()
    {
        var s = Sample();
        s.Entities.Add(Ent(9, "mesh", Vec3d.Zero, Red, c => c.MeshPath = "nothing.obj"));
        var errors = new List<EntityId>();
        var prims = ScenePrimitives.Build(s, new MeshLibrary(Path.GetTempPath()), (id, _) => errors.Add(id));
        Assert.Equal(4, prims.Count);
        Assert.Equal([new EntityId(9)], errors);
    }

    /// <summary>環境変数 ENV3D_RENDER_DUMP にフォルダを指定すると、目視確認用に PPM 画像を書き出す。</summary>
    [Fact]
    public void DumpForVisualCheck()
    {
        var dir = Environment.GetEnvironmentVariable("ENV3D_RENDER_DUMP");
        if (string.IsNullOrEmpty(dir)) return;
        var b = Draw(Sample());
        using var f = File.Create(Path.Combine(dir, "shapes.ppm"));
        f.Write(System.Text.Encoding.ASCII.GetBytes($"P6 {b.Width} {b.Height} 255\n"));
        for (int i = 0; i < b.Width * b.Height; i++) f.Write(b.Pixels.Slice(i * 4, 3));
    }
}
