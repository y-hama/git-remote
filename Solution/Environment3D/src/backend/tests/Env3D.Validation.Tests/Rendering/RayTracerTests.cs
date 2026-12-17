using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Rendering;

namespace Env3D.Validation.Tests.Rendering;

/// <summary>レイトレーサの検証 (設計 04 §11 の V04-3, V04-5)。</summary>
public sealed class RayTracerTests : IDisposable
{
    private readonly ComputeDevice _dev = ComputeDevice.Create(DevicePreference.Cpu);
    private readonly RayTracer _rt;

    public RayTracerTests() => _rt = new RayTracer(_dev.Accelerator);

    public void Dispose()
    {
        _rt.Dispose();
        _dev.Dispose();
    }

    private static EntityDocument Ent(long id, string kind, Vec3d pos, Action<ShapeComponent> cfg, MaterialComponent mat, Quatd? rot = null)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = kind, Transform = new Transform(pos, rot ?? Quatd.Identity, new Vec3d(1, 1, 1)) };
        var s = new ShapeComponent { Kind = kind };
        cfg(s);
        e.SetComponent(CommonComponents.Shape, s);
        e.SetComponent(CommonComponents.Material, mat);
        return e;
    }

    private static RenderView View(SceneDocument scene, long version = 1) => new(0, 0, ScenePrimitives.Build(scene, null), version);

    private static MaterialComponent Glass => new() { BaseColor = new Vec3d(1, 1, 1), Transmission = 1, Ior = 1.5, Roughness = 0 };

    /// <summary>V04-3: 屈折率 1.5 の板で、入射角・屈折角がスネルの法則に合い、板を出た光は元の向きに戻る。</summary>
    [Theory]
    [InlineData(0.0, 30.0)]
    [InlineData(0.0, 60.0)]
    [InlineData(20.0, 45.0)]
    public void V04_3_Refraction_FollowsSnell(double tiltDeg, double incidenceDeg)
    {
        var tilt = Quatd.FromAxisAngle(new Vec3d(0, 0, 1), tiltDeg * Math.PI / 180);
        var scene = new SceneDocument();
        scene.Entities.Add(Ent(1, "box", Vec3d.Zero, s => s.HalfExtents = new Vec3d(20, 0.5, 20), Glass, tilt));
        var normal = tilt.Rotate(new Vec3d(0, 1, 0));
        // 法線から incidenceDeg 傾けた向きで、上から板に入る
        double a = incidenceDeg * Math.PI / 180;
        var tangent = tilt.Rotate(new Vec3d(1, 0, 0));
        var dir = (-normal * Math.Cos(a) + tangent * Math.Sin(a)).Normalized();
        var origin = normal * 3 - dir * 0.0;   // 板の上 3m
        var ev = _rt.Probe(View(scene), Vec3d.Zero, origin, dir);
        Assert.True(ev.Count >= 2, $"交差 {ev.Count} 回");
        // 1 回目: 入る。屈折角 = asin(sin a / 1.5)
        var t1 = ev[0].Direction;
        double cosT = -Vec3d.Dot(t1, normal);
        double sinT = Math.Sqrt(Math.Max(0, 1 - cosT * cosT));
        Assert.Equal(Math.Sin(a) / 1.5, sinT, 5);
        // 接線方向の成分は入射と同じ側に残る (法線の反対側へは折れない) / 向きは板の中へ
        Assert.True(Vec3d.Dot(t1, tangent) > 0 && cosT > 0, "屈折の向き");
        // 入った点は上の面 (法線方向の座標が 0.5)
        Assert.Equal(0.5, Vec3d.Dot(ev[0].Point, normal), 4);
        // 2 回目: 下の面で出る。向きは元に戻る
        Assert.Equal(-0.5, Vec3d.Dot(ev[1].Point, normal), 4);
        var t2 = ev[1].Direction;
        Assert.True((t2 - dir).Length < 1e-5, $"出た向き {t2} ≠ 入射 {dir}");
    }

    /// <summary>V04-3 補足: ガラスの中から臨界角を超えて当たると全反射する。</summary>
    [Fact]
    public void V04_3_TotalInternalReflection()
    {
        var scene = new SceneDocument();
        scene.Entities.Add(Ent(1, "box", Vec3d.Zero, s => s.HalfExtents = new Vec3d(20, 0.5, 20), Glass));
        double a = 60 * Math.PI / 180;   // 臨界角 41.8° より大きい
        var dir = new Vec3d(Math.Sin(a), Math.Cos(a), 0);   // 中から上の面へ
        var ev = _rt.Probe(View(scene), Vec3d.Zero, new Vec3d(0, 0, 0), dir, 1);
        Assert.Single(ev);
        Assert.Equal(0.5, ev[0].Point.Y, 4);
        var t = ev[0].Direction;
        Assert.True((t - new Vec3d(dir.X, -dir.Y, 0)).Length < 1e-5, $"全反射の向き {t}");
    }

    private static SceneDocument Shapes(Vec3d offset)
    {
        var scene = new SceneDocument();
        scene.Entities.Add(Ent(1, "sphere", offset + new Vec3d(-1.5, 0.6, 0), s => s.Radius = 0.6, new MaterialComponent { BaseColor = new Vec3d(0.9, 0.2, 0.2) }));
        scene.Entities.Add(Ent(2, "box", offset + new Vec3d(0, 0.5, -1), s => s.HalfExtents = new Vec3d(0.5, 0.5, 0.5), new MaterialComponent { BaseColor = new Vec3d(0.2, 0.8, 0.3) },
            Quatd.FromAxisAngle(new Vec3d(0, 1, 0), 0.5)));
        scene.Entities.Add(Ent(3, "sphere", offset + new Vec3d(1.4, 0.7, 0.2), s => s.Radius = 0.7, Glass));
        scene.Entities.Add(Ent(4, "capsule", offset + new Vec3d(0.2, 0.4, 1.2), s => { s.Radius = 0.3; s.HalfHeight = 0.3; },
            new MaterialComponent { BaseColor = new Vec3d(0.9, 0.9, 0.9), Metallic = 1 }));
        scene.Entities.Add(Ent(5, "box", offset + new Vec3d(0, -0.05, 0), s => s.HalfExtents = new Vec3d(4, 0.05, 4), new MaterialComponent { BaseColor = new Vec3d(0.6, 0.6, 0.6) }));
        return scene;
    }

    /// <summary>V04-5: 原点から 1e7 離れた所でも、カメラごと動かせば原点近くと同じ画像になる (カメラ中心座標の効果)。</summary>
    [Fact]
    public void V04_5_FarFromOrigin_SameImage()
    {
        const int W = 160, H = 100;
        var far = new Vec3d(1e7, 3e6, -1e7);
        var cam = CameraState.LookAt(new Vec3d(0, 2.5, 6), new Vec3d(0, 0.5, 0), 50);
        var camFar = CameraState.LookAt(far + new Vec3d(0, 2.5, 6), far + new Vec3d(0, 0.5, 0), 50);
        _rt.Settings.ShowGrid = 0;   // 格子は世界の原点に固定の表示補助なので比べない
        var a = new FrameBuffer(W, H, 0);
        var b = new FrameBuffer(W, H, 0);
        _rt.Render(new RenderRequest(cam, W, H), View(Shapes(Vec3d.Zero), 1), a);
        _rt.Render(new RenderRequest(camFar, W, H), View(Shapes(far), 2), b);
        int maxDiff = 0, differing = 0, objectPixels = 0;
        for (int i = 0; i < a.Pixels.Length; i += 4)
        {
            int d = 0;
            for (int c = 0; c < 3; c++) d = Math.Max(d, Math.Abs(a.Pixels[i + c] - b.Pixels[i + c]));
            maxDiff = Math.Max(maxDiff, d);
            if (d > 0) differing++;
            if (a.Pixels[i] + a.Pixels[i + 1] + a.Pixels[i + 2] > 0) objectPixels++;   // 背景は何もない黒
        }
        Assert.True(objectPixels > W * H / 10, "物体が写っていない");
        // カメラの向きの計算 (LookAt) の丸めの差だけが残る
        Assert.True(maxDiff <= 3 && differing < W * H / 200, $"最大差 {maxDiff}、差のある画素 {differing}");
    }

    /// <summary>決定的: 同じ入力から同じ画像。</summary>
    [Fact]
    public void Render_IsDeterministic()
    {
        const int W = 96, H = 64;
        var cam = CameraState.LookAt(new Vec3d(0, 2.5, 6), new Vec3d(0, 0.5, 0), 50);
        var a = new FrameBuffer(W, H, 0);
        var b = new FrameBuffer(W, H, 0);
        _rt.Render(new RenderRequest(cam, W, H), View(Shapes(Vec3d.Zero), 1), a);
        _rt.Render(new RenderRequest(cam, W, H), View(Shapes(Vec3d.Zero), 2), b);
        Assert.Equal(a.Pixels, b.Pixels);
    }

    /// <summary>直接光の影: 球の影 (光源の方向の反対側の床) は、影の外の床より暗い。</summary>
    [Fact]
    public void DirectLight_CastsShadow()
    {
        const int W = 160, H = 160;
        var scene = new SceneDocument();
        // 天球なし = 環境光なし (影は真っ暗になる)
        scene.Entities.Add(Ent(1, "plane", Vec3d.Zero, _ => { }, new MaterialComponent { BaseColor = new Vec3d(0.8, 0.8, 0.8) }));
        var c = new Vec3d(0, 3, 0);
        scene.Entities.Add(Ent(2, "sphere", c, s => s.Radius = 0.8, new MaterialComponent { BaseColor = new Vec3d(0.8, 0.8, 0.8) }));
        var cam = CameraState.LookAt(new Vec3d(0, 12, 0.001), Vec3d.Zero, 60);
        _rt.Settings.ShowGrid = 0;
        var buf = new FrameBuffer(W, H, 0);
        _rt.Render(new RenderRequest(cam, W, H), new RenderView(0, 0, ScenePrimitives.Build(scene, null), 1, RenderEnvironment.Build(scene)), buf);
        var L = new Vec3d(0.4242641, 0.8485281, 0.3181981);
        var shadow = c - L * (c.Y / L.Y);
        var lit = new Vec3d(-shadow.X, 0, -shadow.Z) * 1.0 + new Vec3d(2.5, 0, 2.5);
        int Gray(Vec3d w)
        {
            var d = w - cam.Position;
            double z = Vec3d.Dot(d, cam.Forward), tan = Math.Tan(cam.FovYDeg * Math.PI / 360);
            int x = (int)((Vec3d.Dot(d, cam.Right) / z / tan + 1) / 2 * W), y = (int)((1 - Vec3d.Dot(d, cam.Up) / z / tan) / 2 * H);
            return buf.Pixels[(y * W + x) * 4 + 1];
        }
        int gs = Gray(shadow), gl = Gray(lit);
        Assert.True(gs < 5 && gl > 100, $"影 {gs} / 日向 {gl}");
    }
}
