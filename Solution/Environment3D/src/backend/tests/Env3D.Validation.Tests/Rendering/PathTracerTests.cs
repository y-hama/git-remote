using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Rendering;

namespace Env3D.Validation.Tests.Rendering;

/// <summary>パストレースの検証 (設計 04 §11 の V04-1 ほか)。</summary>
public sealed class PathTracerTests : IDisposable
{
    private readonly ComputeDevice _dev = ComputeDevice.Create(DevicePreference.Cpu);
    private readonly RayTracer _rt;

    public PathTracerTests() => _rt = new RayTracer(_dev.Accelerator);

    public void Dispose()
    {
        _rt.Dispose();
        _dev.Dispose();
    }

    private static EntityDocument Ent(long id, Vec3d pos, params (string Name, object Value)[] comps)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = $"e{id}", Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        foreach (var (n, v) in comps) e.SetComponent(n, v);
        return e;
    }

    private static SceneDocument UniformSky(double radiance)
    {
        var s = new SceneDocument();
        s.Render.DefaultLight = false;
        if (radiance > 0) SkyScenes.AddSky(s, radiance);
        return s;
    }

    private static RenderView View(SceneDocument s) => new(0, 0, ScenePrimitives.Build(s, null), 1, RenderEnvironment.Build(s));

    /// <summary>
    /// V04-1 白色炉テスト: 反射率 1 の物体を一様な空 (放射輝度 Ls) で照らすと、どの画素も Ls (相対誤差 1%、光線数 1024)。
    /// 拡散 (色 1) と、鏡のような誘電体の鏡面 (粗さ 0)、金属の鏡 (色 1) で確かめる。エネルギーが保存されていれば物体は空に溶けて見えない。
    /// </summary>
    [Theory]
    [InlineData(0.0, 0.0)]   // 誘電体 (拡散 + 鏡面、粗さ 0)
    [InlineData(1.0, 0.0)]   // 金属の鏡
    public void V04_1_WhiteFurnace(double metallic, double roughness)
    {
        const double Ls = 3.0;
        var scene = UniformSky(Ls);
        scene.Entities.Add(Ent(1, Vec3d.Zero, ("Shape", new ShapeComponent { Kind = "sphere", Radius = 1 }),
            ("Material", new MaterialComponent { BaseColor = new Vec3d(1, 1, 1), Metallic = metallic, Roughness = roughness })));
        scene.Entities.Add(Ent(2, new Vec3d(2.2, 0, 0), ("Shape", new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.6, 0.6, 0.6) }),
            ("Material", new MaterialComponent { BaseColor = new Vec3d(1, 1, 1), Metallic = metallic, Roughness = roughness })));
        const int W = 24, H = 16;
        var cam = CameraState.LookAt(new Vec3d(0.6, 0.8, 5), new Vec3d(0.6, 0, 0), 45);
        var img = _rt.RenderPath(new RenderRequest(cam, W, H), View(scene), 1024);
        double sum = 0, worst = 0;
        for (int i = 0; i < W * H; i++)
        {
            double v = img[i * 3 + 1];
            sum += v;
            worst = Math.Max(worst, Math.Abs(v / Ls - 1));
        }
        double mean = sum / (W * H);
        Assert.True(Math.Abs(mean / Ls - 1) < 0.01, $"平均 {mean} (期待 {Ls})");
        Assert.True(worst < 0.05, $"画素ごとの最大の相対誤差 {worst}");   // 1 画素 1024 本の標本のばらつきを含む
    }

    /// <summary>
    /// V04-10 天球: 一様に光る天球 (内側) の中の白い物体で白色炉テストを満たす。無限遠の天球と、有限の大きさの球 (普通の物体) の両方。
    /// </summary>
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void V04_10_WhiteFurnace_InsideEmissiveSphere(bool atInfinity)
    {
        const double Ls = 2.0;
        var scene = new SceneDocument();
        scene.Render.DefaultLight = false;
        SkyScenes.AddSky(scene, Ls, atInfinity, radius: 30);
        scene.Entities.Add(Ent(1, Vec3d.Zero, ("Shape", new ShapeComponent { Kind = "sphere", Radius = 1 }),
            ("Material", new MaterialComponent { BaseColor = new Vec3d(1, 1, 1), Roughness = 0.3 })));
        const int W = 16, H = 12;
        var img = _rt.RenderPath(new RenderRequest(CameraState.LookAt(new Vec3d(0, 0.5, 4), Vec3d.Zero, 40), W, H), View(scene), 512);
        double mean = 0;
        for (int i = 0; i < W * H; i++) mean += img[i * 3 + 1] / (W * H);
        Assert.True(Math.Abs(mean / Ls - 1) < 0.01, $"平均 {mean} (期待 {Ls})");
    }

    /// <summary>V04-10: 何も置かない空間は黒 (光も確認用の光もなし)。物体を置いても光がなければ黒。</summary>
    [Fact]
    public void V04_10_EmptySpace_IsBlack()
    {
        var scene = UniformSky(0);
        var req = new RenderRequest(CameraState.LookAt(new Vec3d(0, 1, 4), Vec3d.Zero, 50), 8, 6);
        Assert.All(_rt.RenderPath(req, View(scene), 4), v => Assert.Equal(0f, v));
        scene.Entities.Add(Ent(1, Vec3d.Zero, ("Shape", new ShapeComponent { Kind = "sphere", Radius = 1 }), ("Material", new MaterialComponent())));
        Assert.All(_rt.RenderPath(req, View(scene), 4), v => Assert.Equal(0f, v));
        Assert.All(_rt.RenderLinear(req, View(scene)), v => Assert.Equal(0f, v));
    }

    /// <summary>
    /// 中身と両面 (設計 04 §4.2): 詰まった球の中にカメラがあると、表のみの面は裏から透明で外の光が見える。
    /// 殻にすると (自動で両面) 内側の面が見えて外は見えない。発光する面は光る側でだけ光る。
    /// </summary>
    [Fact]
    public void Interior_And_Sides()
    {
        var scene = UniformSky(1);
        var ball = Ent(1, Vec3d.Zero, ("Shape", new ShapeComponent { Kind = "sphere", Radius = 2 }), ("Material", new MaterialComponent { BaseColor = Vec3d.Zero, Metallic = 1 }));
        scene.Entities.Add(ball);
        var req = new RenderRequest(CameraState.LookAt(Vec3d.Zero, new Vec3d(0, 0, -1), 30), 4, 4);
        Assert.All(_rt.RenderLinear(req, View(scene)), v => Assert.Equal(1f, v, 4));   // solid: 裏は透明、天球が見える
        ball.SetComponent("Shape", new ShapeComponent { Kind = "sphere", Radius = 2, Interior = "shell" });
        Assert.All(_rt.RenderLinear(req, View(scene)), v => Assert.Equal(0f, v));      // 殻: 黒い内側の面
        ball.SetComponent("Emission", new EmissionComponent { Radiance = 5, Side = "front" });
        Assert.All(_rt.RenderLinear(req, View(scene)), v => Assert.Equal(0f, v));      // 表 (外側) だけ光る: 内からは黒
        ball.SetComponent("Emission", new EmissionComponent { Radiance = 5, Side = "back" });
        Assert.All(_rt.RenderLinear(req, View(scene)), v => Assert.Equal(5f, v, 4));
    }

    /// <summary>点光源 (半径 0) の直接光は、パストレースでもリアルタイムと同じ解析値 (間接光のない黒い空)。</summary>
    [Fact]
    public void PointLight_MatchesRealtime()
    {
        var scene = UniformSky(0);
        scene.Entities.Add(Ent(1, Vec3d.Zero, ("Shape", new ShapeComponent { Kind = "plane" }), ("Material", new MaterialComponent { BaseColor = new Vec3d(0.5, 0.5, 0.5), Roughness = 1 })));
        scene.Entities.Add(Ent(2, new Vec3d(0, 2, 0), ("Light", new LightComponent { Kind = "point", Power = 1000 })));
        var cam = CameraState.LookAt(new Vec3d(0, 1, 1e-6), Vec3d.Zero, 5);
        var req = new RenderRequest(cam, 9, 9);
        float rt = _rt.RenderLinear(req, View(scene))[(4 * 9 + 4) * 3 + 1];
        float pt = _rt.RenderPath(req, View(scene), 1024)[(4 * 9 + 4) * 3 + 1];   // 波長の標本化のばらつきを 1% 未満に
        Assert.True(Math.Abs(pt / rt - 1) < 0.01, $"パス {pt} / リアルタイム {rt}");
    }

    /// <summary>決定的: 同じ標本数なら同じ値。</summary>
    [Fact]
    public void Path_IsDeterministic()
    {
        var scene = UniformSky(1);
        scene.Render.DefaultLight = true;
        scene.Entities.Add(Ent(1, Vec3d.Zero, ("Shape", new ShapeComponent { Kind = "sphere", Radius = 1 }), ("Material", new MaterialComponent { Roughness = 0.4 })));
        var req = new RenderRequest(CameraState.LookAt(new Vec3d(0, 1, 4), Vec3d.Zero, 50), 16, 12);
        Assert.Equal(_rt.RenderPath(req, View(scene), 8), _rt.RenderPath(req, View(scene), 8));
    }

    /// <summary>静止すると描画ループが描き続け、標本が増える。カメラが動くとリアルタイムに戻る。</summary>
    [Fact]
    public void Progressive_AccumulatesWhenStill()
    {
        var scene = UniformSky(1);
        scene.Entities.Add(Ent(1, Vec3d.Zero, ("Shape", new ShapeComponent { Kind = "sphere", Radius = 1 }), ("Material", new MaterialComponent())));
        var view = View(scene);
        var cam = CameraState.LookAt(new Vec3d(0, 1, 4), Vec3d.Zero, 50);
        var buf = new FrameBuffer(16, 12, 0);
        _rt.MaxSamples = 5;
        _rt.Render(new RenderRequest(cam, 16, 12), view, buf);
        Assert.Equal(0, _rt.Samples);
        Assert.True(_rt.WantsMoreFrames);
        for (int i = 0; i < 5; i++) _rt.Render(new RenderRequest(cam, 16, 12), view, buf);
        Assert.Equal(5, _rt.Samples);
        Assert.False(_rt.WantsMoreFrames);
        _rt.Render(new RenderRequest(CameraState.LookAt(new Vec3d(0, 1.1, 4), Vec3d.Zero, 50), 16, 12), view, buf);
        Assert.Equal(0, _rt.Samples);
    }
}
