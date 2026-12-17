using System.Security.Cryptography;
using Env3D.Compute;
using Env3D.Core.Mathematics;
using Env3D.Protocol;
using Env3D.Rendering;

namespace Env3D.Integration.Tests;

public sealed class RenderingTests : IDisposable
{
    private readonly ComputeDevice _dev = ComputeDevice.Create(DevicePreference.Cpu);
    private readonly RayTracer _r;

    public RenderingTests() => _r = new RayTracer(_dev.Accelerator);

    public void Dispose()
    {
        _r.Dispose();
        _dev.Dispose();
    }

    private FrameBuffer Draw(CameraState cam, int w = 160, int h = 90)
    {
        var buf = new FrameBuffer(w, h, 0);
        _r.Render(new RenderRequest(cam, w, h), RenderView.Empty, buf);
        return buf;
    }

    private static (int R, int G, int B) Px(FrameBuffer b, int x, int y)
    {
        int i = (y * b.Width + x) * 4;
        var p = b.Pixels;
        Assert.Equal(255, p[i + 3]);
        return (p[i], p[i + 1], p[i + 2]);
    }

    private static string Hash(FrameBuffer b) => Convert.ToHexString(SHA256.HashData(b.Pixels));

    [Fact]
    public void SameInput_SameImageHash_DifferentCamera_DifferentHash()
    {
        var cam = CameraState.Default;
        Assert.Equal(Hash(Draw(cam)), Hash(Draw(cam)));
        Assert.NotEqual(Hash(Draw(cam)), Hash(Draw(CameraState.LookAt(new Vec3d(3, 5, 8), Vec3d.Zero, 50))));
    }

    [Fact]
    public void EmptySpace_IsBlack_WithGridAndAxes()
    {
        var b = Draw(CameraState.Default);
        // 何もない空間は黒 (空・床は描画の設定ではなく物体。設計 04 §4.1)。格子と座標軸は表示の補助として重なる
        Assert.Equal((0, 0, 0), Px(b, 5, 0));
        Assert.Contains(Enumerable.Range(0, 160).SelectMany(x => Enumerable.Range(60, 30).Select(y => Px(b, x, y))), p => p.R > 20 && Math.Abs(p.R - p.G) < 10);
        // 注視点 (原点) は画面中央。中央の行に X 軸 (赤)、中央の列に Z 軸 (青)、中央より上に Y 軸 (緑) がある
        Assert.Contains(Enumerable.Range(0, 160).Select(x => Px(b, x, 45)), p => p.R > p.G + 60 && p.R > p.B + 60);
        Assert.Contains(Enumerable.Range(46, 40).Select(y => Px(b, 80, y)), p => p.B > p.R + 60);
        Assert.Contains(Enumerable.Range(5, 38).Select(y => Px(b, 80, y)), p => p.G > p.R + 60 && p.G > p.B + 40);
    }

    /// <summary>環境変数 ENV3D_RENDER_DUMP にフォルダを指定すると、目視確認用に PPM 画像を書き出す。</summary>
    [Fact]
    public void DumpForVisualCheck()
    {
        var dir = Environment.GetEnvironmentVariable("ENV3D_RENDER_DUMP");
        if (string.IsNullOrEmpty(dir)) return;
        var b = Draw(CameraState.Default, 960, 540);
        using var f = File.Create(Path.Combine(dir, "preview.ppm"));
        f.Write(System.Text.Encoding.ASCII.GetBytes($"P6 {b.Width} {b.Height} 255\n"));
        for (int i = 0; i < b.Width * b.Height; i++) f.Write(b.Pixels.Slice(i * 4, 3));
    }

    [Fact]
    public void CameraLookAt_PointsAtTarget()
    {
        var c = CameraState.LookAt(new Vec3d(1, 2, 3), new Vec3d(4, -1, 0), 60);
        var f = c.Forward;
        var expected = (new Vec3d(3, -3, -3)).Normalized();
        Assert.True((f - expected).Length < 1e-12);
        Assert.True(Math.Abs(Vec3d.Dot(c.Right, new Vec3d(0, 1, 0))) < 1e-12);   // 右方向は水平
        Assert.True(c.Up.Y > 0);
    }

    [Fact]
    public void SceneEdits_TriggerRedraw_WithMovedShape()
    {
        using var host = new Env3D.Simulation.Control.SimulationHost([]);
        host.Load(new Env3D.Core.Scene.SceneDocument());
        var editor = new Env3D.Server.SceneEditor(host);
        var src = new Env3D.Server.SceneRenderSource(host);
        using var loop = new RenderLoop(new RayTracer(_dev.Accelerator), src.View);
        loop.SetResolution(64, 36);
        var sink = new Sink { Buf = new FrameBuffer(64, 36, 0) };
        loop.AddSink(sink);
        Assert.True(loop.Tick());
        var center = () => { var p = sink.Buf.Pixels; int i = (18 * 64 + 32) * 4; return (p[i], p[i + 1], p[i + 2]); };
        var before = center();
        var e = System.Text.Json.JsonSerializer.SerializeToElement(new { name = "s", components = new { Shape = new { kind = "sphere", radius = 0.5 }, Material = new { baseColor = new[] { 0.9, 0.1, 0.1 } } } });
        editor.ApplyRequest(new SceneEditRequest([new SceneEditOp("add", Value: e)]));
        Assert.True(loop.Tick());
        var red = center();
        Assert.True(red.Item1 > red.Item2 + 40, $"原点の球 (赤) が描かれる: {red} (前 {before})");
        editor.ApplyRequest(new SceneEditRequest([new SceneEditOp("setTransform", Entity: 1, Position: [0.2, 0.1, 0])]));
        Assert.True(loop.Tick());
        red = center();
        Assert.True(red.Item1 > red.Item2 + 40, $"少し動かしても中央は球: {red}");
        editor.ApplyRequest(new SceneEditRequest([new SceneEditOp("setTransform", Entity: 1, Position: [0, 5, 0])]));
        Assert.True(loop.Tick());
        Assert.Equal(before, center());   // 球が上へ移動した
    }

    [Fact]
    public void FrontendLikeEdits_KeepShapeVisible()
    {
        using var host = new Env3D.Simulation.Control.SimulationHost([]);
        host.Load(new Env3D.Core.Scene.SceneDocument());
        var editor = new Env3D.Server.SceneEditor(host);
        var src = new Env3D.Server.SceneRenderSource(host);
        using var loop = new RenderLoop(new RayTracer(_dev.Accelerator), src.View);
        loop.SetResolution(320, 192);
        var sink = new Sink { Buf = new FrameBuffer(320, 192, 0) };
        loop.AddSink(sink);
        var cam = CameraState.LookAt(new Vec3d(0, 2, 8), Vec3d.Zero, 50);
        loop.SetCamera(cam);
        void Req(string json) => editor.ApplyRequest(ProtocolJson.ParseEnvelope($$"""{"v":1,"type":"scene.edit","id":"x","payload":{{json}}}""").PayloadAsRecord<SceneEditRequest>());
        (int, int, int) At(Vec3d p)
        {
            var d = p - cam.Position; double z = Vec3d.Dot(d, cam.Forward), tan = Math.Tan(25 * Math.PI / 180);
            int x = (int)((Vec3d.Dot(d, cam.Right) / z / (tan * 320 / 192.0) + 1) / 2 * 320), y = (int)((1 - Vec3d.Dot(d, cam.Up) / z / tan) / 2 * 192);
            var px = sink.Buf.Pixels; int i = (y * 320 + x) * 4; return (px[i], px[i + 1], px[i + 2]);
        }
        Req("""{"ops":[{"op":"add","parent":null,"value":{"name":"球","components":{"Shape":{"kind":"sphere","radius":0.5,"halfExtents":[0.5,0.5,0.5],"halfHeight":0.5},"Material":{"baseColor":[0.9,0.1,0.1],"metallic":0,"roughness":0.5,"transmission":0,"ior":1.5,"emission":[0,0,0]},"PhysicalMaterial":{"density":1000,"fixed":false}}}}],"label":"作成: 球"}""");
        loop.Tick();
        var a = At(new Vec3d(0, 0.25, 0));
        Assert.True(a.Item1 > a.Item2 + 40, $"作成直後: {a}");
        Req("""{"ops":[{"op":"setTransform","entity":1,"position":[0,1.25,0]}],"label":"位置"}""");
        loop.Tick();
        var b = At(new Vec3d(0, 1.25, 0));
        Assert.True(b.Item1 > b.Item2 + 40, $"移動後: {b}");
        Req("""{"ops":[{"op":"rename","entity":1,"name":"検査球"}],"label":null}""");
        loop.Tick();
        Req("""{"ops":[{"op":"setComponent","entity":1,"component":"PhysicalMaterial","value":{"density":7870,"fixed":false}},{"op":"setComponent","entity":1,"component":"Material","value":{"baseColor":[0.1,0.9,0.1],"metallic":0,"roughness":0.5,"transmission":0,"ior":1.5,"emission":[0,0,0]}}],"label":"プリセット"}""");
        loop.Tick();
        var c = At(new Vec3d(0, 1.25, 0));
        Assert.True(c.Item2 > c.Item1 + 40, $"プリセット後 (緑): {c}");
    }

    private sealed class Sink : IFrameSink
    {
        public FrameBuffer Buf { get; init; } = new(32, 18, 0);
        public bool Busy;
        public List<FrameMeta> Published { get; } = [];
        public FrameTransport Kind => FrameTransport.WebSocket;
        public bool TryAcquire(int w, int h, out FrameBuffer b) { b = Buf; return !Busy; }
        public void Publish(FrameBuffer b, FrameMeta m) => Published.Add(m);
    }

    [Fact]
    public void RenderLoop_DrawsOnlyWhenSomethingChanges()
    {
        long step = 0;
        using var loop = new RenderLoop(new RayTracer(_dev.Accelerator) { Progressive = false }, () => new RenderView(step, 0));
        loop.SetResolution(32, 18);
        Assert.False(loop.Tick());          // 送り先がない
        var sink = new Sink();
        loop.AddSink(sink);
        Assert.True(loop.Tick());
        Assert.False(loop.Tick());          // 変化なし → 描かない
        step = 1;
        Assert.True(loop.Tick());           // 物理が進んだ
        loop.SetCamera(CameraState.LookAt(new Vec3d(0, 1, 1), Vec3d.Zero, 40));
        sink.Busy = true;
        Assert.False(loop.Tick());          // 送り先が詰まっている → 捨てる
        sink.Busy = false;
        Assert.True(loop.Tick());           // 次の機会に描く
        Assert.Equal([1L, 2L, 3L], sink.Published.Select(m => m.Sequence));
    }

    [Fact]
    public void RenderLoop_KeepsDrawingWhileAccumulating_ThenStops()
    {
        using var loop = new RenderLoop(new RayTracer(_dev.Accelerator) { MaxSamples = 3 }, () => new RenderView(0, 0));
        loop.SetResolution(32, 18);
        var sink = new Sink();
        loop.AddSink(sink);
        Assert.True(loop.Tick());           // リアルタイム
        Assert.True(loop.Tick());           // 静止: 標本 1
        Assert.True(loop.Tick());           // 2
        Assert.True(loop.Tick());           // 3 (上限)
        Assert.False(loop.Tick());          // 上限に達したら描かない (省電力)
        loop.SetCamera(CameraState.LookAt(new Vec3d(0, 1, 1), Vec3d.Zero, 40));
        Assert.True(loop.Tick());           // 動いたらリアルタイムからやり直す
    }
}

public class CameraStateTests
{
    [Fact]
    public void FromPose_YawPitchQuaternion_MatchesFrontendConvention()
    {
        // フロントの rotation(): q = ヨー(Y 軸) × ピッチ(X 軸) と同じ式で作り、前方向が一致することを確認する
        double yaw = 0.7, pitch = -0.3;
        var q = Quatd.FromAxisAngle(new Vec3d(0, 1, 0), yaw) * Quatd.FromAxisAngle(new Vec3d(1, 0, 0), pitch);
        var c = CameraState.FromPose(new Vec3d(1, 2, 3), q, 40, 5);
        var expected = new Vec3d(-Math.Sin(yaw) * Math.Cos(pitch), Math.Sin(pitch), -Math.Cos(yaw) * Math.Cos(pitch));
        Assert.True((c.Forward - expected).Length < 1e-12);
        Assert.Equal(5, c.PivotDistance);
        Assert.Equal(5e-4, c.Near, 15);
    }
}
