using System.Security.Cryptography;
using Env3D.Compute;
using Env3D.Core.Mathematics;
using Env3D.Protocol;
using Env3D.Rendering;

namespace Env3D.Integration.Tests;

public sealed class RenderingTests : IDisposable
{
    private readonly ComputeDevice _dev = ComputeDevice.Create(DevicePreference.Cpu);
    private readonly PreviewRenderer _r;

    public RenderingTests() => _r = new PreviewRenderer(_dev.Accelerator);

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
    public void DrawsSkyFloorAndAxes()
    {
        var b = Draw(CameraState.Default);
        var sky = Px(b, 5, 0);
        Assert.True(sky.B > sky.R + 20, $"空は青み: {sky}");
        var floor = Px(b, 5, 89);
        Assert.True(Math.Abs(floor.R - floor.G) < 15 && floor.R < 140, $"床は灰色: {floor}");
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

    private sealed class Sink : IFrameSink
    {
        public readonly FrameBuffer Buf = new(32, 18, 0);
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
        using var loop = new RenderLoop(new PreviewRenderer(_dev.Accelerator), () => new RenderView(step, 0));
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
