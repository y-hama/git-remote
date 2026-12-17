using Env3D.UI.Services;

namespace Env3D.UI.Tests;

public class CameraTests
{
    private static void Near(double[] a, double[] b, double eps = 1e-12)
    {
        Assert.Equal(a.Length, b.Length);
        for (var i = 0; i < a.Length; i++) Assert.True(Math.Abs(a[i] - b[i]) < eps, $"[{i}] {a[i]} vs {b[i]}");
    }

    private static readonly Camera Base = new(new V3(0, 2, 8), 0, -Math.Atan2(2, 8), 50, Math.Sqrt(4 + 64));

    [Fact]
    public void 基準の向きは前方マイナスZ_右プラスX_上プラスY()
    {
        var c = new Camera(new V3(0, 0, 0), 0, 0, 50, 1);
        Near(c.Forward.ToArray(), [0, 0, -1]);
        Near(c.Right.ToArray(), [1, 0, 0]);
        Near(c.Up.ToArray(), [0, 1, 0]);
        Near(Base.Pivot.ToArray(), [0, 0, 0]);
    }

    [Fact]
    public void 四元数との相互変換()
    {
        var c = new Camera(new V3(1, 2, 3), 0.7, -0.3, 40, 5);
        var q = c.Rotation;
        Near([Math.Sqrt(q.X * q.X + q.Y * q.Y + q.Z * q.Z + q.W * q.W)], [1]);
        var back = Camera.FromPose(c.Position, q, c.FovYDeg, c.Distance);
        Near([back.Yaw, back.Pitch], [c.Yaw, c.Pitch]);
        Near([-(2 * (q.X * q.Z + q.W * q.Y)), -(2 * (q.Y * q.Z - q.W * q.X)), -(1 - 2 * (q.X * q.X + q.Y * q.Y))], c.Forward.ToArray());
    }

    [Fact]
    public void 画面座標と光線は互いに逆()
    {
        var cam = Camera.FromPose(new V3(0, 2, 8), Q4.Identity, 50, 8) with { Pitch = -0.2 };
        var p = new V3(1.3, 0.4, -2);
        var uv = cam.Project(p, 16.0 / 9)!.Value;
        var d = cam.RayDirection(uv.U, uv.V, 16.0 / 9);
        var to = (p - cam.Position).Norm();
        Near(d.ToArray(), to.ToArray(), 1e-12);
    }
}

public class GizmoTests
{
    private static void Close(V3 a, double[] b, double eps = 1e-9) => Close(a.ToArray(), b, eps);
    private static void Close(double[] a, double[] b, double eps = 1e-9)
    {
        for (var i = 0; i < a.Length; i++) Assert.True(Math.Abs(a[i] - b[i]) < eps, $"[{i}] {a[i]} vs {b[i]}");
    }

    private static readonly Camera Cam = Camera.FromPose(new V3(0, 2, 8), Q4.Identity, 50, 8) with { Pitch = -0.2 };
    private static readonly Xform World = Xform.Identity;
    private static V3 RayTo(V3 p) { var uv = Cam.Project(p, 1.5)!.Value; return Cam.RayDirection(uv.U, uv.V, 1.5); }

    [Fact]
    public void 親子の合成と逆変換が往復する()
    {
        var p = new Xform(new V3(1, 2, 3), Q4.Axis(new V3(0, 1, 0), 0.7), new V3(2, 2, 2));
        var c = new Xform(new V3(-4, 0.5, 1), Q4.Axis(new V3(1, 0, 0), 0.3), new V3(1, 3, 1));
        var r = Xform.Relative(p, Xform.Compose(p, c));
        Close(r.Position, c.Position.ToArray()); Close(r.Rotation.ToArray(), c.Rotation.ToArray()); Close(r.Scale, c.Scale.ToArray());
    }

    [Fact]
    public void 軸の移動は掴んだ点から動かした分だけ_Ctrlで刻み()
    {
        var s = GizmoMath.BeginDrag(new Handle.Axis(0), World, GizmoSpace.World, Cam.Position, RayTo(new V3(0.5, 0, 0)), 1, false, (0, 0))!;
        Close(GizmoMath.DragTo(s, Cam.Position, RayTo(new V3(1.73, 0, 0)), false).Position, [1.23, 0, 0]);
        Close(GizmoMath.DragTo(s, Cam.Position, RayTo(new V3(1.73, 0, 0)), true).Position, [1.2, 0, 0], 1e-12);
    }

    [Fact]
    public void 平面の移動と回転の輪()
    {
        var s = GizmoMath.BeginDrag(new Handle.Plane(1), World, GizmoSpace.World, Cam.Position, RayTo(new V3(0.3, 0, 0.3)), 1, false, (0, 0))!;
        Close(GizmoMath.DragTo(s, Cam.Position, RayTo(new V3(1.3, 0, -0.7)), false).Position, [1, 0, -1]);
        var r = GizmoMath.BeginDrag(new Handle.Ring(1), World, GizmoSpace.World, Cam.Position, RayTo(new V3(1, 0, 0)), 1, false, (0, 0))!;
        var o = GizmoMath.DragTo(r, Cam.Position, RayTo(new V3(0, 0, -1)), false);
        Close(o.Rotation.Rotate(new V3(1, 0, 0)), [0, 0, -1]);
        var sn = GizmoMath.DragTo(r, Cam.Position, RayTo(new V3(Math.Cos(0.3), 0, -Math.Sin(0.3))), true);
        Close(sn.Rotation.Rotate(new V3(1, 0, 0)), [Math.Cos(Math.PI / 12), 0, -Math.Sin(Math.PI / 12)]);
    }

    [Fact]
    public void 拡大は箱が1軸_球は一様()
    {
        var box = GizmoMath.BeginDrag(new Handle.ScaleAxis(0), World, GizmoSpace.World, Cam.Position, RayTo(new V3(1, 0, 0)), 1, true, (0, 0))!;
        Close(GizmoMath.DragTo(box, Cam.Position, RayTo(new V3(2, 0, 0)), false).Scale, [2, 1, 1]);
        var ball = GizmoMath.BeginDrag(new Handle.ScaleAxis(0), World, GizmoSpace.World, Cam.Position, RayTo(new V3(1, 0, 0)), 1, false, (0, 0))!;
        Close(GizmoMath.DragTo(ball, Cam.Position, RayTo(new V3(2, 0, 0)), false).Scale, [2, 2, 2]);
    }

    [Fact]
    public void オイラー角とクォータニオンの往復()
    {
        foreach (var e in new[] { new[] { 10.0, 20, 30 }, [-45, 170, 5], [0, 90, 0], [89, -30, 60] })
            Close(Euler.FromQuat(Euler.ToQuat(e)), e, 1e-7);
        Close(Q4.From(Euler.ToQuat([0, 90, 0])).Rotate(new V3(1, 0, 0)), [0, 0, -1], 1e-12);
        var q = Q4.From(Euler.ToQuat([30, 40, 50]));
        var v = new V3(0.3, -0.5, 0.8);
        static Q4 A(V3 a, double deg) => Q4.Axis(a, deg * Math.PI / 180);
        Close(q.Rotate(v), A(new V3(0, 1, 0), 40).Rotate(A(new V3(1, 0, 0), 30).Rotate(A(new V3(0, 0, 1), 50).Rotate(v))).ToArray(), 1e-12);
    }
}

public class MassTests
{
    private static Mass.ShapeDoc S(string kind, double radius = 0.5, double[]? he = null, string interior = "solid", double shell = 0.01, bool inf = false)
        => new(kind, radius, he, 0.5, interior, shell, inf);

    [Fact]
    public void 質量は中身に応じて体積_殻_面積_かける密度()
    {
        Assert.Equal(4.0 / 3 * Math.PI, Mass.MassPerDensity(S("sphere", 1))!.Value, 12);
        Assert.Equal(4.0 / 3 * Math.PI * (1 - 0.729), Mass.MassPerDensity(S("sphere", 1, interior: "shell", shell: 0.1))!.Value, 12);
        Assert.Equal(4 * Math.PI, Mass.MassPerDensity(S("sphere", 1, interior: "surface"))!.Value, 12);
        Assert.Equal(48 * 8, Mass.MassPerDensity(S("box", he: [1, 2, 3]), 2)!.Value, 9);
        Assert.Equal(double.PositiveInfinity, Mass.MassPerDensity(S("plane")));
        Assert.Equal(double.PositiveInfinity, Mass.MassPerDensity(S("sphere", inf: true)));
        Assert.Null(Mass.MassPerDensity(S("mesh")));
        var d = Mass.Describe(S("box", he: [1, 2, 3]), null, 8, [1, 1, 1]);
        Assert.Equal(8, d.Mass); Assert.Equal(8.0 / 48, d.Density!.Value, 12); Assert.Equal("density", d.Derived);
        Assert.Equal(523.5988, Mass.Describe(S("sphere", 0.5), 1000, null, [1, 1, 1]).Mass!.Value, 3);
    }
}

public class ResolutionTests
{
    [Fact]
    public void 百パーセントは表示領域とDPIに一致_8の倍数()
    {
        Assert.Equal((800, 600), ResolutionMath.Render(800, 600, 1, 1));
        Assert.Equal((1200, 672), ResolutionMath.Render(800, 450, 1.5, 1));
        Assert.Equal((640, 360), ResolutionMath.Render(1280, 720, 1, 0.5));
    }

    [Fact]
    public void 上限はFullHDの画素数_下限は長辺320()
    {
        var r = ResolutionMath.Render(2560, 1440, 2, 1);
        Assert.True(r.Width * r.Height <= ResolutionMath.MaxPixels);
        Assert.Equal(16.0 / 9, (double)r.Width / r.Height, 1);
        var tall = ResolutionMath.Render(1000, 3000, 1, 1);
        Assert.True(tall.Width * tall.Height <= ResolutionMath.MaxPixels);
        Assert.Equal((320, 160), ResolutionMath.Render(200, 100, 1, 0.25));
        Assert.Equal(320, Math.Max(ResolutionMath.Render(1000, 500, 1, 0.25).Width, ResolutionMath.Render(1000, 500, 1, 0.25).Height));
        foreach (var (w, h, d, s) in new[] { (1013.0, 577.0, 1.25, 0.75), (333, 999, 1, 1), (1920, 1080, 1, 1) })
        {
            var x = ResolutionMath.Render(w, h, d, s);
            Assert.Equal(0, x.Width % 8); Assert.Equal(0, x.Height % 8);
        }
    }

    [Fact]
    public void 出力の大きさは長辺と縦横比から決まる_偶数()
    {
        Assert.Equal((1920, 1080), ResolutionMath.ExportSize(1920, 16.0 / 9));
        Assert.Equal((7680, 4320), ResolutionMath.ExportSize(7680, 16.0 / 9));
        Assert.Equal((1920, 3840), ResolutionMath.ExportSize(3840, 0.5));
        Assert.Equal((1920, 1080), ResolutionMath.ExportSize(1920, 0));
        Assert.Equal(16, ResolutionMath.ExportSize(1920, 1000).Height);
    }
}

public class GraphDataTests
{
    [Fact]
    public void 対数軸のため0以下は下限に置き換え_欠けた点はnull()
    {
        var s1 = new Env3D.Protocol.InvariantSeries("a", "A", 0, 0, 0, [new(1, 0), new(3, 1e-3)]);
        var s2 = new Env3D.Protocol.InvariantSeries("b", "B", 0, 0, 0, [new(2, double.NaN)]);
        var d = GraphData.Build([s1, s2], 1e-6, 1e-3);
        Assert.Equal([1.0, 2, 3], d[0].Select(x => x!.Value));
        Assert.Equal(GraphData.LogFloor, d[1][0]); Assert.Null(d[1][1]); Assert.Equal(1e-3, d[1][2]);
        Assert.Null(d[2][0]); Assert.Null(d[2][1]); Assert.Null(d[2][2]);
        Assert.All(d[3], x => Assert.Equal(1e-6, x)); Assert.All(d[4], x => Assert.Equal(1e-3, x));
    }
}
