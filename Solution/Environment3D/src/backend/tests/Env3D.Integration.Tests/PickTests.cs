using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Shapes;
using Env3D.Rendering;
using Env3D.Server;
using Env3D.Simulation.Control;

namespace Env3D.Integration.Tests;

/// <summary>V03-2: 画面座標 → 当たった物体 (重なり・端・遠方 1e6)。</summary>
public sealed class PickTests : IDisposable
{
    private readonly SimulationHost _host = new([]);

    public void Dispose() => _host.Dispose();

    private static EntityDocument Sphere(long id, Vec3d pos, double r, EntityId? parent = null)
    {
        var e = new EntityDocument { Id = new EntityId(id), Parent = parent, Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = r });
        return e;
    }

    private SceneEditor Editor(params EntityDocument[] es)
    {
        var s = new SceneDocument();
        s.Entities.AddRange(es);
        _host.Load(s);
        return new SceneEditor(_host);
    }

    /// <summary>世界の点を画面座標 (u, v) へ (RayDirection の逆)。</summary>
    private static (double U, double V) Project(CameraState c, Vec3d p, double aspect)
    {
        var d = p - c.Position;
        double z = Vec3d.Dot(d, c.Forward), tan = Math.Tan(c.FovYDeg * Math.PI / 360);
        double sx = Vec3d.Dot(d, c.Right) / z / (tan * aspect), sy = Vec3d.Dot(d, c.Up) / z / tan;
        return ((sx + 1) / 2, (1 - sy) / 2);
    }

    private static long? Pick(SceneEditor ed, CameraState c, double u, double v, double aspect = 16.0 / 9) =>
        ed.Pick(new Ray(c.Position, c.RayDirection(u, v, aspect)))?.Entity.Value;

    [Fact]
    public void Overlap_PicksNearest_AndCenterOfScreenIsForward()
    {
        var ed = Editor(Sphere(1, new Vec3d(0, 0, -10), 1), Sphere(2, new Vec3d(0, 0, -5), 0.5), Sphere(3, new Vec3d(3, 0, -5), 0.5));
        var cam = CameraState.LookAt(Vec3d.Zero, new Vec3d(0, 0, -1), 50);
        Assert.Equal(2, Pick(ed, cam, 0.5, 0.5));
        var (u, v) = Project(cam, new Vec3d(3, 0, -5), 16.0 / 9);
        Assert.Equal(3, Pick(ed, cam, u, v));
        // 手前の球を非表示にすると奥の球
        ed.Apply(new SetVisibleEdit(new EntityId(2), false));
        Assert.Equal(1, Pick(ed, cam, 0.5, 0.5));
        Assert.Null(Pick(ed, cam, 0.02, 0.02));
    }

    [Fact]
    public void Edge_InsideAndOutsideSilhouette()
    {
        var ed = Editor(Sphere(1, new Vec3d(0, 0, -10), 1));
        var cam = CameraState.LookAt(Vec3d.Zero, new Vec3d(0, 0, -1), 50);
        // 輪郭の接線方向: 中心からの角度 asin(r/d)
        double edge = Math.Tan(Math.Asin(1.0 / 10)), tan = Math.Tan(25 * Math.PI / 180);
        double vIn = 0.5 - edge * (1 - 1e-9) / tan / 2, vOut = 0.5 - edge * (1 + 1e-9) / tan / 2;
        Assert.Equal(1, Pick(ed, cam, 0.5, vIn));
        Assert.Null(Pick(ed, cam, 0.5, vOut));
    }

    [Fact]
    public void FarAway_1e6_AndChildOfMovedParent()
    {
        var far = new Vec3d(1e6, 2e5, -3e5);
        // 視線 (原点 → far) に垂直な 1.2m のずれ
        var side = Vec3d.Cross(far.Normalized(), new Vec3d(0, 1, 0)).Normalized() * 1.2;
        var parent = new EntityDocument { Id = new EntityId(10), Transform = new Transform(far, Quatd.Identity, new Vec3d(1, 1, 1)) };
        var ed = Editor(parent, Sphere(11, new Vec3d(0, 0, 0), 0.5, parent.Id), Sphere(12, side, 0.5, parent.Id));
        // 原点から 1e6 先の 1m 程度の物体を見分ける
        var cam = CameraState.LookAt(Vec3d.Zero, far, 0.001);
        var a = Project(cam, far, 1);
        var b = Project(cam, far + side, 1);
        Assert.Equal(11, Pick(ed, cam, a.U, a.V, 1));
        Assert.Equal(12, Pick(ed, cam, b.U, b.V, 1));
        // カメラ自体が 1e6 の位置にあっても近くの物体を選べる
        var cam2 = CameraState.LookAt(far - far.Normalized() * 5, far, 50);
        Assert.Equal(11, Pick(ed, cam2, 0.5, 0.5));
        var c = Project(cam2, far + side, 16.0 / 9);
        Assert.Equal(12, Pick(ed, cam2, c.U, c.V));
    }
}
