using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

public class GizmoTests(RayTracerFixture fixture) : IClassFixture<RayTracerFixture>
{
    private const int W = 200, H = 160;
    private static readonly Guid Ball = Guid.NewGuid(), Group = Guid.NewGuid();

    private static Scene Sample() => SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.Batch([
        new SceneEdit.AddGroup(Group, "グループ", null),
        new SceneEdit.SetPose(Group, new(new(1, 0, 0), QuaternionD.FromAxisAngle(Vector3D.UnitZ, 0.5))),
        new SceneEdit.AddObject(Ball, "球", Group, [TraitKeys.Shape]),
    ])).Scene;

    /// <summary>ワールド座標の点が写る画素。</summary>
    private static (double X, double Y) Project(Camera c, Vector3D p)
    {
        var v = p - c.Position;
        var depth = Vector3D.Dot(v, c.Forward) * c.PixelSize(W, H);
        return (W / 2.0 + Vector3D.Dot(v, c.Right) / depth, H / 2.0 - Vector3D.Dot(v, c.Up) / depth);
    }

    [Theory]
    [InlineData(GizmoMode.Move)]
    [InlineData(GizmoMode.Rotate)]
    [InlineData(GizmoMode.Scale)]
    public void Every_visible_handle_pixel_can_be_grabbed(GizmoMode mode)
    {
        var scene = Sample();
        var camera = Camera.Of(scene);
        var gizmo = Gizmo.For(scene, Ball, mode)!;
        var empty = Scene.Create(SceneScale.Normal);
        empty = empty with { View = empty.View with { ShowGrid = false, ShowAxes = false } };
        var image = fixture.Tracer.Render(empty, camera, W, H, gizmo).Rgba;
        var axes = new HashSet<int>();
        for (var i = 0; i < W * H; i++)
            if (Math.Max(image[4 * i], Math.Max(image[4 * i + 1], image[4 * i + 2])) > 128)
            {
                var axis = gizmo.HitTest(camera, i % W + 0.5, i / W + 0.5, W, H);
                Assert.NotNull(axis);
                axes.Add(axis.Value);
            }
        Assert.Equal(3, axes.Count);
        Assert.Null(gizmo.HitTest(camera, 2, 2, W, H));
    }

    [Fact]
    public void Groups_have_no_scale_handle() => Assert.Null(Gizmo.For(Sample(), Group, GizmoMode.Scale));

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void Moving_follows_the_pointer_along_the_axis(int axis)
    {
        var scene = Sample();
        var camera = Camera.Of(scene);
        var gizmo = Gizmo.For(scene, Ball, GizmoMode.Move)!;
        var start = gizmo.Center + gizmo.Axis(axis) * (gizmo.Size(camera) * 0.5);
        var from = Project(camera, start);
        var to = Project(camera, start + gizmo.Axis(axis) * 0.7);
        var drag = GizmoDrag.Begin(scene, Ball, GizmoMode.Move, camera, from.X, from.Y, W, H)!;
        var moved = SceneEditor.Apply(scene, drag.Update(to.X, to.Y)!).Scene.WorldPose(Ball).Position;
        Assert.True((moved - gizmo.Center - gizmo.Axis(axis) * 0.7).Length < 1e-9);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void Rotating_follows_the_pointer_around_the_axis(int axis)
    {
        var scene = Sample();
        var camera = Camera.Of(new FreeCamera(new(1, 0, 0), 8, 0.7, 0.6, Math.PI / 4));
        var gizmo = Gizmo.For(scene, Ball, GizmoMode.Rotate)!;
        // 他の輪と重ならない角度で輪をつかみ、0.3 rad 動かす。
        Vector3D On(double angle) => gizmo.Center + (gizmo.Axis((axis + 1) % 3) * Math.Cos(angle) + gizmo.Axis((axis + 2) % 3) * Math.Sin(angle)) * gizmo.Size(camera);
        var (from, to) = (Project(camera, On(0.7)), Project(camera, On(1.0)));
        var drag = GizmoDrag.Begin(scene, Ball, GizmoMode.Rotate, camera, from.X, from.Y, W, H)!;
        var rotated = SceneEditor.Apply(scene, drag.Update(to.X, to.Y)!).Scene.WorldPose(Ball).Rotation;
        var expected = QuaternionD.FromAxisAngle(gizmo.Axis(axis), 0.3) * scene.WorldPose(Ball).Rotation;
        var probe = new Vector3D(1, 2, 3);
        Assert.True((rotated.Rotate(probe) - expected.Rotate(probe)).Length < 1e-9);
    }

    /// <summary>1周を超えて回しても、角度を数え続ける。範囲のある関節を、反対の端へ飛ばさないため。</summary>
    [Fact]
    public void Turning_past_half_a_round_keeps_counting()
    {
        var scene = Sample();
        var camera = Camera.Of(new FreeCamera(new(1, 0, 0), 8, 0.7, 0.9, Math.PI / 4));
        var gizmo = Gizmo.For(scene, Ball, GizmoMode.Rotate)!;
        (double X, double Y) On(double angle) => Project(camera, gizmo.Center + new Vector3D(Math.Cos(angle), Math.Sin(angle), 0) * gizmo.Size(camera));
        var from = On(0.7);
        var drag = GizmoDrag.Begin(scene, Ball, GizmoMode.Rotate, camera, from.X, from.Y, W, H)!;
        for (var turned = 0.5; turned <= 8; turned += 0.5)
        {
            var at = On(0.7 + turned);
            drag.Update(at.X, at.Y);
            Assert.Equal(turned, drag.Spin!.Value.Angle, 1e-9);
        }
    }

    /// <summary>フィックスした関節の回転の輪は、関節の軸に合わせる。</summary>
    [Theory]
    [InlineData("on")]
    [InlineData("off")]
    public void Fixed_joint_is_turned_about_its_own_axis(string fix)
    {
        var joint = Guid.NewGuid();
        var turn = QuaternionD.FromAxisAngle(new(1, 1, 0), 0.8);
        var scene = SceneEditor.Apply(Sample(), new SceneEdit.Batch([new SceneEdit.AddObject(joint, "関節", null, [TraitKeys.Joint]), new SceneEdit.SetPose(joint, new(default, turn)),
            new SceneEdit.SetProperty(joint, TraitKeys.Joint, "fix", new PropertyValue.Text(fix))])).Scene;
        var axis = Gizmo.For(scene, joint, GizmoMode.Rotate)!.AxisZ;
        Assert.True((axis - (fix == "on" ? turn.Rotate(Vector3D.UnitZ) : Vector3D.UnitZ)).Length < 1e-12);
    }

    [Fact]
    public void Edge_on_ring_turns_the_near_side_with_the_pointer()
    {
        var scene = Sample();
        var camera = Camera.Of(new FreeCamera(new(1, 0, 0), 8, -Math.PI / 2, 0, Math.PI / 4));
        var center = Project(camera, new(1, 0, 0));
        var drag = GizmoDrag.Begin(scene, Ball, GizmoMode.Rotate, camera, center.X + 8, center.Y, W, H)!;
        var rotated = SceneEditor.Apply(scene, drag.Update(center.X + 14, center.Y)!).Scene.WorldPose(Ball).Rotation;
        // Z 軸まわり。手前（−Y 側）の点は、右（+X）へ動くはず。
        var near = (rotated * scene.WorldPose(Ball).Rotation.Conjugate()).Rotate(new(0, -1, 0));
        Assert.True(near.X > 0.05, near.ToString());
    }

    [Fact]
    public void Scaling_changes_only_the_dragged_axis()
    {
        var scene = Sample();
        // 既定の視点では Y 軸と Z 軸が画面上で重なるため、軸が離れて見える向きを使う。
        var camera = Camera.Of(new FreeCamera(new(1, 0, 0), 8, -0.3, 0.6, Math.PI / 4));
        var gizmo = Gizmo.For(scene, Ball, GizmoMode.Scale)!;
        var size = gizmo.Size(camera);
        var from = Project(camera, gizmo.Center + gizmo.AxisY * (size * 0.5));
        var to = Project(camera, gizmo.Center + gizmo.AxisY * (size * 1.5));
        var drag = GizmoDrag.Begin(scene, Ball, GizmoMode.Scale, camera, from.X, from.Y, W, H)!;
        var scale = ((SceneEdit.SetScale)drag.Update(to.X, to.Y)!).Scale;
        Assert.Equal((1, 2, 1), (scale.X, Math.Round(scale.Y, 9), scale.Z));
    }
}
