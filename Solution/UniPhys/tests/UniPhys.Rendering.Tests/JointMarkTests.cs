using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

public class JointMarkTests(RayTracerFixture fixture) : IClassFixture<RayTracerFixture>
{
    private const int W = 240, H = 200;

    /// <summary>物体の中に隠れた関節も、印が手前に見えて、印の上を押すと選べる。</summary>
    [Theory]
    [InlineData("hinge")]
    [InlineData("ball")]
    [InlineData("slide")]
    public void Marks_are_seen_through_objects_and_can_be_picked(string kind)
    {
        Guid ball = Guid.NewGuid(), joint = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.Batch([
            new SceneEdit.AddObject(ball, "球", null, [TraitKeys.Shape, TraitKeys.Dynamics]),
            new SceneEdit.AddObject(joint, "関節", null, [TraitKeys.Joint]),
            new SceneEdit.SetPose(joint, new(new(0.1, 0, 0), QuaternionD.FromAxisAngle(Vector3D.UnitX, 0.6))),
            new SceneEdit.SetProperty(joint, TraitKeys.Joint, "kind", new PropertyValue.Text(kind)),
            new SceneEdit.SetProperty(joint, TraitKeys.Joint, "first", new PropertyValue.Reference(ball)),
        ])).Scene;
        var camera = Camera.Of(scene);
        var plain = fixture.Tracer.Render(scene, camera, W, H).Rgba.ToArray();
        var marked = fixture.Tracer.Render(scene, camera, W, H, joints: true).Rgba;
        var changed = Enumerable.Range(0, W * H).Where(i => Math.Abs(marked[4 * i] - plain[4 * i]) + Math.Abs(marked[4 * i + 2] - plain[4 * i + 2]) > 60).ToArray();
        Assert.InRange(changed.Length, 15, 600);

        var v = scene.WorldPose(joint).Position - camera.Position;
        var depth = Vector3D.Dot(v, camera.Forward) * camera.PixelSize(W, H);
        var (x, y) = (W / 2.0 + Vector3D.Dot(v, camera.Right) / depth, H / 2.0 - Vector3D.Dot(v, camera.Up) / depth);
        Assert.All(changed, i => Assert.InRange(Math.Abs(i % W + 0.5 - x) + Math.Abs(i / W + 0.5 - y), 0, 40));
        Assert.Equal(joint, JointMarks.Pick(scene, camera, x, y, W, H));
        Assert.Null(JointMarks.Pick(scene, camera, x + 20, y, W, H));

        // フィックスすると、印が緑になる。
        var green = fixture.Tracer.Render(SceneEditor.Apply(scene, new SceneEdit.SetProperty(joint, TraitKeys.Joint, "fix", new PropertyValue.Text("on"))).Scene, camera, W, H, joints: true).Rgba;
        Assert.InRange(changed.Count(i => green[4 * i + 1] > green[4 * i] + 30), changed.Length / 2, changed.Length);
    }
}
