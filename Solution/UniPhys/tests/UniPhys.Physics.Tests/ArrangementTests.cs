using UniPhys.Core;
using UniPhys.Physics;

namespace UniPhys.Physics.Tests;

public sealed class ArrangementTests
{
    private static readonly Guid A = Guid.NewGuid(), B = Guid.NewGuid(), C = Guid.NewGuid();

    private static Scene Boxes(params (Guid Id, Vector3D At, double Size)[] boxes) => boxes.Aggregate(Scene.Create(), (scene, b) => SceneEditor.Apply(scene, new SceneEdit.Batch(
        [new SceneEdit.AddObject(b.Id, "箱", null, ["shape"]), new SceneEdit.SetProperty(b.Id, TraitKeys.Shape, "kind", new PropertyValue.Text("box")),
         new SceneEdit.SetPose(b.Id, new(b.At, QuaternionD.Identity)), new SceneEdit.SetScale(b.Id, Vector3D.One * b.Size)])).Scene);

    private static Scene Arrange(Scene scene, ArrangeKind kind, int axis, params Guid[] ids) =>
        SceneEditor.Apply(scene, new SceneEdit.Batch([.. Arrangement.Edits(scene, ids, kind, axis, _ => null)])).Scene;

    private static double Edge(Scene scene, Guid id, int side) => scene.WorldPose(id).Position.X + side * ((SceneObject)scene.Nodes[id]).Scale.X * Half(scene, id);

    private static double Half(Scene scene, Guid id) => BodyShape.Of((SceneObject)scene.Nodes[id], scene.WorldPose(id), _ => null) is { } shape
        ? (shape.Max.X - shape.Min.X) / 2 / ((SceneObject)scene.Nodes[id]).Scale.X : 0;

    [Fact]
    public void Align_and_distribute_use_the_edges_of_objects_of_different_sizes()
    {
        var scene = Boxes((A, new(0, 0, 0), 1), (B, new(3, 2, 0), 2), (C, new(10, 4, 0), 1));
        var aligned = Arrange(scene, ArrangeKind.AlignMin, 0, A, B, C);
        Assert.Equal(Edge(aligned, A, -1), Edge(aligned, B, -1), 6);
        Assert.Equal(Edge(aligned, A, -1), Edge(aligned, C, -1), 6);
        var spread = Arrange(scene, ArrangeKind.Distribute, 0, A, B, C);
        Assert.Equal(Edge(spread, B, -1) - Edge(spread, A, 1), Edge(spread, C, -1) - Edge(spread, B, 1), 6);
        Assert.Equal(scene.WorldPose(C).Position, spread.WorldPose(C).Position);
    }

    [Fact]
    public void Rest_stacks_objects_on_what_is_below_them()
    {
        var scene = Boxes((A, new(0, 0, 3), 1), (B, new(0.2, 0, 7), 1));
        var rested = Arrange(scene, ArrangeKind.Rest, 0, A, B);
        var height = 2 * Half(scene, A) * ((SceneObject)scene.Nodes[A]).Scale.X;
        Assert.Equal(height / 2, rested.WorldPose(A).Position.Z, 6);
        Assert.Equal(height * 1.5, rested.WorldPose(B).Position.Z, 6);
    }

    [Fact]
    public void Aligning_one_object_is_refused()
    {
        var scene = Boxes((A, new(0, 0, 0), 1));
        Assert.Throws<SceneEditException>(() => Arrangement.Edits(scene, [A], ArrangeKind.AlignMin, 0, _ => null).ToList());
    }
}
