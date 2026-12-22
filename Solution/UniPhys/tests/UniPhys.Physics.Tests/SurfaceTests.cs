using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>描画のために、物体の表面を三角形で覆い、変形に合わせて動かす。</summary>
public sealed class SurfaceTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private IElasticField Field(bool mpm, ContinuumBody[] bodies, bool[] spins, double h, Surface[]? outlines) =>
        mpm ? new MpmField(devices.AcceleratorFor(DeviceRole.Physics), bodies, spins, h, outlines) : new ElasticField(devices.AcceleratorFor(DeviceRole.Physics), bodies, spins, h, outlines);

    private static SceneObject Node(string kind, Vector3D scale)
    {
        var id = Guid.NewGuid();
        SceneEdit Set(string key, PropertyValue value) => new SceneEdit.SetProperty(id, TraitKeys.Shape, key, value);
        return (SceneObject)SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.Batch([
            new SceneEdit.AddObject(id, kind, null, [TraitKeys.Shape]), Set("kind", new PropertyValue.Text(kind)),
            Set("radius", new PropertyValue.Real(1)), Set("height", new PropertyValue.Real(2)), Set("size", new PropertyValue.Vector(new(2, 1, 0.5))),
            Set("majorRadius", new PropertyValue.Real(1)), Set("minorRadius", new PropertyValue.Real(0.4)), new SceneEdit.SetScale(id, scale)])).Scene.Nodes[id];
    }

    [Theory]
    [InlineData("sphere", 4.0 / 3 * Math.PI)]
    [InlineData("box", 1)]
    [InlineData("cylinder", 2 * Math.PI)]
    [InlineData("cone", 2.0 / 3 * Math.PI)]
    [InlineData("torus", 0.32 * Math.PI * Math.PI)]
    [InlineData("mesh", 4.0 / 3)]
    public void Surface_is_closed_faces_outward_and_encloses_the_shape(string kind, double volume)
    {
        var octahedron = MeshFile.ParseObj("v 1 0 0\nv -1 0 0\nv 0 1 0\nv 0 -1 0\nv 0 0 1\nv 0 0 -1\nf 1 3 5\nf 3 2 5\nf 2 4 5\nf 4 1 5\nf 3 1 6\nf 2 3 6\nf 4 2 6\nf 1 4 6");
        var scale = new Vector3D(1, 0.8, 1.5);
        var pose = new Pose(new(3, -2, 1), QuaternionD.FromAxisAngle(new(1, 2, 3), 0.7));
        var surface = BodySurface.Of(Node(kind, scale), pose, _ => octahedron, 0.15);
        // どの辺も、逆向きの辺とちょうど同じ数だけある。
        var edges = surface.Layout.Triangles.SelectMany(t => new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) }).ToHashSet();
        Assert.Equal(3 * surface.Layout.Triangles.Length, edges.Count);
        Assert.All(edges, e => Assert.Contains((e.Item2, e.Item1), edges));
        Assert.InRange(surface.Volume() / (volume * 1.2), 0.985, 1.0001);
        Assert.InRange(surface.Layout.Triangles.Max(t => (surface.Vertices[t.A] - surface.Vertices[t.B]).Length), 0, 0.3);
        // 法線の番号は、その三角形の向きに近い外向きの法線を指す。
        var normals = surface.Normals();
        for (var i = 0; i < surface.Layout.Triangles.Length; i++)
        {
            var ((a, b, c), corner) = (surface.Layout.Triangles[i], surface.Layout.Corners[i]);
            var n = Vector3D.Cross(surface.Vertices[b] - surface.Vertices[a], surface.Vertices[c] - surface.Vertices[a]).Normalized();
            if (corner.A >= 0)
                Assert.True(Vector3D.Dot(n, normals[corner.A]) > 0.85);
        }
    }

    /// <summary>回る箱の表面は、角もゆがまず物体とともに回る。表面を求めても、計算の結果は変わらない。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Surface_turns_with_a_spinning_box_and_does_not_affect_it(bool mpm)
    {
        const double half = 0.05, h = half / 4;
        var box = Node("box", Vector3D.One * 0.1);
        box = box with { Traits = [.. box.Traits.Select(t => t.Key == TraitKeys.Shape ? t.With("size", new PropertyValue.Vector(Vector3D.One)) : t)] };
        var spin = new Vector3D(0, 24, 32);
        bool Inside(Vector3D p) => Math.Abs(p.X) < half && Math.Abs(p.Y) < half && Math.Abs(p.Z) < half;
        var body = new ContinuumBody(Scenarios.Rubber, Inside, Vector3D.One * -half, Vector3D.One * half, p => new Vector3D(1, 0, 0) + Vector3D.Cross(spin, p));
        var outline = BodySurface.Of(box, Pose.Identity, _ => null, h);
        using var field = Field(mpm, [body], [true], h, [outline]);
        using var plain = Field(mpm, [body], [true], h, null);
        var steps = (int)(1 / spin.Length / field.TimeStep);
        for (var i = 0; i < steps; i++)
        {
            field.Step();
            plain.Step();
        }
        var state = field.Look()[0];
        Assert.Equal(plain.Look()[0], state with { Surface = null });
        var surface = state.Surface!;
        Assert.InRange(surface.Volume() / outline.Volume(), 0.98, 1.03);
        var furthest = surface.Vertices.Zip(outline.Vertices, (now, start) => (now - state.Center - state.Turn.Rotate(start)).Length).Max();
        Assert.True(furthest < 0.35 * h, $"最も大きいずれは格子の {furthest / h:F2} 倍");
    }

    /// <summary>ぶつかった球の表面は、触れた面でつぶれ、相手にめり込まない。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Surfaces_flatten_where_balls_touch(bool mpm)
    {
        const double radius = 0.05, h = radius / 5, speed = 3;
        var node = Node("sphere", Vector3D.One * radius);
        ContinuumBody Ball(double x, double v) => new(Scenarios.Rubber, p => (p - new Vector3D(x, 0, 0)).Length < radius,
            new(x - radius, -radius, -radius), new(x + radius, radius, radius), _ => new(v, 0, 0));
        const double apart = radius + h;
        var outlines = new[] { -apart, apart }.Select(x => BodySurface.Of(node, new(new(x, 0, 0), QuaternionD.Identity), _ => null, h)).ToArray();
        using var field = Field(mpm, [Ball(-apart, speed), Ball(apart, -speed)], [false, false], h, outlines);
        // 運動エネルギーが最も小さくなる時、最もつぶれている。触れる前は、丸め誤差で増減するだけなので待つ。
        var states = field.Look();
        double Kinetic() => states.Sum(s => s.Totals.KineticEnergy);
        var start = Kinetic();
        for (var least = start; Kinetic() <= least || least > start / 2; states = field.Look())
        {
            least = Kinetic();
            for (var i = 0; i < 6; i++)
                field.Step();
        }
        var (a, b) = (states[0].Surface!, states[1].Surface!);
        var (right, left) = (a.Vertices.Max(p => p.X), b.Vertices.Min(p => p.X));
        Assert.InRange(right - left, -0.1 * h, 0.4 * h);
        Assert.InRange((right - a.Vertices.Min(p => p.X)) / (2 * radius), 0.85, 0.9);
        Assert.True(a.Vertices.Max(p => p.Y) > 1.015 * radius, "横にふくらむ");
        Assert.InRange(a.Volume() / outlines[0].Volume(), 0.96, 1);
    }
}
