namespace MulDimen.Core.Tests;

/// <summary>n 次元の回転、投影、図形、動きが、理論どおりであることを確かめる。</summary>
public class GeometryTests
{
    private const double Tolerance = 1e-12;

    private static double[,] Mixed(int n) =>
        Axes.Planes(n).Select((p, i) => Rotation.InPlane(n, p.A, p.B, 0.3 + 0.7 * i)).Aggregate(Rotation.Multiply);

    private static double Distance(double[] p, double[] q) => Math.Sqrt(p.Zip(q, (a, b) => (a - b) * (a - b)).Sum());

    private static void AssertSame(double[,] expected, double[,] actual, double tolerance = Tolerance)
    {
        for (var i = 0; i < expected.GetLength(0); i++)
            for (var j = 0; j < expected.GetLength(1); j++)
                Assert.Equal(expected[i, j], actual[i, j], tolerance);
    }

    [Theory, InlineData(3), InlineData(4), InlineData(5), InlineData(6)]
    public void Rotation_keeps_distances_and_its_inverse_undoes_it(int n)
    {
        var m = Mixed(n);
        var points = Shapes.Create("hypercube", n).Vertices;
        var turned = points.Select(p => Rotation.Apply(m, p)).ToArray();
        for (var i = 1; i < points.Count; i++)
        {
            Assert.Equal(Distance(points[0], points[i]), Distance(turned[0], turned[i]), Tolerance);
            Assert.Equal(0, Distance(points[i], Rotation.Apply(Rotation.Transpose(m), turned[i])), Tolerance);
        }
    }

    [Fact]
    public void Turning_a_quarter_in_a_plane_moves_only_that_plane()
    {
        var p = Rotation.Apply(Rotation.InPlane(4, 0, 3, Math.PI / 2), [1, 2, 3, 4]);
        double[] expected = [-4, 2, 3, 1];
        Assert.Equal(0, Distance(expected, p), Tolerance);
    }

    [Fact]
    public void Exponential_matches_rotations_in_separate_planes()
    {
        // XY と ZW は互いに影響しないので、同時の回転は、順に回したものと同じになる。
        var w = new double[4, 4];
        (w[1, 0], w[0, 1]) = (200.5, -200.5);
        (w[3, 2], w[2, 3]) = (-0.4, 0.4);
        AssertSame(Rotation.Multiply(Rotation.InPlane(4, 0, 1, 200.5), Rotation.InPlane(4, 2, 3, -0.4)), Rotation.Exp(w), 1e-10);
    }

    [Theory, InlineData(2), InlineData(3), InlineData(4), InlineData(5), InlineData(8)]
    public void Hypercube_has_the_known_counts_and_equal_edges(int n)
    {
        var shape = Shapes.Create("hypercube", n);
        Assert.Equal(1 << n, shape.Vertices.Count);
        Assert.Equal(n << (n - 1), shape.Edges.Count);
        Assert.Equal(shape.Edges.Count, shape.Edges.Distinct().Count());
        Assert.All(shape.Vertices, v => Assert.Equal(1, Distance(v, new double[n]), Tolerance));
        Assert.All(shape.Edges, e => Assert.Equal(2 / Math.Sqrt(n), Distance(shape.Vertices[e.A], shape.Vertices[e.B]), Tolerance));
    }

    [Fact]
    public void Projection_matches_values_worked_out_by_hand()
    {
        double[] point = [0.3, -0.2, 0.1, 0.5];
        Assert.Equal([0.3, -0.2, 0.1], new Projection(false, 2).Apply(point));
        // 倍率は √(2²-1) / (2-0.5) = √3 / 1.5。
        var scale = Math.Sqrt(3) / 1.5;
        Assert.Equal(0, Distance([0.3 * scale, -0.2 * scale, 0.1 * scale], new Projection(true, 2).Apply(point)), Tolerance);
        // 5次元では、V、W の順に取り除く。W の値も V の倍率で変わっている。
        var first = Math.Sqrt(3) / (2 - 0.2);
        var second = Math.Sqrt(3) / (2 - 0.5 * first);
        Assert.Equal(0.3 * first * second, new Projection(true, 2).Apply([0.3, -0.2, 0.1, 0.5, 0.2])[0], Tolerance);
    }

    [Theory, InlineData(4), InlineData(6)]
    public void Projected_shape_stays_inside_the_unit_sphere(int n)
    {
        var m = Mixed(n);
        foreach (var distance in new[] { Projection.MinDistance, 2, Projection.MaxDistance })
            Assert.All(Shapes.Create("hypercube", n).Vertices, v =>
                Assert.InRange(Distance(new Projection(true, distance).Apply(Rotation.Apply(m, v)), new double[3]), 0, 1 + 1e-9));
    }

    [Fact]
    public void Pose_depends_only_on_time()
    {
        var motion = new Motion(4).Turn(0, 1, 0.5, 0).WithSpeed(0, 3, 0.8, 0).WithSpeed(1, 2, -0.3, 0);
        var before = motion.At(12.5);
        motion.At(90);
        AssertSame(before, motion.At(12.5), 0);
    }

    [Fact]
    public void Changing_speed_or_turning_does_not_make_the_pose_jump()
    {
        var motion = new Motion(4).WithSpeed(0, 3, 0.8, 0).WithSpeed(1, 3, 0.5, 0);
        var pose = motion.At(7);
        var changed = motion.WithSpeed(0, 1, 1.2, 7);
        AssertSame(pose, changed.At(7), 1e-10);
        Assert.Equal(1.2, changed.Speed(0, 1));
        Assert.Equal(-1.2, changed.Speed(1, 0));
        AssertSame(Rotation.Multiply(Rotation.InPlane(4, 2, 3, 0.2), pose), motion.Turn(2, 3, 0.2, 7).At(7), 1e-10);
    }

    [Fact]
    public void Scene_file_sets_the_shape_motion_and_projection()
    {
        var scene = SceneFile.Parse("""
            { "version": 1, "shape": "hypercube", "dimension": 5, "projection": { "perspective": false, "distance": 3 },
              "start": [{ "plane": "XY", "degrees": 90 }], "spin": [{ "plane": "XV", "degrees": 180 }] }
            """);
        Assert.Equal(32, scene.Shape.Vertices.Count);
        Assert.Equal(new Projection(false, 3), scene.Projection);
        Assert.Equal(Math.PI, scene.Motion.Speed(0, 4), Tolerance);
        Assert.Equal(1, scene.Motion.At(0)[1, 0], Tolerance);
    }

    [Theory]
    [InlineData("")]
    [InlineData("null")]
    [InlineData("""{ "version": 2, "shape": "hypercube", "dimension": 4 }""")]
    [InlineData("""{ "version": 1, "dimension": 4 }""")]
    [InlineData("""{ "version": 1, "shape": "hypercube" }""")]
    [InlineData("""{ "version": 1, "shape": "e8", "dimension": 7 }""")]
    [InlineData("""{ "version": 1, "shape": "e8", "glide": { "begin": 3, "end": 3 } }""")]
    [InlineData("""{ "version": 1, "shape": "e8", "glide": { "begin": 1, "end": 3 }, "spin": [{ "plane": "XY", "degrees": 1 }] }""")]
    [InlineData("""{ "version": 1, "shape": "blob", "dimension": 4 }""")]
    [InlineData("""{ "version": 1, "shape": "hypercube", "dimension": 40 }""")]
    [InlineData("""{ "version": 1, "shape": "hypercube", "dimension": 4, "spin": [{ "plane": "XV", "degrees": 1 }] }""")]
    [InlineData("""{ "version": 1, "shape": "hypercube", "dimension": 4, "spin": [{ "plane": "X", "degrees": 1 }] }""")]
    [InlineData("""{ "version": 1, "shape": "hypercube", "dimension": 4, "projection": { "perspective": true, "distance": 1 } }""")]
    [InlineData("""{ "version": 1, "shape": "hypercube", "dimension": 4, "typo": 1 }""")]
    public void Broken_scene_files_are_refused(string json) => Assert.Throws<FormatException>(() => SceneFile.Parse(json));
}
