namespace MulDimen.Core.Tests;

/// <summary>E8 などの点の集まりと、対称に見える姿勢、影の長さが、既知の値と合うことを確かめる。</summary>
public class RootSystemTests
{
    private static double Distance(double[] p, double[] q) => Math.Sqrt(p.Zip(q, (a, b) => (a - b) * (a - b)).Sum());

    [Theory]
    [InlineData("d4", 4, 24, 96, 6)]
    [InlineData("e6", 6, 72, 720, 12)]
    [InlineData("e7", 7, 126, 2016, 18)]
    [InlineData("e8", 8, 240, 6720, 30)]
    public void Counts_lengths_and_folds_match_the_known_values(string kind, int dimension, int points, int lines, int folds)
    {
        var shape = Shapes.Create(kind);
        Assert.Equal((dimension, points, lines, folds), (shape.Dimension, shape.Vertices.Count, shape.Edges.Count, shape.Symmetric.Folds));
        Assert.All(shape.Vertices, v => Assert.Equal(1, Distance(v, new double[dimension]), 1e-12));
        Assert.All(shape.Edges, e => Assert.Equal(1, Distance(shape.Vertices[e.A], shape.Vertices[e.B]), 1e-12));
        // どの点からも、同じ数の線が出る。
        var ends = shape.Edges.SelectMany(e => new[] { e.A, e.B }).CountBy(v => v).Select(c => c.Value).Distinct();
        Assert.Equal([2 * lines / points], ends);
        // 高さは、一番高い点で「対称の数 - 1」になる。
        Assert.Equal(folds - 1, shape.Values.Single(v => v.Key == "height").Values.Max());
    }

    [Fact]
    public void E8_shows_eight_rings_of_thirty_points()
    {
        var shape = Shapes.Create("e8");
        var rings = shape.Values.Single(v => v.Key == "ring").Values.CountBy(v => v).OrderBy(c => c.Key).ToArray();
        Assert.Equal(Enumerable.Range(1, 8).Select(i => KeyValuePair.Create((double)i, 30)), rings);
    }

    public static TheoryData<string, int?> AllShapes => new() { { "hypercube", 3 }, { "hypercube", 4 }, { "hypercube", 5 }, { "hypercube", 8 }, { "d4", null }, { "e6", null }, { "e7", null }, { "e8", null } };

    [Theory, MemberData(nameof(AllShapes))]
    public void The_symmetric_pose_repeats_after_one_fold_even_when_lines_are_thinned(string kind, int? dimension)
    {
        var shape = Shapes.Create(kind, dimension);
        var pose = shape.Symmetric.Pose;
        Assert.False(Rotation.IsMirrored(pose));
        var flat = shape.Vertices.Select(v => Rotation.Apply(pose, v)).Select(p => (X: p[0], Y: p[1])).ToArray();
        var (sin, cos) = Math.SinCos(2 * Math.PI / shape.Symmetric.Folds);
        (double, double) Key(double x, double y) => (Math.Round(x, 5) + 0.0, Math.Round(y, 5) + 0.0);
        (double, double) Turn((double X, double Y) p) => Key(p.X * cos - p.Y * sin, p.X * sin + p.Y * cos);
        Assert.Equal(flat.Select(p => Key(p.X, p.Y)).Order(), flat.Select(Turn).Order());
        foreach (var count in shape.EdgeSteps)
        {
            // 線は、中点で比べる。
            var middles = shape.Edges.Take(count).Select(e => (X: (flat[e.A].X + flat[e.B].X) / 2, Y: (flat[e.A].Y + flat[e.B].Y) / 2)).ToArray();
            var turned = middles.Select(Turn).Order().ToArray();
            var still = middles.Select(p => Key(p.X, p.Y)).Order().ToArray();
            // 丸めの境目で並びが入れ替わることがあるので、合計で比べる。
            Assert.Equal(still.Sum(p => p.Item1 * p.Item1 * p.Item1 * p.Item1), turned.Sum(p => p.Item1 * p.Item1 * p.Item1 * p.Item1), 1e-2);
        }
        Assert.Equal(shape.Edges.Count, shape.EdgeSteps[^1]);
        Assert.Equal(shape.Edges.Count, shape.EdgeCount(1));
        Assert.Equal(0, shape.EdgeCount(0));
    }

    [Theory]
    [InlineData("hypercube", 4, 4)]
    [InlineData("hypercube", 8, 8)]
    [InlineData("d4", null, 4.21)]
    [InlineData("e8", null, 5.84)]
    public void The_average_shadow_matches_the_known_value(string kind, int? dimension, double expected)
    {
        var average = Shapes.Create(kind, dimension).ShadowAverage;
        Assert.InRange(average.Error, 0, 0.01);
        Assert.Equal(expected, average.Mean, 0.005 + 4 * average.Error);
    }

    [Fact]
    public void A_shadow_along_an_edge_of_a_square_is_worked_out_by_hand()
    {
        // 辺の向きの影は1。線分の平均を長さに合わせる倍率は π/2。
        var square = Shapes.Create("hypercube", 2);
        Assert.Equal(Math.PI / 2, Shadow.Length(square.Vertices, [1, 0], square.EdgeLength), 1e-12);
    }

    [Fact]
    public void Gliding_ends_exactly_at_the_target_and_depends_only_on_time()
    {
        var target = Shapes.Create("e8").Symmetric.Pose;
        var start = new Motion(8).Turn(0, 5, 1.1, 0).Turn(2, 7, -2, 0).WithSpeed(1, 4, 0.7, 0);
        var glide = start.GlideTo(target, 3, 8);
        Same(start.At(3), glide.At(3));
        Same(start.At(3), glide.At(0));
        Same(target, glide.At(8));
        Same(target, glide.At(100));
        // 途中も回転のままで、急に飛ばない。
        for (var t = 3.0; t < 8; t += 0.1)
        {
            var pose = glide.At(t);
            Same(Rotation.Identity(8), Rotation.Multiply(pose, Rotation.Transpose(pose)));
            var next = glide.At(t + 0.001);
            Assert.All(Enumerable.Range(0, 64), i => Assert.Equal(pose[i / 8, i % 8], next[i / 8, i % 8], 0.02));
        }
        Assert.Equal(0, glide.Speed(1, 4));
        // 途中で手で回しても、そこから続く。
        Same(glide.At(5), glide.WithSpeed(0, 1, 1, 5).At(5));
    }

    private static void Same(double[,] expected, double[,] actual)
    {
        for (var i = 0; i < expected.GetLength(0); i++)
            for (var j = 0; j < expected.GetLength(1); j++)
                Assert.Equal(expected[i, j], actual[i, j], 1e-9);
    }
}
