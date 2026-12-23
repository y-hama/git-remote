namespace UniPhys.Core.Tests;

/// <summary>物体の間だけを丸い面でつなぐメッシュ。</summary>
public class JoinedMeshTests
{
    private static Mesh Ball(Vector3D center, double radius)
    {
        const int count = 1500;
        return ConvexHull.Of([.. Enumerable.Range(0, count).Select(i =>
        {
            var z = 1 - (2 * i + 1.0) / count;
            var (turn, across) = (i * Math.PI * (3 - Math.Sqrt(5)), Math.Sqrt(1 - z * z));
            return center + new Vector3D(across * Math.Cos(turn), across * Math.Sin(turn), z) * radius;
        })]);
    }

    private static Mesh Box(Vector3D low, Vector3D high) => ConvexHull.Of([.. from x in new[] { low.X, high.X } from y in new[] { low.Y, high.Y } from z in new[] { low.Z, high.Z } select new Vector3D(x, y, z)]);

    /// <summary>Z 軸のまわりの輪。</summary>
    private static Mesh Ring(double major, double minor)
    {
        const int around = 72, across = 36;
        int At(int i, int j) => i % around * across + j % across;
        return new([.. from i in Enumerable.Range(0, around) from j in Enumerable.Range(0, across)
                let turn = 2 * Math.PI * i / around let tilt = 2 * Math.PI * j / across let reach = major + minor * Math.Cos(tilt)
                select new Vector3D(reach * Math.Cos(turn), reach * Math.Sin(turn), minor * Math.Sin(tilt))],
            [.. from i in Enumerable.Range(0, around) from j in Enumerable.Range(0, across)
                from t in new[] { (At(i, j), At(i + 1, j), At(i + 1, j + 1)), (At(i, j), At(i + 1, j + 1), At(i, j + 1)) } select t]);
    }

    private static void AssertClosed(Mesh mesh)
    {
        var balance = new Dictionary<(int, int), int>();
        foreach (var (a, b) in mesh.Triangles.SelectMany(t => new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) }))
            balance[(Math.Min(a, b), Math.Max(a, b))] = balance.GetValueOrDefault((Math.Min(a, b), Math.Max(a, b))) + (a < b ? 1 : -1);
        Assert.All(balance.Values, n => Assert.Equal(0, n));
    }

    /// <summary>頂点 − 辺 + 面。1つにつながった面では、2 − 2 × 貫く穴の数。</summary>
    private static int Euler(Mesh mesh) => mesh.Vertices.Length - mesh.Triangles.Length / 2;

    [Fact]
    public void Faces_at_the_edge_of_the_filled_part_stay_in_place()
    {
        // 重なる2つの箱でできた物に、下から棒をつなぐ。埋める所は、箱の前後の面にも届く。
        const double step = 3.0 / 128;
        var mesh = JoinedMesh.Of([[Box(new(-1, -0.5, 0), new(1, 0.5, 0.8)), Box(new(-0.8, -0.5, 0.1), new(0.8, 0.5, 0.9))], [Box(new(-0.3, -0.3, -2), new(0.3, 0.3, 0))]], step, strength: 2);
        AssertClosed(mesh);
        Assert.InRange(mesh.Vertices.Max(v => Math.Abs(v.Y)), 0.5 - 0.15 * step, 0.5 + 0.15 * step);
        Assert.InRange(mesh.Vertices.Max(v => Math.Abs(v.X)), 1 - 0.15 * step, 1 + 0.15 * step);
    }

    [Fact]
    public void Separate_balls_are_joined_by_the_trace_of_a_rolling_ball()
    {
        const double gap = 0.6, step = 4.6 / 128;
        var mesh = JoinedMesh.Of([[Ball(new(0, 0, 0), 1)], [Ball(new(2 + gap, 0, 0), 1)]], step);
        AssertClosed(mesh);
        Assert.Equal(2, Euler(mesh));
        // 両方に触れる半径 r の球の中心は、真ん中の平面の上で、半径 √((1 + r)² − (1 + gap / 2)²) の円をなす。
        var width = Math.Sqrt(2.0 / 3);
        var r = width + gap + gap * gap / (4 * width);
        var neck = Math.Sqrt((1 + r) * (1 + r) - (1 + gap / 2) * (1 + gap / 2)) - r;
        double Across(Vector3D v) => Math.Sqrt(v.Y * v.Y + v.Z * v.Z);
        Assert.InRange(mesh.Vertices.Where(v => Math.Abs(v.X - 1 - gap / 2) < 0.6).Min(Across), neck - 0.3 * step, neck + 0.3 * step);
        // どの点も、球の面か、転がる球の跡にある。
        Assert.All(mesh.Vertices, v =>
        {
            var x = Math.Abs(v.X - 1 - gap / 2);
            var away = Math.Sqrt(x * x + Math.Pow(neck + r - Across(v), 2)) - r;
            Assert.True(Math.Min(Math.Abs(away), Math.Abs(Math.Sqrt(Math.Pow(1 + gap / 2 - x, 2) + Across(v) * Across(v)) - 1)) < 0.3 * step, $"{v}");
        });
    }

    [Fact]
    public void Corner_between_touching_boxes_is_rounded_and_other_edges_stay()
    {
        var parts = new[] { Box(new(0, 0, 0), new(2, 2, 0.5)), Box(new(0.5, 0.5, 0.5), new(1.5, 1.5, 2)) };
        var mesh = JoinedMesh.Of([[parts[0]], [parts[1]]], 2.0 / 96);
        AssertClosed(mesh);
        Assert.Equal(2, Euler(mesh));
        foreach (var corner in parts[0].Vertices.Concat(parts[1].Vertices.Where(v => v.Z > 1)))
            Assert.True(mesh.Vertices.Min(v => (v - corner).Length) < 1e-3, $"{corner}");
        // 合わせただけの体積は 3.5、凸包は 5.5。
        Assert.InRange(mesh.Fill().Volume, 3.6, 4);
        double Volume(double strength) => JoinedMesh.Of([[parts[0]], [parts[1]]], 2.0 / 48, strength: strength).Fill().Volume;
        Assert.True(Volume(0.5) < Volume(2));
    }

    [Fact]
    public void Hole_of_a_ring_stays_when_a_ball_is_joined_to_it()
    {
        var mesh = JoinedMesh.Of([[Ring(1, 0.25)], [Ball(new(1, 0, 0.6), 0.3)]], 2.5 / 96);
        AssertClosed(mesh);
        Assert.Equal(0, Euler(mesh));
    }

    [Fact]
    public void Links_decide_what_is_joined()
    {
        // 横に3つ並ぶ球。右の球は真ん中の球に近いが、左の球とつなぐように指定する。
        Mesh[][] balls = [[Ball(new(0, 0, 0), 0.3)], [Ball(new(1, 0.8, 0), 0.3)], [Ball(new(1.7, 0, 0), 0.3)]];
        var step = 2.3 / 96;
        bool Filled(Mesh mesh, Vector3D p) => new NearestSurface(mesh).Contains(p);
        var (left, right) = (new Vector3D(0.85, 0, 0), new Vector3D(1.35, 0.4, 0));
        var near = JoinedMesh.Of(balls, step);
        var linked = JoinedMesh.Of(balls, step, [(0, 2), (0, 1)]);
        Assert.Equal((false, true), (Filled(near, left), Filled(near, right)));
        Assert.Equal((true, false), (Filled(linked, left), Filled(linked, right)));
        Assert.Equal((2, 2), (Euler(near), Euler(linked)));
    }

    [Fact]
    public void Nearest_points_agree_with_checking_every_triangle()
    {
        var random = new Random(5);
        Vector3D Next() => new(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
        var ball = Ball(Vector3D.Zero, 0.4);
        var (tree, points) = (new NearestSurface(ball), new NearestSurface([.. ball.Vertices]));
        for (var i = 0; i < 200; i++)
        {
            var p = Next() * 2;
            Assert.Equal(ball.Vertices.Min(v => (v - p).Length), points.Distance(p), 12);
            // 球に内接する細かい多面体なので、球の面までの距離との差は小さい。
            var exact = Math.Abs(p.Length - 0.4);
            Assert.InRange(tree.Distance(p), exact - 2e-3, exact + 2e-3);
            Assert.Equal((tree.Distance(p) < 0.1, p.Length < 0.4), (tree.Within(p, 0.1), exact < 2e-3 ? p.Length < 0.4 : tree.Contains(p)));
        }
    }
}
