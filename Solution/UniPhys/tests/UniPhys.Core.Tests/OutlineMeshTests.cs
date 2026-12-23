namespace UniPhys.Core.Tests;

public class OutlineMeshTests
{
    /// <summary>辺が座標の軸に沿う箱。</summary>
    private static Mesh Box(Vector3D low, Vector3D high) => ConvexHull.Of([.. from x in new[] { low.X, high.X } from y in new[] { low.Y, high.Y } from z in new[] { low.Z, high.Z } select new Vector3D(x, y, z)]);

    private static Mesh Turn(Mesh mesh, QuaternionD turn) => mesh with { Vertices = [.. mesh.Vertices.Select(turn.Rotate)] };

    private static void AssertClosed(Mesh mesh)
    {
        var edges = mesh.Triangles.SelectMany(t => new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) }).ToArray();
        Assert.Equal(edges.Length, edges.Distinct().Count());
        var set = edges.ToHashSet();
        Assert.All(edges, e => Assert.Contains((e.Item2, e.Item1), set));
    }

    /// <summary>頂点 − 辺 + 面。1つにつながった面では、2 − 2 × 貫く穴の数。</summary>
    private static int Euler(Mesh mesh) => mesh.Vertices.Length - mesh.Triangles.Length / 2;

    [Theory]
    [InlineData(0)]
    [InlineData(0.4)]
    public void Notch_and_edges_stay_sharp(double angle)
    {
        // 重なる2つの箱で作った L 字。体積は 2 + 1、角の点は 12。
        var turn = QuaternionD.FromAxisAngle(new(1, 2, 3), angle);
        var mesh = OutlineMesh.Of([Turn(Box(new(0, 0, 0), new(2, 1, 1)), turn), Turn(Box(new(0, 0, 0), new(1, 1, 2)), turn)], 2.0 / 64);
        AssertClosed(mesh);
        Assert.Equal(2, Euler(mesh));
        Assert.Equal(3, mesh.Fill().Volume, 4);
        foreach (var corner in new Vector3D[] { new(0, 0, 0), new(2, 0, 0), new(2, 1, 1), new(1, 0, 1), new(1, 1, 1), new(1, 1, 2), new(0, 1, 2) })
            Assert.True(mesh.Vertices.Min(v => (v - turn.Rotate(corner)).Length) < 1e-3, $"{corner}");
        // 平らな面の三角形はまとまる。
        Assert.InRange(mesh.Triangles.Length, 20, angle == 0 ? 20 : 100);
    }

    [Fact]
    public void Touching_boxes_merge_and_a_through_hole_remains()
    {
        // 4つの箱を、面を合わせて額縁の形に並べる。
        var mesh = OutlineMesh.Of([Box(new(0, 0, 0), new(3, 1, 1)), Box(new(0, 2, 0), new(3, 3, 1)), Box(new(0, 1, 0), new(1, 2, 1)), Box(new(2, 1, 0), new(3, 2, 1))], 3.0 / 64);
        AssertClosed(mesh);
        Assert.Equal(0, Euler(mesh));
        Assert.Equal(8, mesh.Fill().Volume, 6);
        Assert.Equal(32, mesh.Triangles.Length);
    }

    [Fact]
    public void Separate_parts_and_random_overlaps_stay_closed()
    {
        var random = new Random(3);
        for (var trial = 0; trial < 5; trial++)
        {
            Mesh[] parts = [.. Enumerable.Range(0, 12).Select(_ =>
            {
                Vector3D Next() => new(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                var move = Next() * 3;
                return ConvexHull.Of([.. Enumerable.Range(0, 30).Select(_ => Next() + move)]);
            })];
            var mesh = OutlineMesh.Of(parts, 4.0 / 64);
            // 面どうしが線で触れる所では、同じ辺が2度現れてもよい。向きの釣り合いだけを確かめる。
            var balance = new Dictionary<(int, int), int>();
            foreach (var (a, b) in mesh.Triangles.SelectMany(t => new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) }))
                balance[(Math.Min(a, b), Math.Max(a, b))] = balance.GetValueOrDefault((Math.Min(a, b), Math.Max(a, b))) + (a < b ? 1 : -1);
            Assert.All(balance.Values, n => Assert.Equal(0, n));
            // でたらめな点で、どれかの形の中にある割合と体積を比べる。
            var hits = Enumerable.Range(0, 40_000).Count(_ =>
            {
                var p = new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5) * 4;
                return parts.Any(m => m.Triangles.All(t => Vector3D.Dot(Vector3D.Cross(m.Vertices[t.B] - m.Vertices[t.A], m.Vertices[t.C] - m.Vertices[t.A]), p - m.Vertices[t.A]) < 0));
            });
            var expected = hits / 40_000.0 * 64;
            Assert.InRange(mesh.Fill().Volume / expected, 0.94, 1.06);
        }
    }
}
