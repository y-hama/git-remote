namespace UniPhys.Core.Tests;

public class ConvexHullTests
{
    /// <summary>閉じていて、どの点もどの面の外側にも出ないことを確かめる。</summary>
    private static void AssertWraps(Mesh hull, IEnumerable<Vector3D> points, double size)
    {
        // 閉じた球面と同じつながり方なら、頂点 − 辺 + 面 = 2。
        Assert.Equal(2, hull.Vertices.Length - hull.Triangles.Length * 3 / 2 + hull.Triangles.Length);
        var edges = hull.Triangles.SelectMany(t => new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) }).ToHashSet();
        Assert.Equal(hull.Triangles.Length * 3, edges.Count);
        Assert.All(edges, e => Assert.Contains((e.Item2, e.Item1), edges));
        var all = points.ToArray();
        foreach (var t in hull.Triangles)
        {
            var a = hull.Vertices[t.A];
            var n = Vector3D.Cross(hull.Vertices[t.B] - a, hull.Vertices[t.C] - a);
            // 丸め誤差で細くなった三角形は、向きが定まらない。
            if (n.Length < 1e-5 * size * size)
                continue;
            Assert.True(all.Max(p => Vector3D.Dot(n, p - a)) / n.Length < 2e-6 * size);
        }
    }

    [Fact]
    public void Points_inside_and_on_the_faces_are_dropped()
    {
        // 立方体の中と面と辺に、格子状に並ぶ点。同じ平面に多くの点が並ぶ、最も崩れやすい場合。
        var turn = QuaternionD.FromAxisAngle(new(1, 2, 3), 0.7);
        var points = (from x in Enumerable.Range(0, 9) from y in Enumerable.Range(0, 9) from z in Enumerable.Range(0, 9) select new Vector3D(x, y, z) * 0.25).ToArray();
        var hull = ConvexHull.Of(points);
        Assert.Equal((8, 12), (hull.Vertices.Length, hull.Triangles.Length));
        Assert.Equal(8, hull.Fill().Volume, 12);
        var turned = points.Select(p => turn.Rotate(p) + new Vector3D(1e3, 0, 0)).ToArray();
        hull = ConvexHull.Of(turned);
        AssertWraps(hull, turned, 2);
        Assert.Equal(8, hull.Fill().Volume, 4);
    }

    [Theory]
    [InlineData(1e-9)]
    [InlineData(1)]
    [InlineData(1e9)]
    public void Wraps_scattered_points_at_any_scale(double scale)
    {
        var random = new Random(1);
        var points = Enumerable.Range(0, 20_000).Select(i =>
        {
            var p = new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            return (i % 2 == 0 ? p : p.Normalized() * 0.6) * scale;
        }).ToArray();
        AssertWraps(ConvexHull.Of(points), points, scale);
    }

    [Fact]
    public void Flat_or_missing_points_are_rejected()
    {
        Assert.Throws<MeshFormatException>(() => ConvexHull.Of([]));
        Assert.Throws<MeshFormatException>(() => ConvexHull.Of([Vector3D.One, Vector3D.One]));
        Assert.Throws<MeshFormatException>(() => ConvexHull.Of([.. Enumerable.Range(0, 50).Select(i => new Vector3D(i % 7, i / 7, i % 7 + i / 7))]));
    }

    [Theory]
    [InlineData("形.stl")]
    [InlineData("形.obj")]
    public void Saved_mesh_loads_as_the_same_shape(string name)
    {
        var folder = Directory.CreateTempSubdirectory();
        try
        {
            var random = new Random(2);
            var mesh = ConvexHull.Of([.. Enumerable.Range(0, 5000).Select(_ => new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5).Normalized())]);
            var path = Path.Combine(folder.FullName, name);
            File.WriteAllText(path, "old");
            MeshFile.Save(mesh, path);
            var loaded = MeshFile.Load(path);
            Assert.Single(folder.GetFiles());
            Assert.Equal(mesh.Triangles.Length, loaded.Triangles.Length);
            Assert.Equal(mesh.Fill().Volume, loaded.Fill().Volume, 5);
        }
        finally
        {
            folder.Delete(true);
        }
    }
}
