using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Geometry.Bvh;
using Env3D.Geometry.Mesh;
using Env3D.Geometry.Shapes;

namespace Env3D.Validation.Tests.Geometry;

/// <summary>S04-T01: BVH と総当たりの交差結果の一致、決定性。</summary>
public class BvhTests
{
    private static Vec3d RandV(Random r, double s) => new((r.NextDouble() * 2 - 1) * s, (r.NextDouble() * 2 - 1) * s, (r.NextDouble() * 2 - 1) * s);

    private static MeshAsset RandomMesh(Random r, int tris)
    {
        var v = new List<Vec3d>(); var idx = new List<int>();
        for (int i = 0; i < tris; i++)
        {
            var c = RandV(r, 5);
            for (int k = 0; k < 3; k++) { idx.Add(v.Count); v.Add(c + RandV(r, 0.6)); }
        }
        // 同じ三角形を 2 回入れる (同じ t の比べ方の確認)
        for (int k = 0; k < 3; k++) { idx.Add(v.Count); v.Add(v[k]); }
        return new MeshAsset([.. v], [.. idx]);
    }

    [Theory]
    [InlineData(1, 1)]
    [InlineData(2, 7)]
    [InlineData(3, 500)]
    [InlineData(4, 3000)]
    public void MeshBvh_MatchesBruteForce_ExactlyIncludingTies(int seed, int tris)
    {
        var r = new Random(seed);
        var shape = new TriangleMeshShape(RandomMesh(r, tris));
        int hits = 0;
        for (int i = 0; i < 2000; i++)
        {
            var o = RandV(r, 9);
            var target = i % 5 == 0 ? shape.Mesh.Vertices[0] * (1 - 1e-3) + shape.Mesh.Vertices[1] * 5e-4 + shape.Mesh.Vertices[2] * 5e-4 : RandV(r, 5);
            var ray = new Ray(o, (target - o).Normalized());
            bool a = shape.Intersect(ray, 1e-9, double.PositiveInfinity, out var ha);
            bool b = shape.IntersectBruteForce(ray, 1e-9, double.PositiveInfinity, out var hb);
            Assert.Equal(b, a);
            if (a) { Assert.Equal(hb.T, ha.T); Assert.Equal(hb.Normal, ha.Normal); hits++; }
        }
        Assert.True(hits > 0);
    }

    [Fact]
    public void MeshBvh_IsDeterministic()
    {
        var m1 = RandomMesh(new Random(9), 1000);
        var m2 = RandomMesh(new Random(9), 1000);
        var a = MeshBvh.Build(m1); var b = MeshBvh.Build(m2);
        Assert.Equal(a.Tris, b.Tris);
        Assert.Equal(a.Nodes.Select(n => (n.Box, n.Left, n.Right, n.First, n.Count)), b.Nodes.Select(n => (n.Box, n.Left, n.Right, n.First, n.Count)));
    }

    private static List<ShapeInstance> RandomInstances(Random r, int n)
    {
        var list = new List<ShapeInstance>();
        for (int i = 0; i < n; i++)
        {
            IShape s = (i % 4) switch
            {
                0 => new SphereShape(0.2 + r.NextDouble()),
                1 => new BoxShape(new Vec3d(0.2 + r.NextDouble(), 0.3, 0.5)),
                2 => new CylinderShape(0.4, 0.7),
                _ => new CapsuleShape(0.3, 0.5),
            };
            var pos = RandV(r, 20);
            // 一部は同じ場所に重ねる (同じ距離 → EntityId の小さい方)
            if (i % 50 == 49) pos = list[^1].Transform.Position;
            if (i % 50 == 49) s = list[^1].Shape;
            list.Add(new ShapeInstance(new EntityId(1000 - i), s, new Transform(pos, Quatd.FromAxisAngle(RandV(r, 1).Normalized(), r.NextDouble() * 3), new Vec3d(1, 1, 1))));
        }
        return list;
    }

    [Theory]
    [InlineData(1, 1)]
    [InlineData(2, 2)]
    [InlineData(3, 37)]
    [InlineData(4, 1000)]
    public void Lbvh_RayQuery_MatchesBruteForce(int seed, int n)
    {
        var r = new Random(seed);
        var inst = RandomInstances(r, n);
        var bvh = Lbvh.Build(inst.Select(i => i.WorldBounds).ToArray());
        Assert.Equal(n, bvh.Count);
        Assert.Equal(Enumerable.Range(0, n), bvh.Order.Order());
        int hits = 0;
        for (int i = 0; i < 3000; i++)
        {
            var o = RandV(r, 30);
            var target = i % 3 == 0 ? inst[r.Next(n)].Transform.Position : RandV(r, 20);
            var ray = new Ray(o, (target - o).Normalized());
            var a = RayQuery.Closest(inst, bvh, ray);
            var b = RayQuery.Closest(inst, ray);
            Assert.Equal(b?.Instance.Entity, a?.Instance.Entity);
            if (a is { } x) { Assert.Equal(b!.Value.Hit.T, x.Hit.T); hits++; }
        }
        Assert.True(hits > 100);
    }

    [Fact]
    public void Lbvh_BoxesContainChildren_AndIsDeterministic()
    {
        var r = new Random(5);
        var boxes = Enumerable.Range(0, 777).Select(_ => { var c = RandV(r, 100); return new Aabb(c - new Vec3d(1, 1, 1), c + new Vec3d(2, 1, 1)); }).ToArray();
        // 重心が全部同じものも混ぜる
        for (int i = 0; i < 50; i++) boxes[i] = new Aabb(Vec3d.Zero, new Vec3d(1, 1, 1));
        var a = Lbvh.Build(boxes); var b = Lbvh.Build(boxes.ToArray());
        Assert.Equal(a.Order, b.Order);
        Assert.Equal(a.Nodes, b.Nodes);
        int n = boxes.Length;
        var seen = new int[2 * n - 1];
        for (int i = 0; i < n - 1; i++)
        {
            var nd = a.Nodes[i];
            foreach (var c in new[] { nd.Left, nd.Right })
            {
                seen[c]++;
                Assert.Equal(i, a.Nodes[c].Parent);
                var cb = a.Nodes[c].Box; var pb = nd.Box;
                Assert.True(pb.Union(cb) == pb, "親の箱は子を含む");
            }
        }
        Assert.Equal(0, seen[0]);
        Assert.All(seen.Skip(1), s => Assert.Equal(1, s));   // 根以外はちょうど 1 つの親
    }
}
