using Env3D.Core.Mathematics;
using Env3D.Geometry.Mesh;

namespace Env3D.Validation.Tests.Geometry;

public class MeshAssetTests
{
    [Fact]
    public void ParsesObjVariants()
    {
        var m = MeshAsset.ParseObj(new StringReader(ShapeIntersectionTests.CubeObj));
        Assert.Equal(8, m.Vertices.Length);
        Assert.Equal(12, m.TriangleCount);
        Assert.Equal(new Aabb(new Vec3d(-1, -1, -1), new Vec3d(1, 1, 1)), m.Bounds);
        // 全三角形が外向き (反時計回り) か: 重心から外へ向く
        for (int i = 0; i < m.Indices.Length; i += 3)
        {
            var a = m.Vertices[m.Indices[i]]; var b = m.Vertices[m.Indices[i + 1]]; var c = m.Vertices[m.Indices[i + 2]];
            var n = Vec3d.Cross(b - a, c - a);
            Assert.True(Vec3d.Dot(n, (a + b + c) / 3) > 0, $"三角形 {i / 3} が内向き");
        }
    }

    [Theory]
    [InlineData("v 0 0 0\nv 1 0 0\nf 1 2")]
    [InlineData("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 9")]
    [InlineData("v 0 0 x\n")]
    [InlineData("v 0 0 0\n")]
    public void RejectsBadObj(string obj) => Assert.Throws<FormatException>(() => MeshAsset.ParseObj(new StringReader(obj)));

    [Fact]
    public void BinaryRoundTrip_AndLibraryCache()
    {
        var m = MeshAsset.ParseObj(new StringReader(ShapeIntersectionTests.CubeObj));
        var ms = new MemoryStream();
        m.WriteBinary(ms);
        ms.Position = 0;
        var back = MeshAsset.ReadBinary(ms);
        Assert.Equal(m.Vertices, back.Vertices);
        Assert.Equal(m.Indices, back.Indices);

        var dir = Path.Combine(Path.GetTempPath(), $"env3d-mesh-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        try
        {
            File.WriteAllText(Path.Combine(dir, "cube.obj"), ShapeIntersectionTests.CubeObj);
            var lib = new MeshLibrary(dir);
            var a = lib.Load("cube.obj");
            Assert.Single(Directory.GetFiles(Path.Combine(dir, "assets"), "*.e3mesh"));
            var b = new MeshLibrary(dir).Load("cube.obj");   // 2 回目はキャッシュから
            Assert.Equal(a.Indices, b.Indices);
        }
        finally { Directory.Delete(dir, true); }
    }
}
