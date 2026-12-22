using System.Text;

namespace UniPhys.Core.Tests;

public class MeshFileTests
{
    private const string Tetrahedron = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";

    private static double Volume(Mesh m) => m.Triangles.Sum(t => Vector3D.Dot(m.Vertices[t.A], Vector3D.Cross(m.Vertices[t.B], m.Vertices[t.C]))) / 6;

    [Fact]
    public void Obj_with_normals_and_negative_indices()
    {
        Assert.Equal(1.0 / 6, Volume(MeshFile.ParseObj(Tetrahedron)), 12);
        Assert.Equal(1.0 / 6, Volume(MeshFile.ParseObj(Tetrahedron.Replace("f 1 3 2", "f -4//1 -2//1 -3//1"))), 12);
    }

    [Fact]
    public void Stl_in_both_formats_matches_obj()
    {
        var mesh = MeshFile.ParseObj(Tetrahedron);
        var text = new StringBuilder("solid t\n");
        var binary = new MemoryStream();
        // バイナリでも「solid」で始まるものがある。
        binary.Write(Encoding.ASCII.GetBytes("solid t".PadRight(80)));
        binary.Write(BitConverter.GetBytes(mesh.Triangles.Length));
        foreach (var (a, b, c) in mesh.Triangles)
        {
            text.Append("facet normal 0 0 0\nouter loop\n");
            binary.Write(new byte[12]);
            foreach (var v in new[] { a, b, c }.Select(i => mesh.Vertices[i]))
            {
                text.Append($"vertex {v.X} {v.Y} {v.Z}\n");
                foreach (var x in new[] { v.X, v.Y, v.Z })
                    binary.Write(BitConverter.GetBytes((float)x));
            }
            text.Append("endloop\nendfacet\n");
            binary.Write(new byte[2]);
        }
        foreach (var data in new[] { Encoding.ASCII.GetBytes(text + "endsolid t\n"), binary.ToArray() })
        {
            var stl = MeshFile.ParseStl(data);
            Assert.Equal(4, stl.Vertices.Length);
            Assert.Equal(1.0 / 6, Volume(stl), 7);
        }
    }

    [Fact]
    public void Inside_out_mesh_is_flipped() =>
        Assert.Equal(1.0 / 6, Volume(MeshFile.ParseObj("v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 4 2\nf 1 3 4\nf 2 4 3\n")), 12);

    [Theory]
    [InlineData("v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\n")]
    [InlineData("v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 2 4\nf 1 4 3\nf 2 3 4\n")]
    [InlineData("v 0 0 0\nf 1 2 3\n")]
    [InlineData("v 0 zero 0\n")]
    [InlineData("")]
    public void Open_or_broken_meshes_are_rejected(string obj) =>
        Assert.NotEmpty(Assert.Throws<MeshFormatException>(() => MeshFile.ParseObj(obj)).Text.Ja);
}
