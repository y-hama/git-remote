using System.Collections.Immutable;
using System.Security.Cryptography;

namespace UniPhys.Core;

/// <summary>
/// グループから作り、シーンの中に持つメッシュの形。形状の「file」には、内容から決まる鍵（scene:…）を書く。
/// </summary>
public static class SceneMeshes
{
    private const string prefix = "scene:";

    public static bool IsKey(string file) => file.StartsWith(prefix, StringComparison.Ordinal);

    public static string Key(Mesh mesh)
    {
        var bytes = new MemoryStream();
        using (var writer = new BinaryWriter(bytes))
        {
            foreach (var v in mesh.Vertices)
                (writer, v).Write();
            foreach (var (a, b, c) in mesh.Triangles)
            {
                writer.Write(a);
                writer.Write(b);
                writer.Write(c);
            }
        }
        return prefix + Convert.ToHexStringLower(SHA256.HashData(bytes.ToArray()))[..24];
    }

    private static void Write(this (BinaryWriter Writer, Vector3D Vertex) to)
    {
        to.Writer.Write(to.Vertex.X);
        to.Writer.Write(to.Vertex.Y);
        to.Writer.Write(to.Vertex.Z);
    }

    /// <summary>物体が使っている、シーンの中の形の鍵。</summary>
    public static IEnumerable<string> Used(Scene scene) => scene.Nodes.Values.OfType<SceneObject>()
        .Select(o => o.Trait(TraitKeys.Shape)?.Text("file")).OfType<string>().Where(IsKey).Distinct();

    /// <summary>scene の物体と作ったメッシュが使う形を、すべて返す。</summary>
    public static ImmutableSortedDictionary<string, Mesh> Referenced(Scene scene) => Used(scene).Concat(scene.Library.SelectMany(Used))
        .Distinct().Where(scene.Meshes.ContainsKey).ToImmutableSortedDictionary(k => k, k => scene.Meshes[k], StringComparer.Ordinal);
}
