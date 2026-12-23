using System.Globalization;
using System.Text;

namespace UniPhys.Core;

/// <summary>三角形メッシュ。座標は m、三角形は外側から見て反時計回り。</summary>
public sealed record Mesh(Vector3D[] Vertices, (int A, int B, int C)[] Triangles)
{
    /// <summary>囲む体積と、一様に満たした時の重心。</summary>
    public (double Volume, Vector3D Center) Fill()
    {
        // 桁落ちを避けるため、頂点の1つを基準にする。
        var origin = Vertices[0];
        var (volume, sum) = (0.0, Vector3D.Zero);
        foreach (var t in Triangles)
        {
            var (a, b, c) = (Vertices[t.A] - origin, Vertices[t.B] - origin, Vertices[t.C] - origin);
            var part = Vector3D.Dot(a, Vector3D.Cross(b, c)) / 6;
            volume += part;
            sum += (a + b + c) * (part / 4);
        }
        return (volume, origin + sum * (1 / volume));
    }
}

public sealed class MeshFormatException(LocalizedText text, Exception? inner = null) : Exception(text.En, inner)
{
    public LocalizedText Text { get; } = text;
}

/// <summary>STL（バイナリ・テキスト）と OBJ の読込と保存。物質で満たせるよう、閉じたメッシュだけを受け付ける。</summary>
public static class MeshFile
{
    /// <exception cref="MeshFormatException">読み込めない、または閉じていない。</exception>
    public static Mesh Load(string path) => Path.GetExtension(path).ToLowerInvariant() switch
    {
        ".stl" => ParseStl(File.ReadAllBytes(path)),
        ".obj" => ParseObj(File.ReadAllText(path)),
        _ => throw Fail("STL または OBJ ファイルを選んでください", "Choose an STL or OBJ file"),
    };

    /// <summary>拡張子が .obj なら OBJ、それ以外はバイナリ STL で書く。一時ファイルに書いてから置き換える。</summary>
    public static void Save(Mesh mesh, string path)
    {
        var temporary = $"{path}.{Guid.NewGuid():N}.tmp";
        try
        {
            File.WriteAllBytes(temporary, Path.GetExtension(path).Equals(".obj", StringComparison.OrdinalIgnoreCase) ? WriteObj(mesh) : WriteStl(mesh));
            File.Move(temporary, path, overwrite: true);
        }
        finally
        {
            File.Delete(temporary);
        }
    }

    private static byte[] WriteObj(Mesh mesh)
    {
        var text = new StringBuilder("# UniPhys (m)\n");
        foreach (var v in mesh.Vertices)
            text.Append(CultureInfo.InvariantCulture, $"v {v.X:R} {v.Y:R} {v.Z:R}\n");
        foreach (var (a, b, c) in mesh.Triangles)
            text.Append(CultureInfo.InvariantCulture, $"f {a + 1} {b + 1} {c + 1}\n");
        return Encoding.UTF8.GetBytes(text.ToString());
    }

    private static byte[] WriteStl(Mesh mesh)
    {
        using var stream = new MemoryStream();
        using var writer = new BinaryWriter(stream);
        writer.Write(new byte[80]);
        writer.Write((uint)mesh.Triangles.Length);
        void Write(Vector3D v)
        {
            writer.Write((float)v.X);
            writer.Write((float)v.Y);
            writer.Write((float)v.Z);
        }
        foreach (var t in mesh.Triangles)
        {
            var (a, b, c) = (mesh.Vertices[t.A], mesh.Vertices[t.B], mesh.Vertices[t.C]);
            var normal = Vector3D.Cross(b - a, c - a);
            Write(normal.Length > 0 ? normal.Normalized() : Vector3D.Zero);
            Write(a);
            Write(b);
            Write(c);
            writer.Write((ushort)0);
        }
        writer.Flush();
        return stream.ToArray();
    }

    public static Mesh ParseStl(byte[] data)
    {
        var points = new List<Vector3D>();
        // 「solid」で始まるバイナリ STL もあるため、三角形の数とファイル長の一致で見分ける。
        if (data.Length >= 84 && BitConverter.ToUInt32(data, 80) is var count && data.Length == 84 + 50L * count)
        {
            for (var t = 0; t < count; t++)
                for (var v = 0; v < 3; v++)
                {
                    var o = 84 + t * 50 + 12 + v * 12;
                    points.Add(new(BitConverter.ToSingle(data, o), BitConverter.ToSingle(data, o + 4), BitConverter.ToSingle(data, o + 8)));
                }
        }
        else
        {
            foreach (var parts in Lines(Encoding.UTF8.GetString(data)))
                if (parts[0] == "vertex")
                    points.Add(Point(parts));
        }
        if (points.Count % 3 != 0)
            throw Corrupted();
        var triangles = Enumerable.Range(0, points.Count / 3).Select(i => (3 * i, 3 * i + 1, 3 * i + 2));
        return Finish(points, triangles);
    }

    public static Mesh ParseObj(string text)
    {
        var points = new List<Vector3D>();
        var triangles = new List<(int, int, int)>();
        foreach (var parts in Lines(text))
        {
            if (parts[0] == "v")
                points.Add(Point(parts));
            else if (parts[0] == "f")
            {
                var face = parts.Skip(1).Select(p =>
                {
                    if (!int.TryParse(p.Split('/')[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out var i))
                        throw Corrupted();
                    return i < 0 ? points.Count + i : i - 1;
                }).ToArray();
                if (face.Length < 3 || face.Any(i => i < 0 || i >= points.Count))
                    throw Corrupted();
                for (var i = 2; i < face.Length; i++)
                    triangles.Add((face[0], face[i - 1], face[i]));
            }
        }
        return Finish(points, triangles);
    }

    private static Mesh Finish(List<Vector3D> points, IEnumerable<(int A, int B, int C)> source)
    {
        if (points.Count == 0)
            throw Corrupted();
        // 同じ座標の頂点をまとめる。STL は三角形ごとに頂点を持つため、辺の共有を調べるのに必要。
        var index = new Dictionary<Vector3D, int>();
        var vertices = new List<Vector3D>();
        var map = points.Select(p =>
        {
            if (!p.IsFinite)
                throw Corrupted();
            if (!index.TryGetValue(p, out var i))
            {
                index.Add(p, i = vertices.Count);
                vertices.Add(p);
            }
            return i;
        }).ToArray();
        var triangles = source.Select(t => (A: map[t.A], B: map[t.B], C: map[t.C]))
            .Where(t => t.A != t.B && t.B != t.C && t.C != t.A).ToArray();

        // 閉じていて向きが揃っていれば、どの辺も、逆向きの辺とちょうど同じ数だけある。
        var edges = new Dictionary<(int, int), int>();
        foreach (var (a, b, c) in triangles)
            foreach (var (from, to) in new[] { (a, b), (b, c), (c, a) })
            {
                var key = from < to ? (from, to) : (to, from);
                edges[key] = edges.GetValueOrDefault(key) + (from < to ? 1 : -1);
            }
        if (triangles.Length < 4 || edges.Values.Any(n => n != 0))
            throw Fail("閉じていないメッシュです。穴や面の向きを直してください", "The mesh is not closed; fix holes or face orientation");

        var volume = triangles.Sum(t => Vector3D.Dot(vertices[t.A], Vector3D.Cross(vertices[t.B], vertices[t.C])));
        if (volume == 0)
            throw Fail("体積の無いメッシュです", "The mesh has no volume");
        if (volume < 0)
            triangles = [.. triangles.Select(t => (t.A, t.C, t.B))];
        return new([.. vertices], triangles);
    }

    private static IEnumerable<string[]> Lines(string text) => text.Split('\n')
        .Select(l => l.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries)).Where(p => p.Length > 0);

    private static Vector3D Point(string[] parts)
    {
        var v = new double[3];
        for (var i = 0; i < 3; i++)
            if (parts.Length < 4 || !double.TryParse(parts[i + 1], NumberStyles.Float, CultureInfo.InvariantCulture, out v[i]))
                throw Corrupted();
        return new(v[0], v[1], v[2]);
    }

    private static MeshFormatException Corrupted() => Fail("メッシュファイルの内容が壊れています", "The mesh file is corrupted");
    private static MeshFormatException Fail(string ja, string en) => new(new(ja, en));
}
