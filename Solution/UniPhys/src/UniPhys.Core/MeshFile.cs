using System.Globalization;
using System.Text;

namespace UniPhys.Core;

/// <summary>三角形メッシュ。座標は m、三角形は外側から見て反時計回り。</summary>
public sealed record Mesh(Vector3D[] Vertices, (int A, int B, int C)[] Triangles);

public sealed class MeshFormatException(LocalizedText text, Exception? inner = null) : Exception(text.En, inner)
{
    public LocalizedText Text { get; } = text;
}

/// <summary>STL（バイナリ・テキスト）と OBJ の読込。物質で満たせるよう、閉じたメッシュだけを受け付ける。</summary>
public static class MeshFile
{
    /// <exception cref="MeshFormatException">読み込めない、または閉じていない。</exception>
    public static Mesh Load(string path) => Path.GetExtension(path).ToLowerInvariant() switch
    {
        ".stl" => ParseStl(File.ReadAllBytes(path)),
        ".obj" => ParseObj(File.ReadAllText(path)),
        _ => throw Fail("STL または OBJ ファイルを選んでください", "Choose an STL or OBJ file"),
    };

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
