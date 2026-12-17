using System.Buffers.Binary;
using System.Globalization;
using System.Security.Cryptography;
using Env3D.Core.Mathematics;

namespace Env3D.Geometry.Mesh;

/// <summary>三角形メッシュの資産 (頂点・インデックス、倍精度)。設計 03 §1。</summary>
public sealed class MeshAsset(Vec3d[] vertices, int[] indices)
{
    public Vec3d[] Vertices { get; } = vertices;
    /// <summary>3 つずつで 1 つの三角形 (反時計回りが表)。</summary>
    public int[] Indices { get; } = indices;
    public int TriangleCount => Indices.Length / 3;

    public Aabb Bounds { get; } = vertices.Aggregate(Aabb.Empty, (b, v) => b.Union(v));

    private Bvh.MeshBvh? _bvh;
    /// <summary>三角形の BVH (初めて使うときに作る)。</summary>
    public Bvh.MeshBvh Bvh => _bvh ??= Env3D.Geometry.Bvh.MeshBvh.Build(this);

    // ---- OBJ の読み込み ----

    /// <summary>
    /// OBJ を読む。対応: v (頂点)、f (三角形・四角形・多角形は扇形に分割。"i"、"i/t"、"i//n"、"i/t/n"、負の番号)。
    /// それ以外の行 (vt, vn, o, g, s, usemtl, mtllib など) は読み飛ばす。
    /// </summary>
    public static MeshAsset ParseObj(TextReader reader)
    {
        var verts = new List<Vec3d>();
        var idx = new List<int>();
        string? line;
        int lineNo = 0;
        while ((line = reader.ReadLine()) is not null)
        {
            lineNo++;
            var s = line.AsSpan().Trim();
            if (s.IsEmpty || s[0] == '#') continue;
            var parts = s.ToString().Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            switch (parts[0])
            {
                case "v":
                    if (parts.Length < 4) throw new FormatException($"OBJ {lineNo} 行目: 頂点の座標が足りません");
                    verts.Add(new Vec3d(P(parts[1], lineNo), P(parts[2], lineNo), P(parts[3], lineNo)));
                    break;
                case "f":
                    if (parts.Length < 4) throw new FormatException($"OBJ {lineNo} 行目: 面の頂点が 3 つ未満です");
                    var face = new int[parts.Length - 1];
                    for (int i = 1; i < parts.Length; i++)
                    {
                        var head = parts[i].Split('/')[0];
                        if (!int.TryParse(head, NumberStyles.Integer, CultureInfo.InvariantCulture, out int k) || k == 0)
                            throw new FormatException($"OBJ {lineNo} 行目: 頂点番号 '{parts[i]}' が不正です");
                        int vi = k > 0 ? k - 1 : verts.Count + k;
                        if (vi < 0 || vi >= verts.Count) throw new FormatException($"OBJ {lineNo} 行目: 頂点番号 {k} が範囲外です");
                        face[i - 1] = vi;
                    }
                    for (int i = 1; i + 1 < face.Length; i++) { idx.Add(face[0]); idx.Add(face[i]); idx.Add(face[i + 1]); }
                    break;
            }
        }
        if (idx.Count == 0) throw new FormatException("OBJ に面がありません");
        return new MeshAsset([.. verts], [.. idx]);
    }

    private static double P(string s, int lineNo) =>
        double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out var v) && double.IsFinite(v)
            ? v : throw new FormatException($"OBJ {lineNo} 行目: 数値 '{s}' が不正です");

    // ---- 内部形式 (.e3mesh) ----
    // "E3MESH\0\0" (8) + 版 (int32) + 頂点数 (int32) + インデックス数 (int32) + 頂点 (double × 3 × n) + インデックス (int32 × m)。リトルエンディアン

    private static readonly byte[] Magic = "E3MESH\0\0"u8.ToArray();
    private const int Version = 1;

    public void WriteBinary(Stream s)
    {
        var head = new byte[20];
        Magic.CopyTo(head, 0);
        BinaryPrimitives.WriteInt32LittleEndian(head.AsSpan(8), Version);
        BinaryPrimitives.WriteInt32LittleEndian(head.AsSpan(12), Vertices.Length);
        BinaryPrimitives.WriteInt32LittleEndian(head.AsSpan(16), Indices.Length);
        s.Write(head);
        var buf = new byte[8];
        foreach (var v in Vertices)
            foreach (var x in new[] { v.X, v.Y, v.Z }) { BinaryPrimitives.WriteDoubleLittleEndian(buf, x); s.Write(buf); }
        foreach (var i in Indices) { BinaryPrimitives.WriteInt32LittleEndian(buf, i); s.Write(buf.AsSpan(0, 4)); }
    }

    public static MeshAsset ReadBinary(Stream s)
    {
        var head = new byte[20];
        s.ReadExactly(head);
        if (!head.AsSpan(0, 8).SequenceEqual(Magic)) throw new InvalidDataException("e3mesh ではありません");
        if (BinaryPrimitives.ReadInt32LittleEndian(head.AsSpan(8)) != Version) throw new InvalidDataException("未対応の e3mesh の版");
        int nv = BinaryPrimitives.ReadInt32LittleEndian(head.AsSpan(12)), ni = BinaryPrimitives.ReadInt32LittleEndian(head.AsSpan(16));
        var data = new byte[checked(nv * 24 + ni * 4)];
        s.ReadExactly(data);
        var verts = new Vec3d[nv];
        for (int i = 0; i < nv; i++)
            verts[i] = new Vec3d(BinaryPrimitives.ReadDoubleLittleEndian(data.AsSpan(i * 24)),
                BinaryPrimitives.ReadDoubleLittleEndian(data.AsSpan(i * 24 + 8)), BinaryPrimitives.ReadDoubleLittleEndian(data.AsSpan(i * 24 + 16)));
        var idx = new int[ni];
        for (int i = 0; i < ni; i++) idx[i] = BinaryPrimitives.ReadInt32LittleEndian(data.AsSpan(nv * 24 + i * 4));
        if (idx.Any(i => i < 0 || i >= nv)) throw new InvalidDataException("e3mesh のインデックスが範囲外です");
        return new MeshAsset(verts, idx);
    }
}

/// <summary>
/// メッシュ資産の読み込みとキャッシュ。シーンのフォルダを基準に相対パスで OBJ を読み、
/// 内容のハッシュで assets/{hash}.e3mesh に内部形式を保存して次回から使う。
/// </summary>
public sealed class MeshLibrary(string sceneDirectory)
{
    private readonly Dictionary<string, MeshAsset> _loaded = [];

    public string SceneDirectory { get; } = sceneDirectory;

    public MeshAsset Load(string relativePath)
    {
        if (_loaded.TryGetValue(relativePath, out var m)) return m;
        var full = Path.GetFullPath(Path.Combine(SceneDirectory, relativePath));
        var bytes = File.ReadAllBytes(full);
        var hash = Convert.ToHexString(SHA256.HashData(bytes))[..16].ToLowerInvariant();
        var cacheDir = Path.Combine(SceneDirectory, "assets");
        var cache = Path.Combine(cacheDir, $"{hash}.e3mesh");
        if (File.Exists(cache))
        {
            using var f = File.OpenRead(cache);
            m = MeshAsset.ReadBinary(f);
        }
        else
        {
            using (var r = new StreamReader(new MemoryStream(bytes))) m = MeshAsset.ParseObj(r);
            try
            {
                // キャッシュは書けなくてもよい (読み取り専用の場所に置かれたサンプルなど)
                Directory.CreateDirectory(cacheDir);
                using var f = File.Create(cache);
                m.WriteBinary(f);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException) { }
        }
        _loaded[relativePath] = m;
        return m;
    }
}
