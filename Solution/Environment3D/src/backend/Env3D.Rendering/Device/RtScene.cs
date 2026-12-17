using ILGPU;
using System.Runtime.InteropServices;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Geometry.Bvh;
using Env3D.Geometry.Mesh;

namespace Env3D.Rendering;

/// <summary>レイトレーサ用の形状 (単精度、中心はカメラ相対)。交差の扱いは GpuPrim と同じで、材質を足したもの。</summary>
[StructLayout(LayoutKind.Sequential)]
public struct RtPrim
{
    public GpuPrim G;
    public float Metallic, Roughness, Transmission, Ior;
    /// <summary>発光の放射輝度 (色 × 強さ、W/(m²·sr))。</summary>
    public float Er, Eg, Eb;
    /// <summary>メッシュの BLAS の根 (全メッシュ共通の配列の番号)。メッシュ以外は -1。</summary>
    public int BlasRoot;
    /// <summary>RtPrimFlags の組み合わせ。</summary>
    public int Flags;
    /// <summary>発光の模様: 0 一様 / 1 星空 / 2 画像 (Images の ImgOff から ImgW×ImgH×3)。</summary>
    public int EmitPattern, ImgOff, ImgW, ImgH;
    /// <summary>基本色の反射スペクトル (Spectra.FitReflectance、パストレース用)。</summary>
    public float RA, RB, RC;
    public int RMode;
    /// <summary>発光のスペクトル (強さを含む、パストレース用)。</summary>
    public GpuSpec ES;
}

/// <summary>RtPrim.Flags の意味。</summary>
public static class RtPrimFlags
{
    /// <summary>表のみ: 裏から当たったら透明 (当たらない)。</summary>
    public const int CullBack = 1;
    public const int EmitFront = 2;
    public const int EmitBack = 4;
    /// <summary>無限遠の物体 (BVH に入れず、何にも当たらなかった光線が当たる)。</summary>
    public const int AtInfinity = 8;
}

/// <summary>メッシュの BLAS の節 (メッシュの局所座標、単精度)。Count &gt; 0 なら葉で、三角形 First..First+Count (tris 配列の通し番号)。</summary>
public struct RtBlasNode
{
    public float MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
    public int Left, Right, First, Count;
}

/// <summary>カーネルに渡すシーン一式。</summary>
public struct RtSceneData
{
    public ArrayView<RtPrim> Prims;
    public ArrayView<float> Tris;
    public ArrayView<RtBlasNode> Blas;
    public ArrayView<GpuLbvhNode> Tlas;
    /// <summary>TLAS の葉 i が指す形状の番号。</summary>
    public ArrayView<int> TlasItems;
    /// <summary>無限平面 (BVH に入れられない) の番号。</summary>
    public ArrayView<int> Planes;
    public int TlasCount, PlaneCount;
    /// <summary>無限遠の物体の番号。</summary>
    public ArrayView<int> Infinite;
    public int InfiniteCount;
    /// <summary>発光の模様の画像 (RGB を並べたもの)。</summary>
    public ArrayView<float> Images;
    /// <summary>発光のスペクトルの表 (波長, 値 の組)。</summary>
    public ArrayView<float> Tables;
    /// <summary>集光模様のフォトンマップ (RtPhoton.cs)。CausticMode 0 なら使わない (リアルタイム)。</summary>
    public ArrayView<float> Photons;
    /// <summary>格子の番号ごとのフォトンの範囲 [Cells[h], Cells[h+1])。</summary>
    public ArrayView<int> PhotonCells;
    public int PhotonHashMask, CausticMode;
    /// <summary>フォトンを集める半径 (= 格子の大きさ)。</summary>
    public float PhotonRadius;
}

/// <summary>ホスト側で作るレイトレーサ用のシーン。</summary>
public sealed class RtSceneHost
{
    public RtPrim[] Prims = [];
    public float[] Tris = [];
    public RtBlasNode[] Blas = [];
    public GpuLbvh.GpuBox[] Boxes = [];
    /// <summary>Boxes[i] が指す形状の番号。</summary>
    public int[] BoxItems = [];
    public int[] Planes = [];
    public int[] Infinite = [];
    public float[] Images = [];
    public float[] Tables = [];
    /// <summary>画像を読めなかった物体と理由。</summary>
    public List<(EntityId Entity, string Message)> ImageErrors = [];

    /// <summary>描画プリミティブから作る。カメラ位置を倍精度で引いてから単精度にする (遠方でも桁落ちしない)。</summary>
    public static RtSceneHost Pack(IReadOnlyList<RenderPrimitive> list, Vec3d camera, Func<string, (int W, int H, float[] Rgb)>? loadImage = null)   // keep-float
    {
        var images = new List<float>();
        var imageAt = new Dictionary<string, (int Off, int W, int H)>();
        var infinite = new List<int>();
        var specTables = new List<float>();   // keep-float
        var (gp, _) = PreviewShapes.Pack(list, camera);
        var host = new RtSceneHost();
        var prims = new RtPrim[list.Count];
        var tris = new List<float>();
        var blas = new List<RtBlasNode>();
        var meshes = new Dictionary<MeshAsset, (int Root, int TriStart, int TriCount)>(ReferenceEqualityComparer.Instance);
        var boxes = new List<GpuLbvh.GpuBox>();
        var items = new List<int>();
        var planes = new List<int>();
        for (int i = 0; i < list.Count; i++)
        {
            var p = list[i];
            var m = p.Material;
            var rp = new RtPrim
            {
                G = gp[i],
                Metallic = (float)(m?.Metallic ?? 0), Roughness = (float)(m?.Roughness ?? 0.5),
                Transmission = (float)(m?.Transmission ?? 0), Ior = (float)(m?.Ior ?? 1.5),
                BlasRoot = -1,
            };
            var (ra, rb, rc, rmode) = Spectra.FitReflectance(p.Color);
            rp.RA = (float)ra; rp.RB = (float)rb; rp.RC = (float)rc; rp.RMode = rmode;
            // 面の表示と中身 (設計 04 §4.2): 自動なら詰まった物は表のみ、殻・面は両面。透過する物は裏 (出口) が要るので常に両面
            string interior = p.Shape?.EffectiveInterior ?? (p.Kind == PrimitiveKind.Plane ? "surface" : "solid");
            string sides = m?.Sides ?? "auto";
            bool twoSided = sides == "both" || (sides != "front" && interior != "solid") || (m?.Transmission ?? 0) > 0;
            if (!twoSided) rp.Flags |= RtPrimFlags.CullBack;
            if (p.Emission is { } em && em.Radiance > 0)
            {
                SpectrumSpec spec;
                try { spec = SpectrumSpec.From(em); }
                catch (FormatException err) { host.ImageErrors.Add((p.Entity, err.Message)); spec = new SpectrumSpec(3, em.Color, 0, 0, 0, []); }
                var col = Spectra.Rgb(spec);
                rp.Er = (float)(col.X * em.Radiance); rp.Eg = (float)(col.Y * em.Radiance); rp.Eb = (float)(col.Z * em.Radiance);
                var sd = Spectra.Describe(spec, em.Radiance, specTables);
                rp.ES = new GpuSpec { Kind = sd.Kind, Mode = sd.Mode, TabOff = sd.TabOff, TabN = sd.TabN, A = (float)sd.A, B = (float)sd.B, C = (float)sd.C, Scale = (float)sd.Scale };
                if (em.Side is "front" or "both") rp.Flags |= RtPrimFlags.EmitFront;
                if (em.Side is "back" or "both") rp.Flags |= RtPrimFlags.EmitBack;
                rp.EmitPattern = em.Pattern switch { "stars" => 1, "image" => 2, _ => 0 };
                if (rp.EmitPattern == 2)
                {
                    string key = em.ImagePath ?? "";
                    if (!imageAt.TryGetValue(key, out var at))
                    {
                        at = (0, 0, 0);
                        try
                        {
                            if (loadImage is null || key.Length == 0) throw new InvalidDataException("画像が指定されていません");
                            var img = loadImage(key);
                            at = (images.Count, img.W, img.H);
                            foreach (var v in img.Rgb) images.Add(v);
                        }
                        catch (Exception err) when (err is IOException or InvalidDataException or UnauthorizedAccessException or FormatException)
                        {
                            host.ImageErrors.Add((p.Entity, $"発光の画像を読めません ({key}): {err.Message}"));
                        }
                        imageAt[key] = at;
                    }
                    (rp.ImgOff, rp.ImgW, rp.ImgH) = at;
                }
            }
            if (p.Kind == PrimitiveKind.Sphere && p.Shape?.AtInfinity == true)
            {
                rp.Flags |= RtPrimFlags.AtInfinity;
                prims[i] = rp;
                infinite.Add(i);
                continue;
            }
            Vec3d half;   // 局所空間での境界箱の半分の大きさ (中心は原点)
            Vec3d localCenter = Vec3d.Zero;
            switch (p.Kind)
            {
                case PrimitiveKind.Sphere: half = new Vec3d(p.Radius, p.Radius, p.Radius); break;
                case PrimitiveKind.Box: half = p.HalfExtents; break;
                case PrimitiveKind.Cylinder: half = new Vec3d(p.Radius, p.HalfHeight, p.Radius); break;
                case PrimitiveKind.Capsule: half = new Vec3d(p.Radius, p.HalfHeight + p.Radius, p.Radius); break;
                case PrimitiveKind.Mesh when p.Mesh is { } mesh:
                {
                    if (!meshes.TryGetValue(mesh, out var info))
                    {
                        info = AddMesh(mesh, tris, blas);
                        meshes[mesh] = info;
                    }
                    rp.BlasRoot = info.Root;
                    rp.G.TriStart = info.TriStart; rp.G.TriCount = info.TriCount;
                    var root = mesh.Bvh.Nodes[0].Box;
                    half = root.Size * 0.5; localCenter = root.Center;
                    break;
                }
                default:
                    planes.Add(i);
                    prims[i] = rp;
                    continue;
            }
            prims[i] = rp;
            // 世界の境界箱 (カメラ相対): 中心 = 位置 + R (s ⊙ c)、半幅 = |R| (s ⊙ h)
            var w = p.World;
            var R = Mat3d.FromQuaternion(w.Rotation);
            var s = new Vec3d(Math.Abs(w.Scale.X), Math.Abs(w.Scale.Y), Math.Abs(w.Scale.Z));
            var hs = new Vec3d(half.X * s.X, half.Y * s.Y, half.Z * s.Z);
            var cs = new Vec3d(localCenter.X * w.Scale.X, localCenter.Y * w.Scale.Y, localCenter.Z * w.Scale.Z);
            var c = w.Position - camera + R * cs;
            double ex = Math.Abs(R.M00) * hs.X + Math.Abs(R.M01) * hs.Y + Math.Abs(R.M02) * hs.Z;
            double ey = Math.Abs(R.M10) * hs.X + Math.Abs(R.M11) * hs.Y + Math.Abs(R.M12) * hs.Z;
            double ez = Math.Abs(R.M20) * hs.X + Math.Abs(R.M21) * hs.Y + Math.Abs(R.M22) * hs.Z;
            // 単精度に丸めたとき縮まないよう、わずかに広げる
            double pad = 1e-6 * (Math.Max(ex, Math.Max(ey, ez)) + c.Length) + 1e-30;
            boxes.Add(new GpuLbvh.GpuBox(Dn(c.X - ex - pad), Dn(c.Y - ey - pad), Dn(c.Z - ez - pad), Up(c.X + ex + pad), Up(c.Y + ey + pad), Up(c.Z + ez + pad)));   // keep-float
            items.Add(i);
        }
        if (tris.Count == 0) tris.AddRange(new float[9]);
        if (blas.Count == 0) blas.Add(default);
        host.Prims = prims.Length > 0 ? prims : new RtPrim[1];
        host.Tris = tris.ToArray();
        host.Blas = blas.ToArray();
        host.Boxes = boxes.ToArray();
        host.BoxItems = items.ToArray();
        host.Planes = planes.Count > 0 ? planes.ToArray() : [];
        host.Infinite = infinite.ToArray();
        if (images.Count == 0) images.AddRange(new float[3]);
        host.Images = images.ToArray();
        if (specTables.Count == 0) specTables.AddRange(new float[2]);   // keep-float
        host.Tables = specTables.Select(v => (float)v).ToArray();
        return host;
    }

    // TLAS の箱は単精度のまま (外側に丸めるので交差の判定は保守的で、倍精度の光線でも漏れない)
    private static float Dn(double v) { float f = (float)v; return f > v ? MathF.BitDecrement(f) : f; }   // keep-float
    private static float Up(double v) { float f = (float)v; return f < v ? MathF.BitIncrement(f) : f; }   // keep-float
    // BLAS の箱 (倍精度版ではそのまま)
    private static float Lo(double v) { float f = (float)v; return f > v ? MathF.BitDecrement(f) : f; }
    private static float Hi(double v) { float f = (float)v; return f < v ? MathF.BitIncrement(f) : f; }

    /// <summary>メッシュの三角形を BVH の葉の順に並べ、節を通し番号にして足す。</summary>
    private static (int Root, int TriStart, int TriCount) AddMesh(MeshAsset mesh, List<float> tris, List<RtBlasNode> blas)
    {
        var bvh = mesh.Bvh;
        int triStart = tris.Count / 9;
        int nodeStart = blas.Count;
        foreach (int t in bvh.Tris)
        {
            for (int k = 0; k < 3; k++)
            {
                var v = mesh.Vertices[mesh.Indices[3 * t + k]];
                tris.Add((float)v.X); tris.Add((float)v.Y); tris.Add((float)v.Z);
            }
        }
        foreach (var n in bvh.Nodes)
        {
            blas.Add(new RtBlasNode
            {
                MinX = Lo(n.Box.Min.X), MinY = Lo(n.Box.Min.Y), MinZ = Lo(n.Box.Min.Z),
                MaxX = Hi(n.Box.Max.X), MaxY = Hi(n.Box.Max.Y), MaxZ = Hi(n.Box.Max.Z),
                Left = n.Count > 0 ? -1 : nodeStart + n.Left, Right = n.Count > 0 ? -1 : nodeStart + n.Right,
                First = n.Count > 0 ? triStart + n.First : 0, Count = n.Count,
            });
        }
        return (nodeStart, triStart, bvh.Tris.Length);
    }
}
