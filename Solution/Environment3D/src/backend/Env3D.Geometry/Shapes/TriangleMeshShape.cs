using Env3D.Core.Mathematics;
using Env3D.Geometry.Bvh;
using Env3D.Geometry.Mesh;

namespace Env3D.Geometry.Shapes;

/// <summary>
/// 三角形メッシュ (局所座標)。交差は BVH (MeshBvh) で調べる。結果は総当たり (IntersectBruteForce) と同じ。
/// 法線は三角形の面法線で、光線の向きに関係なく三角形の表 (反時計回り) を向く。
/// </summary>
public sealed class TriangleMeshShape(MeshAsset mesh) : IShape
{
    public MeshAsset Mesh { get; } = mesh;
    public string Kind => "mesh";
    public Aabb LocalBounds { get; } = mesh.Bounds;

    public bool Intersect(in Ray ray, double tMin, double tMax, out RayHit hit)
    {
        hit = default;
        if (!Mesh.Bvh.Intersect(Mesh, ray, tMin, tMax, out double t, out int tri)) return false;
        var v = Mesh.Vertices; var idx = Mesh.Indices;
        var a = v[idx[3 * tri]]; var b = v[idx[3 * tri + 1]]; var c = v[idx[3 * tri + 2]];
        hit = new RayHit(t, Vec3d.Cross(b - a, c - a).Normalized());
        return true;
    }

    /// <summary>総当たり (BVH の検証用)。</summary>
    public bool IntersectBruteForce(in Ray ray, double tMin, double tMax, out RayHit hit)
    {
        hit = default;
        var v = Mesh.Vertices; var idx = Mesh.Indices;
        double best = tMax; bool found = false; Vec3d n = default;
        for (int i = 0; i < idx.Length; i += 3)
        {
            var a = v[idx[i]]; var b = v[idx[i + 1]]; var c = v[idx[i + 2]];
            if (IntersectTriangle(ray, a, b, c, out double t) && t > tMin && t < best)
            {
                best = t; found = true;
                n = Vec3d.Cross(b - a, c - a).Normalized();
            }
        }
        if (found) hit = new RayHit(best, n);
        return found;
    }

    /// <summary>Möller–Trumbore 法 (両面)。</summary>
    public static bool IntersectTriangle(in Ray ray, Vec3d a, Vec3d b, Vec3d c, out double t)
    {
        t = 0;
        var e1 = b - a; var e2 = c - a;
        var p = Vec3d.Cross(ray.Direction, e2);
        double det = Vec3d.Dot(e1, p);
        if (det == 0) return false;
        double inv = 1.0 / det;
        var s = ray.Origin - a;
        double u = Vec3d.Dot(s, p) * inv;
        if (u < 0 || u > 1) return false;
        var q = Vec3d.Cross(s, e1);
        double w = Vec3d.Dot(ray.Direction, q) * inv;
        if (w < 0 || u + w > 1) return false;
        t = Vec3d.Dot(e2, q) * inv;
        return true;
    }
}
