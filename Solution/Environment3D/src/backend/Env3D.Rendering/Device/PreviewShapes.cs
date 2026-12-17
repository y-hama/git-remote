using System.Runtime.InteropServices;
using Env3D.Core.Mathematics;

namespace Env3D.Rendering;

/// <summary>
/// カーネルに渡す形状 (単精度)。中心はカメラからの相対位置 (倍精度で引いてから単精度にする。遠くの物体でも桁落ちしない)。
/// M は世界→局所の回転 (行列の行)、Is は拡大の逆数。光線を局所空間へ移して交差を調べ、t は世界と共通。
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public struct GpuPrim
{
    public int Kind;
    public float Cx, Cy, Cz;
    public float M00, M01, M02, M10, M11, M12, M20, M21, M22;
    public float Isx, Isy, Isz;
    public float Radius, HalfHeight, Hx, Hy, Hz;
    public float Cr, Cg, Cb;
    public int TriStart, TriCount;
}

/// <summary>カーネルの交差結果 (局所空間の法線)。</summary>
public struct PrimHit
{
    public float T, Nx, Ny, Nz;
    public static PrimHit Miss => new() { T = float.PositiveInfinity };
}

public static class PreviewShapes
{
    /// <summary>描画プリミティブをカーネル用に変換する。三角形は局所座標で tris に 9 個ずつ並べる。</summary>
    public static (GpuPrim[] Prims, float[] Tris) Pack(IReadOnlyList<RenderPrimitive> prims, Vec3d camera)
    {
        var outp = new GpuPrim[prims.Count];
        var tris = new List<float>();
        var meshStart = new Dictionary<object, (int, int)>(ReferenceEqualityComparer.Instance);
        for (int i = 0; i < prims.Count; i++)
        {
            var p = prims[i];
            var w = p.World;
            var R = Mat3d.FromQuaternion(w.Rotation).Transpose;   // 世界→局所
            var c = w.Position - camera;
            var g = new GpuPrim
            {
                Kind = (int)p.Kind,
                Cx = (float)c.X, Cy = (float)c.Y, Cz = (float)c.Z,
                M00 = (float)R.M00, M01 = (float)R.M01, M02 = (float)R.M02,
                M10 = (float)R.M10, M11 = (float)R.M11, M12 = (float)R.M12,
                M20 = (float)R.M20, M21 = (float)R.M21, M22 = (float)R.M22,
                Isx = (float)(1 / w.Scale.X), Isy = (float)(1 / w.Scale.Y), Isz = (float)(1 / w.Scale.Z),
                Radius = (float)p.Radius, HalfHeight = (float)p.HalfHeight,
                Hx = (float)p.HalfExtents.X, Hy = (float)p.HalfExtents.Y, Hz = (float)p.HalfExtents.Z,
                Cr = (float)p.Color.X, Cg = (float)p.Color.Y, Cb = (float)p.Color.Z,
            };
            if (p.Mesh is { } m)
            {
                if (!meshStart.TryGetValue(m, out var range))
                {
                    range = (tris.Count / 9, m.TriangleCount);
                    foreach (int vi in m.Indices)
                    {
                        var v = m.Vertices[vi];
                        tris.Add((float)v.X); tris.Add((float)v.Y); tris.Add((float)v.Z);
                    }
                    meshStart[m] = range;
                }
                (g.TriStart, g.TriCount) = range;
            }
            outp[i] = g;
        }
        if (tris.Count == 0) tris.AddRange(new float[9]);   // 長さ 0 の領域を避ける
        return (outp, tris.ToArray());
    }

    // ---- 以下はカーネルから呼ぶ (局所空間、o は原点、d は正規化していない方向) ----

    private const float Eps = 1e-5f;

    public static PrimHit Sphere(float ox, float oy, float oz, float dx, float dy, float dz, float r)
    {
        float dd = dx * dx + dy * dy + dz * dz;
        float tc = -(ox * dx + oy * dy + oz * dz) / dd;   // 最接近点 (判別式の桁落ちを避ける)
        float qx = ox + tc * dx, qy = oy + tc * dy, qz = oz + tc * dz;
        float h2 = r * r - (qx * qx + qy * qy + qz * qz);
        if (h2 < 0) return PrimHit.Miss;
        float dt = MathF.Sqrt(h2 / dd);
        float t = tc - dt;
        if (t <= Eps) t = tc + dt;
        if (t <= Eps) return PrimHit.Miss;
        return new PrimHit { T = t, Nx = ox + t * dx, Ny = oy + t * dy, Nz = oz + t * dz };
    }

    public static PrimHit Box(float ox, float oy, float oz, float dx, float dy, float dz, float hx, float hy, float hz)
    {
        float t0 = -float.MaxValue, t1 = float.MaxValue;
        int axis = -1; float sgn = 0;
        int axis1 = -1; float sgn1 = 0;
        for (int a = 0; a < 3; a++)
        {
            float o = a == 0 ? ox : a == 1 ? oy : oz;
            float d = a == 0 ? dx : a == 1 ? dy : dz;
            float h = a == 0 ? hx : a == 1 ? hy : hz;
            if (MathF.Abs(d) < 1e-20f)
            {
                if (o < -h || o > h) return PrimHit.Miss;
                continue;
            }
            float ta = (-h - o) / d, tb = (h - o) / d;
            float s = -1f;
            if (ta > tb) { float tmp = ta; ta = tb; tb = tmp; s = 1f; }
            if (ta > t0) { t0 = ta; axis = a; sgn = s; }
            if (tb < t1) { t1 = tb; axis1 = a; sgn1 = -s; }
            if (t0 > t1) return PrimHit.Miss;
        }
        if (t0 > Eps && axis >= 0)
            return new PrimHit { T = t0, Nx = axis == 0 ? sgn : 0, Ny = axis == 1 ? sgn : 0, Nz = axis == 2 ? sgn : 0 };
        // 内側から: 出口の面 (法線は外向き。屈折で箱の中を進む光線に使う)
        if (t1 > Eps && axis1 >= 0)
            return new PrimHit { T = t1, Nx = axis1 == 0 ? sgn1 : 0, Ny = axis1 == 1 ? sgn1 : 0, Nz = axis1 == 2 ? sgn1 : 0 };
        return PrimHit.Miss;
    }

    public static PrimHit Cylinder(float ox, float oy, float oz, float dx, float dy, float dz, float r, float hh, bool capsule)
    {
        var best = PrimHit.Miss;
        float a = dx * dx + dz * dz;
        if (a > 1e-20f)
        {
            float tc = -(ox * dx + oz * dz) / a;
            float qx = ox + tc * dx, qz = oz + tc * dz;
            float h2 = r * r - (qx * qx + qz * qz);
            if (h2 >= 0)
            {
                float dt = MathF.Sqrt(h2 / a);
                for (int k = 0; k < 2; k++)
                {
                    float t = k == 0 ? tc - dt : tc + dt;
                    float y = oy + t * dy;
                    if (t > Eps && t < best.T && MathF.Abs(y) <= hh)
                        best = new PrimHit { T = t, Nx = ox + t * dx, Ny = 0, Nz = oz + t * dz };
                }
            }
        }
        if (capsule)
        {
            for (int k = 0; k < 2; k++)
            {
                float cy = k == 0 ? hh : -hh;
                var s = Sphere(ox, oy - cy, oz, dx, dy, dz, r);
                if (s.T < best.T) best = s;
            }
        }
        else if (MathF.Abs(dy) > 1e-20f)
        {
            for (int k = 0; k < 2; k++)
            {
                float cy = k == 0 ? hh : -hh;
                float t = (cy - oy) / dy;
                float x = ox + t * dx, z = oz + t * dz;
                if (t > Eps && t < best.T && x * x + z * z <= r * r)
                    best = new PrimHit { T = t, Nx = 0, Ny = cy > 0 ? 1 : -1, Nz = 0 };
            }
        }
        return best;
    }

    public static PrimHit Plane(float oy, float dy)
    {
        if (MathF.Abs(dy) < 1e-20f) return PrimHit.Miss;
        float t = -oy / dy;
        return t > Eps ? new PrimHit { T = t, Nx = 0, Ny = 1, Nz = 0 } : PrimHit.Miss;
    }

    public static PrimHit Triangle(float ox, float oy, float oz, float dx, float dy, float dz,
        float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz)
    {
        // Möller–Trumbore (両面)
        float e1x = bx - ax, e1y = by - ay, e1z = bz - az;
        float e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
        float px = dy * e2z - dz * e2y, py = dz * e2x - dx * e2z, pz = dx * e2y - dy * e2x;
        float det = e1x * px + e1y * py + e1z * pz;
        if (MathF.Abs(det) < 1e-30f) return PrimHit.Miss;
        float inv = 1f / det;
        float sx = ox - ax, sy = oy - ay, sz = oz - az;
        float u = (sx * px + sy * py + sz * pz) * inv;
        if (u < 0 || u > 1) return PrimHit.Miss;
        float qx = sy * e1z - sz * e1y, qy = sz * e1x - sx * e1z, qz = sx * e1y - sy * e1x;
        float v = (dx * qx + dy * qy + dz * qz) * inv;
        if (v < 0 || u + v > 1) return PrimHit.Miss;
        float t = (e2x * qx + e2y * qy + e2z * qz) * inv;
        if (t <= Eps) return PrimHit.Miss;
        return new PrimHit { T = t, Nx = e1y * e2z - e1z * e2y, Ny = e1z * e2x - e1x * e2z, Nz = e1x * e2y - e1y * e2x };
    }
}
