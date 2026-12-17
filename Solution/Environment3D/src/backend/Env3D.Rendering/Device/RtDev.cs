using Env3D.Core.Mathematics;
using Env3D.Geometry.Bvh;
using ILGPU;

namespace Env3D.Rendering;

// 単精度の GPU 側の共通コード (交差・空・材質)。scripts/gen-double.py がこのファイルから倍精度版 (*.Double.g.cs) を作る。
// 単精度のままにする行には "keep-float" と書く。

/// <summary>カーネルに渡す光源 (カメラ相対、単精度)。Kind は LightKind。R,G,B は色 × 強さ (平行光: 放射照度、点・スポット・球: 放射強度 W/sr)。</summary>
public struct GpuLight
{
    public int Kind;
    public float Px, Py, Pz, Dx, Dy, Dz;
    public float R, G, B;
    public float CosInner, CosOuter, Radius, SunRadiance, CosSun;
    /// <summary>スペクトル (パストレース用)。Scale は R,G,B と同じ強さ (放射照度・放射強度) を含む。</summary>
    public GpuSpec S;
}

/// <summary>カーネル用のスペクトル (Spectra.Describe)。値 = Scale × 形 (λ nm)。Kind: 0 RGB / 1 黒体 (A = T) / 2 輝線 (A = 中心, B = σ) / 3 表。</summary>
public struct GpuSpec
{
    public int Kind, Mode, TabOff, TabN;
    public float A, B, C, Scale;
}


/// <summary>カーネルに渡す光源・露出・リアルタイムの環境光。</summary>
public struct RtEnvData
{
    public ArrayView<GpuLight> Lights;
    public int LightCount;
    /// <summary>光プローブで求めた環境光の立方体 (18 個、設計 04 §4.4)。リアルタイムのみ。</summary>
    public ArrayView<float> Ambient;
    /// <summary>波長ごとの計算の表 (Spectra.DeviceTables)。光源のスペクトルの表もここ (Spectra.OffUser 以降)。</summary>
    public ArrayView<float> Spec;
    /// <summary>画面の値 = 放射輝度 × ExposureScale。</summary>
    public float ExposureScale;
}


/// <summary>交差の結果 (カメラ相対の世界座標)。</summary>
public struct RtHit
{
    public float T;
    public int Prim;
    /// <summary>形状の外向きの法線 (正規化済み)。</summary>
    public float Nx, Ny, Nz;
    /// <summary>当たった点と、当たった時点の光線の向き。</summary>
    public float Px, Py, Pz, Dx, Dy, Dz;
}


/// <summary>レイトレーサの GPU 側の共通の関数 (単精度)。リアルタイム・パストレース・検証から使う。</summary>
public static partial class RtDev
{
    public static float Clamp01(float x) => x < 0 ? 0 : x > 1 ? 1 : x;

    public static GpuLight ToGpu(RenderLight l, Vec3d camera, List<float>? tables = null)   // keep-float
    {
        var p = l.Position - camera;
        var g = new GpuLight
        {
            Kind = (int)l.Kind,
            Px = (float)p.X, Py = (float)p.Y, Pz = (float)p.Z,
            Dx = (float)l.Direction.X, Dy = (float)l.Direction.Y, Dz = (float)l.Direction.Z,
            Radius = (float)l.Radius,
            CosInner = (float)Math.Cos(Math.Min(l.InnerAngleDeg, l.OuterAngleDeg) * Math.PI / 180),
            CosOuter = (float)Math.Cos(l.OuterAngleDeg * Math.PI / 180),
        };
        double k = l.Kind switch
        {
            LightKind.Directional => l.Irradiance,
            LightKind.Point or LightKind.Spot => l.Power / (4 * Math.PI),
            _ => l.Radiance * Math.PI * l.Radius * l.Radius,   // 球の面光源を遠くから見た放射強度
        };
        g.R = (float)(l.Color.X * k); g.G = (float)(l.Color.Y * k); g.B = (float)(l.Color.Z * k);
        var sd = Spectra.Describe(l.Spec ?? SpectrumSpec.White, k, tables);
        g.S = new GpuSpec { Kind = sd.Kind, Mode = sd.Mode, TabOff = Spectra.OffUser + sd.TabOff, TabN = sd.TabN, A = (float)sd.A, B = (float)sd.B, C = (float)sd.C, Scale = (float)sd.Scale };
        if (l.Kind == LightKind.Directional)
        {
            // 太陽の円盤: 放射照度 E を角半径 θ の円盤に配った放射輝度 E / (π θ²)
            double th = Math.Max(l.AngularRadiusDeg, 1e-3) * Math.PI / 180;
            g.SunRadiance = (float)(1.0 / (Math.PI * th * th));
            g.CosSun = (float)Math.Cos(th);
        }
        return g;
    }

    /// <summary>1 つの形状と光線 (カメラ相対の o, 正規化した d) の交差。法線は世界の外向き (未正規化)。</summary>
    public static PrimHit HitPrim(in RtPrim rp, RtSceneData sc, float ox0, float oy0, float oz0, float dx, float dy, float dz, float tMax)
    {
        var q = rp.G;
        float rx = ox0 - q.Cx, ry = oy0 - q.Cy, rz = oz0 - q.Cz;
        float ox = (q.M00 * rx + q.M01 * ry + q.M02 * rz) * q.Isx;
        float oy = (q.M10 * rx + q.M11 * ry + q.M12 * rz) * q.Isy;
        float oz = (q.M20 * rx + q.M21 * ry + q.M22 * rz) * q.Isz;
        float ldx = (q.M00 * dx + q.M01 * dy + q.M02 * dz) * q.Isx;
        float ldy = (q.M10 * dx + q.M11 * dy + q.M12 * dz) * q.Isy;
        float ldz = (q.M20 * dx + q.M21 * dy + q.M22 * dz) * q.Isz;
        PrimHit hh;
        if (q.Kind == 0) hh = PreviewShapes.Sphere(ox, oy, oz, ldx, ldy, ldz, q.Radius);
        else if (q.Kind == 1) hh = PreviewShapes.Box(ox, oy, oz, ldx, ldy, ldz, q.Hx, q.Hy, q.Hz);
        else if (q.Kind == 2) hh = PreviewShapes.Cylinder(ox, oy, oz, ldx, ldy, ldz, q.Radius, q.HalfHeight, false);
        else if (q.Kind == 3) hh = PreviewShapes.Cylinder(ox, oy, oz, ldx, ldy, ldz, q.Radius, q.HalfHeight, true);
        else if (q.Kind == 4) hh = PreviewShapes.Plane(oy, ldy);
        else hh = HitMesh(rp.BlasRoot, sc, ox, oy, oz, ldx, ldy, ldz, tMax);
        if (hh.T >= tMax) return PrimHit.Miss;
        // 法線を世界へ: R (n / s)、R の列 = M の行
        float vx = hh.Nx * q.Isx, vy = hh.Ny * q.Isy, vz = hh.Nz * q.Isz;
        var res = new PrimHit
        {
            T = hh.T,
            Nx = q.M00 * vx + q.M10 * vy + q.M20 * vz,
            Ny = q.M01 * vx + q.M11 * vy + q.M21 * vz,
            Nz = q.M02 * vx + q.M12 * vy + q.M22 * vz,
        };
        // 表のみの面を裏から見たら透明 (設計 04 §4.2)
        if ((rp.Flags & RtPrimFlags.CullBack) != 0 && res.Nx * dx + res.Ny * dy + res.Nz * dz > 0) return PrimHit.Miss;
        return res;
    }

    /// <summary>
    /// 発光の模様の色 (倍率、RGB)。光らない側・面なら false。(px,py,pz) は当たった点 (カメラ相対)、d は光線の向き、front は表から当たったか。
    /// 無限遠の物体は光線の向きで模様を引き、表裏を問わない (設計 04 §4.2, §4.3)。
    /// </summary>
    public static bool PatternRgb(in RtPrim m, RtSceneData sc, float px, float py, float pz, float dx, float dy, float dz, bool front,
        out float pr, out float pg, out float pb)
    {
        pr = pg = pb = 0;
        bool inf = (m.Flags & RtPrimFlags.AtInfinity) != 0;
        if (!inf && (m.Flags & (front ? RtPrimFlags.EmitFront : RtPrimFlags.EmitBack)) == 0) return false;
        if (inf && (m.Flags & (RtPrimFlags.EmitFront | RtPrimFlags.EmitBack)) == 0) return false;
        if (m.EmitPattern == 0) { pr = pg = pb = 1f; return true; }
        // 物体の中心から見た方向を局所座標へ
        var q = m.G;
        float wx = inf ? dx : px - q.Cx, wy = inf ? dy : py - q.Cy, wz = inf ? dz : pz - q.Cz;
        float lx = q.M00 * wx + q.M01 * wy + q.M02 * wz;
        float ly = q.M10 * wx + q.M11 * wy + q.M12 * wz;
        float lz = q.M20 * wx + q.M21 * wy + q.M22 * wz;
        float l = MathF.Sqrt(lx * lx + ly * ly + lz * lz);
        if (!(l > 0)) return false;
        lx /= l; ly /= l; lz /= l;
        if (m.EmitPattern == 1) { SkyK.Stars(lx, ly, lz, out pr, out pg, out pb); return true; }
        if (m.ImgW <= 0) return false;
        var sky = new GpuSky { Kind = 2, Scale = 1f, ImageWidth = m.ImgW, ImageHeight = m.ImgH };
        SkyK.Image(sky, sc.Images.SubView(m.ImgOff, (long)m.ImgW * m.ImgH * 3), lx, ly, lz, out pr, out pg, out pb);
        return true;
    }

    /// <summary>物体の表面の発光 (リニア sRGB の放射輝度、リアルタイム用)。</summary>
    public static void EmitRadiance(in RtPrim m, RtSceneData sc, float px, float py, float pz, float dx, float dy, float dz, bool front,
        out float r, out float g, out float b)
    {
        r = g = b = 0;
        if (!PatternRgb(m, sc, px, py, pz, dx, dy, dz, front, out float pr, out float pg, out float pb)) return;
        r = pr * m.Er; g = pg * m.Eg; b = pb * m.Eb;
    }

    /// <summary>
    /// 物体の表面の発光を 3 つの波長で (パストレース用、設計 04 §10.2)。模様は RGB の指定なら色ごと基底で波長に直し、
    /// それ以外のスペクトルでは模様の明るさだけを掛ける (近似)。
    /// </summary>
    public static void EmitSpectral(in RtPrim m, RtSceneData sc, RtEnvData env, float px, float py, float pz, float dx, float dy, float dz, bool front,
        float l0, float l1, float l2, out float e0, out float e1, out float e2)
    {
        e0 = e1 = e2 = 0;
        if (m.ES.Scale == 0) return;
        if (!PatternRgb(m, sc, px, py, pz, dx, dy, dz, front, out float pr, out float pg, out float pb)) return;
        if (m.EmitPattern == 0)
        {
            e0 = SpecAt(m.ES, env.Spec, sc.Tables, l0); e1 = SpecAt(m.ES, env.Spec, sc.Tables, l1); e2 = SpecAt(m.ES, env.Spec, sc.Tables, l2);
        }
        else if (m.ES.Kind == 0)
        {
            float cr = pr * m.Er, cg = pg * m.Eg, cb = pb * m.Eb;
            e0 = PatternAt(env.Spec, cr, cg, cb, l0); e1 = PatternAt(env.Spec, cr, cg, cb, l1); e2 = PatternAt(env.Spec, cr, cg, cb, l2);
        }
        else
        {
            float lum = 0.2126f * pr + 0.7152f * pg + 0.0722f * pb;
            e0 = lum * SpecAt(m.ES, env.Spec, sc.Tables, l0); e1 = lum * SpecAt(m.ES, env.Spec, sc.Tables, l1); e2 = lum * SpecAt(m.ES, env.Spec, sc.Tables, l2);
        }
    }

    // ---------------- 波長 (設計 04 §10) ----------------

    /// <summary>5nm の表 (380〜780nm) を線形補間。範囲外 0。</summary>
    public static float Tab5(ArrayView<float> t, int off, float nm)
    {
        float f = (nm - 380f) / 5f;
        if (!(f >= 0f && f <= 80f)) return 0f;
        int i = (int)f;
        if (i > 79) i = 79;
        float a = f - i;
        return t[off + i] * (1f - a) + t[off + i + 1] * a;
    }

    public static float SigmoidF(float z) => 0.5f + z / (2f * MathF.Sqrt(1f + z * z));

    /// <summary>反射スペクトル (Spectra.Refl と同じ式)。</summary>
    public static float ReflAt(float a, float b, float c, int mode, float nm)
    {
        if (mode == 1) return c;
        float x = (nm - 580f) / 200f;
        return SigmoidF(a * x * x + b * x + c);
    }

    /// <summary>スペクトルの値 (Spectra.Eval と同じ式)。user は表の置き場。</summary>
    public static float SpecAt(in GpuSpec s, ArrayView<float> spec, ArrayView<float> user, float nm)
    {
        if (s.Scale == 0 || !(nm > 0)) return 0f;
        if (s.Kind == 0) return s.Scale * Tab5(spec, Spectra.OffD65, nm) * ReflAt(s.A, s.B, s.C, s.Mode, nm);
        if (s.Kind == 1)
        {
            float n2 = nm * nm;
            float e = MathF.Exp(1.4387769e7f / (nm * s.A)) - 1f;
            return s.Scale / (n2 * n2 * nm * e);
        }
        if (s.Kind == 2)
        {
            float d = nm - s.A;
            return s.Scale * MathF.Exp(-d * d / (2f * s.B * s.B));
        }
        if (s.TabN < 2 || nm < user[s.TabOff] || nm > user[s.TabOff + 2 * (s.TabN - 1)]) return 0f;
        for (int i = 1; i < s.TabN; i++)
        {
            float li = user[s.TabOff + 2 * i];
            if (nm <= li)
            {
                float lp = user[s.TabOff + 2 * i - 2], vp = user[s.TabOff + 2 * i - 1], vi = user[s.TabOff + 2 * i + 1];
                float w = li - lp;
                return s.Scale * (w > 0 ? vp + (vi - vp) * (nm - lp) / w : vi);
            }
        }
        return 0f;
    }

    /// <summary>模様の RGB を波長の値にする (Spectra.PatternAt と同じ)。</summary>
    public static float PatternAt(ArrayView<float> spec, float r, float g, float b, float nm) =>
        MathF.Max(0f, r * Tab5(spec, Spectra.OffBasis, nm) + g * Tab5(spec, Spectra.OffBasis + 81, nm) + b * Tab5(spec, Spectra.OffBasis + 162, nm));

    /// <summary>波長を選ぶ (5nm の区間ごとに一定の確率密度。累積の表を二分探索)。pdf は 1/nm。</summary>
    public static float SampleLambda(ArrayView<float> spec, float u, out float pdf)
    {
        int lo = 0, hi = 80;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) / 2;
            if (spec[Spectra.OffCdf + mid] <= u) lo = mid; else hi = mid;
        }
        float c0 = spec[Spectra.OffCdf + lo], c1 = spec[Spectra.OffCdf + lo + 1];
        pdf = spec[Spectra.OffPdf + lo];
        float f = c1 > c0 ? (u - c0) / (c1 - c0) : 0.5f;
        return 380f + 5f * (lo + Clamp01(f));
    }

    public static bool SlabF(float minX, float minY, float minZ, float maxX, float maxY, float maxZ,
        float ox, float oy, float oz, float ix, float iy, float iz, float tMax)
    {
        float t0 = 0, t1 = tMax;
        float a = (minX - ox) * ix, b = (maxX - ox) * ix;
        t0 = MathF.Max(t0, MathF.Min(a, b)); t1 = MathF.Min(t1, MathF.Max(a, b));
        a = (minY - oy) * iy; b = (maxY - oy) * iy;
        t0 = MathF.Max(t0, MathF.Min(a, b)); t1 = MathF.Min(t1, MathF.Max(a, b));
        a = (minZ - oz) * iz; b = (maxZ - oz) * iz;
        t0 = MathF.Max(t0, MathF.Min(a, b)); t1 = MathF.Min(t1, MathF.Max(a, b));
        return t0 <= t1;
    }

    public static PrimHit HitMesh(int root, RtSceneData sc, float ox, float oy, float oz, float dx, float dy, float dz, float tMax)
    {
        var best = PrimHit.Miss;
        best.T = tMax;
        float ix = 1f / dx, iy = 1f / dy, iz = 1f / dz;
        var stack = LocalMemory.Allocate1D<int>(64);
        int sp = 0;
        stack[sp++] = root;
        while (sp > 0)
        {
            var nd = sc.Blas[stack[--sp]];
            if (!SlabF(nd.MinX, nd.MinY, nd.MinZ, nd.MaxX, nd.MaxY, nd.MaxZ, ox, oy, oz, ix, iy, iz, best.T)) continue;
            if (nd.Count > 0)
            {
                for (int k = 0; k < nd.Count; k++)
                {
                    int b0 = (nd.First + k) * 9;
                    var th = PreviewShapes.Triangle(ox, oy, oz, dx, dy, dz,
                        sc.Tris[b0], sc.Tris[b0 + 1], sc.Tris[b0 + 2], sc.Tris[b0 + 3], sc.Tris[b0 + 4], sc.Tris[b0 + 5], sc.Tris[b0 + 6], sc.Tris[b0 + 7], sc.Tris[b0 + 8]);
                    if (th.T < best.T) best = th;
                }
                continue;
            }
            if (sp < 63) { stack[sp++] = nd.Left; stack[sp++] = nd.Right; }
        }
        return best.T < tMax ? best : PrimHit.Miss;
    }

    /// <summary>直線の 1 区間 (0 &lt; t &lt; tMax) で最も近い形状。同じ t なら番号の小さい方 (決定的)。</summary>
    public static RtHit ClosestInSegment(RtSceneData sc, float ox, float oy, float oz, float dx, float dy, float dz, float tMax)
    {
        var hit = new RtHit { T = tMax, Prim = -1 };
        for (int k = 0; k < sc.PlaneCount; k++)
        {
            int pi = sc.Planes[k];
            var h = HitPrim(sc.Prims[pi], sc, ox, oy, oz, dx, dy, dz, hit.T * 1.0000001f + 1e-30f);
            Take(ref hit, h, pi);
        }
        if (sc.TlasCount > 0)
        {
            float ix = 1f / dx, iy = 1f / dy, iz = 1f / dz;
            var stack = LocalMemory.Allocate1D<int>(64);
            int sp = 0;
            stack[sp++] = 0;
            int n = sc.TlasCount;
            while (sp > 0)
            {
                int node = stack[--sp];
                var nd = sc.Tlas[node];
                if (!SlabF(nd.MinX, nd.MinY, nd.MinZ, nd.MaxX, nd.MaxY, nd.MaxZ, ox, oy, oz, ix, iy, iz, hit.T)) continue;
                if (node >= n - 1)
                {
                    int pi = sc.TlasItems[node - (n - 1)];
                    var h = HitPrim(sc.Prims[pi], sc, ox, oy, oz, dx, dy, dz, hit.T * 1.0000001f + 1e-30f);
                    Take(ref hit, h, pi);
                    continue;
                }
                if (sp < 63) { stack[sp++] = nd.Left; stack[sp++] = nd.Right; }
            }
        }
        if (hit.Prim >= 0)
        {
            float l = MathF.Sqrt(hit.Nx * hit.Nx + hit.Ny * hit.Ny + hit.Nz * hit.Nz);
            if (l > 0) { hit.Nx /= l; hit.Ny /= l; hit.Nz /= l; }
            hit.Px = ox + hit.T * dx; hit.Py = oy + hit.T * dy; hit.Pz = oz + hit.T * dz;
            hit.Dx = dx; hit.Dy = dy; hit.Dz = dz;
        }
        return hit;
    }

    public static void Take(ref RtHit hit, PrimHit h, int pi)
    {
        if (h.T < hit.T || (h.T == hit.T && hit.Prim >= 0 && pi < hit.Prim))
        {
            hit.T = h.T; hit.Prim = pi; hit.Nx = h.Nx; hit.Ny = h.Ny; hit.Nz = h.Nz;
        }
    }

    /// <summary>光線を伝搬器の区間ごとに追い、最初に当たった形状を返す。T は全区間の合計の長さ。</summary>
    public static RtHit Trace<TProp>(TProp prop, RtSceneData sc, float ox, float oy, float oz, float dx, float dy, float dz, float tMax)
        where TProp : struct, IRayPropagator<float>
    {
        var ray = new RayState<float> { Ox = ox, Oy = oy, Oz = oz, Dx = dx, Dy = dy, Dz = dz, EnergyRatio = 1f };
        float traveled = 0;
        var miss = new RtHit { T = float.PositiveInfinity, Prim = -1, Dx = dx, Dy = dy, Dz = dz };
        for (int guard = 0; guard < 4096; guard++)
        {
            if (!prop.NextSegment(ref ray, out var seg)) return miss;
            float limit = MathF.Min(seg.Length, tMax - traveled);
            var h = ClosestInSegment(sc, seg.Ox, seg.Oy, seg.Oz, seg.Dx, seg.Dy, seg.Dz, limit);
            if (h.Prim >= 0) { h.T += traveled; return h; }
            traveled += seg.Length;
            prop.EndSegment(ref ray, seg);
            miss.Dx = ray.Dx; miss.Dy = ray.Dy; miss.Dz = ray.Dz;
            if (traveled >= tMax) return miss;
        }
        return miss;
    }

    /// <summary>自分自身に当たらないよう、面から少し離す量 (カメラからの距離に比例)。</summary>
    public static float Offset(float px, float py, float pz) =>
        1e-4f * (1f + MathF.Max(MathF.Abs(px), MathF.Max(MathF.Abs(py), MathF.Abs(pz))));

    /// <summary>屈折 (スネルの法則)。全反射なら false。n は入射側を向いた法線、eta = n1/n2。</summary>
    public static bool Refract(float dx, float dy, float dz, float nx, float ny, float nz, float eta, out float tx, out float ty, out float tz)
    {
        float cosi = -(dx * nx + dy * ny + dz * nz);
        float k = 1f - eta * eta * (1f - cosi * cosi);
        if (k < 0) { tx = ty = tz = 0; return false; }
        float a = eta * cosi - MathF.Sqrt(k);
        tx = eta * dx + a * nx; ty = eta * dy + a * ny; tz = eta * dz + a * nz;
        float l = MathF.Sqrt(tx * tx + ty * ty + tz * tz);
        tx /= l; ty /= l; tz /= l;
        return true;
    }

    /// <summary>フレネル反射率 (誘電体、偏光なしの厳密式)。</summary>
    public static float Fresnel(float cosi, float eta)
    {
        float sin2t = eta * eta * (1f - cosi * cosi);
        if (sin2t >= 1f) return 1f;
        float cost = MathF.Sqrt(1f - sin2t);
        float rs = (eta * cosi - cost) / (eta * cosi + cost);
        float rp = (cosi - eta * cost) / (cosi + eta * cost);
        return 0.5f * (rs * rs + rp * rp);
    }

    /// <summary>何にも当たらなかった光線の放射輝度を 3 つの波長で (パストレース用。EscapeRadiance と同じ規則)。</summary>
    public static void EscapeSpectral(RtEnvData env, RtSceneData sc, float dx, float dy, float dz, bool showSun, float l0, float l1, float l2,
        out float e0, out float e1, out float e2)
    {
        e0 = e1 = e2 = 0;
        for (int k = 0; k < sc.InfiniteCount; k++)
        {
            EmitSpectral(sc.Prims[sc.Infinite[k]], sc, env, 0, 0, 0, dx, dy, dz, false, l0, l1, l2, out float a0, out float a1, out float a2);
            e0 += a0; e1 += a1; e2 += a2;
        }
        if (!showSun) return;
        for (int i = 0; i < env.LightCount; i++)
        {
            var l = env.Lights[i];
            if (l.Kind != 0) continue;
            if (-(dx * l.Dx + dy * l.Dy + dz * l.Dz) >= l.CosSun)
            {
                e0 += l.SunRadiance * SpecAt(l.S, env.Spec, env.Spec, l0);
                e1 += l.SunRadiance * SpecAt(l.S, env.Spec, env.Spec, l1);
                e2 += l.SunRadiance * SpecAt(l.S, env.Spec, env.Spec, l2);
            }
        }
    }

    /// <summary>
    /// 何にも当たらなかった光線の放射輝度: 無限遠の物体 (天球など) の発光の和。何もなければ 0 (設計 04 §4.1)。
    /// showSun なら、直接見た平行光源を太陽の円盤として足す (平行光源は無限遠の物体より手前にある)。
    /// </summary>
    public static void EscapeRadiance(RtEnvData env, RtSceneData sc, float dx, float dy, float dz, bool showSun, out float r, out float g, out float b)
    {
        r = g = b = 0;
        for (int k = 0; k < sc.InfiniteCount; k++)
        {
            EmitRadiance(sc.Prims[sc.Infinite[k]], sc, 0, 0, 0, dx, dy, dz, false, out float er, out float eg, out float eb);
            r += er; g += eg; b += eb;
        }
        if (!showSun) return;
        for (int i = 0; i < env.LightCount; i++)
        {
            var l = env.Lights[i];
            if (l.Kind != 0) continue;
            if (-(dx * l.Dx + dy * l.Dy + dz * l.Dz) >= l.CosSun)
            {
                r += l.R * l.SunRadiance; g += l.G * l.SunRadiance; b += l.B * l.SunRadiance;
            }
        }
    }

    /// <summary>GGX の法線分布 D と Smith の遮蔽 G (Schlick 近似) の積を 4 (n·l)(n·v) で割ったもの。</summary>
    public static float GgxSpec(float nh, float nl, float nv, float rough)
    {
        float a = MathF.Max(rough * rough, 0.002f);
        float a2 = a * a;
        float d = nh * nh * (a2 - 1f) + 1f;
        float D = a2 / (MathF.PI * d * d);
        float k = a * 0.5f;
        float G = nl / (nl * (1f - k) + k) * (nv / (nv * (1f - k) + k));
        return D * G / MathF.Max(4f * nl * nv, 1e-6f);
    }

    public static float Schlick(float f0, float c)
    {
        float m = 1f - Clamp01(c);
        float m2 = m * m;
        return f0 + (1f - f0) * m2 * m2 * m;
    }

}
