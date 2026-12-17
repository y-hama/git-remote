using Env3D.Core.Mathematics;
using ILGPU;

namespace Env3D.Rendering;

/// <summary>パストレースのカメラ (カメラ中心座標、向きと画角)。単精度・倍精度の両方を作る。</summary>
public struct RtCamera
{
    public float Rx, Ry, Rz, Ux, Uy, Uz, Fx, Fy, Fz;
    public float TanHalf, Aspect;
    public int Width, Height;
    /// <summary>画面の一部 (タイル) だけを描くときの左上の位置と全体の大きさ。タイルでなければ 0 と Width/Height。</summary>
    public int OffsetX, OffsetY, FullWidth, FullHeight;

    public static RtCamera From(in RenderRequest req)
    {
        var c = req.Camera;
        Vec3d r = c.Right, u = c.Up, f = c.Forward;
        return new RtCamera
        {
            Rx = (float)r.X, Ry = (float)r.Y, Rz = (float)r.Z,
            Ux = (float)u.X, Uy = (float)u.Y, Uz = (float)u.Z,
            Fx = (float)f.X, Fy = (float)f.Y, Fz = (float)f.Z,
            TanHalf = (float)Math.Tan(c.FovYDeg * Math.PI / 360.0),
            Aspect = (float)((double)req.Width / req.Height),
            Width = req.Width, Height = req.Height, FullWidth = req.Width, FullHeight = req.Height,
        };
    }
}

/// <summary>
/// パストレース (設計 04 §1 の「静止時」)。間接光・柔らかい影・粗い面の反射を、画素ごとの標本を足し合わせて求める。
/// 乱数は (画素, 標本の番号, 次元) のハッシュで決めるので、同じ標本数なら結果は決定的。
/// 光源 (平行・点・スポット・球) は形を持たないので、拡散・粗い鏡面の点で光源を直接標本化 (NEE) して数える。
/// 鏡のような面 (粗さ 0.01 未満) とガラスは鏡面の向きだけを追い、その先で見えた太陽の円盤を数える (二重に数えない)。
/// 近似の扱い: ガラスの粗さは無視する (滑らかな屈折)。GGX は単散乱 (粗い面で数 % 暗くなる)。
/// </summary>
public static partial class RtDev
{
    /// <summary>1 次元の乱数 [0, 1)。(画素, 標本, 次元) から決まる。</summary>
    public static float Rnd(uint pixel, uint sample, uint dim)
    {
        uint x = pixel * 0x9E3779B1u ^ (sample + 0x7F4A7C15u) * 0x85EBCA77u ^ (dim + 1u) * 0xC2B2AE3Du;
        x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; x ^= x >> 16;
        return (x >> 8) * (1f / 16777216f);
    }

    /// <summary>法線 n の周りの正規直交基底 (Duff ほか 2017)。</summary>
    public static void Basis(float nx, float ny, float nz, out float tx, out float ty, out float tz, out float bx, out float by, out float bz)
    {
        float sign = nz >= 0 ? 1f : -1f;
        float a = -1f / (sign + nz);
        float b = nx * ny * a;
        tx = 1f + sign * nx * nx * a; ty = sign * b; tz = -sign * nx;
        bx = b; by = sign + ny * ny * a; bz = -ny;
    }

    /// <summary>Smith の遮蔽 G1 (GGX)。c は法線との余弦。</summary>
    public static float SmithG1(float c, float a)
    {
        float c2 = c * c;
        return 2f * c / (c + MathF.Sqrt(a * a + (1f - a * a) * c2));
    }

    /// <summary>可視法線分布 (VNDF) から微小面の法線を選ぶ (Heitz 2018)。v は局所座標 (z が法線)。</summary>
    public static void SampleVndf(float vx, float vy, float vz, float a, float u1, float u2, out float hx, out float hy, out float hz)
    {
        float Vx = a * vx, Vy = a * vy, Vz = vz;
        float l = MathF.Sqrt(Vx * Vx + Vy * Vy + Vz * Vz);
        Vx /= l; Vy /= l; Vz /= l;
        float lensq = Vx * Vx + Vy * Vy;
        float T1x, T1y, T1z;
        if (lensq > 0) { float il = 1f / MathF.Sqrt(lensq); T1x = -Vy * il; T1y = Vx * il; T1z = 0; }
        else { T1x = 1; T1y = 0; T1z = 0; }
        float T2x = Vy * T1z - Vz * T1y, T2y = Vz * T1x - Vx * T1z, T2z = Vx * T1y - Vy * T1x;
        float r = MathF.Sqrt(u1);
        float phi = 2f * MathF.PI * u2;
        float t1 = r * MathF.Cos(phi), t2 = r * MathF.Sin(phi);
        float s = 0.5f * (1f + Vz);
        t2 = (1f - s) * MathF.Sqrt(MathF.Max(0f, 1f - t1 * t1)) + s * t2;
        float t3 = MathF.Sqrt(MathF.Max(0f, 1f - t1 * t1 - t2 * t2));
        float Nx = t1 * T1x + t2 * T2x + t3 * Vx, Ny = t1 * T1y + t2 * T2y + t3 * Vy, Nz = t1 * T1z + t2 * T2z + t3 * Vz;
        hx = a * Nx; hy = a * Ny; hz = MathF.Max(1e-6f, Nz);
        float hl = MathF.Sqrt(hx * hx + hy * hy + hz * hz);
        hx /= hl; hy /= hl; hz /= hl;
    }

    /// <summary>
    /// 光源を 1 つずつ標本化した直接光 (影あり)。BRDF は 拡散 (1-Fv)·色/π + GGX の鏡面。戻り値は放射輝度への寄与。
    /// 3 つの成分は波長 l0, l1, l2 での値 (色の成分も各波長の反射率)。
    /// </summary>
    public static void DirectLight<TProp>(TProp prop, RtSceneData sc, RtEnvData env, uint pix, uint smp, uint dimBase,
        float px, float py, float pz, float ox, float oy, float oz, float fx, float fy, float fz, float vx, float vy, float vz,
        float kdR, float kdG, float kdB, float f0r, float f0g, float f0b, float rough, float l0, float l1, float l2, out float r, out float g, out float b)
        where TProp : struct, IRayPropagator<float>
    {
        r = g = b = 0;
        float nv = MathF.Max(fx * vx + fy * vy + fz * vz, 1e-4f);
        for (int li = 0; li < env.LightCount; li++)
        {
            var l = env.Lights[li];
            uint d = dimBase + (uint)li * 2u;
            float u1 = Rnd(pix, smp, d), u2 = Rnd(pix, smp, d + 1u);
            float lx, ly, lz, er, eg, eb, dist;
            // 円錐の中の向き (軸 c、cosMax) を一様に選ぶ
            float cx, cy, cz, cosMax;
            if (l.Kind == 0)
            {
                cx = -l.Dx; cy = -l.Dy; cz = -l.Dz; cosMax = l.CosSun; dist = float.PositiveInfinity;
                er = SpecAt(l.S, env.Spec, env.Spec, l0); eg = SpecAt(l.S, env.Spec, env.Spec, l1); eb = SpecAt(l.S, env.Spec, env.Spec, l2);
            }
            else
            {
                cx = l.Px - px; cy = l.Py - py; cz = l.Pz - pz;
                float d2 = cx * cx + cy * cy + cz * cz;
                float dd = MathF.Sqrt(d2);
                if (dd <= l.Radius) continue;
                cx /= dd; cy /= dd; cz /= dd;
                float att = 1f / d2;
                if (l.Kind == 2)
                {
                    float c = -(cx * l.Dx + cy * l.Dy + cz * l.Dz);
                    float t = l.CosInner > l.CosOuter ? Clamp01((c - l.CosOuter) / (l.CosInner - l.CosOuter)) : (c >= l.CosOuter ? 1f : 0f);
                    att *= t * t * (3f - 2f * t);
                }
                // 半径のある光源: 見込む円錐の中で向きを選ぶ (放射強度 I を立体角 π R²/d² に配った近似で、遠方では点光源と一致)
                float sr = l.Radius / dd;
                cosMax = sr > 0 ? MathF.Sqrt(MathF.Max(0f, 1f - sr * sr)) : 1f;
                er = SpecAt(l.S, env.Spec, env.Spec, l0) * att; eg = SpecAt(l.S, env.Spec, env.Spec, l1) * att; eb = SpecAt(l.S, env.Spec, env.Spec, l2) * att;
                dist = dd - l.Radius;
            }
            if (cosMax < 1f)
            {
                float cosT = 1f - u1 * (1f - cosMax);
                float sinT = MathF.Sqrt(MathF.Max(0f, 1f - cosT * cosT));
                float ph = 2f * MathF.PI * u2;
                Basis(cx, cy, cz, out float tx, out float ty, out float tz, out float bx, out float by, out float bz);
                float a = sinT * MathF.Cos(ph), bb = sinT * MathF.Sin(ph);
                lx = cx * cosT + tx * a + bx * bb; ly = cy * cosT + ty * a + by * bb; lz = cz * cosT + tz * a + bz * bb;
            }
            else { lx = cx; ly = cy; lz = cz; }
            float nl = fx * lx + fy * ly + fz * lz;
            if (nl <= 0 || er + eg + eb <= 0) continue;
            var sh = Trace(prop, sc, ox, oy, oz, lx, ly, lz, dist * 0.9999f);
            if (sh.Prim >= 0) continue;
            float hx = lx + vx, hy = ly + vy, hz = lz + vz;
            float hl = MathF.Sqrt(hx * hx + hy * hy + hz * hz);
            float nh = hl > 0 ? MathF.Max(0f, (fx * hx + fy * hy + fz * hz) / hl) : 0f;
            float vh = hl > 0 ? MathF.Max(0f, (vx * hx + vy * hy + vz * hz) / hl) : 0f;
            float spec = rough >= 0.01f ? GgxSpec(nh, nl, nv, rough) : 0f;
            r += er * nl * (kdR / MathF.PI + spec * Schlick(f0r, vh));
            g += eg * nl * (kdG / MathF.PI + spec * Schlick(f0g, vh));
            b += eb * nl * (kdB / MathF.PI + spec * Schlick(f0b, vh));
        }
    }

    public static void PathKernel<TProp>(Index1D index, ArrayView<float> accum, RtCamera p, RtSettings set, RtSceneData sc, RtEnvData env, int sample)
        where TProp : struct, IRayPropagator<float>
    {
        var prop = default(TProp);
        int x = index % p.Width + p.OffsetX, y = index / p.Width + p.OffsetY;
        uint pix = (uint)(y * p.FullWidth + x), smp = (uint)sample;
        // 画素内の位置をずらして縁を滑らかにする
        float jx = Rnd(pix, smp, 0), jy = Rnd(pix, smp, 1);
        float sx = ((x + jx) / p.FullWidth * 2f - 1f) * p.TanHalf * p.Aspect;
        float sy = (1f - (y + jy) / p.FullHeight * 2f) * p.TanHalf;
        float dx = p.Fx + sx * p.Rx + sy * p.Ux, dy = p.Fy + sx * p.Ry + sy * p.Uy, dz = p.Fz + sx * p.Rz + sy * p.Uz;
        float inv = 1f / MathF.Sqrt(dx * dx + dy * dy + dz * dz);
        dx *= inv; dy *= inv; dz *= inv;
        // 波長: 3 つを等間隔にずらして選ぶ (hero wavelength 法)。以下の (r, g, b) は 3 つの波長での値として扱う
        float uL = Rnd(pix, smp, 1000u);
        float u1L = uL + 1f / 3f, u2L = uL + 2f / 3f;
        if (u1L >= 1f) u1L -= 1f;
        if (u2L >= 1f) u2L -= 1f;
        float l0 = SampleLambda(env.Spec, uL, out float p0), l1 = SampleLambda(env.Spec, u1L, out float p1), l2 = SampleLambda(env.Spec, u2L, out float p2);
        float ox = 0, oy = 0, oz = 0;
        float tr = 1, tg = 1, tb = 1;       // これまでの経路の重み
        float r = 0, g = 0, b = 0;
        bool sawSun = true;                 // 太陽の円盤を数えるか (直前が鏡面の向きだけを追った点なら true)
        bool diffuseBefore = false;         // 鏡面でない向きを選んだことがあるか (集光模様はフォトンで数える)
        float pX = 0, pY = 0, pZ = 0;       // フォトンで集めた集光模様 (XYZ)
        for (int bounce = 0; bounce <= set.MaxBounces; bounce++)
        {
            uint dim = 2u + (uint)bounce * 32u;
            var h = Trace(prop, sc, ox, oy, oz, dx, dy, dz, float.PositiveInfinity);
            if (h.Prim < 0)
            {
                EscapeSpectral(env, sc, h.Dx, h.Dy, h.Dz, sawSun && !(diffuseBefore && sc.CausticMode != 0), l0, l1, l2, out float kr, out float kg, out float kb);
                r += tr * kr; g += tg * kg; b += tb * kb;
                break;
            }
            var m = sc.Prims[h.Prim];
            float nx = h.Nx, ny = h.Ny, nz = h.Nz;
            bool entering = h.Dx * nx + h.Dy * ny + h.Dz * nz < 0;
            EmitSpectral(m, sc, env, h.Px, h.Py, h.Pz, h.Dx, h.Dy, h.Dz, entering, l0, l1, l2, out float emr, out float emg, out float emb);
            r += tr * emr; g += tg * emg; b += tb * emb;
            float fx = entering ? nx : -nx, fy = entering ? ny : -ny, fz = entering ? nz : -nz;
            float vx = -h.Dx, vy = -h.Dy, vz = -h.Dz;
            float cosv = MathF.Max(fx * vx + fy * vy + fz * vz, 1e-4f);
            float off = Offset(h.Px, h.Py, h.Pz);
            float ux = h.Px + fx * off, uy = h.Py + fy * off, uz = h.Pz + fz * off;
            float cr = ReflAt(m.RA, m.RB, m.RC, m.RMode, l0), cg = ReflAt(m.RA, m.RB, m.RC, m.RMode, l1), cb = ReflAt(m.RA, m.RB, m.RC, m.RMode, l2);
            float metal = Clamp01(m.Metallic), trans = Clamp01(m.Transmission) * (1f - metal);
            float rough = Clamp01(m.Roughness);
            float uLobe = Rnd(pix, smp, dim), u1 = Rnd(pix, smp, dim + 1), u2 = Rnd(pix, smp, dim + 2);

            if (uLobe < trans)
            {
                // ガラス: フレネルで反射か屈折を選ぶ (重みは 1、屈折は色を掛ける)
                float eta = entering ? 1f / m.Ior : m.Ior;
                float F = Fresnel(cosv, eta);
                if (u1 < F || !Refract(h.Dx, h.Dy, h.Dz, fx, fy, fz, eta, out float tx, out float ty, out float tz))
                {
                    dx = h.Dx + 2f * cosv * fx; dy = h.Dy + 2f * cosv * fy; dz = h.Dz + 2f * cosv * fz;
                    ox = ux; oy = uy; oz = uz;
                }
                else
                {
                    dx = tx; dy = ty; dz = tz;
                    ox = h.Px - fx * off; oy = h.Py - fy * off; oz = h.Pz - fz * off;
                    tr *= cr; tg *= cg; tb *= cb;
                }
                sawSun = true;
            }
            else
            {
                // 不透明: 誘電体は 拡散 + 鏡面 (F0 0.04)、金属は鏡面のみ (F0 = 色)
                float f0r = 0.04f + (cr - 0.04f) * metal, f0g = 0.04f + (cg - 0.04f) * metal, f0b = 0.04f + (cb - 0.04f) * metal;
                float fv = Schlick(0.04f, cosv);
                float kdR = (1f - metal) * (1f - fv) * cr, kdG = (1f - metal) * (1f - fv) * cg, kdB = (1f - metal) * (1f - fv) * cb;
                bool mirror = rough < 0.01f;
                // 拡散の後の光沢: 光源の鋭い映り込みはフォトンで数えるので、直接光は拡散だけ
                bool noSpecLight = mirror || (sc.CausticMode != 0 && diffuseBefore && rough < GlossyRough);
                // 直接光 (鏡の点では数えない: 鏡面の向きの先で太陽の円盤として数える)
                if (!mirror || metal < 1f)
                {
                    DirectLight(prop, sc, env, pix, smp, dim + 8u, h.Px, h.Py, h.Pz, ux, uy, uz, fx, fy, fz, vx, vy, vz,
                        kdR, kdG, kdB, noSpecLight ? 0f : f0r, noSpecLight ? 0f : f0g, noSpecLight ? 0f : f0b, rough, l0, l1, l2, out float lr, out float lg, out float lb);
                    r += tr * lr; g += tg * lg; b += tb * lb;
                    if (sc.CausticMode != 0)
                        GatherPhotons(sc, env, m, h.Px, h.Py, h.Pz, fx, fy, fz, vx, vy, vz, l0, tr, l1, tg, l2, tb, ref pX, ref pY, ref pZ);
                }
                // 次の向き: 鏡面の確率 ps (金属は 1、誘電体は Schlick(0.04, cosv))
                float ps = metal + (1f - metal) * fv;
                float uS = Rnd(pix, smp, dim + 3);
                if (uS < ps)
                {
                    float a = MathF.Max(rough * rough, 1e-4f);
                    Basis(fx, fy, fz, out float tx, out float ty, out float tz, out float bx, out float by, out float bz);
                    float lvx = vx * tx + vy * ty + vz * tz, lvy = vx * bx + vy * by + vz * bz, lvz = cosv;
                    float hx = 0, hy = 0, hz = 1;
                    if (!mirror) SampleVndf(lvx, lvy, lvz, a, u1, u2, out hx, out hy, out hz);
                    float vh = lvx * hx + lvy * hy + lvz * hz;
                    float llx = 2f * vh * hx - lvx, lly = 2f * vh * hy - lvy, llz = 2f * vh * hz - lvz;
                    if (llz <= 0) break;
                    dx = llx * tx + lly * bx + llz * fx; dy = llx * ty + lly * by + llz * fy; dz = llx * tz + lly * bz + llz * fz;
                    // 重み: 鏡面の BRDF (金属の割合は F0 = 色、残りは F0 = 0.04) を VNDF で選んだときの F·G2/G1 を、選ぶ確率 ps で割る
                    float gw = mirror ? 1f : SmithG1(llz, a);
                    float fd = (1f - metal) * Schlick(0.04f, vh);
                    tr *= gw * (metal * Schlick(cr, vh) + fd) / ps;
                    tg *= gw * (metal * Schlick(cg, vh) + fd) / ps;
                    tb *= gw * (metal * Schlick(cb, vh) + fd) / ps;
                    sawSun = mirror;
                    if (rough >= GlossyRough) diffuseBefore = true;
                }
                else
                {
                    // 拡散: 余弦に比例して選ぶ。重み = 色·(1-Fv)/(1-ps)
                    float rr = MathF.Sqrt(u1), ph = 2f * MathF.PI * u2;
                    float lx0 = rr * MathF.Cos(ph), ly0 = rr * MathF.Sin(ph), lz0 = MathF.Sqrt(MathF.Max(0f, 1f - u1));
                    Basis(fx, fy, fz, out float tx, out float ty, out float tz, out float bx, out float by, out float bz);
                    dx = lx0 * tx + ly0 * bx + lz0 * fx; dy = lx0 * ty + ly0 * by + lz0 * fy; dz = lx0 * tz + ly0 * bz + lz0 * fz;
                    float q = 1f - ps;
                    tr *= kdR / q; tg *= kdG / q; tb *= kdB / q;
                    sawSun = false;
                    diffuseBefore = true;
                }
                ox = ux; oy = uy; oz = uz;
            }
            // ロシアンルーレット (4 回目以降)
            if (bounce >= 3)
            {
                float pc = MathF.Min(0.95f, MathF.Max(tr, MathF.Max(tg, tb)));
                if (Rnd(pix, smp, dim + 30) >= pc) break;
                tr /= pc; tg /= pc; tb /= pc;
            }
        }
        if (!(r >= 0 && r < float.PositiveInfinity)) r = 0;
        if (!(g >= 0 && g < float.PositiveInfinity)) g = 0;
        if (!(b >= 0 && b < float.PositiveInfinity)) b = 0;
        // 3 つの波長の値 → XYZ (等色関数 / 確率密度 の平均) → リニア sRGB
        float w0 = r / (3f * p0), w1 = g / (3f * p1), w2 = b / (3f * p2);
        var t = env.Spec;
        float X = w0 * Tab5(t, Spectra.OffX, l0) + w1 * Tab5(t, Spectra.OffX, l1) + w2 * Tab5(t, Spectra.OffX, l2);
        float Y = w0 * Tab5(t, Spectra.OffY, l0) + w1 * Tab5(t, Spectra.OffY, l1) + w2 * Tab5(t, Spectra.OffY, l2);
        float Z = w0 * Tab5(t, Spectra.OffZ, l0) + w1 * Tab5(t, Spectra.OffZ, l1) + w2 * Tab5(t, Spectra.OffZ, l2);
        if (pX >= 0 && pX < float.PositiveInfinity && pY >= 0 && pY < float.PositiveInfinity && pZ >= 0 && pZ < float.PositiveInfinity)
        {
            X += pX; Y += pY; Z += pZ;
        }
        int mo = Spectra.OffMatrix;
        accum[index * 3] += t[mo] * X + t[mo + 1] * Y + t[mo + 2] * Z;
        accum[index * 3 + 1] += t[mo + 3] * X + t[mo + 4] * Y + t[mo + 5] * Z;
        accum[index * 3 + 2] += t[mo + 6] * X + t[mo + 7] * Y + t[mo + 8] * Z;
    }
}
