using ILGPU;

namespace Env3D.Rendering;

/// <summary>フォトンを放つ先 (光源 × 鏡・ガラスの物体の外接球、カメラ相対)。Cdf は選ぶ確率の累積、Prob はその確率。</summary>
public struct RtPhotonTarget
{
    public int Light;
    public float Cx, Cy, Cz, R, Prob, Cdf;
}

/// <summary>フォトンを放つときの設定。Map はマップの番号 (乱数を変える)。SceneRadius は太陽のフォトンを放つ位置の遠さ。</summary>
public struct RtPhotonSettings
{
    public int Count, TargetCount, Map;
    public float SceneRadius;
}

/// <summary>
/// 集光模様 (コースティクス) のフォトンマップ (設計 04 §7)。光源から鏡・ガラスへ向けて光を放ち、鏡面の向きだけを追って、
/// 最初に当たった鏡面でない面に記録する。パストレースは、鏡面でない向きを選んだ後に鏡面を経て太陽に届いた経路を数えず、
/// その代わりに鏡面でない点でフォトンを集める (太陽が小さく明るいので、経路だけで探すとまれに当たって点になる)。
/// 1 つのフォトン = 8 個の値 (位置 xyz, 進む向き xyz, 光束, 波長)。光束 0 は空き。
/// </summary>
public static partial class RtDev
{
    public const int PhotonStride = 8, PhotonSlots = 2;
    /// <summary>これより滑らかな面の鏡面反射 (光沢) は、太陽を鋭く映すのでフォトンで扱う (経路の側では光源を数えない)。</summary>
    public const float GlossyRough = 0.2f;

    /// <summary>軸 (cx, cy, cz) の円錐 (cosMax) の中で向きを一様に選ぶ。</summary>
    public static void ConeDir(float cx, float cy, float cz, float cosMax, float u1, float u2, out float dx, out float dy, out float dz)
    {
        if (cosMax >= 1f) { dx = cx; dy = cy; dz = cz; return; }
        float cosT = 1f - u1 * (1f - cosMax);
        float sinT = MathF.Sqrt(MathF.Max(0f, 1f - cosT * cosT));
        float ph = 2f * MathF.PI * u2;
        Basis(cx, cy, cz, out float tx, out float ty, out float tz, out float bx, out float by, out float bz);
        float a = sinT * MathF.Cos(ph), b = sinT * MathF.Sin(ph);
        dx = cx * cosT + tx * a + bx * b; dy = cy * cosT + ty * a + by * b; dz = cz * cosT + tz * a + bz * b;
    }

    /// <summary>フォトンを 1 つ放って追う (1 スレッド = 1 フォトン、記録は PhotonSlots 個まで)。</summary>
    public static void PhotonKernel<TProp>(Index1D index, ArrayView<float> outp, RtPhotonSettings ps, ArrayView<RtPhotonTarget> targets, RtSceneData sc, RtEnvData env)
        where TProp : struct, IRayPropagator<float>
    {
        var prop = default(TProp);
        int i = index;
        for (int s = 0; s < PhotonSlots; s++) outp[(i * PhotonSlots + s) * PhotonStride + 6] = 0f;
        uint pix = (uint)i, smp = (uint)ps.Map * 7919u + 104729u;
        float uT = (i + Rnd(pix, smp, 0)) / ps.Count;
        int k = 0;
        while (k < ps.TargetCount - 1 && targets[k].Cdf <= uT) k++;
        var tg = targets[k];
        var l = env.Lights[tg.Light];
        float lam = SampleLambda(env.Spec, Rnd(pix, smp, 1), out float pl);
        float flux = SpecAt(l.S, env.Spec, env.Spec, lam);
        float u1 = Rnd(pix, smp, 2), u2 = Rnd(pix, smp, 3), u3 = Rnd(pix, smp, 4), u4 = Rnd(pix, smp, 5);
        float ox, oy, oz, dx, dy, dz;
        if (l.Kind == 0)
        {
            // 太陽: 円盤の中で向きを選び、外接球を覆う円 (半径 R) の上の点を通るように遠くから放つ。光束 = 放射照度 × πR²
            ConeDir(l.Dx, l.Dy, l.Dz, l.CosSun, u1, u2, out dx, out dy, out dz);
            Basis(dx, dy, dz, out float tx, out float ty, out float tz, out float bx, out float by, out float bz);
            float rr = tg.R * MathF.Sqrt(u3), ph = 2f * MathF.PI * u4;
            float a = rr * MathF.Cos(ph), b = rr * MathF.Sin(ph);
            ox = tg.Cx + tx * a + bx * b - dx * ps.SceneRadius;
            oy = tg.Cy + ty * a + by * b - dy * ps.SceneRadius;
            oz = tg.Cz + tz * a + bz * b - dz * ps.SceneRadius;
            flux *= MathF.PI * tg.R * tg.R;
        }
        else
        {
            // 点・スポット・球: 外接球を見込む円錐の中で向きを選ぶ。光束 = 放射強度 × 立体角 × スポットの減衰
            float cx = tg.Cx - l.Px, cy = tg.Cy - l.Py, cz = tg.Cz - l.Pz;
            float dd = MathF.Sqrt(cx * cx + cy * cy + cz * cz);
            if (dd <= tg.R * 1.0001f) return;
            cx /= dd; cy /= dd; cz /= dd;
            float sr = tg.R / dd;
            float cosMax = MathF.Sqrt(MathF.Max(0f, 1f - sr * sr));
            ConeDir(cx, cy, cz, cosMax, u1, u2, out dx, out dy, out dz);
            float att = 1f;
            if (l.Kind == 2)
            {
                float c = dx * l.Dx + dy * l.Dy + dz * l.Dz;
                float t = l.CosInner > l.CosOuter ? Clamp01((c - l.CosOuter) / (l.CosInner - l.CosOuter)) : (c >= l.CosOuter ? 1f : 0f);
                att = t * t * (3f - 2f * t);
            }
            flux *= att * 2f * MathF.PI * (1f - cosMax);
            ox = l.Px; oy = l.Py; oz = l.Pz;
        }
        flux /= pl * ps.Count * tg.Prob;
        if (!(flux > 0)) return;
        int slot = 0;
        bool spec = false;
        for (int bounce = 0; bounce < 12; bounce++)
        {
            var h = Trace(prop, sc, ox, oy, oz, dx, dy, dz, float.PositiveInfinity);
            if (h.Prim < 0) return;
            var m = sc.Prims[h.Prim];
            bool entering = h.Dx * h.Nx + h.Dy * h.Ny + h.Dz * h.Nz < 0;
            float fx = entering ? h.Nx : -h.Nx, fy = entering ? h.Ny : -h.Ny, fz = entering ? h.Nz : -h.Nz;
            float cosv = MathF.Max(-(h.Dx * fx + h.Dy * fy + h.Dz * fz), 1e-4f);
            float off = Offset(h.Px, h.Py, h.Pz);
            float c = ReflAt(m.RA, m.RB, m.RC, m.RMode, lam);
            float metal = Clamp01(m.Metallic), trans = Clamp01(m.Transmission) * (1f - metal);
            float rough = Clamp01(m.Roughness);
            bool mirror = rough < 0.01f, glossy = rough < GlossyRough;
            // 鏡面・光沢を経てきたなら、拡散 (か粗い鏡面) の成分のある面に記録する
            if (spec && trans < 1f && !(glossy && metal >= 1f))
            {
                int o = (i * PhotonSlots + slot) * PhotonStride;
                outp[o] = h.Px; outp[o + 1] = h.Py; outp[o + 2] = h.Pz;
                outp[o + 3] = h.Dx; outp[o + 4] = h.Dy; outp[o + 5] = h.Dz;
                outp[o + 6] = flux; outp[o + 7] = lam;
                slot++;
                if (slot >= PhotonSlots) return;
            }
            uint dim = 10u + (uint)bounce * 4u;
            float uL = Rnd(pix, smp, dim), uF = Rnd(pix, smp, dim + 1);
            if (uL < trans)
            {
                float eta = entering ? 1f / m.Ior : m.Ior;
                float F = Fresnel(cosv, eta);
                if (uF < F || !Refract(h.Dx, h.Dy, h.Dz, fx, fy, fz, eta, out float tx, out float ty, out float tz))
                {
                    dx = h.Dx + 2f * cosv * fx; dy = h.Dy + 2f * cosv * fy; dz = h.Dz + 2f * cosv * fz;
                    ox = h.Px + fx * off; oy = h.Py + fy * off; oz = h.Pz + fz * off;
                }
                else
                {
                    dx = tx; dy = ty; dz = tz;
                    ox = h.Px - fx * off; oy = h.Py - fy * off; oz = h.Pz - fz * off;
                    flux *= c;
                }
            }
            else
            {
                // 不透明: 鏡・光沢の面で鏡面を選んだときだけ追う (パストレースと同じ確率と重み。GGX は向きを入れ替えても同じ)
                float fv = Schlick(0.04f, cosv);
                float psp = metal + (1f - metal) * fv;
                if (!glossy || Rnd(pix, smp, dim + 2) >= psp) return;
                float a = MathF.Max(rough * rough, 1e-4f);
                Basis(fx, fy, fz, out float tx, out float ty, out float tz, out float bx, out float by, out float bz);
                float vx = -h.Dx, vy = -h.Dy, vz = -h.Dz;
                float lvx = vx * tx + vy * ty + vz * tz, lvy = vx * bx + vy * by + vz * bz, lvz = cosv;
                float hx = 0, hy = 0, hz = 1;
                if (!mirror) SampleVndf(lvx, lvy, lvz, a, uL, uF, out hx, out hy, out hz);
                float vh = lvx * hx + lvy * hy + lvz * hz;
                float llx = 2f * vh * hx - lvx, lly = 2f * vh * hy - lvy, llz = 2f * vh * hz - lvz;
                if (llz <= 0) return;
                dx = llx * tx + lly * bx + llz * fx; dy = llx * ty + lly * by + llz * fy; dz = llx * tz + lly * bz + llz * fz;
                float gw = mirror ? 1f : SmithG1(llz, a);
                flux *= gw * (metal * Schlick(c, vh) + (1f - metal) * Schlick(0.04f, vh)) / psp;
                ox = h.Px + fx * off; oy = h.Py + fy * off; oz = h.Pz + fz * off;
            }
            spec = true;
            if (!(flux > 0)) return;
        }
    }

    /// <summary>フォトンの格子の番号 (ホスト側 PhotonMap.Build と同じ式)。</summary>
    public static int PhotonHash(int ix, int iy, int iz, int mask) =>
        (int)(((uint)ix * 73856093u ^ (uint)iy * 19349663u ^ (uint)iz * 83492791u) & (uint)mask);

    /// <summary>3 つの波長 (l, t) の組から波長 lam での値を線形補間 (範囲外は端の値)。</summary>
    public static float InterpLambda(float lam, float l0, float t0, float l1, float t1, float l2, float t2)
    {
        // 並べ替え
        if (l1 < l0) { float a = l0; l0 = l1; l1 = a; a = t0; t0 = t1; t1 = a; }
        if (l2 < l1) { float a = l1; l1 = l2; l2 = a; a = t1; t1 = t2; t2 = a; }
        if (l1 < l0) { float a = l0; l0 = l1; l1 = a; a = t0; t0 = t1; t1 = a; }
        if (lam <= l0) return t0;
        if (lam >= l2) return t2;
        if (lam <= l1) return l1 > l0 ? t0 + (t1 - t0) * (lam - l0) / (l1 - l0) : t1;
        return l2 > l1 ? t1 + (t2 - t1) * (lam - l1) / (l2 - l1) : t2;
    }

    /// <summary>
    /// 点 p (面の向き f、見る向き v) でフォトンを集め、集光模様の放射輝度を XYZ で足す (経路の重みは 3 つの波長から補間)。
    /// BRDF は拡散 + (粗い面なら) GGX の鏡面で、DirectLight と同じ。
    /// </summary>
    public static void GatherPhotons(RtSceneData sc, RtEnvData env, RtPrim m, float px, float py, float pz, float fx, float fy, float fz,
        float vx, float vy, float vz, float l0, float t0, float l1, float t1, float l2, float t2, ref float X, ref float Y, ref float Z)
    {
        float r = sc.PhotonRadius, r2 = r * r;
        int cx = (int)MathF.Floor(px / r), cy = (int)MathF.Floor(py / r), cz = (int)MathF.Floor(pz / r);
        float metal = Clamp01(m.Metallic), rough = Clamp01(m.Roughness);
        float nv = MathF.Max(fx * vx + fy * vy + fz * vz, 1e-4f);
        float fv = Schlick(0.04f, nv);
        float norm = 1f / (MathF.PI * r2);
        var t = env.Spec;
        for (int qz = cz - 1; qz <= cz + 1; qz++)
            for (int qy = cy - 1; qy <= cy + 1; qy++)
                for (int qx = cx - 1; qx <= cx + 1; qx++)
                {
                    int hh = PhotonHash(qx, qy, qz, sc.PhotonHashMask);
                    int a = sc.PhotonCells[hh], b = sc.PhotonCells[hh + 1];
                    for (int j = a; j < b; j++)
                    {
                        int o = j * PhotonStride;
                        float ppx = sc.Photons[o], ppy = sc.Photons[o + 1], ppz = sc.Photons[o + 2];
                        float ddx = ppx - px, ddy = ppy - py, ddz = ppz - pz;
                        float d2 = ddx * ddx + ddy * ddy + ddz * ddz;
                        if (d2 > r2) continue;
                        // 同じ番号に入った別の格子のフォトンは数えない (重複を防ぐ)
                        if ((int)MathF.Floor(ppx / r) != qx || (int)MathF.Floor(ppy / r) != qy || (int)MathF.Floor(ppz / r) != qz) continue;
                        // 面から離れたもの (別の面) は数えない
                        float dn = ddx * fx + ddy * fy + ddz * fz;
                        if (dn * dn > 0.04f * r2) continue;
                        float lx = -sc.Photons[o + 3], ly = -sc.Photons[o + 4], lz = -sc.Photons[o + 5];
                        float nl = lx * fx + ly * fy + lz * fz;
                        if (nl <= 0) continue;
                        float lam = sc.Photons[o + 7];
                        float c = ReflAt(m.RA, m.RB, m.RC, m.RMode, lam);
                        float f = (1f - metal) * (1f - fv) * c / MathF.PI;
                        if (rough >= GlossyRough)
                        {
                            float hx = lx + vx, hy = ly + vy, hz = lz + vz;
                            float hl = MathF.Sqrt(hx * hx + hy * hy + hz * hz);
                            float nh = hl > 0 ? MathF.Max(0f, (fx * hx + fy * hy + fz * hz) / hl) : 0f;
                            float vh = hl > 0 ? MathF.Max(0f, (vx * hx + vy * hy + vz * hz) / hl) : 0f;
                            f += GgxSpec(nh, nl, nv, rough) * Schlick(0.04f + (c - 0.04f) * metal, vh);
                        }
                        float w = f * sc.Photons[o + 6] * norm * InterpLambda(lam, l0, t0, l1, t1, l2, t2);
                        if (!(w > 0 && w < float.PositiveInfinity)) continue;
                        X += w * Tab5(t, Spectra.OffX, lam);
                        Y += w * Tab5(t, Spectra.OffY, lam);
                        Z += w * Tab5(t, Spectra.OffZ, lam);
                    }
                }
    }
}
