using ILGPU.Algorithms;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>
/// 回転するブラックホールのまわりの時空（Kerr 時空）と、カメラから出る光線の始め方。カーネルに渡す。長さは注視距離を1とし、G = c = 1 とする。
/// 光線は時間をさかのぼるので、時間の向きを逆にした時空（回転も逆になる）を、未来へ進む光として解く。
/// こうすると、地平面で特別な扱いが要らない（落ち込む向きの Kerr–Schild 座標）。
/// </summary>
public struct KerrData
{
    /// <summary>質量（長さの単位）。0 なら、ブラックホールは無い。</summary>
    public float Mass;
    /// <summary>時間を逆にした時空での、質量あたりの角運動量。実際の回転と符号が逆になる。</summary>
    public float Spin;
    /// <summary>ブラックホールの中心（カメラが原点）と、X・Y・Z 軸の向き。Z 軸が回転軸。</summary>
    public Float3 Center, AxisX, AxisY, AxisZ;
    /// <summary>地平面の半径。</summary>
    public float Horizon;
    /// <summary>カメラの位置と、止まっている観測者の見る向き d の光線の運動量 P0 + P1·d.X + P2·d.Y + P3·d.Z。ブラックホールの軸での成分。</summary>
    public Float3 Start, P0, P1, P2, P3;
    /// <summary>光線の、変わらないエネルギー（カメラの所で止まっている人が測る値を1とする）。</summary>
    public float Energy;
    /// <summary>降着円盤の内側と外側の半径。円盤が無ければ、外側を 0 とする。</summary>
    public float DiskInner, DiskOuter;
    /// <summary>円盤の温度の表の始めの番号と、色の表の始めの番号。円盤の明るさに掛ける値。</summary>
    public int DiskFirst, ShiftFirst;
    public float Exposure;
    /// <summary>円盤の光のずれの強さ、乱れの強さ、光学的な厚さ、模様が進んだ時間 [GM/c³]。</summary>
    public float DiskShift, DiskDetail, DiskDepth, Age;
    /// <summary>円盤の厚みの上限 [GM/c²]。0 なら、厚みの無い面として描く。</summary>
    public float DiskHeight;
    /// <summary>円盤の最も熱い所の温度。色の表の単位。</summary>
    public float DiskHot;
    /// <summary>1 なら、背景に星空を描く。</summary>
    public int Sky;
    /// <summary>これより内側へ入った光線は、もう外へ出ず、何にも当たらない。</summary>
    public float Lost;
    /// <summary>これより遠くへ離れていく光線は、もう戻らず、何にも当たらない。</summary>
    public float Far;
    /// <summary>物体がある半径の範囲。この外では、当たるかどうかを調べない。</summary>
    public float ShellInner, ShellOuter;
    /// <summary>電波を出す気体の格子。半径の向きの数が 0 なら、気体は無い。格子の値は、色の表の GasFirst から GasGlow.Parts 個ずつ並べる。</summary>
    public int GasRadial, GasPolar, GasFirst;
    /// <summary>1 なら、電波の強さの桁を色で表す。</summary>
    public int GasDigits;
    /// <summary>最も内側の格子の真ん中の ln r（重力半径を1とする）、隣の格子との差、外側の端の半径（注視距離を1とする）。</summary>
    public float GasLow, GasStep, GasOuter;

    /// <summary>ブラックホールの軸での成分に直す。</summary>
    public readonly Float3 ToHole(Float3 v) => new(Float3.Dot(AxisX, v), Float3.Dot(AxisY, v), Float3.Dot(AxisZ, v));
    public readonly Float3 FromHole(Float3 v) => AxisX * v.X + AxisY * v.Y + AxisZ * v.Z;
}

/// <summary>Kerr–Schild 座標での光線の位置、運動量、始めからの時間。</summary>
/// <remarks>
/// ILGPU 1.5.3 は、入れ子の順だけが違って中身の並びが同じ構造体（ここでは <see cref="Hit"/>）を取り違え、カーネルを作れない。
/// 半径も持たせて、並びを変えてある。変わり方（Rate）も同じ型で返す。
/// </remarks>
public readonly struct KerrRay(Float3 x, Float3 p, float time, float radius)
{
    public readonly Float3 X = x, P = p;
    public readonly float Time = time, Radius = radius;

    /// <summary>円盤の温度を、内側から外側まで対数の間隔で並べた表の大きさ。</summary>
    public const int DiskSize = 256;
    /// <summary>1本の光線を進める回数の上限。限界に近い速さで回る時、光子球のまわりを長く回る光線は 3000 回を超える。ここで打ち切ると影が大きくなる。</summary>
    public const int MostSteps = 4000;

    /// <summary>Boyer–Lindquist 座標の r。</summary>
    public static float RadiusAt(Float3 x, float a)
    {
        var (a2, b) = (a * a, x.LengthSquared() - a * a);
        var root = XMath.Sqrt(b * b + 4f * a2 * x.Z * x.Z);
        // b が負の時も桁落ちしない形にする。
        var squared = b >= 0f ? (b + root) * 0.5f : 2f * a2 * x.Z * x.Z / XMath.Max(root - b, 1e-30f);
        return XMath.Sqrt(squared);
    }

    /// <summary>計量を g = η + f l l と書いた時の f。止まっている人の時計の進みは √(1−f) 倍。</summary>
    public static float Depth(Float3 x, float r, KerrData hole)
    {
        var r2 = r * r;
        return 2f * hole.Mass * r2 * r / (r2 * r2 + hole.Spin * hole.Spin * x.Z * x.Z);
    }

    /// <summary>H = (−E² + p² − f S²) / 2 から求めた、位置、運動量、時間の変わり方。S = E + l·p。</summary>
    private static KerrRay Rate(Float3 x, Float3 p, KerrData hole)
    {
        var (a, m) = (hole.Spin, hole.Mass);
        var r = RadiusAt(x, a);
        var (r2, a2) = (r * r, a * a);
        var w = 1f / (r2 + a2);
        var q = 1f / (r2 * r2 + a2 * x.Z * x.Z);
        var f = 2f * m * r2 * r * q;
        var l = new Float3((r * x.X + a * x.Y) * w, (r * x.Y - a * x.X) * w, x.Z / r);
        var across = x.X * p.X + x.Y * p.Y;
        var s = hole.Energy + Float3.Dot(l, p);
        // r の勾配。(x² + y²)/(r² + a²) + z²/r² = 1 を微分したもの。
        var d = 1f / (r * ((x.X * x.X + x.Y * x.Y) * w * w + x.Z * x.Z / (r2 * r2)));
        var slope = new Float3(x.X * w * d, x.Y * w * d, x.Z / r2 * d);
        var depth = slope * (2f * m * r2 * (3f - 4f * r2 * r2 * q) * q);
        depth += new Float3(0f, 0f, -4f * m * r2 * r * a2 * x.Z * q * q);
        var turned = (r * x.X + a * x.Y) * p.X + (r * x.Y - a * x.X) * p.Y;
        var twist = new Float3((r * p.X - a * p.Y) * w, (a * p.X + r * p.Y) * w, p.Z / r) + slope * (across * w - 2f * r * turned * w * w - x.Z * p.Z / r2);
        return new(p - l * (f * s), depth * (0.5f * s * s) + twist * (f * s), hole.Energy + f * s, r);
    }

    /// <summary>4次の Runge–Kutta 法で step だけ進める。</summary>
    public static KerrRay Advanced(KerrRay ray, float step, KerrData hole)
    {
        var (x, p) = (ray.X, ray.P);
        var a = Rate(x, p, hole);
        var b = Rate(x + a.X * (step * 0.5f), p + a.P * (step * 0.5f), hole);
        var c = Rate(x + b.X * (step * 0.5f), p + b.P * (step * 0.5f), hole);
        var d = Rate(x + c.X * step, p + c.P * step, hole);
        var to = x + (a.X + (b.X + c.X) * 2f + d.X) * (step / 6f);
        return new(to, p + (a.P + (b.P + c.P) * 2f + d.P) * (step / 6f), ray.Time + (a.Time + (b.Time + c.Time) * 2f + d.Time) * (step / 6f), RadiusAt(to, hole.Spin));
    }

    /// <summary>位置の変わり方。</summary>
    public static Float3 Velocity(KerrRay ray, KerrData hole) => Rate(ray.X, ray.P, hole).X;

    /// <summary>Kerr–Schild 座標の時刻と、遠くで止まっている人の時刻の差。</summary>
    public static float Lag(float r, KerrData hole)
    {
        var (m, a) = (hole.Mass, hole.Spin);
        var root = XMath.Sqrt(XMath.Max(m * m - a * a, 1e-6f * m * m));
        var (outer, inner) = (m + root, m - root);
        return m / root * (outer * XMath.Log(XMath.Max(r - outer, 1e-6f * m) / m) - inner * XMath.Log(XMath.Max(r - inner, 1e-6f * m) / m));
    }

    /// <summary>次の1歩の長さ。曲がりは近くほど強いので、r に合わせて細かくする。</summary>
    public static float Step(float r, KerrData hole) => r * XMath.Min(0.3f, 0.1f + 0.004f * r / hole.Mass);

    /// <summary>
    /// Kerr–Schild 座標の位置を、遠くで止まっている人の時刻と角度に基づく位置（Boyer–Lindquist 座標を x + iy = √(r²+a²) sinθ e^{iφ} としたもの）に直す。
    /// 物体はこの座標に置く。
    /// </summary>
    public static Float3 ToWorld(Float3 x, float r, KerrData hole)
    {
        if (hole.Spin == 0f)
            return x;
        var turn = -Twist(r, hole.Spin, hole.Mass);
        var (sin, cos) = (XMath.Sin(turn), XMath.Cos(turn));
        return new(x.X * cos - x.Y * sin, x.X * sin + x.Y * cos, x.Z);
    }

    private static float Twist(float r, float a, float mass)
    {
        var root = XMath.Sqrt(XMath.Max(mass * mass - a * a, 1e-12f * mass * mass));
        var (outer, inner) = (mass + root, mass - root);
        return XMath.Atan2(a, r) + a / (2f * root) * XMath.Log(XMath.Max(r - outer, 1e-6f * mass) / XMath.Max(r - inner, 1e-6f * mass));
    }

    /// <summary>カメラの所の光線の始め方を求める。</summary>
    /// <param name="hole">質量、回転、中心、軸を入れたもの。</param>
    /// <returns>止まっていられない所（エルゴ球の中）では null。</returns>
    public static KerrData? Begin(KerrData hole, Vector3D eye, double mass, double spin)
    {
        // 倍精度で、Boyer–Lindquist 座標の止まっている観測者の見る向きと、運動量の関係を求める。
        var (m, a) = (mass, spin);
        var rho = Vector3D.Dot(eye, eye);
        var b = rho - a * a;
        var r = Math.Sqrt((b + Math.Sqrt(b * b + 4 * a * a * eye.Z * eye.Z)) / 2);
        var cos = Math.Clamp(eye.Z / r, -1, 1);
        // 軸の上では角度が決まらないので、わずかに離す。
        var sin = Math.Max(Math.Sqrt(1 - cos * cos), 1e-7);
        var phi = Math.Atan2(eye.Y, eye.X);
        var (sigma, delta) = (r * r + a * a * cos * cos, r * r - 2 * m * r + a * a);
        var gtt = 1 - 2 * m * r / sigma;
        if (gtt <= 0 || delta <= 0)
            return null;
        var gtp = -2 * m * a * r * sin * sin / sigma;
        var ut = 1 / Math.Sqrt(gtt);
        // 局所的な向き (r, θ, φ) への、共変成分。
        var (pr, pt, pp) = (Math.Sqrt(sigma / delta), Math.Sqrt(sigma), sin * Math.Sqrt(delta / gtt));
        var energy = Math.Sqrt(gtt);
        var root = Math.Sqrt(m * m - a * a);
        var twist = a == 0 ? 0 : Math.Atan2(a, r) + a / (2 * root) * Math.Log((r - m - root) / (r - m + root));
        var (sk, ck) = Math.SinCos(phi + twist - Math.Atan2(a, r));
        // Kerr–Schild 座標での位置と、(r, θ, φ) の向きの接線。
        var x = new Vector3D((r * ck - a * sk) * sin, (r * sk + a * ck) * sin, r * cos);
        var er = new Vector3D(sin * ck, sin * sk, cos);
        var et = new Vector3D(x.X * cos / sin, x.Y * cos / sin, -r * sin);
        var ep = new Vector3D(-x.Y, x.X, 0);
        var volume = Vector3D.Dot(er, Vector3D.Cross(et, ep));
        var (fr, ft, fp) = (Vector3D.Cross(et, ep) * (1 / volume), Vector3D.Cross(ep, er) * (1 / volume), Vector3D.Cross(er, et) * (1 / volume));
        // dt と dφ を Kerr–Schild 座標のものに直すと、r の成分が変わる。
        Vector3D Covector(double e, double pr, double pt, double pp) => fr * (pr + 2 * m * r / delta * e - a / delta * pp) + ft * pt + fp * pp;
        var p0 = Covector(energy, 0, 0, gtp * ut);
        var (tr, tt, tp) = (Covector(0, pr, 0, 0), Covector(0, 0, pt, 0), Covector(0, 0, 0, pp));
        // 見る向きは、平らな空間の球座標の向きで表す。
        var (sp, cp) = Math.SinCos(phi);
        var (nr, nt, np) = (new Vector3D(sin * cp, sin * sp, cos), new Vector3D(cos * cp, cos * sp, -sin), new Vector3D(-sp, cp, 0));
        hole.Start = Float3.From(x);
        hole.P0 = Float3.From(p0);
        hole.P1 = Float3.From(tr * nr.X + tt * nt.X + tp * np.X);
        hole.P2 = Float3.From(tr * nr.Y + tt * nt.Y + tp * np.Y);
        hole.P3 = Float3.From(tr * nr.Z + tt * nt.Z + tp * np.Z);
        hole.Energy = (float)energy;
        return hole;
    }
}
