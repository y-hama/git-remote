using Env3D.Core.Mathematics;

namespace Env3D.Geometry.Shapes;

/// <summary>光線 o + t d (倍精度)。d は正規化していなくてよい (t は d の長さを単位とする)。</summary>
public readonly record struct Ray(Vec3d Origin, Vec3d Direction)
{
    public Vec3d At(double t) => Origin + Direction * t;
}

/// <summary>交点: パラメータ t と外向きの法線 (正規化済み)。</summary>
public readonly record struct RayHit(double T, Vec3d Normal);

/// <summary>
/// 形状 (局所座標)。形状の定義・交差判定は描画 (S04) と物理 (S05 以降) で共用する (設計 03 §1)。
/// </summary>
public interface IShape
{
    string Kind { get; }
    /// <summary>tMin &lt; t &lt; tMax の範囲で最も近い交点。法線は外向き (光線が内側から当たっても外向き)。</summary>
    bool Intersect(in Ray ray, double tMin, double tMax, out RayHit hit);
    /// <summary>局所座標での外接箱。無限の形状 (平面) は無限大を含む。</summary>
    Aabb LocalBounds { get; }
}

internal static class Quadratic
{
    /// <summary>
    /// 光線 o + t d と、原点中心・半径 r の球 (dims=3) または Y 軸を中心とする無限円柱 (dims=2: x, z のみ使う) の交点。
    /// 判別式を「光線上の最接近点までの距離」から求めて桁落ちを避ける (小さな物体を遠くから見るとき、
    /// |o|² − r² の形では r² の情報が失われるため)。t0 ≤ t1。
    /// </summary>
    public static bool SolveRaySphere(Vec3d o, Vec3d d, double r, bool cylinder, out double t0, out double t1)
    {
        t0 = t1 = 0;
        if (cylinder) { o = o with { Y = 0 }; d = d with { Y = 0 }; }
        double a = Vec3d.Dot(d, d);
        if (a == 0) return false;
        double b = Vec3d.Dot(o, d);
        var l = o - d * (b / a);                       // 光線上の最接近点 (原点から見たベクトル)
        double disc = a * (r * r - Vec3d.Dot(l, l));   // = b² − a c を桁落ちなしで
        if (disc < 0) return false;
        double c = Vec3d.Dot(o, o) - r * r;
        double q = -(b + Math.CopySign(Math.Sqrt(disc), b));
        if (q == 0) { t0 = t1 = 0; return true; }
        double r0 = q / a, r1 = c / q;
        (t0, t1) = r0 <= r1 ? (r0, r1) : (r1, r0);
        return true;
    }
}
