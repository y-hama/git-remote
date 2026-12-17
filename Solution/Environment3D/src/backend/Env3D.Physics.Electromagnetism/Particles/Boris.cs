using Env3D.Core.Mathematics;

namespace Env3D.Physics.Electromagnetism.Particles;

/// <summary>
/// 相対論的ボリス法 (Boris 1970、設計 07 §4)。u = γv を、電場の半分の加速 → 磁場の回転 → 電場の半分の加速 で進める。
/// 回転角は tan で補正し (t = b̂ tan(θ/2)、θ = qBh/(γm))、一様磁場でのサイクロトロン周波数を刻みによらず正確にする
/// (回転なので |u| は丸め誤差の範囲で変わらない)。a は電場以外の加速度 (重力など、du/dt に足す)。
/// </summary>
public static class Boris
{
    public static Vec3d Push(Vec3d u, double qOverM, Vec3d e, Vec3d b, Vec3d a, double h, double c)
    {
        var half = (0.5 * h) * (qOverM * e + a);
        var um = u + half;
        double bl = b.Length;
        if (bl > 0)
        {
            double gamma = Math.Sqrt(1 + um.LengthSquared / (c * c));
            double theta = qOverM * bl * h / gamma;
            var t = b * (Math.Tan(0.5 * theta) / bl);
            var s = t * (2 / (1 + t.LengthSquared));
            var up = um + Vec3d.Cross(um, t);
            um += Vec3d.Cross(up, s);
        }
        return um + half;
    }
}
