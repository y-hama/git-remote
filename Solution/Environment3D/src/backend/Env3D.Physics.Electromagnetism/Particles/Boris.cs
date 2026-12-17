using Env3D.Core.Mathematics;

namespace Env3D.Physics.Electromagnetism.Particles;

/// <summary>
/// 相対論的ボリス法 (Boris 1970、設計 07 §4)。u = γv を、電場の半分の加速 → 磁場の回転 → 電場の半分の加速 で進める。
/// 回転は t = b̂ tan(θ/2) (θ = qBh/(γm)) とし、一様磁場でのサイクロトロン周波数を刻みによらず正確にする
/// (回転なので |u| は丸め誤差の範囲で変わらない)。このままでは E×B ドリフトの速さがずれる (θ²/12 程度) ので、
/// 磁場に垂直な加速だけを tan(θ/2)/(θ/2) 倍する。こうすると一様な場で周波数とドリフトの両方が刻みによらず正確になる
/// (非相対論の範囲。磁場に平行な加速はそのまま)。a は電場以外の加速度 (重力など、du/dt に足す。g×B のドリフトも同じく正確)。
/// </summary>
public static class Boris
{
    public static Vec3d Push(Vec3d u, double qOverM, Vec3d e, Vec3d b, Vec3d a, double h, double c)
    {
        var acc = qOverM * e + a;
        double bl = b.Length;
        if (bl == 0) return u + h * acc;
        var bh = b / bl;
        double gamma = Math.Sqrt(1 + (u + 0.5 * h * acc).LengthSquared / (c * c));
        double theta = qOverM * bl * h / gamma;
        double tau = Math.Tan(0.5 * theta);
        double f = theta != 0 ? tau / (0.5 * theta) : 1;
        var par = Vec3d.Dot(acc, bh) * bh;
        var half = (0.5 * h) * (par + f * (acc - par));
        var um = u + half;
        var t = bh * tau;
        var s = t * (2 / (1 + tau * tau));
        var up = um + Vec3d.Cross(um, t);
        um += Vec3d.Cross(up, s);
        return um + half;
    }
}
