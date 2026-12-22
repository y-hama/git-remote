using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>電荷を持つ粒子。速さが光速に近くても正しい（SI 単位）。</summary>
/// <param name="Momentum">運動量 ÷ 質量 [m/s]。遅い時は速度に等しい。</param>
public readonly record struct ChargedParticle(Vector3D Position, Vector3D Momentum, double Mass, double Charge)
{
    private const double c2 = Electromagnetism.LightSpeed * Electromagnetism.LightSpeed;

    public static ChargedParticle Moving(Vector3D position, Vector3D velocity, double mass, double charge) =>
        new(position, velocity * (1 / Math.Sqrt(1 - Vector3D.Dot(velocity, velocity) / c2)), mass, charge);

    /// <summary>ローレンツ因子 γ。</summary>
    public double Gamma => Math.Sqrt(1 + Vector3D.Dot(Momentum, Momentum) / c2);
    public Vector3D Velocity => Momentum * (1 / Gamma);
    /// <summary>運動エネルギー [J]。遅い時にも桁落ちしない形で求める。</summary>
    public double KineticEnergy => Mass * Vector3D.Dot(Momentum, Momentum) / (Gamma + 1);

    /// <summary>
    /// ローレンツ力 q(E + v×B) で dt だけ進める（Boris 法、2次）。電場で押す分と、磁場で回す分を分けて解く。
    /// 磁場は粒子に仕事をしないので、磁場だけなら速さは変わらない。回る角度は厳密に取る。
    /// </summary>
    public ChargedParticle Step(Func<Vector3D, (Vector3D Electric, Vector3D Magnetic)> field, double dt)
    {
        var middle = Position + Velocity * (dt / 2);
        var (e, b) = field(middle);
        var push = e * (Charge * dt / (2 * Mass));
        var u = Momentum + push;
        var gamma = Math.Sqrt(1 + Vector3D.Dot(u, u) / c2);
        var strength = b.Length;
        if (strength > 0)
        {
            var t = b * (Math.Tan(Charge * strength * dt / (2 * Mass * gamma)) / strength);
            var half = u + Vector3D.Cross(u, t);
            u += Vector3D.Cross(half, t * (2 / (1 + Vector3D.Dot(t, t))));
        }
        var next = this with { Momentum = u + push };
        return next with { Position = middle + next.Velocity * (dt / 2) };
    }
}
