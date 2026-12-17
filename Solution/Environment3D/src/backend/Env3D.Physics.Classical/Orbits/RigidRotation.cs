using Env3D.Core.Mathematics;

namespace Env3D.Physics.Classical.Orbits;

/// <summary>
/// 剛体の回転の分割法 (設計 06 §4、Dullweber・Leimkuhler・McLachlan 1997)。向き q (主軸系 → 世界) と主軸系の角運動量 π を持つ。
/// 自由回転のハミルトニアン Σ π_i²/(2 I_i) を主軸ごとに分け、各主軸まわりの厳密な回転を 1-2-3-2-1 の対称な順に合成する (2 次)。
/// どの小段も世界系の角運動量 q·π と |π| を厳密に保つ。外部トルクは前後の半分ずつのキックで加える (シンプレクティック)。
/// </summary>
public static class RigidRotation
{
    private static readonly Vec3d[] Axes = [Vec3d.UnitX, Vec3d.UnitY, Vec3d.UnitZ];

    private static double C(Vec3d v, int i) => i == 0 ? v.X : i == 1 ? v.Y : v.Z;

    /// <summary>主軸 i まわりの自由回転を h だけ: 角度 θ = h·π_i/I_i で、向きは θ 回り、π は主軸系で −θ 回る。</summary>
    private static void AxisFlow(ref Quatd q, ref Vec3d pi, Vec3d inertia, int i, double h)
    {
        double th = h * C(pi, i) / C(inertia, i);
        if (th == 0) return;
        var r = Quatd.FromAxisAngle(Axes[i], th);
        pi = r.Conjugate.Rotate(pi);
        q = (q * r).Normalized();
    }

    /// <summary>自由回転を h だけ進める (トルクなし)。</summary>
    public static void Free(ref Quatd q, ref Vec3d pi, Vec3d inertia, double h)
    {
        AxisFlow(ref q, ref pi, inertia, 0, 0.5 * h);
        AxisFlow(ref q, ref pi, inertia, 1, 0.5 * h);
        AxisFlow(ref q, ref pi, inertia, 2, h);
        AxisFlow(ref q, ref pi, inertia, 1, 0.5 * h);
        AxisFlow(ref q, ref pi, inertia, 0, 0.5 * h);
    }

    /// <summary>世界系のトルクを Δt だけ加える (角運動量のキック)。</summary>
    public static void Kick(Quatd q, ref Vec3d pi, Vec3d torqueWorld, double dt) =>
        pi = q.Conjugate.Rotate(q.Rotate(pi) + dt * torqueWorld);

    /// <summary>
    /// 向きだけで決まるトルク (重力など) のもとで h だけ進める: キック h/2 → 自由回転 h → キック h/2。
    /// torque は向きからトルク (世界系) を返す。
    /// </summary>
    public static void Step(ref Quatd q, ref Vec3d pi, Vec3d inertia, Func<Quatd, Vec3d> torque, double h)
    {
        Kick(q, ref pi, torque(q), 0.5 * h);
        Free(ref q, ref pi, inertia, h);
        Kick(q, ref pi, torque(q), 0.5 * h);
    }

    /// <summary>回転の運動エネルギー Σ π_i²/(2 I_i)。</summary>
    public static double Energy(Vec3d pi, Vec3d inertia) =>
        0.5 * (pi.X * pi.X / inertia.X + pi.Y * pi.Y / inertia.Y + pi.Z * pi.Z / inertia.Z);

    /// <summary>主軸系の角速度 ω_i = π_i / I_i。</summary>
    public static Vec3d AngularVelocityBody(Vec3d pi, Vec3d inertia) => new(pi.X / inertia.X, pi.Y / inertia.Y, pi.Z / inertia.Z);
}
