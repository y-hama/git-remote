using Env3D.Core.Mathematics;
using Env3D.Physics.Classical.Orbits;

namespace Env3D.Validation.Tests.Classical;

/// <summary>剛体の回転の検証 (設計 06 §7 の V06-6, V06-7)。</summary>
public sealed class RotationTests
{
    private static readonly Vec3d I = new(1, 2, 3);

    /// <summary>主軸 axis のまわりに回し始め (他の成分は 1e-3 だけ乱す)、t 秒の間の π[axis] の符号の変化と保存量の誤差。</summary>
    private static (bool Flipped, double DE, double DL) Spin(int axis, double t, double h = 1e-4)
    {
        var w = new Vec3d(axis == 0 ? 1 : 1e-3, axis == 1 ? 1 : 1e-3, axis == 2 ? 1 : 1e-3);
        var pi = new Vec3d(I.X * w.X, I.Y * w.Y, I.Z * w.Z);
        var q = Quatd.Identity;
        double e0 = RigidRotation.Energy(pi, I);
        var l0 = q.Rotate(pi);
        double sign0 = Math.Sign(axis == 0 ? pi.X : axis == 1 ? pi.Y : pi.Z);
        bool flipped = false;
        double de = 0, dl = 0;
        int steps = (int)Math.Round(t / h);
        for (int k = 0; k < steps; k++)
        {
            RigidRotation.Free(ref q, ref pi, I, h);
            double c = axis == 0 ? pi.X : axis == 1 ? pi.Y : pi.Z;
            if (Math.Sign(c) != sign0) flipped = true;
            de = Math.Max(de, Math.Abs(RigidRotation.Energy(pi, I) - e0) / e0);
            dl = Math.Max(dl, (q.Rotate(pi) - l0).Length / l0.Length);
        }
        return (flipped, de, dl);
    }

    /// <summary>V06-6: テニスラケットの定理。中間軸まわりの回転だけが反転し、回転エネルギーと角運動量 (世界系) が 1e-8 で保存。</summary>
    [Fact]
    public void V06_6_TennisRacketTheorem()
    {
        var a = Spin(0, 40); var b = Spin(1, 40); var c = Spin(2, 40);
        Assert.False(a.Flipped, "最小の軸まわりは安定のはず");
        Assert.True(b.Flipped, "中間軸まわりは反転するはず");
        Assert.False(c.Flipped, "最大の軸まわりは安定のはず");
        foreach (var r in new[] { a, b, c })
        {
            Assert.True(r.DE < 1e-8, $"エネルギーの相対誤差 {r.DE:E2}");
            Assert.True(r.DL < 1e-8, $"角運動量の相対誤差 {r.DL:E2}");
        }
    }

    /// <summary>
    /// V06-7: 重いコマの歳差。支点から重心まで l、質量 m、y が上。速く回るコマの歳差の角速度が mgl/(I₃ω₃) と 1% で一致。
    /// 章動を小さくするため、最初に歳差の角速度を与えておく。
    /// </summary>
    [Fact]
    public void V06_7_HeavyTopPrecession()
    {
        double m = 0.5, gAcc = 9.80665, l = 0.04, I1 = 4e-4, I3 = 2e-4, w3 = 300;
        var inertia = new Vec3d(I1, I1, I3);   // 支点まわり (主軸系の z が対称軸)
        double tilt = Math.PI / 6;
        // 主軸系の z を、世界の y から x の向きに tilt だけ傾ける
        var q = Quatd.FromAxisAngle(Vec3d.UnitX, -Math.PI / 2) ;
        q = (Quatd.FromAxisAngle(Vec3d.UnitZ, -tilt) * q).Normalized();
        var axis0 = q.Rotate(Vec3d.UnitZ);
        Assert.True(Math.Abs(axis0.Y - Math.Cos(tilt)) < 1e-12);
        double omegaP = m * gAcc * l / (I3 * w3);
        var wBody = new Vec3d(0, 0, w3) + q.Conjugate.Rotate(new Vec3d(0, omegaP, 0));
        var pi = new Vec3d(inertia.X * wBody.X, inertia.Y * wBody.Y, inertia.Z * wBody.Z);
        Vec3d Torque(Quatd qq) => Vec3d.Cross(l * qq.Rotate(Vec3d.UnitZ), new Vec3d(0, -m * gAcc, 0));
        const double h = 2e-5, T = 2;
        int steps = (int)(T / h);
        double phi0 = Math.Atan2(axis0.Z, axis0.X), prev = phi0, unwrap = 0;
        double sx = 0, sy = 0, sxx = 0, sxy = 0; int n = 0;
        for (int k = 1; k <= steps; k++)
        {
            RigidRotation.Step(ref q, ref pi, inertia, Torque, h);
            if (k % 100 != 0) continue;
            var a = q.Rotate(Vec3d.UnitZ);
            double ph = Math.Atan2(a.Z, a.X);
            double d = ph - prev;
            if (d > Math.PI) unwrap -= 2 * Math.PI; else if (d < -Math.PI) unwrap += 2 * Math.PI;
            prev = ph;
            double t = k * h, y = ph + unwrap - phi0;
            sx += t; sy += y; sxx += t * t; sxy += t * y; n++;
        }
        double slope = Math.Abs((n * sxy - sx * sy) / (n * sxx - sx * sx));
        Assert.True(Math.Abs(slope - omegaP) / omegaP < 0.01, $"歳差の角速度 {slope:F5} rad/s、近似式 {omegaP:F5} rad/s");
    }
}
