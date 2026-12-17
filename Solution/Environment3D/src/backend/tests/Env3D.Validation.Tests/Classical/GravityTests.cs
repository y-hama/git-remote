using Env3D.Compute;
using Env3D.Core.Mathematics;
using Env3D.Physics.Classical.Orbits;

namespace Env3D.Validation.Tests.Classical;

/// <summary>万有引力の直接総和の検証 (設計 06 §7 の V06-5 の直接総和)。単位は G = 1。</summary>
public sealed class GravityTests : IDisposable
{
    private readonly ComputeDevice _dev = ComputeDevice.Create(DevicePreference.Cpu);

    public void Dispose() => _dev.Dispose();

    /// <summary>回転する円盤 (中心に重い質点、周りに n 個がほぼ円軌道)。乱数は固定。</summary>
    public static Particles Disk(int n, int seed = 1)
    {
        var rnd = new Random(seed);
        var x = new Vec3d[n + 1]; var v = new Vec3d[n + 1]; var m = new double[n + 1];
        m[0] = 1;
        double mi = 0.01 / n;
        for (int i = 1; i <= n; i++)
        {
            double r = 0.2 + rnd.NextDouble(), th = 2 * Math.PI * rnd.NextDouble(), z = 0.02 * (rnd.NextDouble() - 0.5);
            x[i] = new Vec3d(r * Math.Cos(th), r * Math.Sin(th), z);
            double vc = Math.Sqrt(1 / r);
            v[i] = new Vec3d(-vc * Math.Sin(th), vc * Math.Cos(th), 0);
            m[i] = mi;
        }
        return new Particles(x, v, m);
    }

    /// <summary>GPU と CPU の直接総和が丸めの違い程度で一致する。</summary>
    [Fact]
    public void Gpu_MatchesCpu()
    {
        var p = Disk(500);
        var cpu = new Vec3d[p.Count]; var gpu = new Vec3d[p.Count];
        new DirectGravity(1).Accelerations(p, cpu);
        using var g = new GpuDirectGravity(_dev.Accelerator, 1);
        g.Accelerations(p, gpu);
        double worst = 0;
        for (int i = 0; i < p.Count; i++) worst = Math.Max(worst, (cpu[i] - gpu[i]).Length / cpu[i].Length);
        Assert.True(worst < 1e-12, $"相対差の最大 {worst:E2}");
    }

    /// <summary>
    /// V06-5 (直接総和): 回転する円盤で、角運動量と運動量が保存 (相対 1e-10)。
    /// 試験では 2,000 体・100 ステップ (CPU で回すため)。1 万体・1,000 ステップは実機確認 (S06-T09) で行う。
    /// </summary>
    [Fact]
    public void V06_5_AngularMomentumConserved_Direct()
    {
        var p = Disk(2000);
        using var g = new GpuDirectGravity(_dev.Accelerator, 1);
        var l0 = p.AngularMomentum(); var p0 = p.Momentum();
        double pScale = 0;
        for (int i = 0; i < p.Count; i++) pScale += p.M[i] * p.V[i].Length;
        for (int k = 0; k < 100; k++) Symplectic.VelocityVerlet(p, g, 1e-3);
        double dl = (p.AngularMomentum() - l0).Length / l0.Length, dp = (p.Momentum() - p0).Length / pScale;
        Assert.True(dl < 1e-10, $"角運動量の相対変化 {dl:E2}");
        Assert.True(dp < 1e-10, $"運動量の相対変化 {dp:E2}");
    }
}
