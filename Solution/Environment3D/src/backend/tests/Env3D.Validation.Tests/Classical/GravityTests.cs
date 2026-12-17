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

    /// <summary>プラマー球 (半径の目安 1、質量の合計 1) の n 体。乱数は固定。</summary>
    public static Particles Plummer(int n, int seed = 2)
    {
        var rnd = new Random(seed);
        var x = new Vec3d[n]; var v = new Vec3d[n]; var m = new double[n];
        for (int i = 0; i < n; i++)
        {
            double u = Math.Max(1e-6, rnd.NextDouble());
            double r = Math.Min(20, 1 / Math.Sqrt(Math.Pow(u, -2.0 / 3) - 1));
            double cz = 2 * rnd.NextDouble() - 1, ph = 2 * Math.PI * rnd.NextDouble(), sz = Math.Sqrt(1 - cz * cz);
            x[i] = r * new Vec3d(sz * Math.Cos(ph), sz * Math.Sin(ph), cz);
            m[i] = 1.0 / n;
        }
        return new Particles(x, v, m);
    }

    /// <summary>S06-T11: 木を並列に作っても、順に作ったのとビット単位で同じ力になる。</summary>
    [Fact]
    public void BarnesHut_ParallelBuild_SameAsSerial()
    {
        var p = Plummer(30000);
        var a = new Vec3d[p.Count]; var b = new Vec3d[p.Count];
        new BarnesHut(1).Accelerations(p, a);
        new BarnesHut(1) { ParallelBuildThreshold = int.MaxValue }.Accelerations(p, b);
        Assert.Equal(a, b);
    }

    /// <summary>S06-T11: GPU 版の Barnes-Hut は CPU 版と丸めの違い程度で一致し (よって V06-4 も同じく満たす)、何度回しても同じ。</summary>
    [Fact]
    public void GpuBarnesHut_MatchesCpu_AndDeterministic()
    {
        var p = Plummer(10000);
        var cpu = new Vec3d[p.Count]; var gpu = new Vec3d[p.Count]; var again = new Vec3d[p.Count]; var exact = new Vec3d[p.Count];
        new BarnesHut(1).Accelerations(p, cpu);
        using var g = new GpuBarnesHut(_dev.Accelerator, 1);
        g.Accelerations(p, gpu);
        g.Accelerations(p, again);
        new DirectGravity(1).Accelerations(p, exact);
        double worst = 0;
        var err = new double[p.Count];
        for (int i = 0; i < p.Count; i++)
        {
            worst = Math.Max(worst, (cpu[i] - gpu[i]).Length / cpu[i].Length);
            err[i] = (gpu[i] - exact[i]).Length / exact[i].Length;
        }
        Assert.True(worst < 1e-12, $"CPU 版との相対差の最大 {worst:E2}");
        Assert.Equal(gpu, again);
        Array.Sort(err);
        Assert.True(err[err.Length / 2] < 1e-4, $"V06-4: 相対誤差の中央値 {err[err.Length / 2]:E2}");
        Assert.Equal(new BarnesHut(1).Potential(p), g.Potential(p));
    }

    /// <summary>V06-4: 1 万体のプラマー球で、Barnes-Hut (θ = 0.3 (既定)、四重極) と直接総和の力の相対誤差の中央値 &lt; 1e-4。</summary>
    [Fact]
    public void V06_4_BarnesHutAccuracy()
    {
        var p = Plummer(10000);
        var exact = new Vec3d[p.Count]; var tree = new Vec3d[p.Count];
        new DirectGravity(1).Accelerations(p, exact);
        var bh = new BarnesHut(1);
        bh.Accelerations(p, tree);
        var err = new double[p.Count];
        for (int i = 0; i < p.Count; i++) err[i] = (tree[i] - exact[i]).Length / exact[i].Length;
        Array.Sort(err);
        double median = err[err.Length / 2];
        Assert.True(median < 1e-4, $"相対誤差の中央値 {median:E2} (99% 点 {err[err.Length * 99 / 100]:E2})");
        // 位置エネルギーも直接総和と合う
        double u0 = new DirectGravity(1).Potential(p), u1 = bh.Potential(p);
        Assert.True(Math.Abs(u1 - u0) / Math.Abs(u0) < 1e-4, $"位置エネルギーの相対差 {Math.Abs(u1 - u0) / Math.Abs(u0):E2}");
    }

    /// <summary>V06-5 (Barnes-Hut): 回転する円盤で角運動量が保存 (相対 1e-6)。木は作用・反作用が厳密には釣り合わないので緩い基準。</summary>
    [Fact]
    public void V06_5_AngularMomentumConserved_BarnesHut()
    {
        var p = Disk(2000);
        var g = new BarnesHut(1);
        var l0 = p.AngularMomentum();
        for (int k = 0; k < 100; k++) Symplectic.VelocityVerlet(p, g, 1e-3);
        double dl = (p.AngularMomentum() - l0).Length / l0.Length;
        Assert.True(dl < 1e-6, $"角運動量の相対変化 {dl:E2}");
    }

    /// <summary>木の結果は並列でも決定的 (2 回求めてビット単位で一致)。</summary>
    [Fact]
    public void BarnesHut_Deterministic()
    {
        var p = Plummer(3000);
        var a = new Vec3d[p.Count]; var b = new Vec3d[p.Count];
        new BarnesHut(1).Accelerations(p, a);
        new BarnesHut(1).Accelerations(p, b);
        Assert.Equal(a, b);
    }
}
