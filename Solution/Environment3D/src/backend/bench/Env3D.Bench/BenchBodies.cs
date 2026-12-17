using Env3D.Core.Mathematics;
using Env3D.Physics.Classical.Orbits;
using ILGPU.Runtime;

/// <summary>多体の万有引力の計測 (S06-T11、V06-11)。</summary>
internal static class BenchBodies
{
    /// <summary>プラマー球 (スケール 1、全質量 1)。</summary>
    public static Particles Plummer(int n, int seed = 2)
    {
        var rng = new Random(seed);
        var x = new Vec3d[n];
        var m = new double[n];
        for (int i = 0; i < n; i++)
        {
            double r = 1 / Math.Sqrt(Math.Pow(rng.NextDouble() * 0.999 + 1e-6, -2.0 / 3) - 1);
            double z = 2 * rng.NextDouble() - 1, ph = 2 * Math.PI * rng.NextDouble(), s = Math.Sqrt(1 - z * z);
            x[i] = new Vec3d(r * s * Math.Cos(ph), r * s * Math.Sin(ph), r * z);
            m[i] = 1.0 / n;
        }
        return new Particles(x, new Vec3d[n], m);
    }

    /// <summary>
    /// V06-5 (全規模): 回転する円盤 (中心に重い質点 + n 体) を GPU の直接総和・速度ベルレで steps ステップ進め、
    /// 角運動量・運動量の相対変化 (基準 1e-10) と 1 ステップの時間を返す。
    /// </summary>
    public static (double DL, double DP, double StepSeconds) AngularMomentum(Accelerator accel, int n, int steps)
    {
        var rnd = new Random(1);
        var x = new Vec3d[n + 1]; var v = new Vec3d[n + 1]; var m = new double[n + 1];
        m[0] = 1;
        for (int i = 1; i <= n; i++)
        {
            double r = 0.2 + rnd.NextDouble(), th = 2 * Math.PI * rnd.NextDouble(), z = 0.02 * (rnd.NextDouble() - 0.5);
            x[i] = new Vec3d(r * Math.Cos(th), r * Math.Sin(th), z);
            double vc = Math.Sqrt(1 / r);
            v[i] = new Vec3d(-vc * Math.Sin(th), vc * Math.Cos(th), 0);
            m[i] = 0.01 / n;
        }
        var p = new Particles(x, v, m);
        using var g = new GpuDirectGravity(accel, 1);
        var l0 = p.AngularMomentum(); var p0 = p.Momentum();
        double pScale = 0;
        for (int i = 0; i < p.Count; i++) pScale += p.M[i] * p.V[i].Length;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        for (int k = 0; k < steps; k++) Symplectic.VelocityVerlet(p, g, 1e-3);
        double per = sw.Elapsed.TotalSeconds / steps;
        return ((p.AngularMomentum() - l0).Length / l0.Length, (p.Momentum() - p0).Length / pScale, per);
    }

    /// <summary>木の構築と辿りの時間 (秒、5 回の中央値。最初の 1 回は準備として除く)。</summary>
    public static (double Build, double Traverse) BarnesHut(Accelerator accel, int n)
    {
        var p = Plummer(n);
        var a = new Vec3d[n];
        using var g = new GpuBarnesHut(accel, 1);
        g.Accelerations(p, a);
        var b = new List<double>(); var t = new List<double>();
        for (int k = 0; k < 5; k++)
        {
            g.Accelerations(p, a);
            b.Add(g.LastTimes.Build); t.Add(g.LastTimes.Traverse);
        }
        b.Sort(); t.Sort();
        return (b[2], t[2]);
    }
}
