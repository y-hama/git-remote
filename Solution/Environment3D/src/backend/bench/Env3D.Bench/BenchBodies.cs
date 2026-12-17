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
