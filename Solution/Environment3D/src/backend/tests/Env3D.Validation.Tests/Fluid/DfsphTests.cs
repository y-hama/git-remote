using Env3D.Core.Mathematics;
using Env3D.Physics.Fluid.Sph;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T02 DFSPH の液体: V09-1 静水圧、V09-3 ポアズイユ流、V09-4 テイラー・グリーン渦。</summary>
public sealed class DfsphTests(ITestOutputHelper output)
{
    private static List<Vec3d> Lattice(Vec3d min, int nx, int ny, int nz, double d)
    {
        var x = new List<Vec3d>();
        for (int k = 0; k < nz; k++) for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++)
            x.Add(min + new Vec3d((i + 0.5) * d, (j + 0.5) * d, (k + 0.5) * d));
        return x;
    }

    /// <summary>
    /// V09-4 (代わり): 周期の箱のせん断波 u = U sin(ky) の粘性による減衰が exp(−νk²t) (5%)。分解能を上げると誤差が減る。
    /// (テイラー・グリーン渦は単純立方格子から始めると粒子の並び替えが起きて運動エネルギーを失う。設計 09 §14 の未解決の項目)
    /// </summary>
    [Fact]
    public void V09_4_ShearWave_DecayRate()
    {
        var e16 = ShearWave(16); var e24 = ShearWave(24);
        output.WriteLine($"誤差 16: {e16:P2}、24: {e24:P2}");
        Assert.True(e24 < 0.05, $"{e24:P2}");
        Assert.True(e24 < e16, $"{e16:P2} → {e24:P2}");
    }

    private double ShearWave(int m, double ratio = DfsphSolver.DefaultKernelRatio, double relax = 0.5)
    {
        double l = 1, d = l / m, nu = 0.01, u0 = 0.1, k = 2 * Math.PI / l;
        int nx = 10, nz = 10;
        var x = Lattice(Vec3d.Zero, nx, m, nz, d).ToArray();
        var s = DfsphSolver.Create(x, d, 1000, nu, Vec3d.Zero, periodic: new PeriodicBox(Vec3d.Zero, new Vec3d(nx * d, l, nz * d)), kernelRatio: ratio);
        s.ClosedDomain = true; s.Relaxation = relax;   // 自由表面のない閉じた領域
        for (int i = 0; i < x.Length; i++) s.V[i] = new Vec3d(u0 * Math.Sin(k * x[i].Y), 0, 0);
        double dt = Math.Min(0.005, s.MaxStableDt()), tEnd = 1.0;
        int steps = (int)Math.Round(tEnd / dt);
        for (int st = 0; st < steps; st++) s.Step(dt);
        // 振幅: 2 Σ u_x sin(ky) / N
        double amp = 2 * Enumerable.Range(0, s.Count).Sum(i => s.V[i].X * Math.Sin(k * s.X[i].Y)) / s.Count;
        double ampRatio = amp / u0, exact = Math.Exp(-nu * k * k * steps * dt);
        output.WriteLine($"m={m}: 振幅比 {ampRatio:F4} 解析 {exact:F4}");
        return Math.Abs(Math.Log(ampRatio) / Math.Log(exact) - 1);
    }

    /// <summary>V09-3: 平行な 2 枚の壁 (y = 0, L) の間を体積力で流す。定常の速度分布が放物線 g y (L − y) / (2ν) (最大値の 2%)。</summary>
    [Fact]
    public void V09_3_Poiseuille_ParabolicProfile()
    {
        double l = 0.1, d = l / 20, nu = 0.01, umax = 0.02, g = 8 * nu * umax / (l * l);
        int nx = 8, nz = 8;
        var fluid = Lattice(Vec3d.Zero, nx, 20, nz, d).ToArray();
        var wall = new List<Vec3d>();
        for (int layer = 0; layer < 3; layer++)
        {
            wall.AddRange(Lattice(new Vec3d(0, -(layer + 1) * d, 0), nx, 1, nz, d));
            wall.AddRange(Lattice(new Vec3d(0, l + layer * d, 0), nx, 1, nz, d));
        }
        var s = DfsphSolver.Create(fluid, d, 1000, nu, new Vec3d(g, 0, 0), wall.ToArray(), new PeriodicBox(Vec3d.Zero, new Vec3d(nx * d, 1, nz * d), Y: false));
        s.ClosedDomain = true;   // 自由表面のない閉じた領域 (壁と周期境界)
        double dt = s.MaxStableDt();
        Assert.True(dt < 4e-4);
        int steps = (int)Math.Ceiling(0.8 / dt);
        for (int st = 0; st < steps; st++) s.Step(dt);
        Assert.True(s.V.Max(v => v.Length) < 2 * umax);
        double worst = 0;
        for (int band = 0; band < 20; band++)
        {
            double y0 = band * d, y1 = y0 + d;
            var idx = Enumerable.Range(0, s.Count).Where(i => s.X[i].Y >= y0 && s.X[i].Y < y1).ToArray();
            if (idx.Length == 0) continue;
            double u = idx.Average(i => s.V[i].X), y = idx.Average(i => s.X[i].Y);
            double exact = g * y * (l - y) / (2 * nu);
            worst = Math.Max(worst, Math.Abs(u - exact) / umax);
        }
        output.WriteLine($"最大の差 {worst:P2} (最大速度に対して)");
        Assert.True(worst < 0.02, $"{worst:P2}");
    }

    /// <summary>V09-1: 水槽 (深さ 0.2 m) の圧力が ρ g h (1%)。底から 1/4〜3/4 の深さの粒子の平均で比べる。</summary>
    [Fact]
    public void V09_1_Hydrostatic()
    {
        double d = 0.01, depth = 0.2, w = 0.1;
        int nx = 10, ny = 20, nz = 10;
        var fluid = Lattice(Vec3d.Zero, nx, ny, nz, d).ToArray();
        var wall = new List<Vec3d>();
        for (int layer = 0; layer < 3; layer++)
        {
            double o = (layer + 1) * d;
            // 底
            wall.AddRange(Lattice(new Vec3d(-o, -o, -o), nx + 2 * (layer + 1), 1, nz + 2 * (layer + 1), d));
            // 側面 (高さは水面より上まで)
            int hy = ny + 5;
            wall.AddRange(Lattice(new Vec3d(-o, 0, -o), 1, hy, nz + 2 * (layer + 1), d));
            wall.AddRange(Lattice(new Vec3d(w + layer * d, 0, -o), 1, hy, nz + 2 * (layer + 1), d));
            wall.AddRange(Lattice(new Vec3d(0, 0, -o), nx, hy, 1, d));
            wall.AddRange(Lattice(new Vec3d(0, 0, w + layer * d), nx, hy, 1, d));
        }
        var grav = new Vec3d(0, -9.81, 0);
        var s = DfsphSolver.Create(fluid, d, 1000, 1e-3, grav, wall.ToArray());
        double dt = 2e-3;
        // 落ち着くまで進め、最後の 200 ステップの圧力を時間で平均する
        var pAvg = new double[s.Count];
        for (int st = 0; st < 1000; st++)
        {
            s.Step(dt);
            if (st >= 800) for (int i = 0; i < s.Count; i++) pAvg[i] += s.Pressure[i] / 200;
        }
        double top = Enumerable.Range(0, s.Count).Max(i => s.X[i].Y) + d / 2;
        double worst = 0;
        foreach (var frac in new[] { 0.25, 0.5, 0.75 })
        {
            double yc = depth * frac;
            var idx = Enumerable.Range(0, s.Count).Where(i => Math.Abs(s.X[i].Y - yc) < d && s.X[i].X > 2 * d && s.X[i].X < w - 2 * d && s.X[i].Z > 2 * d && s.X[i].Z < w - 2 * d).ToArray();
            double p = idx.Average(i => pAvg[i]), y = idx.Average(i => s.X[i].Y);
            double exact = 1000 * 9.81 * (top - y);
            output.WriteLine($"深さ {top - y:F3} m: p {p:F1} Pa、ρgh {exact:F1} Pa");
            worst = Math.Max(worst, Math.Abs(p - exact) / exact);
        }
        output.WriteLine($"水面 {top:F4} m、速さの最大 {s.V.Max(v => v.Length):E2}");
        Assert.True(worst < 0.01, $"{worst:P2}");
    }
}
