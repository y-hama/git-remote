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

    /// <summary>V09-4: 周期の箱の 2 次元の渦。運動エネルギーが exp(−4νk²t) で減る (5%)。分解能を上げると誤差が減る。</summary>
    [Fact]
    public void V09_4_TaylorGreen_DecayRate()
    {
        var e32 = TaylorGreen(32); var e64 = TaylorGreen(64);
        output.WriteLine($"誤差 32: {e32:P2}、64: {e64:P2}");
        Assert.True(e64 < 0.05, $"{e64:P2}");
        Assert.True(e64 < e32, $"{e32:P2} → {e64:P2}");
    }

    private double TaylorGreen(int m)
    {
        double l = 1, d = l / m, nu = 0.01, u0 = 0.1, k = 2 * Math.PI / l, tEnd = 0.5;
        int nz = 8;
        var x = Lattice(Vec3d.Zero, m, m, nz, d).ToArray();
        var s = DfsphSolver.Create(x, d, 1000, nu, Vec3d.Zero, periodic: new PeriodicBox(Vec3d.Zero, new Vec3d(l, l, nz * d)));
        s.ClosedDomain = true; s.TransportVelocity = true; s.ReferenceSpeed = u0;
        for (int i = 0; i < x.Length; i++)
            s.V[i] = new Vec3d(u0 * Math.Sin(k * x[i].X) * Math.Cos(k * x[i].Y), -u0 * Math.Cos(k * x[i].X) * Math.Sin(k * x[i].Y), 0);
        // 最初の射影 (格子の上で離散的に発散 0 でない分を除く) が落ち着いた t = 0.1 から測る
        double dt = 0.005, t1 = 0.1; int steps = (int)Math.Round(tEnd / dt), skip = (int)Math.Round(t1 / dt);
        double e0 = 0;
        for (int st = 0; st < steps; st++) { if (st == skip) e0 = s.KineticEnergy(); s.Step(dt); }
        double ratio = s.KineticEnergy() / e0, exact = Math.Exp(-4 * nu * k * k * (tEnd - t1));
        output.WriteLine($"m={m}: E/E0 {ratio:F4} 解析 {exact:F4}");
        return Math.Abs(Math.Log(ratio) / Math.Log(exact) - 1);
    }

    /// <summary>せん断波 u = U sin(ky) の減衰が exp(−νk²t) (2%)。ν = 0 なら振幅を保つ (0.5%)。</summary>
    [Fact]
    public void ShearWave_DecayRate()
    {
        var (a0, _) = ShearWave(16, 0);
        Assert.Equal(1, a0, 0.005);
        var (a, exact) = ShearWave(16, 0.01);
        output.WriteLine($"振幅比 {a:F4} 解析 {exact:F4}");
        Assert.True(Math.Abs(Math.Log(a) / Math.Log(exact) - 1) < 0.02);
    }

    private static (double Amp, double Exact) ShearWave(int m, double nu)
    {
        double l = 1, d = l / m, u0 = 0.1, k = 2 * Math.PI / l;
        int nx = 10, nz = 10;
        var x = Lattice(Vec3d.Zero, nx, m, nz, d).ToArray();
        var s = DfsphSolver.Create(x, d, 1000, nu, Vec3d.Zero, periodic: new PeriodicBox(Vec3d.Zero, new Vec3d(nx * d, l, nz * d)));
        s.ClosedDomain = true;
        for (int i = 0; i < x.Length; i++) s.V[i] = new Vec3d(u0 * Math.Sin(k * x[i].Y), 0, 0);
        double dt = 0.005; int steps = 200;
        for (int st = 0; st < steps; st++) s.Step(dt);
        double amp = 2 * Enumerable.Range(0, s.Count).Sum(i => s.V[i].X * Math.Sin(k * s.X[i].Y)) / s.Count / u0;
        return (amp, Math.Exp(-nu * k * k * steps * dt));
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
        s.TransportVelocity = false;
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
        // 水面の位置は粒子間隔の半分ほどあいまいなので、圧力の深さに対する傾き (最小二乗) が ρg であることを確かめる
        var idx = Enumerable.Range(0, s.Count).Where(i => s.X[i].Y > 0.15 * depth && s.X[i].Y < 0.85 * depth
            && s.X[i].X > 2 * d && s.X[i].X < w - 2 * d && s.X[i].Z > 2 * d && s.X[i].Z < w - 2 * d).ToArray();
        double my = idx.Average(i => s.X[i].Y), mp = idx.Average(i => pAvg[i]);
        double slope = idx.Sum(i => (s.X[i].Y - my) * (pAvg[i] - mp)) / idx.Sum(i => (s.X[i].Y - my) * (s.X[i].Y - my));
        double rhoG = 1000 * 9.81, err = Math.Abs(-slope / rhoG - 1);
        // 水面は傾きと平均から推定: p = ρg (y_s − y)
        double surface = my + mp / rhoG;
        output.WriteLine($"dp/dy {slope:F1} Pa/m (−ρg = {-rhoG:F1})、誤差 {err:P2}、推定の水面 {surface:F4} m、速さの最大 {s.V.Max(v => v.Length):E2}");
        Assert.True(err < 0.01, $"{err:P2}");
        Assert.InRange(surface, depth - d, depth + d);
    }
}
