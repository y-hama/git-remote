using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S05-T05: 弾性 (V05-5 片持ち梁, V05-6 弾性波の速さ, V05-7 刻み非依存の剛性)。</summary>
public sealed class ElasticTests
{
    private static SimulationHost Rod(Vec3d half, int res, double e, double nu, double rho, Vec3d gravity, double damping, int substeps = 20, double dt = 1.0 / 240)
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = dt;
        s.Settings.Gravity = gravity;
        var ent = new EntityDocument { Id = new EntityId(1), Name = "棒", Transform = new Transform(new Vec3d(half.X, 0, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        ent.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = half });
        ent.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { YoungModulus = e, PoissonRatio = nu, Density = rho });
        ent.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "deformable", Resolution = res, Damping = damping });
        s.Entities.Add(ent);
        var host = new SimulationHost([new BodiesModule(substeps: substeps)]);
        host.Load(s);
        return host;
    }

    private static SoftBodies Soft(SimulationHost h) => XpbdTests.Bodies(h).Soft;

    [Fact]
    public void RestState_StaysAtRest()
    {
        using var h = Rod(new Vec3d(0.5, 0.1, 0.1), 10, 1e6, 0.3, 1000, Vec3d.Zero, 0);
        var x0 = Soft(h).X.ToArray();
        h.StepFrames(120);
        double maxMove = Soft(h).X.Zip(x0, (a, b) => (a - b).Length).Max();
        Assert.True(maxMove < 1e-9, $"静止状態から {maxMove} 動いた");
    }

    /// <summary>
    /// V05-6: 両端自由の棒を一様に縮めて離すと、長さが周期 T = 2L/c (c = √(E/ρ)) で振動する (細い棒の縦波)。
    /// </summary>
    [Fact]
    public void V05_6_LongitudinalWaveSpeed()
    {
        double L = 1, E = 1e6, rho = 1000, c = Math.Sqrt(E / rho);   // c = 31.6 m/s、T = 63 ms
        using var h = Rod(new Vec3d(L / 2, 0.025, 0.025), 40, E, 0.0, rho, Vec3d.Zero, 0, substeps: 40, dt: 1.0 / 2000);
        var soft = Soft(h);
        // 1% 縮める
        for (int i = 0; i < soft.NodeCount; i++) soft.X[i] = new Vec3d(L / 2 + (soft.X[i].X - L / 2) * 0.99, soft.X[i].Y, soft.X[i].Z);
        double Length() => soft.X.Max(p => p.X) - soft.X.Min(p => p.X);
        var times = new List<double>();
        double prev = Length(), prevT = 0;
        bool growing = true;
        while (h.Time < 0.25)
        {
            h.StepFrames(1);
            double len = Length();
            // 長さの極大を数える
            if (growing && len < prev) { times.Add(prevT); growing = false; }
            else if (!growing && len > prev) growing = true;
            prev = len; prevT = h.Time;
        }
        Assert.True(times.Count >= 3, string.Join(",", times));
        double period = (times[^1] - times[0]) / (times.Count - 1);
        double cMeasured = 2 * L / period;
        Assert.Equal(c, cMeasured, 0.05 * c);
    }

    /// <summary>
    /// 片持ち梁の自重によるたわみ (根元の頂点を固定)。たわみが長さの 1.5% 程度の線形の範囲になる物性。
    /// 1 次モード (約 4 Hz) を臨界減衰に近い減衰で止めてから先端を測る。
    /// </summary>
    private static (double Tip, double Exact) Cantilever(int res, int substeps = 20, double hScale = 1)
    {
        double L = 1, a = 0.1, E = 1e8, rho = 1000, g = 9.80665;
        // 刻みの上限 (CFL) で決まるサブステップ幅の hScale 倍にする
        using var probe = Rod(new Vec3d(L / 2, a / 2, a / 2), res, E, 0.3, rho, Vec3d.Zero, 0);
        double hmax = Soft(probe).MaxSubstep();
        double dt = substeps * hmax * hScale;
        using var h = Rod(new Vec3d(L / 2, a / 2, a / 2), res, E, 0.3, rho, new Vec3d(0, -g, 0), damping: 60, substeps: substeps, dt: dt);
        var soft = Soft(h);
        for (int i = 0; i < soft.NodeCount; i++) if (soft.X[i].X < 1e-9) soft.InvMass[i] = 0;
        var tip = Enumerable.Range(0, soft.NodeCount).Where(i => soft.X[i].X > L - 1e-6).ToArray();   // 動かす前に先端の頂点を選ぶ
        h.StepFrames((int)Math.Ceiling(0.25 / dt));
        double I = Math.Pow(a, 4) / 12, q = rho * g * a * a;
        return (-tip.Average(i => soft.X[i].Y), q * Math.Pow(L, 4) / (8 * E * I));
    }

    /// <summary>
    /// V05-5: 1 次の四面体は曲げで硬すぎる (ロッキング) ので、分割を細かくすると誤差が減ること (収束) を確かめ、
    /// 最も細かい 2 つの分割から外挿した値 (2 次のリチャードソン外挿) が梁の理論値 qL⁴/(8EI) と 5% で一致することを確かめる。
    /// </summary>
    [Fact]
    public void V05_5_Cantilever_ConvergesToBeamTheory()
    {
        var (d10, exact) = Cantilever(10);
        var (d20, _) = Cantilever(20);
        var (d40, _) = Cantilever(40);
        Assert.True(Math.Abs(d20 - exact) < Math.Abs(d10 - exact) && Math.Abs(d40 - exact) < Math.Abs(d20 - exact), $"収束しない: {d10}, {d20}, {d40} / 理論 {exact}");
        double extrapolated = d40 + (d40 - d20) / 3;   // 変位は要素の大きさの 2 乗で収束するとしたリチャードソン外挿
        Assert.True(Math.Abs(extrapolated - exact) < 0.05 * exact, $"外挿 {extrapolated} / 理論 {exact} ({d10}, {d20}, {d40})");
    }

    /// <summary>V05-7: 刻みを変えても (上限の 1, 1/2, 1/4 倍) 静的なたわみが 1% 以内で同じ。</summary>
    [Fact]
    public void V05_7_Stiffness_IndependentOfTimeStep()
    {
        var (d1, _) = Cantilever(12, hScale: 1);
        var (d2, _) = Cantilever(12, hScale: 0.5);
        var (d4, _) = Cantilever(12, substeps: 10, hScale: 0.25);
        Assert.Equal(d2, d1, 0.01 * d2);
        Assert.Equal(d2, d4, 0.01 * d2);
    }

    /// <summary>S05-T08: フォン・ミーゼス応力。静止形状で 0、x 方向に ε 伸ばす (横は固定) と 2με (微小ひずみ)。</summary>
    [Fact]
    public void VonMises_UniaxialStrain()
    {
        double E = 1e6, nu = 0.3;
        var (mu, _) = SoftBodies.Lame(E, nu);
        using var h = Rod(new Vec3d(0.5, 0.1, 0.1), 6, E, nu, 1000, Vec3d.Zero, 0);
        var soft = Soft(h);
        Assert.True(soft.NodeVonMises().Max() < 1e-6 * E);
        double eps = 1e-3;
        for (int i = 0; i < soft.NodeCount; i++) soft.X[i] = new Vec3d(soft.X[i].X * (1 + eps), soft.X[i].Y, soft.X[i].Z);
        foreach (double v in soft.NodeVonMises()) Assert.Equal(2 * mu * eps, v, 0.01 * 2 * mu * eps);
    }
}
