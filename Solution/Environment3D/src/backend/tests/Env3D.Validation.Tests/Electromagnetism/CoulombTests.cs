using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Fields;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Electromagnetism;

/// <summary>クーロン力 (設計 07 §3、S07-T04)。</summary>
public sealed class CoulombTests
{
    private static readonly PhysicalConstantsDocument K = new();
    private static readonly double Kc = 1 / (4 * Math.PI * K.Epsilon0);

    private static (Vec3d[] X, double[] Q) Random(int n, int seed, bool neutralPairs = false)
    {
        var rng = new System.Random(seed);
        var x = new Vec3d[n]; var q = new double[n];
        for (int i = 0; i < n; i++)
        {
            x[i] = new Vec3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble()) * 2 - new Vec3d(1, 1, 1);
            q[i] = neutralPairs ? (i % 2 == 0 ? 1 : -1) : rng.NextDouble() - 0.3;
        }
        return (x, q);
    }

    /// <summary>
    /// 木の電場は直接総和と、誤差 (電場の二乗平均に対する比) の中央値 1e-4 未満で一致し、何度作っても同じ値になる。
    /// 正負が打ち消す系でも (点ごとの比では、打ち消して小さくなった電場で割ることになるので二乗平均で測る)。
    /// </summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Tree_MatchesDirectSum(bool neutral)
    {
        var (x, q) = Random(6000, 3, neutral);
        var tree = new CoulombTree(1);
        tree.Build(x, q, x.Length);
        var direct = new CoulombTree(1) { DirectThreshold = int.MaxValue };
        direct.Build(x, q, x.Length);
        double rms = 0; int m = 0;
        for (int i = 0; i < x.Length; i += 20) { rms += direct.Field(x[i], i).LengthSquared; m++; }
        rms = Math.Sqrt(rms / m);
        var errs = new List<double>();
        for (int i = 0; i < x.Length; i += 20) errs.Add((tree.Field(x[i], i) - direct.Field(x[i], i)).Length / rms);
        errs.Sort();
        Assert.True(errs[errs.Count / 2] < 1e-4, $"中央値 {errs[errs.Count / 2]}");
        Assert.True(errs[^1] < 1e-3, $"最大 {errs[^1]}");
        var again = new CoulombTree(1);
        again.Build(x, q, x.Length);
        Assert.Equal(tree.Field(x[5], 5), again.Field(x[5], 5));
        // 遠くの点 (系の大きさ a の約 20 倍) は根の節の展開 (四重極まで) で。打ち切りの誤差は主な項の (a/r)² 程度 (中性なら双極子が主)
        var far = new Vec3d(30, -20, 10);
        Assert.True((tree.Field(far) - direct.Field(far)).Length < 5e-3 * direct.Field(far).Length);
        Assert.Equal(direct.Energy(), tree.Energy(), Math.Abs(direct.Energy()) * 1e-4);
    }

    /// <summary>粒子が多いとき (θ = 0.5) の木: 誤差の中央値 3e-3 未満、最大 3e-2 未満 (電場の二乗平均に対する比。正負が打ち消す系で中央値 2.2e-3)。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void LargeTree_IsAccurateEnough(bool neutral)
    {
        int n = CoulombTree.LargeThreshold + 5000;
        Assert.Equal(0.5, CoulombTree.ThetaFor(n));
        var (x, q) = Random(n, 4, neutral);
        var tree = new CoulombTree(1, CoulombTree.ThetaFor(n));
        tree.Build(x, q, n);
        var direct = new CoulombTree(1) { DirectThreshold = int.MaxValue };
        direct.Build(x, q, n);
        var idx = Enumerable.Range(0, 300).Select(k => k * (n / 300)).ToArray();
        var ed = idx.AsParallel().AsOrdered().Select(i => direct.Field(x[i], i)).ToArray();
        double rms = Math.Sqrt(ed.Average(e => e.LengthSquared));
        var errs = idx.Select((i, k) => (tree.Field(x[i], i) - ed[k]).Length / rms).OrderBy(v => v).ToList();
        Assert.True(errs[errs.Count / 2] < 3e-3, $"中央値 {errs[errs.Count / 2]}");
        Assert.True(errs[^1] < 3e-2, $"最大 {errs[^1]}");
    }

    /// <summary>GPU 版 (ILGPU の CPU 実行で確かめる) は CPU 版の木と丸めの違い程度で一致し、何度回しても同じ。木の外の点 (self = −1) も。</summary>
    [Fact]
    public void GpuTree_MatchesCpu_AndDeterministic()
    {
        var (x, q) = Random(5000, 5, true);
        var tree = new CoulombTree(Kc, 0.25, 1e-3);
        tree.Build(x, q, x.Length);
        using var dev = ComputeDevice.Create(DevicePreference.Cpu);
        using var g = new GpuCoulomb(dev.Accelerator);
        var pts = x.Append(new Vec3d(0.1, 0.2, 3)).ToArray();
        var self = Enumerable.Range(0, x.Length).Append(-1).ToArray();
        var e1 = new Vec3d[pts.Length]; var e2 = new Vec3d[pts.Length];
        g.Fields(tree, x, q, pts, self, pts.Length, e1);
        g.Fields(tree, x, q, pts, self, pts.Length, e2);
        for (int i = 0; i < pts.Length; i += 7)
        {
            var c = tree.Field(pts[i], self[i]);
            Assert.True((e1[i] - c).Length <= 1e-12 * c.Length + 1e-300, $"点 {i}: {e1[i]} と {c}");
            Assert.Equal(e1[i], e2[i]);
        }
    }

    private static EntityDocument Set(long id, ParticleSetComponent p, Vec3d at = default)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = $"粒子 {id}", Transform = new Transform(at, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(ParticleSetComponent.Name, p);
        return e;
    }

    private static SceneDocument Scene(double dt)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = dt;
        return s;
    }

    private static EmState Em(SimulationHost h) => (EmState)h.State!.Modules[ElectromagnetismModule.ModuleIdValue];

    /// <summary>2 個の陽子は反発し、運動エネルギー + 静電エネルギーが保たれる (蛙跳びの 2 次の誤差、刻み t0/200 で 1e-5)。運動量は 0 のまま。</summary>
    [Fact]
    public void TwoProtons_ConserveEnergyAndMomentum()
    {
        double r0 = 1e-9, e2 = Kc * K.ElementaryCharge * K.ElementaryCharge;
        double t0 = Math.Sqrt(K.ProtonMass * r0 * r0 * r0 / e2);   // 時間の尺度
        var s = Scene(t0 / 200);
        s.Entities.Add(Set(1, new ParticleSetComponent { Species = "proton", Count = 1, Distribution = "point" }, new Vec3d(-r0 / 2, 0, 0)));
        s.Entities.Add(Set(2, new ParticleSetComponent { Species = "proton", Count = 1, Distribution = "point" }, new Vec3d(r0 / 2, 0, 0)));
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        double E() { var p = Em(h).Sets; return 0.5 * K.ProtonMass * (p.U[0].LengthSquared + p.U[1].LengthSquared) + e2 / (p.X[0] - p.X[1]).Length; }
        double e0 = E();
        h.StepFrames(4000);
        Assert.True(Math.Abs(E() / e0 - 1) < 1e-5, $"{E() / e0 - 1}");
        var sets = Em(h).Sets;
        Assert.True((sets.U[0] + sets.U[1]).Length < 1e-12 * sets.U[0].Length);
        Assert.True((sets.X[1] - sets.X[0]).Length > 10 * r0);
    }

    /// <summary>
    /// V07-7: プラズマ振動。動かないイオンの一様な球 (半径 1.5) の中で、つり合いの半径 1 の電子の球を半径方向に縮めて放すと、
    /// 電子の各殻は λ'' = −(ωp²/3)(λ³ − 1)/λ² (λ は半径の比、ωp = √(ne²/(ε0 m))) で伸び縮みする (ガウスの法則。電子はイオンの球の外へ出ない)。
    /// 振幅が小さければ周期は 2π/ωp。振幅 25% の周期をこの式から求め、粒子の計算と比べる (2%)。
    /// 振幅を大きめにするのは、乱雑な配置から生じる加熱 (粒子 1 個あたり ~ke²/d) より振動のエネルギーを十分大きくするため。
    /// </summary>
    [Fact]
    public void V07_7_PlasmaOscillation()
    {
        const int ne = 600, ni = 2025;   // イオンの密度 = 電子のつり合いの密度 (600 / 1³ = 2025 / 1.5³)
        double alpha = 0.25, density = ne / (4.0 / 3 * Math.PI);
        double wp = Math.Sqrt(density * K.ElementaryCharge * K.ElementaryCharge / (K.Epsilon0 * K.ElectronMass));
        double expect = OscillationPeriod(wp, 1 - alpha);
        Assert.Equal(2 * Math.PI / wp, OscillationPeriod(wp, 1 - 1e-4), 2 * Math.PI / wp * 1e-6);   // 小さな振幅では 2π/ωp
        var s = Scene(expect / 50);
        s.Entities.Add(Set(1, new ParticleSetComponent { Species = "custom", Mass = 1e-20, ChargeNumber = 1, Count = ni, Scale = 1.5, Seed = 11, Softening = 0.05 }));
        s.Entities.Add(Set(2, new ParticleSetComponent { Species = "electron", Count = ne, Scale = 1 - alpha, Seed = 12, Softening = 0.05 }));
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        double Rms() { var p = Em(h).Sets; double r2 = 0; for (int i = ni; i < ni + ne; i++) r2 += p.X[i].LengthSquared; return Math.Sqrt(r2 / ne); }
        var t = new List<double> { 0 }; var r = new List<double> { Rms() };
        for (int k = 0; k < 165; k++) { h.StepFrames(1); t.Add(h.Time); r.Add(Rms()); }
        // 半径の二乗平均の極大 (伸びきった時刻) の間隔が周期
        var maxima = new List<double>();
        for (int k = 1; k < r.Count - 1; k++)
            if (r[k] > r[k - 1] && r[k] >= r[k + 1])
            {
                double a = r[k - 1], b = r[k], c = r[k + 1], dt = t[k] - t[k - 1];
                maxima.Add(t[k] + 0.5 * dt * (a - c) / (a - 2 * b + c));   // 放物線で補間
            }
        Assert.True(maxima.Count >= 2, $"極大 {maxima.Count} 個");
        double measured = (maxima[^1] - maxima[0]) / (maxima.Count - 1);

        Assert.True(Math.Abs(measured / expect - 1) < 0.02, $"周期の比 {measured / expect} (極大 {maxima.Count} 個)");
    }

    /// <summary>λ'' = −(ωp²/3)(λ³ − 1)/λ² を λ(0) = λ0、λ'(0) = 0 から RK4 で解いた周期。</summary>
    private static double OscillationPeriod(double wp, double lambda0)
    {
        double A(double l) => -(wp * wp / 3) * (l * l * l - 1) / (l * l);
        double h = 2 * Math.PI / wp / 1e5, l = lambda0, v = 0, t = 0;
        bool rising = false;
        while (true)
        {
            double k1x = v, k1v = A(l);
            double k2x = v + 0.5 * h * k1v, k2v = A(l + 0.5 * h * k1x);
            double k3x = v + 0.5 * h * k2v, k3v = A(l + 0.5 * h * k2x);
            double k4x = v + h * k3v, k4v = A(l + h * k3x);
            double vn = v + h / 6 * (k1v + 2 * k2v + 2 * k3v + k4v);
            double ln = l + h / 6 * (k1x + 2 * k2x + 2 * k3x + k4x);
            if (vn > 0) rising = true;
            if (rising && vn <= 0) return 2 * (t + h * v / (v - vn));   // 最小から最大までが半周期
            l = ln; v = vn; t += h;
        }
    }

    /// <summary>
    /// V07-5: ラザフォード散乱。固定した金の原子核 (79e) に一様な α 粒子の束を当てると、散乱角 θ は衝突径数 b と
    /// tan(θ/2) = d/(2b) (d = 2kqQ/(mv²)) の関係を満たし、その結果 角度の分布は 1/sin⁴(θ/2) に従う (統計誤差内)。
    /// α 粒子は試験粒子 (粒子どうしの力なし)。
    /// </summary>
    [Fact]
    public void V07_5_RutherfordScattering()
    {
        const int n = 4000;
        double mass = 6.644657e-27, q = 2 * K.ElementaryCharge, big = 79 * K.ElementaryCharge, v = 1e6;
        double d = 2 * Kc * q * big / (mass * v * v), w = 3 * d, start = 300 * d;
        var s = Scene(d / (10 * v));
        s.Entities.Add(Set(1, new ParticleSetComponent
        {
            Species = "custom", Mass = mass, ChargeNumber = 2, Count = n, Distribution = "box", Scale = w,
            Velocity = new Vec3d(v, 0, 0), Interacting = false, Seed = 5,
        }, new Vec3d(-start, 0, 0)));
        var nucleus = new EntityDocument { Id = new EntityId(9), Name = "原子核" };
        nucleus.SetComponent(ElectromagneticFieldComponent.Name, new ElectromagneticFieldComponent { Kind = "pointCharge", Charge = big });
        s.Entities.Add(nucleus);
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        var x0 = Em(h).Sets.X.ToArray();
        int steps = (int)Math.Ceiling((2 * start + 2 * w) / (v * d / (10 * v))) + 100;
        h.StepFrames(steps);
        var p = Em(h).Sets;
        Assert.All(p.X, x => Assert.True(x.Length > start * 0.95));
        double Theta(double b) => 2 * Math.Atan(d / (2 * b));
        double Bof(double th) => d / 2 / Math.Tan(th / 2);
        var bins = new[] { (20.0, 40.0), (40.0, 60.0), (60.0, 90.0), (90.0, 160.0) };
        var count = new int[bins.Length];
        for (int i = 0; i < n; i++)
        {
            double b = Math.Sqrt(x0[i].Y * x0[i].Y + x0[i].Z * x0[i].Z);
            double th = Math.Acos(Math.Clamp(p.U[i].X / p.U[i].Length, -1, 1));
            if (b < Bof(20 * Math.PI / 180)) Assert.True(Math.Abs(th - Theta(b)) < 0.01, $"b={b / d}d: {th} vs {Theta(b)}");
            double deg = th * 180 / Math.PI;
            for (int k = 0; k < bins.Length; k++) if (deg >= bins[k].Item1 && deg < bins[k].Item2) count[k]++;
        }
        double areal = n / (2 * w * 2 * w);
        for (int k = 0; k < bins.Length; k++)
        {
            // 1/sin⁴(θ/2) の分布を角度の範囲で積分したもの = 衝突径数の輪の面積 × 面密度
            double b1 = Bof(bins[k].Item1 * Math.PI / 180), b2 = Bof(bins[k].Item2 * Math.PI / 180);
            double expect = areal * Math.PI * (b1 * b1 - b2 * b2);
            Assert.True(Math.Abs(count[k] - expect) < 4 * Math.Sqrt(expect), $"{bins[k]}: {count[k]} vs {expect}");
        }
    }

    private static EntityDocument Ball(long id, Vec3d at, double charge)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = $"球 {id}", Transform = new Transform(at, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.05 });
        e.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 1000 });
        e.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid" });
        e.SetComponent(ChargeComponent.Name, new ChargeComponent { Value = charge });
        return e;
    }

    /// <summary>電荷を持つ 2 つの剛体は反発し、静電エネルギーを含めて全エネルギーが保たれる。運動量は 0 のまま。</summary>
    [Fact]
    public void ChargedBodies_RepelAndConserveEnergy()
    {
        var s = Scene(1e-3);
        s.Entities.Add(Ball(1, new Vec3d(-0.5, 0, 0), 1e-5));
        s.Entities.Add(Ball(2, new Vec3d(0.5, 0, 0), 2e-5));
        using var h = new SimulationHost([new BodiesModule(), new ElectromagnetismModule()]);
        h.Load(s);
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        double e0 = BodiesMonitoring.TotalEnergy(b);
        Assert.Equal(Kc * 2e-10 / 1.0, BodiesMonitoring.PotentialEnergy(b), 1e-9);
        h.StepFrames(1000);
        b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        Assert.True(b.Position[0].X < -0.6 && b.Position[1].X > 0.55);
        Assert.True(Math.Abs(BodiesMonitoring.TotalEnergy(b) / e0 - 1) < 1e-6, $"{BodiesMonitoring.TotalEnergy(b) / e0 - 1}");
        Assert.True(BodiesMonitoring.Momentum(b).Length < 1e-9 * b.Mass[0] * b.Velocity[0].Length + 1e-15);
    }

    /// <summary>
    /// 荷電粒子と電荷を持つ剛体は互いに押し合い、全体の運動量がほぼ保たれる (S13-T08: 両方がステップの初めの写しを外挿して読むので、
    /// ずれは刻みの 2 乗。以前の 1 ステップ遅れの連成では 1% だった)。
    /// </summary>
    [Fact]
    public void ParticleAndBody_PushEachOther()
    {
        var s = Scene(1e-4);
        s.Entities.Add(Ball(1, Vec3d.Zero, 1e-6));
        s.Entities.Add(Set(2, new ParticleSetComponent { Species = "custom", Mass = 1e-3, ChargeNumber = 1e-6 / K.ElementaryCharge, Count = 1, Distribution = "point" }, new Vec3d(0.3, 0, 0)));
        using var h = new SimulationHost([new BodiesModule(), new ElectromagnetismModule()]);
        h.Load(s);
        h.StepFrames(2000);
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        var p = Em(h).Sets;
        var pb = b.Mass[0] * b.Velocity[0]; var pp = 1e-3 * p.U[0];
        Assert.True(pb.X < 0 && pp.X > 0);
        Assert.True((pb + pp).Length < 1e-4 * pp.Length, $"{(pb + pp).Length / pp.Length}");
    }
}
