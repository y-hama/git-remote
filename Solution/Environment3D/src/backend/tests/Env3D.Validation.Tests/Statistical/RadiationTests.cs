using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Statistical;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Statistical;

/// <summary>熱放射 (設計 08 §5、S08-T04)。</summary>
public sealed class RadiationTests
{
    private const double Sigma = 5.670374419e-8;
    private static int _id = 500;

    private static EntityDocument Entity(string name, ShapeComponent shape, Vec3d pos, PhysicalMaterialComponent pm, bool body)
    {
        var e = new EntityDocument { Id = new EntityId(++_id), Name = name, Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, shape);
        e.SetComponent(CommonComponents.PhysicalMaterial, pm);
        if (body) e.SetComponent(BodyComponent.Name, new BodyComponent());
        return e;
    }

    private static EntityDocument Environment(double t)
    {
        var e = new EntityDocument { Id = new EntityId(++_id), Name = "環境" };
        e.SetComponent(RadiativeEnvironmentComponent.Name, new RadiativeEnvironmentComponent { Temperature = t });
        return e;
    }

    private static PhysicalMaterialComponent Steel(double t0, double eps) => new()
    { Density = 7800, SpecificHeat = 500, ThermalConductivity = 50, InitialTemperature = t0, Emissivity = eps };

    private static SceneDocument Scene(double dt)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = dt;
        return s;
    }

    private static SimulationHost Run(SceneDocument s)
    {
        var h = new SimulationHost([new BodiesModule(), new StatisticalModule()]);
        h.Load(s);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        return h;
    }

    private static BodiesState Bodies(SimulationHost h) => (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];

    /// <summary>dT/dt = −k (T⁴ − Te⁴) を 4 次のルンゲ・クッタ法で細かく解く (基準解)。</summary>
    private static double Reference(double t0, double te, double k, double time)
    {
        int n = 200000; double h = time / n, t = t0;
        double F(double x) => -k * (x * x * x * x - te * te * te * te);
        for (int i = 0; i < n; i++)
        {
            double k1 = F(t), k2 = F(t + 0.5 * h * k1), k3 = F(t + 0.5 * h * k2), k4 = F(t + h * k3);
            t += h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
        }
        return t;
    }

    /// <summary>
    /// V08-6: 真空中の鉄の球 (1000 K、ε = 0.8) が 300 K の環境へ放射で冷える。温度の変化が
    /// dT/dt = −εσA(T⁴ − T_env⁴)/(mc) の解と 1% で一致する (温度の下がった分に対して)。熱エネルギー + 出た熱 は一定。
    /// </summary>
    [Fact]
    public void V08_6_RadiativeCooling()
    {
        double r = 0.01, t0 = 1000, te = 300, eps = 0.8, dt = 0.05, time = 100;
        var s = Scene(dt);
        s.Entities.Add(Entity("鉄の球", new ShapeComponent { Kind = "sphere", Radius = r }, Vec3d.Zero, Steel(t0, eps), true));
        s.Entities.Add(Environment(te));
        using var host = Run(s);
        var b = Bodies(host);
        double e0 = b.Thermal.Energy();
        host.StepFrames((int)Math.Round(time / dt));
        double m = 7800 * 4.0 / 3 * Math.PI * r * r * r, a = 4 * Math.PI * r * r;
        double expect = Reference(t0, te, eps * Sigma * a / (m * 500), time);
        double got = b.Thermal.RigidT[0];
        Assert.True(Math.Abs(got - expect) < 0.01 * (t0 - expect), $"{got:F2} K (基準 {expect:F2} K)");
        Assert.Equal(1.0, b.Thermal.Radiation.FEnv[0], 12);   // 何もないので全部が環境へ
        Assert.Equal(e0, b.Thermal.Energy() + b.Thermal.HeatOut, e0 * 1e-9);
        Assert.Equal(b.Thermal.HeatOut, b.Thermal.Radiated, Math.Abs(b.Thermal.HeatOut) * 1e-12);
    }

    /// <summary>形態係数: 無限の平面の近くの小さな球から平面へは 1/2。6 枚の平面で閉じた部屋の中の球から壁へは合計 1 (環境へは 0)。</summary>
    [Fact]
    public void ViewFactors()
    {
        var s = Scene(0.01);
        s.Entities.Add(Entity("球", new ShapeComponent { Kind = "sphere", Radius = 0.01 }, new Vec3d(0, 0.5, 0), Steel(1000, 0.8), true));
        s.Entities.Add(Entity("床", new ShapeComponent { Kind = "plane" }, Vec3d.Zero, new PhysicalMaterialComponent { Fixed = true, Emissivity = 0.9 }, false));
        using var h = Run(s);
        h.StepFrames(1);
        var rad = Bodies(h).Thermal.Radiation;
        Assert.Equal(0.5, rad.F[0][1], 0.05);   // 1,024 本の標準誤差 0.016
        Assert.Equal(1, rad.F[0][1] + rad.FEnv[0], 12);

        var s2 = Scene(0.01);
        s2.Entities.Add(Entity("球", new ShapeComponent { Kind = "sphere", Radius = 0.05 }, Vec3d.Zero, Steel(1000, 0.8), true));
        // 平面は局所 +y が外 (物体のない側)。部屋の内側を向けて 6 面に置く
        var walls = new (Vec3d P, Quatd Q)[]
        {
            (new Vec3d(0, -0.5, 0), Quatd.Identity), (new Vec3d(0, 0.5, 0), Quatd.FromAxisAngle(new Vec3d(1, 0, 0), Math.PI)),
            (new Vec3d(-0.5, 0, 0), Quatd.FromAxisAngle(new Vec3d(0, 0, 1), -Math.PI / 2)), (new Vec3d(0.5, 0, 0), Quatd.FromAxisAngle(new Vec3d(0, 0, 1), Math.PI / 2)),
            (new Vec3d(0, 0, -0.5), Quatd.FromAxisAngle(new Vec3d(1, 0, 0), Math.PI / 2)), (new Vec3d(0, 0, 0.5), Quatd.FromAxisAngle(new Vec3d(1, 0, 0), -Math.PI / 2)),
        };
        foreach (var (p, q) in walls)
        {
            var w = Entity("壁", new ShapeComponent { Kind = "plane" }, p, new PhysicalMaterialComponent { Fixed = true, Emissivity = 1, InitialTemperature = 300 }, false);
            w.Transform = new Transform(p, q, new Vec3d(1, 1, 1));
            s2.Entities.Add(w);
        }
        using var h2 = Run(s2);
        h2.StepFrames(1);
        var r2 = Bodies(h2).Thermal.Radiation;
        Assert.Equal(Vec3d.Zero, Bodies(h2).Pose(0).Position);
        Assert.Equal(0, r2.FEnv[0]);
        Assert.Equal(1, r2.F[0].Sum(), 12);
    }

    /// <summary>
    /// 2 つの剛体の間の放射: 熱いほうから冷たいほうへ熱が移り、2 つの熱エネルギー + 外へ出た熱 は一定。
    /// 環境を同じ温度にした閉じた箱の中では、2 つは同じ温度に近づく。
    /// </summary>
    [Fact]
    public void TwoBodies_ExchangeAndConserve()
    {
        var s = Scene(0.05);
        s.Entities.Add(Entity("熱い球", new ShapeComponent { Kind = "sphere", Radius = 0.02 }, new Vec3d(-0.03, 0, 0), Steel(1200, 0.9), true));
        s.Entities.Add(Entity("冷たい球", new ShapeComponent { Kind = "sphere", Radius = 0.02 }, new Vec3d(0.03, 0, 0), Steel(300, 0.9), true));
        using var h = Run(s);
        var b = Bodies(h);
        double e0 = b.Thermal.Energy();
        h.StepFrames(200);
        Assert.True(b.Thermal.RigidT[1] > 300.5, $"冷たい球 {b.Thermal.RigidT[1]:F2} K");
        Assert.True(b.Thermal.RigidT[0] < 1200);
        Assert.Equal(e0, b.Thermal.Energy() + b.Thermal.HeatOut, e0 * 1e-9);
        // 相反関係: 球どうしの形態係数は同じ大きさなので互いにほぼ等しい
        var f = b.Thermal.Radiation.F;
        Assert.Equal(f[0][1], f[1][0], 0.03);
    }

    /// <summary>
    /// S08-T07 精密再計算: 規則的な系 (放射で温度をやり取りする 2 球)。刻みを 1/4 にした再計算は警告なく同じ時刻に届き、
    /// 刻みを 1/4 にして進めた温度は元の温度と温度差の 1% 以内で合う (陰解法の誤差は刻みに比例)。
    /// </summary>
    [Fact]
    public void Recompute_RegularSystem()
    {
        SceneDocument Make()
        {
            var s = Scene(0.05);
            s.Entities.Add(Entity("熱い球", new ShapeComponent { Kind = "sphere", Radius = 0.02 }, new Vec3d(-0.03, 0, 0), Steel(1200, 0.9), true));
            s.Entities.Add(Entity("冷たい球", new ShapeComponent { Kind = "sphere", Radius = 0.02 }, new Vec3d(0.03, 0, 0), Steel(300, 0.9), true));
            return s;
        }
        var modules = new List<Env3D.Simulation.Modules.IPhysicsModule> { new BodiesModule(), new StatisticalModule() };
        using var host = new SimulationHost(modules);
        var log = new Env3D.Simulation.Persistence.RunLog(host);
        host.Load(Make());
        host.StepFrames(120);
        using (var re = Env3D.Simulation.Persistence.Recomputation.Run(log.Snapshot()!, modules, null, new Env3D.Simulation.Modules.Refinement(4), host))
        {
            Assert.Equal(host.Time, re.Result.ReachedTime, 12);
            Assert.True(re.Result.Steps >= 4 * host.Step.Value);
            Assert.False(re.Result.Warning, $"差 {re.Result.RelativeDiff:E2}");
        }
        var fine = Make();
        fine.Settings.BaseDt /= 4;
        using var h2 = Run(fine);
        while (h2.Time < host.Time - fine.Settings.BaseDt * 0.5) h2.StepFrames(1);
        Assert.Equal(host.Time, h2.Time, 9);
        var a = Bodies(host).Thermal.RigidT; var b = Bodies(h2).Thermal.RigidT;
        for (int i = 0; i < 2; i++) Assert.True(Math.Abs(a[i] - b[i]) < 0.01 * 900, $"球 {i}: {a[i]:F3} と {b[i]:F3}");
    }

    /// <summary>V08-8: 熱の収支と温度の範囲を監視し、収支の誤差は 1e-3 未満、範囲外の温度は 0。</summary>
    [Fact]
    public void V08_8_EnergyBalanceMonitored()
    {
        var s = Scene(0.05);
        s.Entities.Add(Entity("熱い球", new ShapeComponent { Kind = "sphere", Radius = 0.02 }, new Vec3d(-0.03, 0, 0), Steel(1200, 0.9), true));
        s.Entities.Add(Entity("冷たい球", new ShapeComponent { Kind = "sphere", Radius = 0.02 }, new Vec3d(0.03, 0, 0), Steel(300, 0.9), true));
        var h = new SimulationHost([new BodiesModule(), new StatisticalModule()]);
        using var _ = h;
        var m = new Env3D.Simulation.Diagnostics.InvariantMonitor(h, new Env3D.Simulation.Diagnostics.DiagnosticsHub());
        h.Load(s);
        h.StepFrames(200);
        var bal = m.Tracks.Single(x => x.Invariant.Key == "stat.energyBalance");
        var range = m.Tracks.Single(x => x.Invariant.Key == "stat.temperatureRange");
        Assert.True(bal.MaxError < 1e-3, $"{bal.MaxError:E2}");
        Assert.Equal(0, range.MaxError);
    }

    /// <summary>スナップショットから戻して進めても、続けて進めたときと同じ温度 (形態係数と乱数の回数を戻す)。</summary>
    [Fact]
    public void Snapshot_RestoresExactly()
    {
        SceneDocument Make()
        {
            var s = Scene(0.05);
            s.Entities.Add(Entity("球 1", new ShapeComponent { Kind = "sphere", Radius = 0.02 }, new Vec3d(-0.03, 0, 0), Steel(1200, 0.9), true));
            s.Entities.Add(Entity("箱", new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.02, 0.02, 0.02) }, new Vec3d(0.03, 0, 0), Steel(300, 0.9), true));
            return s;
        }
        using var a = Run(Make());
        a.StepFrames(13);
        using var ms = new MemoryStream();
        Env3D.Simulation.Persistence.Snapshot.Save(a, ms);
        a.StepFrames(17);
        double ta = Bodies(a).Thermal.RigidT[1];
        using var c = new SimulationHost([new BodiesModule(), new StatisticalModule()]);
        ms.Position = 0;
        Env3D.Simulation.Persistence.Snapshot.Load(c, ms);
        c.StepFrames(17);
        Assert.Equal(ta, Bodies(c).Thermal.RigidT[1]);
    }
}
