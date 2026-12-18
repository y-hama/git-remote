using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Statistical;
using Env3D.Simulation.Control;
using Env3D.Simulation.Grids;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Statistical;

/// <summary>物体の温度と熱伝導 (設計 08 §4、S08-T03)。</summary>
public sealed class HeatConductionTests(ITestOutputHelper output)
{
    private static int _id = 100;

    private static EntityDocument Entity(string name, ShapeComponent shape, Vec3d pos, PhysicalMaterialComponent pm, BodyComponent? body)
    {
        var e = new EntityDocument { Id = new EntityId(++_id), Name = name, Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, shape);
        pm.Emissivity = 0;   // 伝導・接触・熱伝達だけを調べる (放射は RadiationTests、S08-T04)
        e.SetComponent(CommonComponents.PhysicalMaterial, pm);
        if (body is not null) e.SetComponent(BodyComponent.Name, body);
        return e;
    }

    private static EntityDocument Bath(double t, double h)
    {
        var e = new EntityDocument { Id = new EntityId(++_id), Name = "空気" };
        e.SetComponent(HeatBathComponent.Name, new HeatBathComponent { Temperature = t, Friction = 0, HeatTransfer = h });
        return e;
    }

    private static SimulationHost Run(SceneDocument s)
    {
        var h = new SimulationHost([new BodiesModule(), new StatisticalModule()]);
        h.Load(s);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        return h;
    }

    private static BodiesState Bodies(SimulationHost h) => (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];

    private static PhysicalMaterialComponent Aluminium(double t0) => new()
    { Density = 2700, SpecificHeat = 897, ThermalConductivity = 237, ContactConductance = 1000, InitialTemperature = t0, YoungModulus = 6.9e10, PoissonRatio = 0.33 };

    /// <summary>
    /// V08-5: 浮かんだアルミの球 (400 K) を 300 K の空気 (熱伝達係数 h = 1000 W/(m²·K)) に置く。
    /// T − T_env の対数の傾きから求めた時定数が m c / (h A) と 1% で一致する。熱エネルギー + 出た熱 は一定。
    /// </summary>
    [Fact]
    public void V08_5_NewtonCooling_TimeConstant()
    {
        double r = 0.05, h = 1000, tEnv = 300, t0 = 400, dt = 0.05;
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = dt;
        s.Entities.Add(Entity("球", new ShapeComponent { Kind = "sphere", Radius = r }, Vec3d.Zero, Aluminium(t0), new BodyComponent()));
        s.Entities.Add(Bath(tEnv, h));
        using var host = Run(s);
        var b = Bodies(host);
        double m = b.Mass[0], c = 897, area = 4 * Math.PI * r * r, tau = m * c / (h * area);
        double e0 = b.Thermal.Energy();
        host.StepFrames((int)Math.Round(tau / dt));
        b = Bodies(host);
        double t1 = b.Thermal.RigidT[0], time = host.Time;
        double measured = -time / Math.Log((t1 - tEnv) / (t0 - tEnv));
        output.WriteLine($"τ = {tau:F3} s, 測った τ = {measured:F3} s (誤差 {measured / tau - 1:E2}), T = {t1:F3} K");
        Assert.InRange(measured / tau - 1, -0.01, 0.01);
        Assert.InRange((b.Thermal.Energy() + b.Thermal.HeatOut - e0) / (m * c * (t0 - tEnv)), -1e-9, 1e-9);
        // 小さいビオ数なので集中定数モデルの範囲内
        Assert.True(BodiesApproximations.Biot(b, 0) < BodiesApproximations.BiotLimit);
    }

    /// <summary>
    /// 細い棒 (長さ 1 m、熱拡散率 α = k/(ρc) = 1e-3 m²/s) の一端を 400 K に保つ (大きなコンダクタンスで熱の溜めにつなぐ)。
    /// 時刻 t の温度は半無限の棒の解 T0 + ΔT erfc(x / (2√(αt)))。分割を細かくすると誤差が減り、細かい分割で 1% 以内。
    /// </summary>
    private (double Error, int Nodes) Rod(int resolution, double dt)
    {
        double half = 0.5, side = 0.05, t0 = 300, t1 = 400, alpha = 1e-3, tEnd = 10;
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        var pm = new PhysicalMaterialComponent { Density = 1000, SpecificHeat = 1, ThermalConductivity = alpha * 1000 * 1, InitialTemperature = t0, YoungModulus = 1e9 };
        s.Entities.Add(Entity("棒", new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(half, side, side) }, Vec3d.Zero, pm,
            new BodyComponent { Kind = "deformable", Resolution = resolution }));
        var b = BodiesState.Build(s, null);
        var th = b.Thermal;
        var end = Enumerable.Range(0, b.Soft.NodeCount).Where(i => b.Soft.X[i].X < -half + 1e-9).ToArray();
        int steps = (int)Math.Round(tEnd / dt);
        for (int k = 0; k < steps; k++) th.StepWithNodeReservoir(dt, end, 1e4, t1);
        double err = 0, scale = 2 * Math.Sqrt(alpha * tEnd);
        for (int i = 0; i < b.Soft.NodeCount; i++)
        {
            double x = b.Soft.X[i].X + half;
            double exact = t0 + (t1 - t0) * (1 - ParticleStatistics.Erf(x / scale));
            err = Math.Max(err, Math.Abs(th.NodeT[i] - exact) / (t1 - t0));
        }
        return (err, b.Soft.NodeCount);
    }

    [Fact]
    public void V08_4_RodHeatedAtOneEnd_MatchesErrorFunction_AndConverges()
    {
        var coarse = Rod(20, 0.05);
        var fine = Rod(40, 0.0125);
        output.WriteLine($"分割 20: 誤差 {coarse.Error:E2} (頂点 {coarse.Nodes})、分割 40: 誤差 {fine.Error:E2} (頂点 {fine.Nodes})");
        Assert.True(fine.Error < coarse.Error);
        Assert.True(fine.Error < 0.01, $"誤差 {fine.Error:E2}");
    }

    /// <summary>
    /// 接触: 300 K のアルミの箱 (一辺 0.2 m) が 400 K の固定した床に載る。接触面の面積は箱の底面 (0.04 m²)、
    /// h_c は 1000 と 1000 の直列で 500 W/(m²·K)。温度は時定数 m c / (h_c A) で床の温度へ近づく (1%)。
    /// </summary>
    [Fact]
    public void RigidBox_OnHotFloor_HeatsThroughContactFace()
    {
        double a = 0.1, dt = 1.0 / 60;
        var s = new SceneDocument();
        s.Settings.BaseDt = dt;
        var floor = Aluminium(400); floor.Fixed = true;
        s.Entities.Add(Entity("床", new ShapeComponent { Kind = "plane" }, Vec3d.Zero, floor, null));
        s.Entities.Add(Entity("箱", new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(a, a, a) }, new Vec3d(0, a, 0), Aluminium(300), new BodyComponent()));
        using var host = Run(s);
        var b = Bodies(host);
        double cap = b.Thermal.RigidCap[0], g = 500 * (2 * a) * (2 * a), tau = cap / g;
        double e0 = b.Thermal.Energy();
        host.StepFrames(600);
        b = Bodies(host);
        double t = host.Time, temp = b.Thermal.RigidT[0];
        double expected = 400 - 100 * Math.Exp(-t / tau);
        output.WriteLine($"τ = {tau:F1} s, t = {t:F2} s, T = {temp:F4} K (予想 {expected:F4} K)");
        Assert.InRange((temp - 300) / (expected - 300) - 1, -0.01, 0.01);
        Assert.InRange((b.Thermal.Energy() + b.Thermal.HeatOut - e0) / (cap * 100), -1e-9, 1e-9);
    }

    /// <summary>熱い剛体の箱が冷たい剛体の箱に載ると、熱が上から下へ流れ、2 つの熱エネルギーの和は保たれる (固定物は同じ温度で熱を出し入れしない)。</summary>
    [Fact]
    public void StackedBoxes_ExchangeHeat_ConservingEnergy()
    {
        double a = 0.1;
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 60;
        var floor = Aluminium(300); floor.Fixed = true; floor.ContactConductance = 0;   // 床とは熱をやり取りしない
        s.Entities.Add(Entity("床", new ShapeComponent { Kind = "plane" }, Vec3d.Zero, floor, null));
        s.Entities.Add(Entity("下", new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(a, a, a) }, new Vec3d(0, a, 0), Aluminium(300), new BodyComponent()));
        s.Entities.Add(Entity("上", new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(a, a, a) }, new Vec3d(0, 3 * a, 0), Aluminium(500), new BodyComponent()));
        using var host = Run(s);
        double e0 = Bodies(host).Thermal.Energy();
        host.StepFrames(600);
        var b = Bodies(host);
        output.WriteLine($"下 {b.Thermal.RigidT[0]:F3} K、上 {b.Thermal.RigidT[1]:F3} K");
        Assert.True(b.Thermal.RigidT[0] > 300.5 && b.Thermal.RigidT[1] < 499.5);
        Assert.Equal(0, b.Thermal.HeatOut);
        Assert.InRange(b.Thermal.Energy() / e0 - 1, -1e-12, 1e-12);
    }

    /// <summary>変形体の箱が熱い床に載ると、底の頂点から温まり、上の方ほど低い。熱エネルギー + 出た熱 は一定。</summary>
    [Fact]
    public void SoftBlock_OnHotFloor_HeatsFromBottom()
    {
        double a = 0.1;
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 60;
        var floor = Aluminium(400); floor.Fixed = true;
        s.Entities.Add(Entity("床", new ShapeComponent { Kind = "plane" }, Vec3d.Zero, floor, null));
        var pm = new PhysicalMaterialComponent { Density = 1000, SpecificHeat = 100, ThermalConductivity = 1, ContactConductance = 1000, InitialTemperature = 300, YoungModulus = 1e6, PoissonRatio = 0.3 };
        s.Entities.Add(Entity("塊", new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(a, a, a) }, new Vec3d(0, a, 0), pm,
            new BodyComponent { Kind = "deformable", Resolution = 5, Damping = 20 }));
        using var host = Run(s);
        double e0 = Bodies(host).Thermal.Energy();
        host.StepFrames(120);
        var b = Bodies(host);
        var soft = b.Soft; var th = b.Thermal;
        double bottom = 0, top = 0; int nb = 0, nt = 0;
        for (int i = 0; i < soft.NodeCount; i++)
        {
            if (soft.X[i].Y < 0.01) { bottom += th.NodeT[i]; nb++; }
            if (soft.X[i].Y > 2 * a - 0.01) { top += th.NodeT[i]; nt++; }
        }
        bottom /= nb; top /= nt;
        output.WriteLine($"底 {bottom:F3} K、上 {top:F3} K、熱 {th.HeatOut:E3} J");
        Assert.True(bottom > top + 1 && bottom > 301 && bottom < 400);
        Assert.True(th.HeatOut < 0);   // 床から入った
        Assert.InRange((th.Energy() + th.HeatOut - e0) / -th.HeatOut, -1e-6, 1e-6);
    }

    [Fact]
    public void HullArea_OfSquare()
    {
        var p = new List<(double, double)> { (0, 0), (1, 0), (1, 1), (0, 1), (0.5, 0.5) };
        Assert.Equal(1, BodyThermal.HullArea(p), 12);
    }
}
