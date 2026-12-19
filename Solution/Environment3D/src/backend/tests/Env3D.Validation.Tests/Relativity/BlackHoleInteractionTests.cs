using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Relativity.Scene;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Relativity;

/// <summary>ブラックホールのそばの物体どうしの重力・衝突と、ブラックホールへの反作用 (吸い込み)。</summary>
public sealed class BlackHoleInteractionTests(ITestOutputHelper output)
{
    private static EntityDocument Ball(long id, Vec3d x, Vec3d v, double radius, double? mass = null, double restitution = 0.5, double friction = 0.6)
    {
        var e = BlackHoleSceneTests.Ball(id, x, v, Vec3d.Zero, radius);
        e.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent
        {
            Density = 1000, Mass = mass, Restitution = restitution, StaticFriction = friction, DynamicFriction = friction,
        });
        return e;
    }

    /// <summary>
    /// ブラックホールから 1e5 M 離れた所の 2 つの物体 (各 1e-4 M、間隔 20 M) が、互いの重力で円軌道の連星になり、周期がケプラーの
    /// 2π √(d³ / (G · 2m)) と 1e-4 で一致する (測ると 1.3e-7。ブラックホールの潮汐は 4e-8、相対論の補正は v² ≈ 2.5e-6)。連星のエネルギー
    /// Σ m (E − 1) + 重力のエネルギーが M/R = 1e-5 (相対) 以内で保たれる (物体どうしの重力をブラックホールの座標で平らな式で加えるので、
    /// 無限遠から見たエネルギーとの差は M/R の程度。測ると 2.2e-6)。
    /// </summary>
    [Fact]
    public void MutualGravity_BinaryOrbitsWithKeplerPeriod()
    {
        var scene = BlackHoleSceneTests.Scene(0, Vec3d.Zero, 1);
        var p = RelativityState.Build(scene, null, 1e-12);
        double L = p.LengthUnit, c = scene.Settings.Constants.C, m = 1e-4 * p.BlackHoleMass, d = 20, R = 1e5;
        double omega = Math.Sqrt(2e-4 / (d * d * d)), v = omega * d / 2;   // 幾何学単位
        double period = 2 * Math.PI / omega * p.TimeUnit;
        scene.Settings.BaseDt = period / 400;
        scene.Entities.Add(Ball(2, new Vec3d(R * L, -d / 2 * L, 0), new Vec3d(v * c, 0, 0), 0.5 * L, m));
        scene.Entities.Add(Ball(3, new Vec3d(R * L, d / 2 * L, 0), new Vec3d(-v * c, 0, 0), 0.5 * L, m));
        using var h = new SimulationHost([new BodiesModule(), new RelativityModule()]);
        h.Load(scene);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var s = (RelativityState)h.State!.Modules[RelativityModule.ModuleIdValue];
        double Angle() { var r = s.WorldPosition(1) - s.WorldPosition(0); return Math.Atan2(r.Y, r.X); }   // 世界の xy 面 (連星の軌道面)
        double Binding()
        {
            double e = s.PairPotential();
            for (int i = 0; i < 2; i++) e += s.Mass[i] * (s.Invariants(i).E - 1);
            return e;
        }
        double b0 = Binding(), a0 = Angle(), total = 0, prev = a0, tPrev = 0, tOrbit = double.NaN, worstB = 0;
        for (int f = 0; f < 500 && double.IsNaN(tOrbit); f++)
        {
            h.StepFrames(1);
            Assert.NotEqual(SimStatus.Faulted, h.Status);
            double a = Angle(), da = Math.IEEERemainder(a - prev, 2 * Math.PI), t = h.State.Time;
            if (total + da >= 2 * Math.PI) tOrbit = tPrev + (2 * Math.PI - total) / da * (t - tPrev);
            total += da; prev = a; tPrev = t;
            worstB = Math.Max(worstB, Math.Abs(Binding() / b0 - 1));
        }
        output.WriteLine($"モジュールの時刻 {s.CoordinateTime * p.TimeUnit:E9} / ホスト {h.State.Time:E9}、初めの距離 {d}、今の距離 {(s.GeometricPosition(1) - s.GeometricPosition(0)).Length:F6}");
        output.WriteLine($"周期 {tOrbit:E6} s (ケプラー {period:E6} s、{tOrbit / period - 1:E2})、連星のエネルギーのずれ {worstB:E2}、ブラックホールの速さ {s.BlackHoleVelocity.Length:E2} c");
        Assert.True(Math.Abs(tOrbit / period - 1) < 1e-4, $"{tOrbit / period - 1:E2}");
        Assert.True(worstB < 1e-5, $"{worstB:E2}");
    }

    /// <summary>
    /// ブラックホールから 1e4 M の所で 2 つの球 (半径 1 km) を相対速度 0.002 c で正面衝突させる。反発係数 1 なら相対速度が反転し (1e-4)、
    /// 失うエネルギーは 0。反発係数 0 なら離れる向きの相対速度が 0 になり、失うエネルギーが ½ μ v² (μ は換算質量) と 1e-3 で一致する。
    /// エネルギーの収支 (失った分を含む) は 1e-12 (相対、静止質量を含む値)。反発係数 0 では、くっついた後も互いの重力で押し合うので、接触の撃力を毎刻み与え続ける。
    /// </summary>
    [Theory]
    [InlineData(1.0)]
    [InlineData(0.0)]
    public void HeadOnCollision_RestitutionAndDissipation(double e)
    {
        var scene = BlackHoleSceneTests.Scene(0, Vec3d.Zero, 1e-3);
        var p = RelativityState.Build(scene, null, 1e-12);
        double L = p.LengthUnit, c = scene.Settings.Constants.C, R = 1e4 * L, v = 0.001 * c;
        scene.Entities.Add(Ball(2, new Vec3d(R, -5000, 0), new Vec3d(0, v, 0), 1000, restitution: e, friction: 0));
        scene.Entities.Add(Ball(3, new Vec3d(R, 5000, 0), new Vec3d(0, -v, 0), 1000, restitution: e, friction: 0));
        using var h = new SimulationHost([new BodiesModule(), new RelativityModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(scene);
        var s = (RelativityState)h.State!.Modules[RelativityModule.ModuleIdValue];
        double Rel() => (s.WorldVelocity(1) - s.WorldVelocity(0)).Y;
        double before = Rel();
        for (int f = 0; f < 40 && s.Collisions == 0; f++) h.StepFrames(1);
        h.StepFrames(5);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        Assert.True(s.Collisions > 0, "ぶつからない");
        double after = Rel();
        mon.Check(h);
        double bal = mon.Tracks.Single(k => k.Invariant.Key == "gr.energy").MaxError;
        double mu = s.Mass[0] / 2, expectLoss = 0.5 * mu * before * before / (c * c) * (1 - e * e);
        output.WriteLine($"e = {e}: 相対速度 {before:E4} → {after:E4} m/s、失ったエネルギー {s.Dissipated:E4} kg (予想 {expectLoss:E4})、衝突 {s.Collisions} 回、収支 {bal:E2}");
        if (e == 1)
        {
            Assert.True(Math.Abs(after / before + 1) < 1e-4, $"{after / before}");
            Assert.True(Math.Abs(s.Dissipated) < 1e-3 * 0.5 * mu * before * before / (c * c));
        }
        else
        {
            Assert.True(Math.Abs(after / before) < 1e-4, $"{after / before}");
            Assert.True(Math.Abs(s.Dissipated / expectLoss - 1) < 1e-3, $"{s.Dissipated / expectLoss}");
        }
        Assert.True(bal < 1e-12, $"収支 {bal:E2}");
    }

    /// <summary>
    /// 質量 μ M の物体を 6 M から静止させて落とすと、ブラックホールの質量が m E (E = √(1 − 2/6)) だけ増え、スピンは 0 のまま (動径の落下は角運動量 0)、
    /// 全体の運動量は 0 のまま (落ちる間にブラックホールが物体に引かれて得た運動量と、吸い込んだ物体の運動量が打ち消し合い、ブラックホールはほぼ止まる:
    /// 速さが μ に比べて小さい)。ブラックホールも物体に引かれて動く (有限の質量比の効果) ので、物体の E は落下中に μ の程度変わる:
    /// 増えた質量と m E の差が μ = 1e-4 で 6.5e-5、μ = 1e-6 で 6.5e-7 (μ に比例)。残る速さは 1.4e-5 μ。
    /// </summary>
    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-6)]
    public void Capture_AddsMassEnergyAndMomentumToBlackHole(double ratio)
    {
        var scene = BlackHoleSceneTests.Scene(0, Vec3d.Zero, 1e-4);
        var p = RelativityState.Build(scene, null, 1e-12);
        double L = p.LengthUnit, m0 = p.BlackHoleMass, m = ratio * m0;
        scene.Entities.Add(Ball(2, new Vec3d(6 * L, 0, 0), Vec3d.Zero, 10, m));
        using var h = new SimulationHost([new BodiesModule(), new RelativityModule()]);
        h.Load(scene);
        var s = (RelativityState)h.State!.Modules[RelativityModule.ModuleIdValue];
        double e0 = s.Invariants(0).E;
        for (int f = 0; f < 200 && !s.Captured[0]; f++) h.StepFrames(1);
        Assert.True(s.Captured[0]);
        double gain = s.BlackHoleMass - m0;
        var vBh = s.Frame.Rotate(s.BlackHoleVelocity);
        output.WriteLine($"μ = {ratio:E0}: E = {e0:F12} (√(2/3) = {Math.Sqrt(2.0 / 3):F12})、質量の増加 {gain / m:F12} m、スピン {s.Spacetime!.A:E2}、ブラックホールの速度 ({vBh.X:E3}, {vBh.Y:E3}, {vBh.Z:E3}) c");
        Assert.True(Math.Abs(e0 - Math.Sqrt(2.0 / 3)) < 1e-12);
        Assert.True(Math.Abs(gain / (m * e0) - 1) < 2 * ratio, $"{gain / (m * e0)}");
        Assert.True(s.Spacetime.A < 1e-10);
        Assert.True(vBh.Length < 1e-3 * ratio, $"運動量が残る {vBh.Length / ratio:E2} μ");
    }
}
