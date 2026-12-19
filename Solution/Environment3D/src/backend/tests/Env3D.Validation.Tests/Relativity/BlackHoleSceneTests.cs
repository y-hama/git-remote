using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Relativity.Scene;
using Env3D.Physics.Relativity.Spacetime;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Relativity;

/// <summary>S10-T02: シーンのブラックホールと、測地線で動く剛体 (相対論のモジュール)。</summary>
public sealed class BlackHoleSceneTests(ITestOutputHelper output)
{
    private const double SolarMass = 1.989e30;

    /// <summary>ブラックホール (太陽の 10 倍、スピン a、スピンの向きは世界の y、位置 center) だけのシーン。</summary>
    internal static SceneDocument Scene(double spin, Vec3d center, double baseDt)
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = baseDt;
        var bh = new EntityDocument { Id = new EntityId(1), Name = "ブラックホール", Transform = new Transform(center, Quatd.Identity, new Vec3d(1, 1, 1)) };
        bh.SetComponent(BlackHoleComponent.Name, new BlackHoleComponent { Mass = 10 * SolarMass, Spin = spin, SpinAxis = new Vec3d(0, 1, 0) });
        s.Entities.Add(bh);
        return s;
    }

    internal static EntityDocument Ball(long id, Vec3d x, Vec3d v, Vec3d w, double radius = 1)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = $"球 {id}", Transform = new Transform(x, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = radius });
        e.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 1000 });
        e.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid", Velocity = v, AngularVelocity = w });
        return e;
    }

    /// <summary>
    /// 赤道の順行の円軌道 (BL の半径 r) に置いた球が、シーンの中で (1) 単独の測地線と同じ軌道を進み、(2) 半径を保ち、角度が Ω t で進み
    /// (Ω = 1/(r^{3/2} + a)、座標時刻)、(3) 自転 (ω = 10 rad/s) の角度が固有時 τ = t/u^t の ω 倍になる (時間の遅れ)。
    /// a = 0.9、r = 10 M、約 10 周 (0.1 s)。保存量の監視の誤差は 1e-9 以下。
    /// </summary>
    [Fact]
    public void CircularOrbit_FollowsGeodesicWithTimeDilation()
    {
        const double a = 0.9, r = 10, omegaSpin = 10, dt = 1e-3;
        var center = new Vec3d(100, 5, -3);
        var scene = Scene(a, center, dt);
        var probe = RelativityState.Build(scene, null, 1e-12);
        double L = probe.LengthUnit, T = probe.TimeUnit, c = scene.Settings.Constants.C;
        var st = new KerrSchild(1, a);
        var (x0, u0) = GeodesicTests.Circular(st, r);
        // ブラックホールの座標の (x, y, z) は世界の (z 軸 → y 軸) の回転で移る
        var xw = center + probe.Frame.Rotate(L * x0);
        var vw = probe.Frame.Rotate(c / u0[0] * new Vec3d(u0[1], u0[2], u0[3]));
        var axisWorld = probe.Frame.Rotate(new Vec3d(0, 0, 1));
        Assert.True((axisWorld - new Vec3d(0, 1, 0)).Length < 1e-15);
        scene.Entities.Add(Ball(2, xw, vw, omegaSpin * axisWorld));

        using var h = new SimulationHost([new BodiesModule(), new RelativityModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(scene);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var s = (RelativityState)h.State!.Modules[RelativityModule.ModuleIdValue];
        var bodies = (BodiesState)h.State.Modules[BodiesModule.ModuleIdValue];
        Assert.Equal(0, bodies.Count);
        Assert.Equal(1, s.Count);
        // 同じ初期値の単独の測地線 (シーンの世界座標から戻した値で作る)
        var solo = new Geodesic(st, 0, s.GeometricPosition(0), s.FourVelocity(0).ToArray());
        h.StepFrames(100);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        double t = h.State.Time / T;
        Span<double> y = stackalloc double[8];
        Assert.True(solo.AdvanceToCoordinateTime(t, y, out double tauSolo));
        var x = s.GeometricPosition(0);
        double diff = (x - new Vec3d(y[1], y[2], y[3])).Length;
        // 半径と角度 (KS の角度も BL と r だけの関数の差なので Ω で進む)
        double rNow = st.R(x), phi = Math.Atan2(x.Y, x.X), om = 1 / (Math.Pow(r, 1.5) + a);
        double phase = Math.IEEERemainder(phi - om * t, 2 * Math.PI);
        // 自転: 世界の y 軸まわりの角度
        var q = s.Pose(0).Rotation;
        double spin = 2 * Math.Atan2(q.Y, q.W);
        double tau = t / u0[0], spinErr = Math.IEEERemainder(spin - omegaSpin * tau * T, 2 * Math.PI);
        mon.Check(h);
        double worst = mon.Tracks.Where(k => k.Invariant.Key.StartsWith("gr.")).Max(k => k.MaxError);
        output.WriteLine($"{t * om / (2 * Math.PI):F2} 周: 単独の測地線との差 {diff:E2}、半径 {rNow - r:E2}、位相 {phase:E2}、固有時 {s.Tau[0] - tau:E2} (単独 {tauSolo - tau:E2})、自転の角度 {spinErr:E2}、監視 {worst:E2}");
        Assert.True(diff < 1e-12 * r, $"単独との差 {diff}");
        Assert.True(Math.Abs(rNow - r) < 1e-8, $"半径 {rNow}");
        Assert.True(Math.Abs(phase) < 1e-8, $"位相 {phase}");
        Assert.True(Math.Abs(s.Tau[0] / tau - 1) < 1e-10, $"固有時 {s.Tau[0]} / {tau}");
        Assert.True(Math.Abs(spinErr) < 1e-9, $"自転 {spinErr}");
        Assert.True(worst < 1e-9, $"監視 {worst}");
        // 世界の姿勢と速度 (半径 r の円の速さ)
        var (p, _) = s.Pose(0);
        Assert.True(Math.Abs((p - center).Length / L - Math.Sqrt(r * r + a * a)) < 1e-8);
        Assert.Contains(mon.Tracks, k => k.Invariant.Key == "gr.carter");
    }

    /// <summary>
    /// シュワルツシルトで r0 = 6M に静止させた球はまっすぐ落ち、地平線 (2M) を越えると吸い込まれて止まり、描かれなくなる。
    /// 止めた時の固有時が、静止からの落下の厳密な解 τ = √(r0³/(2M)) (η + sin η)/2 (r = r0 (1 + cos η)/2) と 1e-9 で一致する。
    /// </summary>
    [Fact]
    public void RadialInfall_CapturedAtHorizon()
    {
        var scene = Scene(0, Vec3d.Zero, 1e-4);
        var probe = RelativityState.Build(scene, null, 1e-12);
        double r0 = 6;
        scene.Entities.Add(Ball(2, new Vec3d(r0 * probe.LengthUnit, 0, 0), Vec3d.Zero, Vec3d.Zero));
        using var h = new SimulationHost([new BodiesModule(), new RelativityModule()]);
        h.Load(scene);
        var s = (RelativityState)h.State!.Modules[RelativityModule.ModuleIdValue];
        int frames = 0;
        while (!s.Captured[0] && frames < 1000) { h.StepFrames(1); frames++; }
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        Assert.True(s.Captured[0], "吸い込まれない");
        double r = s.Radius(0), eta = Math.Acos(2 * r / r0 - 1), exact = Math.Sqrt(r0 * r0 * r0 / 2) * (eta + Math.Sin(eta)) / 2;
        output.WriteLine($"{frames} フレーム ({h.State.Time / probe.TimeUnit:F2} M) で吸い込まれた: r = {r:F6}、固有時 {s.Tau[0]:F9} (厳密 {exact:F9}、差 {s.Tau[0] - exact:E2})");
        Assert.True(r <= 2 * (1 + 1e-9));
        Assert.True(Math.Abs(s.Tau[0] - exact) < 1e-9 * exact, $"固有時 {s.Tau[0]} / {exact}");
        // 止まり、描かれない
        var before = s.Now.ToArray();
        h.StepFrames(3);
        Assert.Equal(before, s.Now);
        int hidden = 0;
        s.ReadSurfaces((id, v, tri) => { if (id == new EntityId(2) && tri.Length == 0) hidden++; });
        Assert.Equal(1, hidden);
    }

    /// <summary>傾いた軸で回る箱 (非対称のこま) と、斜めの軌道の球: スナップショットから続けた結果がビット単位で同じ。</summary>
    [Fact]
    public void Snapshot_RestoresAndContinuesIdentically()
    {
        SceneDocument Make()
        {
            var scene = Scene(0.7, new Vec3d(10, 0, 0), 5e-4);
            var p = RelativityState.Build(scene, null, 1e-12);
            double L = p.LengthUnit, c = scene.Settings.Constants.C;
            scene.Entities.Add(Ball(2, new Vec3d(10, 0, 0) + new Vec3d(12 * L, 0, 3 * L), new Vec3d(0, 0.25 * c, 0.05 * c), new Vec3d(1, 2, 3)));
            var box = new EntityDocument { Id = new EntityId(3), Name = "箱", Transform = new Transform(new Vec3d(10, 0, 0) + new Vec3d(-9 * L, 2 * L, 0), Quatd.FromAxisAngle(new Vec3d(1, 1, 0).Normalized(), 0.4), new Vec3d(1, 1, 1)) };
            box.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(1, 2, 3) });
            box.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 500 });
            box.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid", Velocity = new Vec3d(0.02 * c, 0, -0.3 * c), AngularVelocity = new Vec3d(30, 5, -2) });
            scene.Entities.Add(box);
            return scene;
        }
        using var a = new SimulationHost([new BodiesModule(), new RelativityModule()]);
        var mon = new InvariantMonitor(a, new DiagnosticsHub());
        a.Load(Make());
        a.StepFrames(20);
        using var ms = new MemoryStream();
        Env3D.Simulation.Persistence.Snapshot.Save(a, ms);
        a.StepFrames(20);
        mon.Check(a);
        var sa = (RelativityState)a.State!.Modules[RelativityModule.ModuleIdValue];
        using var b = new SimulationHost([new BodiesModule(), new RelativityModule()]);
        ms.Position = 0;
        Env3D.Simulation.Persistence.Snapshot.Load(b, ms);
        b.StepFrames(20);
        var sb = (RelativityState)b.State!.Modules[RelativityModule.ModuleIdValue];
        Assert.Equal(sa.Now, sb.Now);
        Assert.Equal(sa.Tau, sb.Tau);
        Assert.Equal(sa.Rotation, sb.Rotation);
        Assert.Equal(sa.AngularMomentum, sb.AngularMomentum);
        // 自由回転: 世界系の角運動量は保たれる
        var s0 = RelativityState.Build(Make(), null, 1e-12);
        for (int i = 0; i < 2; i++)
        {
            var l0 = s0.Rotation[i].Rotate(s0.AngularMomentum[i]); var l1 = sa.Rotation[i].Rotate(sa.AngularMomentum[i]);
            Assert.True((l1 - l0).Length < 1e-12 * l0.Length, $"角運動量 {i}: {(l1 - l0).Length / l0.Length:E2}");
        }
        foreach (var k in mon.Tracks.Where(k => k.Invariant.Key.StartsWith("gr."))) output.WriteLine($"{k.Invariant.Key}: {k.MaxError:E2}");
        Assert.All(mon.Tracks.Where(k => k.Invariant.Key.StartsWith("gr.")), k => Assert.True(k.MaxError < 1e-9, $"{k.Invariant.Key} {k.MaxError:E2}"));
    }

    /// <summary>近似の登録: 重い物体はテスト粒子近似の範囲外、近すぎる物体は回転の近似の範囲外、重なった物体は相互作用なしの近似の範囲外。</summary>
    [Fact]
    public void Approximations_DetectOutOfRange()
    {
        var scene = Scene(0, Vec3d.Zero, 1e-4);
        var p = RelativityState.Build(scene, null, 1e-12);
        double L = p.LengthUnit;
        scene.Entities.Add(Ball(2, new Vec3d(50 * L, 0, 0), Vec3d.Zero, Vec3d.Zero));
        var heavy = Ball(3, new Vec3d(0, 0, 50 * L), Vec3d.Zero, Vec3d.Zero);
        heavy.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Mass = 0.01 * 10 * SolarMass });
        scene.Entities.Add(heavy);
        scene.Entities.Add(Ball(4, new Vec3d(-10 * L, 0, 0), Vec3d.Zero, Vec3d.Zero, radius: 0.2 * 10 * L));
        scene.Entities.Add(Ball(5, new Vec3d(50 * L + 1.5, 0, 0), Vec3d.Zero, Vec3d.Zero));
        var s = RelativityState.Build(scene, null, 1e-12);
        var tp = RelativityApproximations.TestParticle.Check!(s);
        var rot = RelativityApproximations.Rotation.Check!(s);
        var ni = RelativityApproximations.NoInteraction.Check!(s);
        Assert.False(tp.InRange); Assert.Equal(new[] { new EntityId(3) }, tp.Entities!);
        Assert.False(rot.InRange); Assert.Equal(new[] { new EntityId(4) }, rot.Entities!);
        Assert.False(ni.InRange); Assert.Equal(new[] { new EntityId(2), new EntityId(5) }, ni.Entities!);
        Assert.All(RelativityApproximations.All, x => Assert.True(x.InUse!(s)));
        Assert.False(RelativityApproximations.TestParticle.InUse!(RelativityState.Build(new SceneDocument(), null, 1e-12)));
    }

    /// <summary>入力の誤り: 地平線の内側、光速以上、変形体、ブラックホール 2 個はコンパイルで分かる。ブラックホールのないシーンでは物体のモジュールが剛体を持つ。</summary>
    [Fact]
    public void InvalidScenes_AreRejected()
    {
        var p = RelativityState.Build(Scene(0, Vec3d.Zero, 1e-4), null, 1e-12);
        double L = p.LengthUnit, c = 299792458;
        void Bad(Action<SceneDocument> edit)
        {
            var s = Scene(0, Vec3d.Zero, 1e-4);
            edit(s);
            Assert.Throws<ArgumentException>(() => RelativityState.Build(s, null, 1e-12));
        }
        Bad(s => s.Entities.Add(Ball(2, new Vec3d(1.5 * L, 0, 0), Vec3d.Zero, Vec3d.Zero)));
        Bad(s => s.Entities.Add(Ball(2, new Vec3d(20 * L, 0, 0), new Vec3d(0, c, 0), Vec3d.Zero)));
        Bad(s =>
        {
            var e = Ball(2, new Vec3d(20 * L, 0, 0), Vec3d.Zero, Vec3d.Zero);
            e.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "deformable" });
            s.Entities.Add(e);
        });
        Bad(s => { var e = Scene(0, Vec3d.Zero, 1e-4).Entities[0]; e.Id = new EntityId(9); s.Entities.Add(e); });
        // ブラックホールがなければ何もしない (剛体は物体のモジュール)
        var plain = new SceneDocument();
        plain.Entities.Add(Ball(2, Vec3d.Zero, Vec3d.Zero, Vec3d.Zero));
        using var h = new SimulationHost([new BodiesModule(), new RelativityModule()]);
        h.Load(plain);
        Assert.Equal(1, ((BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue]).Count);
        Assert.Equal(0, ((RelativityState)h.State.Modules[RelativityModule.ModuleIdValue]).Count);
    }
}
