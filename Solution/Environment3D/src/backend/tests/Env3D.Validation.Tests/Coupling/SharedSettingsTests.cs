using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Fluid;
using Env3D.Physics.Statistical;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;

namespace Env3D.Validation.Tests.Coupling;

/// <summary>S13-T07: モジュールが共有する設定 (重力・物理定数・σ) と、連成していないことの表示。</summary>
public sealed class SharedSettingsTests
{
    private static ApproximationDescriptor Constants => new EnvironmentModule().Approximations.Single(a => a.Key == "environment.constants");

    private static IModuleState CompileEnvironment(SceneDocument s) => new EnvironmentModule().Compile(s, new ModuleContext(s, null));

    [Fact]
    public void Constants_DefaultsAreConsistent_AndNotListed()
    {
        var st = CompileEnvironment(new SceneDocument());
        Assert.False(Constants.InUse!(st));
        Assert.True(Constants.Check!(st).InRange);
    }

    [Fact]
    public void Constants_InconsistentScene_IsListedAsOutOfRange()
    {
        var s = new SceneDocument();
        s.Settings.Constants.C *= 2;   // c² ε0 μ0 = 4
        var st = CompileEnvironment(s);
        Assert.True(Constants.InUse!(st));
        var r = Constants.Check!(st);
        Assert.False(r.InRange);
        Assert.Contains("3.00E+000", r.Reason);
    }

    [Fact]
    public void Environment_PublishesSceneGravity()
    {
        var s = new SceneDocument();
        s.Settings.Gravity = new Vec3d(0, -1.62, 0);
        var st = Assert.IsAssignableFrom<IEnvironmentState>(CompileEnvironment(s));
        Assert.Equal(new Vec3d(0, -1.62, 0), st.Gravity);
    }

    /// <summary>熱放射は シーン設定の σ を使う: σ を 2 倍にすると速く冷える (冷え始めは σ にほぼ比例)。</summary>
    [Fact]
    public void Radiation_UsesSceneSigma()
    {
        double Cool(double sigma)
        {
            var s = new SceneDocument();
            s.Settings.Gravity = Vec3d.Zero;
            s.Settings.BaseDt = 0.05;
            s.Settings.Constants.SigmaSB = sigma;
            var ball = new EntityDocument { Id = new EntityId(1), Name = "鉄の球" };
            ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.01 });
            ball.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent
            { Density = 7800, SpecificHeat = 500, ThermalConductivity = 50, InitialTemperature = 1000, Emissivity = 0.8 });
            ball.SetComponent(BodyComponent.Name, new BodyComponent());
            s.Entities.Add(ball);
            var env = new EntityDocument { Id = new EntityId(2), Name = "環境" };
            env.SetComponent(RadiativeEnvironmentComponent.Name, new RadiativeEnvironmentComponent { Temperature = 300 });
            s.Entities.Add(env);
            using var h = new SimulationHost([new BodiesModule(), new StatisticalModule()]);
            h.Load(s);
            Assert.NotEqual(SimStatus.Faulted, h.Status);
            h.StepFrames(100);
            return 1000 - ((BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue]).Thermal.RigidT[0];
        }
        double d1 = Cool(Core.Units.Constants.SigmaSB), d2 = Cool(2 * Core.Units.Constants.SigmaSB);
        Assert.True(d1 > 1, $"{d1}");
        Assert.True(d2 > 1.8 * d1, $"{d1} {d2}");
    }

    [Fact]
    public void Fluid_WithMovingBody_ShowsNoCouplingWarning()
    {
        var s = new SceneDocument();
        s.Settings.Gravity = new Vec3d(0, -9.81, 0);
        s.Settings.BaseDt = 2e-3;
        var water = new EntityDocument { Id = new EntityId(1), Name = "水" };
        water.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.02, 0.02, 0.02) });
        water.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Spacing = 0.01 });
        s.Entities.Add(water);
        var approx = new FluidModule().Approximations.Single(a => a.Key == "fluid.noMovingSolids");

        using (var h = new SimulationHost([new FluidModule()]))
        {
            h.Load(s);
            var f = h.State!.Modules[FluidModule.ModuleIdValue];
            Assert.True(approx.InUse!(f));
            Assert.True(approx.Check!(f).InRange);
        }

        var ball = new EntityDocument { Id = new EntityId(2), Name = "円柱", Transform = new Transform(new Vec3d(0, 0.5, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "cylinder", Radius = 0.05, HalfHeight = 0.05 });
        ball.SetComponent(BodyComponent.Name, new BodyComponent());   // 剛体・変形体の箱・球は連成する (S09-T03・T10)。円柱はしない
        s.Entities.Add(ball);
        using (var h = new SimulationHost([new FluidModule()]))
        {
            h.Load(s);
            var r = approx.Check!(h.State!.Modules[FluidModule.ModuleIdValue]);
            Assert.False(r.InRange);
            Assert.Contains("1 個", r.Reason);
        }
    }
}
