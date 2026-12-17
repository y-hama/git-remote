using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Electromagnetism;

/// <summary>
/// 電磁気学 (設計 07)。荷電粒子群を持ち、積分する。剛体の電荷 (Charge) の部品もここで登録する
/// (剛体の積分は物体のモジュールのまま。07 §4)。
/// </summary>
public sealed class ElectromagnetismModule : IPhysicsModule
{
    public static readonly ModuleId ModuleIdValue = new("electromagnetism");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "電磁気学";
    public IReadOnlyList<IComponentSchema> Components => [ChargeComponent.Schema, ParticleSetComponent.Schema];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => [];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => EmState.Build(scene);
    public IModuleStepper CreateStepper(ModuleContext ctx) => new EmStepper(ctx.Scene.Settings.Gravity);
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];
}

public sealed class EmState : IModuleState, IParticleState, IIntegratingState
{
    public ModuleId Module => ElectromagnetismModule.ModuleIdValue;
    public ParticleSets Sets = new();
    /// <summary>光速 (シーン設定の物理定数)。</summary>
    public double C = Core.Units.Constants.C;

    public IReadOnlyList<EntityId> Entities => [.. Sets.Items.Select(s => s.Entity)];
    public IEnumerable<EntityId> IntegratedEntities => Sets.Items.Select(s => s.Entity);

    public static EmState Build(SceneDocument scene)
    {
        var k = scene.Settings.Constants;
        var sets = new List<(EntityId, ParticleSetComponent, Transform, Vec3d)>();
        foreach (var e in scene.Entities)
            if (e.GetComponent<ParticleSetComponent>(ParticleSetComponent.Name) is { } p)
                sets.Add((e.Id, p, SceneGraph.WorldTransform(scene, e),
                    e.GetComponent<MaterialComponent>(CommonComponents.Material)?.BaseColor ?? new Vec3d(0.3, 0.7, 1.0)));
        return new EmState { Sets = ParticleSets.Build(sets, k), C = k.C };
    }

    public void ReadParticles(Action<EntityId, Vec3d[], double> sink)
    {
        foreach (var s in Sets.Items) sink(s.Entity, Sets.X[s.Start..(s.Start + s.Count)], s.DisplayRadius);
    }

    public void CopyTo(IModuleState destination)
    {
        var d = (EmState)destination;
        d.Sets = Sets.Clone(); d.C = C;
    }

    public IModuleState CreateEmptyLike() => new EmState();

    public void WriteSnapshot(ISnapshotWriter w)
    {
        var a = new double[Sets.Count * 6];
        for (int i = 0; i < Sets.Count; i++)
        {
            a[6 * i] = Sets.X[i].X; a[6 * i + 1] = Sets.X[i].Y; a[6 * i + 2] = Sets.X[i].Z;
            a[6 * i + 3] = Sets.U[i].X; a[6 * i + 4] = Sets.U[i].Y; a[6 * i + 5] = Sets.U[i].Z;
        }
        w.Write("particles", a);
    }

    public void ReadSnapshot(ISnapshotReader r)
    {
        var a = r.ReadDoubles("particles");
        if (a.Length != Sets.Count * 6) throw new InvalidDataException("荷電粒子の数がシーンと合いません");
        for (int i = 0; i < Sets.Count; i++)
        {
            Sets.X[i] = new Vec3d(a[6 * i], a[6 * i + 1], a[6 * i + 2]);
            Sets.U[i] = new Vec3d(a[6 * i + 3], a[6 * i + 4], a[6 * i + 5]);
        }
    }

    public void Dispose() { }
}

/// <summary>
/// 積分 (S07-T01 では一様重力だけ。ボリス法は S07-T02)。重力は質量に比例する力 mg なので、u = p/m に対して du/dt = g。
/// 蛙跳び (半分の蹴り → 移動 → 半分の蹴り)。
/// </summary>
public sealed class EmStepper(Vec3d gravity) : IModuleStepper
{
    public double MaxStableDt(IModuleState s) => double.PositiveInfinity;

    public void Step(IModuleState state, StepContext ctx)
    {
        var s = (EmState)state;
        var p = s.Sets;
        double h = ctx.Dt;
        for (int i = 0; i < p.Count; i++)
        {
            var u = p.U[i] + (0.5 * h) * gravity;
            p.X[i] += u * (h / ParticleSets.Gamma(u, s.C));
            p.U[i] = u + (0.5 * h) * gravity;
        }
    }
}
