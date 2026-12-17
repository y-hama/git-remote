using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Electromagnetism.Fields;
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
    public IReadOnlyList<IComponentSchema> Components => [ChargeComponent.Schema, ParticleSetComponent.Schema, ElectromagneticFieldComponent.Schema];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => [];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => EmState.Build(scene);
    public IModuleStepper CreateStepper(ModuleContext ctx) => new EmStepper(ctx.Scene.Settings.Gravity);
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];
}

public sealed class EmState : IModuleState, IParticleState, IIntegratingState, IElectromagneticFieldSource
{
    public bool HasField => !Fields.IsEmpty;
    public void Field(Vec3d x, double t, out Vec3d e, out Vec3d b) => Fields.Evaluate(x, t, out e, out b);

    public ModuleId Module => ElectromagnetismModule.ModuleIdValue;
    public ParticleSets Sets = new();
    /// <summary>外部の電場・磁場 (シーンから作る。時間の進みでは変わらない)。</summary>
    public ExternalFields Fields = new();
    /// <summary>経過時間 (時間変化する場の評価に使う)。</summary>
    public double Time;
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
        return new EmState { Sets = ParticleSets.Build(sets, k), C = k.C, Fields = ExternalFields.Build(scene) };
    }

    public void ReadParticles(Action<EntityId, Vec3d[], double> sink)
    {
        foreach (var s in Sets.Items) sink(s.Entity, Sets.X[s.Start..(s.Start + s.Count)], s.DisplayRadius);
    }

    public void CopyTo(IModuleState destination)
    {
        var d = (EmState)destination;
        d.Sets = Sets.Clone(); d.C = C; d.Fields = Fields; d.Time = Time;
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
        w.Write("time", [Time]);
    }

    public void ReadSnapshot(ISnapshotReader r)
    {
        var a = r.ReadDoubles("particles");
        Time = r.ReadDoubles("time")[0];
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
/// 積分 (設計 07 §4)。移動の半分 → 相対論的ボリス法 (場はその中点の位置・時刻で評価) → 移動の半分 (2 次の精度、時間反転対称)。
/// 重力は質量に比例する力 mg なので、u = p/m に対して du/dt = g を電場の加速に足す。
/// </summary>
public sealed class EmStepper(Vec3d gravity, double stableDtScale = 1) : IModuleStepper
{
    /// <summary>
    /// 刻みはいちばん速いサイクロトロン運動の周期の 1/20 以下 (各粒子の位置の磁場で。γ ≥ 1 なので非相対論の周期で見積もる)。
    /// </summary>
    public double MaxStableDt(IModuleState state)
    {
        var s = (EmState)state;
        if (s.Fields.IsEmpty) return double.PositiveInfinity;
        double dt = double.PositiveInfinity;
        foreach (var set in s.Sets.Items)
        {
            if (set.Charge == 0) continue;
            double bMax = 0;
            for (int i = set.Start; i < set.Start + set.Count; i++)
            {
                s.Fields.Evaluate(s.Sets.X[i], s.Time, out _, out var b);
                bMax = Math.Max(bMax, b.Length);
            }
            if (bMax > 0) dt = Math.Min(dt, 2 * Math.PI * set.Mass / (Math.Abs(set.Charge) * bMax) / 20);
        }
        return dt * stableDtScale;
    }

    public void Step(IModuleState state, StepContext ctx)
    {
        var s = (EmState)state;
        var p = s.Sets;
        double h = ctx.Dt, c = s.C, tMid = s.Time + 0.5 * h;
        foreach (var set in p.Items)
        {
            double qm = set.Charge / set.Mass;
            for (int i = set.Start; i < set.Start + set.Count; i++)
            {
                var x = p.X[i] + p.U[i] * (0.5 * h / ParticleSets.Gamma(p.U[i], c));
                s.Fields.Evaluate(x, tMid, out var e, out var b);
                var u = Boris.Push(p.U[i], qm, e, b, gravity, h, c);
                p.X[i] = x + u * (0.5 * h / ParticleSets.Gamma(u, c));
                p.U[i] = u;
            }
        }
        s.Time += h;
    }
}
