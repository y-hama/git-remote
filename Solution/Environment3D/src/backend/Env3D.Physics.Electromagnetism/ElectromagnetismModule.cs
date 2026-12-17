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
    /// <summary>外から読む場 (電荷を持つ剛体へ): 外部の場 + 場を作る粒子のクーロン場 (直近のステップの中点の位置で)。</summary>
    public bool HasField => !Fields.IsEmpty || Tree.Count > 0;
    public void Field(Vec3d x, double t, out Vec3d e, out Vec3d b)
    {
        Fields.Evaluate(x, t, out e, out b);
        if (Tree.Count > 0) e += Tree.Field(x);
    }

    /// <summary>粒子どうしのクーロン力の木 (場を作る粒子だけ)。SrcIndex[k] は木の k 番目の粒子の通し番号、TreeIndex はその逆 (作らない粒子は −1)。</summary>
    public CoulombTree Tree = new(1);
    public int[] SrcIndex = [], TreeIndex = [];
    public Vec3d[] SrcX = [];
    public double[] SrcQ = [];
    /// <summary>1/(4πε0)。</summary>
    public double CoulombK = 1 / (4 * Math.PI * Core.Units.Constants.Epsilon0);

    /// <summary>場を作る粒子の今の位置で木を作り直す。</summary>
    public void RebuildTree()
    {
        int n = SrcIndex.Length;
        for (int k = 0; k < n; k++) SrcX[k] = Sets.X[SrcIndex[k]];
        Tree.Build(SrcX, SrcQ, n);
    }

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
        var s = new EmState { Sets = ParticleSets.Build(sets, k), C = k.C, Fields = ExternalFields.Build(scene), CoulombK = 1 / (4 * Math.PI * k.Epsilon0) };
        var src = new List<int>(); var q = new List<double>();
        s.TreeIndex = new int[s.Sets.Count];
        Array.Fill(s.TreeIndex, -1);
        foreach (var set in s.Sets.Items)
        {
            if (!set.Interacting || set.Charge == 0) continue;
            for (int i = set.Start; i < set.Start + set.Count; i++) { s.TreeIndex[i] = src.Count; src.Add(i); q.Add(set.Charge); }
        }
        s.SrcIndex = [.. src]; s.SrcQ = [.. q]; s.SrcX = new Vec3d[src.Count];
        s.Tree = new CoulombTree(s.CoulombK, softening: s.Sets.Softening);
        s.RebuildTree();
        return s;
    }

    public void ReadParticles(Action<EntityId, Vec3d[], double> sink)
    {
        foreach (var s in Sets.Items) sink(s.Entity, Sets.X[s.Start..(s.Start + s.Count)], s.DisplayRadius);
    }

    public void CopyTo(IModuleState destination)
    {
        var d = (EmState)destination;
        d.Sets = Sets.Clone(); d.C = C; d.Fields = Fields; d.Time = Time; d.CoulombK = CoulombK;
        d.SrcIndex = SrcIndex; d.TreeIndex = TreeIndex; d.SrcQ = SrcQ;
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
        RebuildTree();
    }

    public void Dispose() { }
}

/// <summary>
/// 積分 (設計 07 §4)。移動の半分 → 相対論的ボリス法 (場はその中点の位置・時刻で評価) → 移動の半分 (2 次の精度、時間反転対称)。
/// 電場 = 外部の場 + 場を作る粒子のクーロン場 (中点の位置で作った木) + 電荷を持つ物体のクーロン場 (物体の今の位置。1 ステップ内の陽的連成)。
/// 重力は質量に比例する力 mg なので、u = p/m に対して du/dt = g を電場の加速に足す。
/// </summary>
public sealed class EmStepper(Vec3d gravity, double stableDtScale = 1) : IModuleStepper
{
    /// <summary>
    /// 刻みはいちばん速いサイクロトロン運動の周期の 1/20 以下 (各粒子の位置の磁場で。γ ≥ 1 なので非相対論の周期で見積もる)、
    /// かつプラズマ振動の周期 2π/ωp の 1/20 以下 (ωp² = n q²/(ε0 m)、密度 n は粒子群の二乗平均半径の一様な球として見積もる)。
    /// </summary>
    public double MaxStableDt(IModuleState state)
    {
        var s = (EmState)state;
        double dt = double.PositiveInfinity;
        foreach (var set in s.Sets.Items)
        {
            if (set.Charge == 0) continue;
            if (set.Interacting && set.Count > 1)
            {
                var c = Vec3d.Zero;
                for (int i = set.Start; i < set.Start + set.Count; i++) c += s.Sets.X[i];
                c /= set.Count;
                double r2 = 0;
                for (int i = set.Start; i < set.Start + set.Count; i++) r2 += (s.Sets.X[i] - c).LengthSquared;
                double radius = Math.Sqrt(5.0 / 3 * r2 / set.Count);
                if (radius > 0)
                {
                    double n = set.Count / (4.0 / 3 * Math.PI * radius * radius * radius);
                    double wp = Math.Sqrt(n * set.Charge * set.Charge * s.CoulombK * 4 * Math.PI / set.Mass);
                    dt = Math.Min(dt, 2 * Math.PI / wp / 20);
                }
            }
            if (s.Fields.IsEmpty) continue;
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
        // 1. 移動の半分
        for (int i = 0; i < p.Count; i++) p.X[i] += p.U[i] * (0.5 * h / ParticleSets.Gamma(p.U[i], c));
        // 2. 中点の位置で、粒子のクーロン場の木を作る。電荷を持つ物体はその今の位置
        s.RebuildTree();
        var bodies = new List<(Vec3d X, double Q)>();
        foreach (var m in ctx.State.Modules.Values)
            if (m is IChargeSource cs) cs.ReadCharges((_, x, q) => { if (q != 0) bodies.Add((x, q)); });
        // 3. ボリス法 (粒子ごとに独立なので並列。結果は決定的)
        foreach (var set in p.Items)
        {
            double qm = set.Charge / set.Mass;
            Parallel.For(set.Start, set.Start + set.Count, i =>
            {
                var x = p.X[i];
                s.Fields.Evaluate(x, tMid, out var e, out var b);
                if (set.Charge != 0)
                {
                    if (s.Tree.Count > 0) e += s.Tree.Field(x, s.TreeIndex[i]);
                    foreach (var (xb, qb) in bodies)
                    {
                        var r = x - xb; double r2 = r.LengthSquared;
                        if (r2 > 0) e += r * (s.CoulombK * qb / (r2 * Math.Sqrt(r2)));
                    }
                }
                p.U[i] = Boris.Push(p.U[i], qm, e, b, gravity, h, c);
            });
        }
        // 4. 移動の半分
        for (int i = 0; i < p.Count; i++) p.X[i] += p.U[i] * (0.5 * h / ParticleSets.Gamma(p.U[i], c));
        s.Time += h;
    }
}
