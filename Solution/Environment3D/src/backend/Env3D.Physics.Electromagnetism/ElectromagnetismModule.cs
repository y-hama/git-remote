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
public sealed class ElectromagnetismModule(double stableDtScale = 1) : IPhysicsModule, IRefinable
{
    /// <summary>精密再計算: 安定条件の刻みも 1/TimeFactor にする (粒子の数・配置は変えない)。</summary>
    public IPhysicsModule Refined(Refinement r) => new ElectromagnetismModule(stableDtScale / r.TimeFactor);
    public void RefineScene(SceneDocument scene, Refinement r) { }

    public static readonly ModuleId ModuleIdValue = new("electromagnetism");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "電磁気学";
    public IReadOnlyList<IComponentSchema> Components => [ChargeComponent.Schema, ParticleSetComponent.Schema, ElectromagneticFieldComponent.Schema];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => EmApproximations.All;
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => EmState.Build(scene);
    public IModuleStepper CreateStepper(ModuleContext ctx) => new EmStepper(ctx.Scene.Settings.Gravity, stableDtScale,
        ctx.Device is { Kind: not Env3D.Compute.DeviceKind.Cpu } d ? d.Accelerator : null);
    public IReadOnlyList<IInvariant> Invariants(IModuleState s)
    {
        var e = (EmState)s;
        if (e.Sets.Count == 0) return [];
        double scale = EmMonitoring.KineticEnergy(e) + Math.Abs(EmMonitoring.CoulombEnergy(e));
        return [new EmEnergyInvariant(scale > 0 ? scale : 1e-30, e.ExternalSources), new EmChargeInvariant(Math.Max(e.Sets.Items.Sum(x => Math.Abs(x.Charge) * x.Count), 1e-30))];
    }
}

public sealed class EmState : IModuleState, IParticleState, IIntegratingState, IElectromagneticFieldSource, IQuantityState, IParticleQuantityState, IKinematicsState, IChargeSource, IEnergyAccount
{
    /// <summary>粒子群ごとの重心と平均の速度 (精密再計算の比較に使う。粒子 1 個なら粒子そのもの)。</summary>
    public void ReadKinematics(Action<EntityId, Vec3d, Vec3d, Vec3d> sink)
    {
        foreach (var set in Sets.Items)
        {
            var x = Vec3d.Zero; var v = Vec3d.Zero;
            for (int i = set.Start; i < set.Start + set.Count; i++) { x += Sets.X[i]; v += Sets.U[i] / ParticleSets.Gamma(Sets.U[i], C); }
            sink(set.Entity, x / set.Count, v / set.Count, Vec3d.Zero);
        }
    }

    /// <summary>系の外からの場 (外部の場・重力・熱浴・容器の壁) がした仕事の累計 (J)。エネルギーの収支に使う。</summary>
    public double FieldWork;
    /// <summary>ほかのモジュールの電荷 (電荷を持つ剛体) の電場がした仕事の累計 (J、S13-T08)。電磁気の収支では外からの仕事、全体の収支では内部のやり取り。</summary>
    public double CouplingWork;
    /// <summary>放射で失うエネルギーの見積もりの累計 (J、ラーモアの式。実際には差し引かない)。</summary>
    public double Radiated;
    /// <summary>外からの場があるか (エネルギーを収支として監視する)。</summary>
    public bool ExternalSources;
    /// <summary>電荷を持つ剛体と相互作用したか (陽的連成の近似)。</summary>
    public bool CoupledBodies;
    /// <summary>粒子どうしのクーロン力の軟化長。</summary>
    public double Softening;

    public static readonly IReadOnlyList<QuantityInfo> QuantityList =
    [
        new("speed", "速さ", "m/s"),
        new("em.gammaMinusOne", "γ − 1 (運動エネルギー / mc²)", ""),
    ];
    /// <summary>粒子がないシーンでは何も出さない (表示の選択肢を増やさない)。</summary>
    public IReadOnlyList<QuantityInfo> Quantities => Sets.Count > 0 ? QuantityList : [];
    public void ReadQuantity(string key, Action<EntityId, double> perBody, Action<EntityId, double[]> perSurfaceVertex) { }
    public void ReadParticleQuantity(string key, Action<EntityId, double[]> perParticle)
    {
        foreach (var set in Sets.Items)
        {
            var v = new double[set.Count];
            for (int k = 0; k < set.Count; k++)
            {
                var u = Sets.U[set.Start + k];
                v[k] = key switch
                {
                    "speed" => u.Length / ParticleSets.Gamma(u, C),
                    "em.gammaMinusOne" => EmMonitoring.GammaMinusOne(u, C),
                    _ => double.NaN,
                };
            }
            if (key is "speed" or "em.gammaMinusOne") perParticle(set.Entity, v);
        }
    }

    /// <summary>
    /// 外から読む場 (電荷を持つ剛体へ): 外部の場だけ。場を作る粒子のクーロン場は、電荷の写し (Coupling) として別に公開する (S13-T08)。
    /// </summary>
    public bool HasField => !Fields.IsEmpty;
    public void Field(Vec3d x, double t, out Vec3d e, out Vec3d b) => Fields.Evaluate(x, t, out e, out b);

    /// <summary>場を作る粒子 (粒子どうしの力を持つ、電荷のある粒子群) があるか。</summary>
    public bool HasCharges => SrcIndex.Length > 0;
    /// <summary>ステップの初めの、場を作る粒子の位置・速度・電荷 (S13-T08。ほかのモジュールに電荷があるときだけ作る)。</summary>
    public ChargeSnapshot Coupling { get; } = new();
    public void ReadCharges(Action<EntityId, Vec3d, double> sink)
    {
        foreach (var set in Sets.Items)
        {
            if (!set.Interacting || set.Charge == 0) continue;
            for (int i = set.Start; i < set.Start + set.Count; i++) sink(set.Entity, Sets.X[i], set.Charge);
        }
    }

    // 全体のエネルギーの収支 (S13-T08): 運動エネルギー + 粒子どうしの静電エネルギー、系の外からの仕事
    bool IEnergyAccount.HasEnergy => Sets.Count > 0;
    double IEnergyAccount.Energy => EmMonitoring.KineticEnergy(this) + EmMonitoring.CoulombEnergy(this);
    double IEnergyAccount.ExternalInput => FieldWork;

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
        s.Softening = s.Sets.Softening;
        s.Tree = new CoulombTree(s.CoulombK, CoulombTree.ThetaFor(src.Count), s.Softening);
        s.ExternalSources = !s.Fields.IsEmpty || scene.Settings.Gravity != Vec3d.Zero
            || scene.Entities.Any(x => x.Components.ContainsKey(ChargeComponent.Name) || x.Components.ContainsKey("HeatBath") || x.Components.ContainsKey("Container"));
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
        d.SrcIndex = SrcIndex; d.TreeIndex = TreeIndex; d.SrcQ = SrcQ; d.SrcX = new Vec3d[SrcX.Length];
        d.Tree = new CoulombTree(Tree.K, Tree.Theta, Tree.Softening);
        d.FieldWork = FieldWork; d.CouplingWork = CouplingWork; d.Radiated = Radiated; d.ExternalSources = ExternalSources; d.CoupledBodies = CoupledBodies; d.Softening = Softening;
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
        w.Write("time", [Time, FieldWork, Radiated, CoupledBodies ? 1 : 0, CouplingWork]);
    }

    public void ReadSnapshot(ISnapshotReader r)
    {
        var a = r.ReadDoubles("particles");
        var tm = r.ReadDoubles("time");
        Time = tm[0];
        if (tm.Length >= 4) { FieldWork = tm[1]; Radiated = tm[2]; CoupledBodies = tm[3] != 0; }
        CouplingWork = tm.Length >= 5 ? tm[4] : 0;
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
/// 電場 = 外部の場 + 場を作る粒子のクーロン場 (中点の位置で作った木) + ほかのモジュールの電荷のクーロン場
/// (ステップの初めの写しを中点の時刻へ外挿した位置。S13-T08、モジュールの順に依らない)。
/// 重力は質量に比例する力 mg なので、u = p/m に対して du/dt = g を電場の加速に足す。
/// </summary>
public sealed class EmStepper(Vec3d gravity, double stableDtScale = 1, ILGPU.Runtime.Accelerator? accelerator = null) : IModuleStepper
{
    /// <summary>一様重力 (ステップの初めに環境から読む。環境がなければ作ったときの値)。</summary>
    private Vec3d gravity = gravity;
    /// <summary>GPU があれば、粒子どうしの木の場を GPU で辿る。</summary>
    private readonly GpuCoulomb? _gpu = accelerator is null ? null : new GpuCoulomb(accelerator);
    private Vec3d[] _x0 = [], _fExt = [], _fCpl = [], _eInt = [];
    private readonly List<ChargeSnapshot> _others = [];

    /// <summary>
    /// 連成の量の写し (S13-T08): 場を作る粒子の、ステップの初めの位置・速度 (u/γ)・電荷。ほかのモジュールに電荷があるときだけ作る。
    /// </summary>
    public void PrepareCoupling(IModuleState state, StepContext ctx)
    {
        var s = (EmState)state;
        s.Coupling.Begin(ctx.Time);
        if (!s.HasCharges) return;
        bool wanted = false;
        foreach (var m in ctx.State.Modules.Values)
            if (!ReferenceEquals(m, s) && m is IChargeSource { HasCharges: true }) { wanted = true; break; }
        if (!wanted) return;
        var p = s.Sets;
        foreach (int i in s.SrcIndex) s.Coupling.Add(p.X[i], p.U[i] / ParticleSets.Gamma(p.U[i], s.C), s.SrcQ[s.TreeIndex[i]]);
    }
    private double[] _rad = [];

    /// <summary>
    /// 刻みはいちばん速いサイクロトロン運動の周期の 1/20 以下 (各粒子の位置の磁場で。γ ≥ 1 なので非相対論の周期で見積もる)、
    /// かつプラズマ振動の周期 2π/ωp の 1/20 以下 (ωp² = n q²/(ε0 m)、密度 n は粒子群の二乗平均半径の一様な球として見積もる)。
    /// </summary>
    /// <summary>粒子群の相対論的な運動エネルギー (番号順に足す: 決定的)。</summary>
    private static double SetKinetic(ParticleSets p, ParticleSets.Set set, double c)
    {
        double e = 0;
        for (int i = set.Start; i < set.Start + set.Count; i++) e += set.Mass * p.U[i].LengthSquared / (ParticleSets.Gamma(p.U[i], c) + 1);
        return e;
    }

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
        if (ctx.Environment is { } environment) gravity = environment.Gravity;
        var s = (EmState)state;
        var p = s.Sets;
        double h = ctx.Dt, c = s.C, tMid = s.Time + 0.5 * h;
        if (_x0.Length != p.Count) { _x0 = new Vec3d[p.Count]; _fExt = new Vec3d[p.Count]; _fCpl = new Vec3d[p.Count]; _eInt = new Vec3d[p.Count]; _rad = new double[p.Count]; }
        Array.Copy(p.X, _x0, p.Count);
        // 1. 移動の半分
        for (int i = 0; i < p.Count; i++) p.X[i] += p.U[i] * (0.5 * h / ParticleSets.Gamma(p.U[i], c));
        // 2. 中点の位置で、粒子のクーロン場の木を作る。ほかのモジュールの電荷はステップの初めの写しを中点の時刻へ外挿する (S13-T08)
        s.RebuildTree();
        _others.Clear();
        foreach (var m in ctx.State.Modules.Values)
            if (!ReferenceEquals(m, s) && m is IChargeSource { HasCharges: true } cs && cs.Coupling.Count > 0) _others.Add(cs.Coupling);
        bool coupled = _others.Count > 0;
        if (coupled && p.Count > 0) s.CoupledBodies = true;
        bool gpuTree = _gpu is not null && s.Tree.Count > 0 && !s.Tree.Direct;
        if (gpuTree) _gpu!.Fields(s.Tree, s.SrcX, s.SrcQ, p.X, s.TreeIndex, p.Count, _eInt);
        double radK = 1 / (6 * Math.PI * (1 / (4 * Math.PI * s.CoulombK)) * c * c * c);   // 1/(6π ε0 c³)
        // 3. ボリス法 (粒子ごとに独立なので並列。結果は決定的)
        foreach (var set in p.Items)
        {
            double qm = set.Charge / set.Mass;
            Parallel.For(set.Start, set.Start + set.Count, i =>
            {
                var x = p.X[i];
                s.Fields.Evaluate(x, tMid, out var e, out var b);
                var eInt = Vec3d.Zero; var eCpl = Vec3d.Zero;
                if (set.Charge != 0)
                {
                    if (gpuTree) eInt = _eInt[i];
                    else if (s.Tree.Count > 0) eInt = s.Tree.Field(x, s.TreeIndex[i]);
                    foreach (var o in _others) eCpl += o.FieldAt(x, tMid, s.CoulombK);
                }
                var u0 = p.U[i];
                var u1 = Boris.Push(u0, qm, (coupled ? e + eCpl : e) + eInt, b, gravity, h, c);
                p.U[i] = u1;
                // 外からの場の力 (粒子どうしの力は位置エネルギーに数えるので除く。磁場は仕事をしない)。ほかのモジュールの電荷の力は別に数える
                _fExt[i] = set.Charge * e + set.Mass * gravity;
                _fCpl[i] = set.Charge * eCpl;
                // ラーモアの式 (相対論的): P = q² α²/(6π ε0 c³)、固有加速度の 2 乗 α² = γ²(|u̇|² − (u·u̇)²/(γc)²)
                var ud = (u1 - u0) / h; var um = 0.5 * (u0 + u1);
                double g = ParticleSets.Gamma(um, c), uu = Vec3d.Dot(um, ud);
                _rad[i] = set.Charge * set.Charge * radK * g * g * Math.Max(0, ud.LengthSquared - uu * uu / (g * g * c * c)) * h;
            });
        }
        // 熱浴 (08 §3): 力の後に摩擦と揺らぎ (ABOA の順。与えたエネルギーは外からの仕事として数える)。u = γv に施す (非相対論の近似)
        var env = ctx.State.Modules.Values.OfType<IThermalEnvironment>().FirstOrDefault();
        if (env is { HasBath: true })
            foreach (var set in p.Items)
            {
                double k0 = SetKinetic(p, set, c);
                env.ApplyBath(set.Entity, ctx.Step.Value, h, p.X, p.U, set.Start, set.Count, _ => set.Mass);
                s.FieldWork += SetKinetic(p, set, c) - k0;
            }
        // 4. 移動の半分
        for (int i = 0; i < p.Count; i++) p.X[i] += p.U[i] * (0.5 * h / ParticleSets.Gamma(p.U[i], c));
        // 外からの場がした仕事 (中点の力 × 変位) と放射の見積もり (番号順に足す: 決定的)
        for (int i = 0; i < p.Count; i++) { s.FieldWork += Vec3d.Dot(_fExt[i], p.X[i] - _x0[i]); s.Radiated += _rad[i]; }
        if (coupled) for (int i = 0; i < p.Count; i++) s.CouplingWork += Vec3d.Dot(_fCpl[i], p.X[i] - _x0[i]);
        // 容器の壁で跳ね返す (場の仕事を数えた後。折り返した位置は変位に含めない)
        if (env is { HasWalls: true })
            foreach (var set in p.Items)
            {
                double k0 = SetKinetic(p, set, c);
                env.ApplyWalls(set.Entity, ctx.Step.Value, p.X, p.U, set.Start, set.Count, _ => set.Mass);
                s.FieldWork += SetKinetic(p, set, c) - k0;
            }
        s.Time += h;
    }
}
