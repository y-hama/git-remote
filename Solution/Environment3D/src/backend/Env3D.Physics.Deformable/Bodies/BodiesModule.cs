using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Physics.Classical.Orbits;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 物体モジュール (設計 05)。Body の付いた物体 (剛体・変形体) と、固定物 (PhysicalMaterial.fixed) を扱う。
/// </summary>
public sealed class BodiesModule(Func<string, MeshAsset>? loadMesh = null, int substeps = BodiesStepper.DefaultSubsteps, double stableDtScale = 1) : IPhysicsModule, IRefinable
{
    public static readonly ModuleId ModuleIdValue = new("bodies");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "物体 (剛体・変形体)";
    public IReadOnlyList<IComponentSchema> Components => [BodyComponent.Schema, ParticleCloudComponent.Schema];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => BodiesApproximations.All;
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers =>
        [new DragCommand.Handler(DragCommand.Begin), new DragCommand.Handler(DragCommand.Move), new DragCommand.Handler(DragCommand.End)];

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx)
    {
        var s = BodiesState.Build(scene, loadMesh);
        // GPU があれば、多体の万有引力 (Barnes-Hut) の木の辿りを GPU で行う (S06-T11)。CPU の ILGPU は遅いので使わない
        if (ctx.Device is { Kind: not Env3D.Compute.DeviceKind.Cpu } d) s.GravityAccelerator = d.Accelerator;
        return s;
    }
    public IModuleStepper CreateStepper(ModuleContext ctx) => new BodiesStepper(ctx.Scene.Settings) { Substeps = substeps, StableDtScale = stableDtScale };

    /// <summary>精密再計算: 安定条件の刻みも 1/TimeFactor にする (サブステップの数は同じなのでサブステップも細かくなる)。</summary>
    public IPhysicsModule Refined(Refinement r) => new BodiesModule(loadMesh, substeps, stableDtScale / r.TimeFactor);

    /// <summary>精密再計算: 変形体の四面体の分割を SpaceFactor 倍に。</summary>
    public void RefineScene(SceneDocument scene, Refinement r)
    {
        if (r.SpaceFactor == 1) return;
        foreach (var e in scene.Entities)
            if (e.GetComponent<BodyComponent>(BodyComponent.Name) is { Kind: "soft" } b)
            {
                b.Resolution *= r.SpaceFactor;
                e.SetComponent(BodyComponent.Name, b);
            }
    }
    public IReadOnlyList<IInvariant> Invariants(IModuleState s)
    {
        var b = (BodiesState)s;
        if (b.Count == 0 && b.Soft.Bodies.Length == 0) return [];
        // エネルギーの代表値: 運動 + 弾性 + 各物体を自分の大きさだけ持ち上げる仕事
        double scale = BodiesMonitoring.KineticEnergy(b) + b.Soft.ElasticEnergy() + BodiesMonitoring.TotalMass(b) * b.Gravity.Length * BodiesMonitoring.MinSize(b);
        return [new EnergyBalanceInvariant(scale > 0 ? scale : 1e-12), new MomentumInvariant(), new PenetrationInvariant(),
            new ConservedEnergyInvariant(scale > 0 ? scale : 1e-12), new AngularMomentumInvariant(), new CenterOfMassInvariant(),
            .. (b.Thermal.Unknowns > 0 ? (IInvariant[])[new ThermalEnergyBalanceInvariant(Math.Max(b.Thermal.Energy(), 1e-12)), new TemperatureRangeInvariant()] : [])];
    }
}

/// <summary>固定物 (動かない形。接触の相手)。</summary>
public sealed record StaticCollider(EntityId Entity, ShapeComponent Shape, Vec3d Position, Quatd Rotation, PhysicalMaterialComponent Material, MeshAsset? Mesh);

/// <summary>
/// 物体の状態 (SoA)。剛体の Position は重心 (世界)、Rotation は主軸系の向き (世界)。
/// エンティティの原点の姿勢は Rotation·Frame⁻¹ と Position − (その回転)·Com で戻す。
/// </summary>
public sealed class BodiesState : IModuleState, IPoseState, IKinematicsState, IIntegratingState, ISurfaceState, IQuantityState, IParticleState, IChargeSource, IParticleQuantityState, IEnergyAccount, IRigidCouplingSource, ISoftCouplingSource
{
    /// <summary>ステップの初めの剛体の写し (S09-T03: 流体との連成。毎ステップ作り直すのでスナップショットには含めない)。</summary>
    public RigidSnapshot RigidCoupling { get; } = new();
    /// <summary>流体と連成する変形体の写し (S09-T10)。</summary>
    public SoftSnapshot SoftCoupling { get; } = new();
    /// <summary>液体との連成に使う変形体ごとの 2 次の変形の空間 (S09-T10。初めて要るときに基準形状から作る)。</summary>
    private SoftModes[] _softModes = [];
    internal SoftModes SoftModesOf(SoftBodies.Body body, double couplingDt)
    {
        int k = Array.IndexOf(Soft.Bodies, body);
        if (_softModes.Length != Soft.Bodies.Length) _softModes = new SoftModes[Soft.Bodies.Length];
        return _softModes[k] ??= SoftModes.Build(Soft, body, couplingDt);
    }

    public void ReadParticleQuantity(string key, Action<EntityId, double[]> perParticle)
    {
        if (key != "speed") return;
        foreach (var c in Clouds.Items)
        {
            var v = new double[c.Count];
            for (int k = 0; k < c.Count; k++) v[k] = Clouds.V[c.Start + k].Length;
            perParticle(c.Entity, v);
        }
    }

    public void ReadCharges(Action<EntityId, Vec3d, double> sink)
    {
        for (int i = 0; i < Count; i++) if (Charge[i] != 0) sink(Ids[i], Position[i], Charge[i]);
    }

    public bool HasCharges => Array.Exists(Charge, q => q != 0);
    /// <summary>ステップの初めの電荷を持つ剛体の重心・速度・電荷 (S13-T08。スナップショットには含めない: 毎ステップ作り直す)。</summary>
    public ChargeSnapshot Coupling { get; } = new();

    // 全体のエネルギーの収支 (S13-T08): 力学的エネルギー + 散逸、系の外からの仕事 (連成の仕事 CouplingWork は含めない)
    bool IEnergyAccount.HasEnergy => Count > 0 || Clouds.Count > 0 || Soft.NodeCount > 0;
    double IEnergyAccount.Energy => BodiesMonitoring.TotalEnergy(this) + Dissipated;
    double IEnergyAccount.ExternalInput => ExternalWork;

    /// <summary>1/(4πε0) (シーン設定の物理定数)。</summary>
    public double CoulombK = 1 / (4 * Math.PI * Core.Units.Constants.Epsilon0);

    public ModuleId Module => BodiesModule.ModuleIdValue;
    public EntityId[] Ids = [];
    public ShapeComponent[] Shapes = [];
    public PhysicalMaterialComponent[] Materials = [];
    public MeshAsset?[] Meshes = [];
    public Vec3d[] Position = [], Velocity = [], AngularVelocity = [];
    public Quatd[] Rotation = [];
    public double[] InvMass = [];
    /// <summary>主慣性モーメントの逆数 (主軸系)。</summary>
    public Vec3d[] InvInertia = [];
    public Quatd[] Frame = [];
    public Vec3d[] Com = [];
    public double[] Mass = [];
    /// <summary>剛体の電荷 (C)。重心にある点電荷として外部の電磁場の力を受ける (07 §2、近似として登録)。</summary>
    public double[] Charge = [];
    public List<StaticCollider> Statics = [];
    /// <summary>変形体 (S05-T05)。</summary>
    public SoftBodies Soft = new();
    /// <summary>粒子群 (06 §3)。いつも保存系で積分する。</summary>
    public Clouds Clouds = new();
    /// <summary>物体の温度と熱伝導 (08 §4、S08-T03)。</summary>
    public BodyThermal Thermal = new();
    /// <summary>引っ張り操作中ならその状態 (05 §3.4)。</summary>
    public DragState? Drag;
    /// <summary>累積の散逸 (J)。監視の収支に使う。</summary>
    public double Dissipated;
    /// <summary>系の外から加えられた仕事 (引っ張り・外部の電場・熱浴など)。</summary>
    public double ExternalWork;
    /// <summary>ほかのモジュールの電荷 (荷電粒子) の電場がした仕事の累計 (S13-T08)。物体の収支では外からの仕事、全体の収支では内部のやり取り。</summary>
    public double CouplingWork;
    /// <summary>コンパイル時の全エネルギー (散逸量の基準)。</summary>
    public double InitialEnergy;
    /// <summary>一様重力 (シーン設定)。</summary>
    public Vec3d Gravity;
    /// <summary>運動量の監視の基準と代表値。外力 (引っ張り) が入ったら基準を取り直す。</summary>
    public Vec3d MomentumRef;
    public double MomentumScale;
    public bool MomentumReset;
    /// <summary>直近のステップで保存系 (経路 B、設計 06 §2) で積分した剛体なら true (確認用。毎ステップ決め直す)。</summary>
    public bool[] Conservative = [];
    /// <summary>万有引力 (06 §1.1)。固定物の質量と重心 (質量のない固定物・平面は 0)。</summary>
    public bool MutualGravity;
    public double GravitationalConstant = 6.67430e-11, UniformGravityRadius = 6.371e6, WarningThreshold = 1e-3;
    /// <summary>シュテファン＝ボルツマン定数 (シーン設定、S13-T07)。</summary>
    public double SigmaSB = Core.Units.Constants.SigmaSB;
    public double[] StaticMass = [];
    public Vec3d[] StaticCom = [];
    /// <summary>古典力学の監視の基準 (06 §5)。経過時間、角運動量・重心・重心速度の基準、保存系だけの間のエネルギーの基準。</summary>
    public double Elapsed, ConservedRef;
    public bool ConservedActive;
    public Vec3d AngularRef, ComRef, ComVelRef;
    public double ComTime;

    public int Count => Ids.Length;
    public IReadOnlyList<EntityId> Entities => Ids;
    public IEnumerable<EntityId> IntegratedEntities => Ids.Concat(Soft.Bodies.Select(b => b.Entity)).Concat(Clouds.Items.Select(c => c.Entity));

    public void ReadParticles(Action<EntityId, Vec3d[], double> sink)
    {
        foreach (var c in Clouds.Items) sink(c.Entity, Clouds.X[c.Start..(c.Start + c.Count)], c.DisplayRadius);
    }

    public void ReadSurfaces(Action<EntityId, Vec3d[], int[]> sink)
    {
        foreach (var body in Soft.Bodies)
        {
            var (nodes, tris) = SurfaceOrder(body);
            sink(body.Entity, [.. nodes.Select(n => Soft.X[n])], tris);
        }
    }

    /// <summary>表面の頂点 (X の通し番号、初めて出てきた順) と、その局所番号での三角形。</summary>
    private static (int[] Nodes, int[] Tris) SurfaceOrder(SoftBodies.Body body)
    {
        var map = new Dictionary<int, int>();
        var nodes = new List<int>();
        var tris = new int[body.Surface.Length];
        for (int k = 0; k < tris.Length; k++)
        {
            int n = body.Surface[k];
            if (!map.TryGetValue(n, out int li)) { li = nodes.Count; map[n] = li; nodes.Add(n); }
            tris[k] = li;
        }
        return ([.. nodes], tris);
    }

    public static readonly IReadOnlyList<QuantityInfo> QuantityList =
    [
        new("speed", "速さ", "m/s"),
        new("stress", "応力 (フォン・ミーゼス)", "Pa"),
        new("temperature", "温度", "K"),
    ];
    public IReadOnlyList<QuantityInfo> Quantities => QuantityList;

    public void ReadQuantity(string key, Action<EntityId, double> perBody, Action<EntityId, double[]> perSurfaceVertex)
    {
        double[]? nodeValues = key switch
        {
            "speed" => [.. Soft.V.Select(v => v.Length)],
            "stress" => Soft.NodeVonMises(),
            "temperature" => Thermal.NodeT,
            _ => null,
        };
        if (key == "temperature")
            for (int i = 0; i < Count; i++) perBody(Ids[i], Thermal.RigidT[i]);
        if (key == "speed")
            for (int i = 0; i < Count; i++) perBody(Ids[i], Velocity[i].Length);   // 剛体は重心の速さ
        if (nodeValues is null) return;
        foreach (var body in Soft.Bodies)
        {
            var (nodes, _) = SurfaceOrder(body);
            perSurfaceVertex(body.Entity, [.. nodes.Select(n => nodeValues[n])]);
        }
    }

    public static BodiesState Build(SceneDocument scene, Func<string, MeshAsset>? loadMesh)
    {
        var s = new BodiesState();
        var ids = new List<EntityId>(); var shapes = new List<ShapeComponent>(); var mats = new List<PhysicalMaterialComponent>(); var meshes = new List<MeshAsset?>();
        var pos = new List<Vec3d>(); var vel = new List<Vec3d>(); var ang = new List<Vec3d>(); var rot = new List<Quatd>();
        var im = new List<double>(); var ii = new List<Vec3d>(); var fr = new List<Quatd>(); var com = new List<Vec3d>(); var mass = new List<double>();
        var soft = new List<(EntityId, TetMesh, Transform, PhysicalMaterialComponent, BodyComponent)>();
        var clouds = new List<(EntityId, ParticleCloudComponent, Transform, Vec3d)>();
        var charge = new List<double>();
        bool blackHole = scene.Entities.Any(x => x.Components.ContainsKey("BlackHole"));
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<ParticleCloudComponent>(ParticleCloudComponent.Name) is { } cloud)
            {
                var cw = SceneGraph.WorldTransform(scene, e);
                var color = e.GetComponent<MaterialComponent>(CommonComponents.Material)?.BaseColor ?? new Vec3d(0.8, 0.8, 0.8);
                clouds.Add((e.Id, cloud, cw, color));
                continue;
            }
            if (e.Components.ContainsKey("ParticleSet")) continue;   // 荷電粒子群は電磁気学のモジュールが持つ (07 §2)
            if (e.Components.ContainsKey("BlackHole")) continue;     // ブラックホールそのもの (相対論のモジュール、10 §2.1)
            var shape0 = e.GetComponent<ShapeComponent>(CommonComponents.Shape);
            if (shape0 is null || shape0.AtInfinity) continue;
            var pm = e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial) ?? new PhysicalMaterialComponent();
            var body = e.GetComponent<BodyComponent>(BodyComponent.Name);
            if (body is null && !pm.Fixed) continue;   // 物理に参加しない (見た目だけ)
            var w = SceneGraph.WorldTransform(scene, e);
            var shape = MassProperties.Scaled(shape0, w.Scale);
            MeshAsset? mesh = null;
            if (shape.Kind == "mesh")
            {
                if (loadMesh is null || string.IsNullOrEmpty(shape.MeshPath)) throw new ArgumentException($"エンティティ {e.Id}: メッシュを読めません");
                mesh = ScaleMesh(loadMesh(shape.MeshPath), w.Scale);
            }
            if (pm.Fixed || shape.Kind == "plane")
            {
                s.Statics.Add(new StaticCollider(e.Id, shape, w.Position, w.Rotation, pm, mesh));
                continue;
            }
            if (body!.Kind == "deformable")
            {
                try { soft.Add((e.Id, TetMesher.Build(shape, body.Resolution), new Transform(w.Position, w.Rotation, new Vec3d(1, 1, 1)), pm, body)); }
                catch (ArgumentException ex) { throw new ArgumentException($"エンティティ {e.Id}: {ex.Message}"); }
                continue;
            }
            if (body.Kind != "rigid") throw new ArgumentException($"エンティティ {e.Id}: 未知の物体の種類 {body.Kind}");
            if (blackHole) continue;   // ブラックホールのあるシーンの剛体は相対論のモジュールが測地線で動かす (10 §2.2)
            var rm = RigidMass.Of(shape, pm, mesh);
            if (!rm.IsFinite) throw new ArgumentException($"エンティティ {e.Id}: 質量が求まりません (密度か質量を正にしてください)");
            ids.Add(e.Id); shapes.Add(shape); mats.Add(pm); meshes.Add(mesh);
            var q = (w.Rotation * rm.PrincipalFrame).Normalized();
            pos.Add(w.Position + w.Rotation.Rotate(rm.CenterOfMass));
            rot.Add(q);
            vel.Add(body.Velocity); ang.Add(body.AngularVelocity);
            im.Add(1 / rm.Mass);
            ii.Add(new Vec3d(Inv(rm.PrincipalInertia.X), Inv(rm.PrincipalInertia.Y), Inv(rm.PrincipalInertia.Z)));
            fr.Add(rm.PrincipalFrame); com.Add(rm.CenterOfMass); mass.Add(rm.Mass);
            charge.Add(e.GetComponent<ChargeComponent>(ChargeComponent.Name)?.Coulombs(scene.Settings.Constants.ElementaryCharge) ?? 0);
        }
        s.Ids = [.. ids]; s.Shapes = [.. shapes]; s.Materials = [.. mats]; s.Meshes = [.. meshes];
        s.Position = [.. pos]; s.Velocity = [.. vel]; s.AngularVelocity = [.. ang]; s.Rotation = [.. rot];
        s.InvMass = [.. im]; s.InvInertia = [.. ii]; s.Frame = [.. fr]; s.Com = [.. com]; s.Mass = [.. mass]; s.Charge = [.. charge];
        s.CoulombK = 1 / (4 * Math.PI * scene.Settings.Constants.Epsilon0);
        s.Soft = SoftBodies.Build(soft);
        s.Clouds = Clouds.Build(clouds, scene.Settings.GravitationalConstant);
        s.Gravity = scene.Settings.Gravity;
        s.MutualGravity = scene.Settings.MutualGravity;
        s.GravitationalConstant = scene.Settings.GravitationalConstant;
        s.SigmaSB = scene.Settings.Constants.SigmaSB;
        s.UniformGravityRadius = scene.Settings.UniformGravityRadius;
        s.WarningThreshold = scene.Settings.WarningThreshold;
        s.StaticMass = new double[s.Statics.Count]; s.StaticCom = new Vec3d[s.Statics.Count];
        for (int k = 0; k < s.Statics.Count; k++)
        {
            var sc = s.Statics[k];
            s.StaticCom[k] = sc.Position;
            if (!s.MutualGravity || sc.Shape.Kind == "plane") continue;
            var rm = RigidMass.Of(sc.Shape, sc.Material, sc.Mesh);
            if (!rm.IsFinite) continue;
            s.StaticMass[k] = rm.Mass;
            s.StaticCom[k] = sc.Position + sc.Rotation.Rotate(rm.CenterOfMass);
        }
        s.Thermal = BodyThermal.Build(s);
        s.MomentumRef = BodiesMonitoring.Momentum(s);
        BodiesMonitoring.ResetReferences(s);
        s.InitialEnergy = BodiesMonitoring.TotalEnergy(s);
        s.MomentumScale = s.Mass.Select((m, i) => m * s.Velocity[i].Length).Sum()
            + Enumerable.Range(0, s.Soft.NodeCount).Sum(i => s.Soft.InvMass[i] > 0 ? s.Soft.V[i].Length / s.Soft.InvMass[i] : 0)
            + Enumerable.Range(0, s.Clouds.Count).Sum(i => s.Clouds.M[i] * s.Clouds.V[i].Length);
        return s;
    }

    /// <summary>物体の大きさの目安 (外接球の半径)。</summary>
    public double Size(int i)
    {
        var s = Shapes[i];
        return s.Kind switch
        {
            "sphere" => s.Radius,
            "box" => s.HalfExtents.Length,
            "cylinder" => Math.Sqrt(s.Radius * s.Radius + s.HalfHeight * s.HalfHeight),
            "capsule" => s.Radius + s.HalfHeight,
            "mesh" when Meshes[i] is { } m => (m.Bounds.Max - m.Bounds.Min).Length / 2,
            _ => 1,
        };
    }

    private static double Inv(double v) => v > 0 && double.IsFinite(v) ? 1 / v : 0;

    /// <summary>メッシュに拡大を焼き込む (相対論のモジュールも使う)。</summary>
    public static MeshAsset ScaleMesh(MeshAsset m, Vec3d k)
    {
        if (k == new Vec3d(1, 1, 1)) return m;
        return new MeshAsset([.. m.Vertices.Select(v => new Vec3d(v.X * k.X, v.Y * k.Y, v.Z * k.Z))], m.Indices);
    }

    /// <summary>エンティティの原点の姿勢。</summary>
    public (Vec3d Position, Quatd Rotation) Pose(int i)
    {
        var q = (Rotation[i] * Frame[i].Conjugate).Normalized();
        return (Position[i] - q.Rotate(Com[i]), q);
    }

    public void ReadKinematics(Action<EntityId, Vec3d, Vec3d, Vec3d> sink)
    {
        for (int i = 0; i < Ids.Length; i++) sink(Ids[i], Position[i], Velocity[i], AngularVelocity[i]);
        foreach (var body in Soft.Bodies)
        {
            var x = Vec3d.Zero; var v = Vec3d.Zero; double m = 0;
            for (int i = body.NodeStart; i < body.NodeStart + body.NodeCount; i++)
            {
                double mi = Soft.InvMass[i] > 0 ? 1 / Soft.InvMass[i] : 1;   // 固定した頂点は位置だけ同じ重みで
                x += mi * Soft.X[i]; v += Soft.InvMass[i] > 0 ? mi * Soft.V[i] : Vec3d.Zero; m += mi;
            }
            sink(body.Entity, m > 0 ? x / m : Vec3d.Zero, m > 0 ? v / m : Vec3d.Zero, Vec3d.Zero);
        }
        foreach (var c in Clouds.Items)   // 粒子群は重心
        {
            var x = Vec3d.Zero; var v = Vec3d.Zero; double m = 0;
            for (int i = c.Start; i < c.Start + c.Count; i++) { x += Clouds.M[i] * Clouds.X[i]; v += Clouds.M[i] * Clouds.V[i]; m += Clouds.M[i]; }
            sink(c.Entity, x / m, v / m, Vec3d.Zero);
        }
    }

    public void ReadPoses(Action<EntityId, Vec3d, Quatd> sink)
    {
        for (int i = 0; i < Ids.Length; i++)
        {
            var (p, q) = Pose(i);
            sink(Ids[i], p, q);
        }
    }

    public void CopyTo(IModuleState destination)
    {
        var d = (BodiesState)destination;
        d.Ids = Ids; d.Shapes = Shapes; d.Materials = Materials; d.Meshes = Meshes; d.Statics = Statics;
        d.InvMass = InvMass; d.InvInertia = InvInertia; d.Frame = Frame; d.Com = Com; d.Mass = Mass;
        d.Position = [.. Position]; d.Velocity = [.. Velocity]; d.AngularVelocity = [.. AngularVelocity]; d.Rotation = [.. Rotation];
        d.Dissipated = Dissipated;
        d.Soft = Soft.Clone();
        d.Clouds = Clouds.Clone();
        d.Thermal = Thermal.Clone();
        d.Drag = Drag?.Clone();
        d.MutualGravity = MutualGravity; d.GravitationalConstant = GravitationalConstant; d.SigmaSB = SigmaSB; d.UniformGravityRadius = UniformGravityRadius;
        d.WarningThreshold = WarningThreshold; d.StaticMass = StaticMass; d.StaticCom = StaticCom;
        d.Elapsed = Elapsed; d.ConservedRef = ConservedRef; d.ConservedActive = ConservedActive;
        d.AngularRef = AngularRef; d.ComRef = ComRef; d.ComVelRef = ComVelRef; d.ComTime = ComTime;
        d.Charge = Charge; d.CoulombK = CoulombK; d.ExternalWork = ExternalWork; d.CouplingWork = CouplingWork; d.InitialEnergy = InitialEnergy; d.Gravity = Gravity; d.MomentumRef = MomentumRef; d.MomentumScale = MomentumScale; d.MomentumReset = MomentumReset;
    }

    public IModuleState CreateEmptyLike() => new BodiesState();

    public void WriteSnapshot(ISnapshotWriter w)
    {
        int n = Count;
        var a = new double[n * 13 + 1];
        for (int i = 0; i < n; i++)
        {
            int o = i * 13;
            a[o] = Position[i].X; a[o + 1] = Position[i].Y; a[o + 2] = Position[i].Z;
            a[o + 3] = Rotation[i].X; a[o + 4] = Rotation[i].Y; a[o + 5] = Rotation[i].Z; a[o + 6] = Rotation[i].W;
            a[o + 7] = Velocity[i].X; a[o + 8] = Velocity[i].Y; a[o + 9] = Velocity[i].Z;
            a[o + 10] = AngularVelocity[i].X; a[o + 11] = AngularVelocity[i].Y; a[o + 12] = AngularVelocity[i].Z;
        }
        a[n * 13] = Dissipated;
        w.Write("rigid", a);
        var sa = new double[Soft.NodeCount * 6];
        for (int i = 0; i < Soft.NodeCount; i++)
        {
            sa[6 * i] = Soft.X[i].X; sa[6 * i + 1] = Soft.X[i].Y; sa[6 * i + 2] = Soft.X[i].Z;
            sa[6 * i + 3] = Soft.V[i].X; sa[6 * i + 4] = Soft.V[i].Y; sa[6 * i + 5] = Soft.V[i].Z;
        }
        w.Write("soft", sa);
        w.Write("drag", Drag?.ToArray() ?? []);
        var ca = new double[Clouds.Count * 6];
        for (int i = 0; i < Clouds.Count; i++)
        {
            ca[6 * i] = Clouds.X[i].X; ca[6 * i + 1] = Clouds.X[i].Y; ca[6 * i + 2] = Clouds.X[i].Z;
            ca[6 * i + 3] = Clouds.V[i].X; ca[6 * i + 4] = Clouds.V[i].Y; ca[6 * i + 5] = Clouds.V[i].Z;
        }
        w.Write("cloud", ca);
        w.Write("heat", [Thermal.HeatOut, .. Thermal.RigidT, .. Thermal.NodeT]);
        w.Write("heat.in", [Thermal.HeatIn]);
        w.Write("radiation", [Thermal.Radiated, .. Thermal.Radiation.Save()]);
        w.Write("monitor", [InitialEnergy, ExternalWork, MomentumRef.X, MomentumRef.Y, MomentumRef.Z, MomentumReset ? 1 : 0,
            Elapsed, ConservedRef, ConservedActive ? 1 : 0, AngularRef.X, AngularRef.Y, AngularRef.Z,
            ComRef.X, ComRef.Y, ComRef.Z, ComVelRef.X, ComVelRef.Y, ComVelRef.Z, ComTime, CouplingWork]);
    }

    public void ReadSnapshot(ISnapshotReader r)
    {
        var a = r.ReadDoubles("rigid");
        int n = Count;
        if (a.Length != n * 13 + 1) throw new InvalidDataException("物体の数がスナップショットと合いません");
        for (int i = 0; i < n; i++)
        {
            int o = i * 13;
            Position[i] = new(a[o], a[o + 1], a[o + 2]);
            Rotation[i] = new(a[o + 3], a[o + 4], a[o + 5], a[o + 6]);
            Velocity[i] = new(a[o + 7], a[o + 8], a[o + 9]);
            AngularVelocity[i] = new(a[o + 10], a[o + 11], a[o + 12]);
        }
        Dissipated = a[n * 13];
        var da = r.ReadDoubles("drag");
        Drag = da.Length > 0 ? DragState.FromArray(da) : null;
        var mo = r.ReadDoubles("monitor");
        InitialEnergy = mo[0]; ExternalWork = mo[1]; MomentumRef = new(mo[2], mo[3], mo[4]); MomentumReset = mo[5] != 0;
        if (mo.Length >= 19)
        {
            Elapsed = mo[6]; ConservedRef = mo[7]; ConservedActive = mo[8] != 0; AngularRef = new(mo[9], mo[10], mo[11]);
            ComRef = new(mo[12], mo[13], mo[14]); ComVelRef = new(mo[15], mo[16], mo[17]); ComTime = mo[18];
        }
        CouplingWork = mo.Length >= 20 ? mo[19] : 0;
        double[]? heat = null;
        try { heat = r.ReadDoubles("heat"); } catch (InvalidDataException) { }   // 温度を持つ前のスナップショットは初期温度のまま
        if (heat is not null)
        {
            if (heat.Length != 1 + Thermal.RigidT.Length + Thermal.NodeT.Length) throw new InvalidDataException("温度の数がスナップショットと合いません");
            Thermal.HeatOut = heat[0];
            heat.AsSpan(1, Thermal.RigidT.Length).CopyTo(Thermal.RigidT);
            heat.AsSpan(1 + Thermal.RigidT.Length).CopyTo(Thermal.NodeT);
            Thermal.UpdateExpansion(this, countEnergy: false);   // 静止形状は温度から決まる
        }
        // 放射 (S08-T04): 呼び出しの回数と形態係数を戻す (続けて進めたときと同じ結果になる)
        double[]? rad = null;
        try { rad = r.ReadDoubles("radiation"); } catch (InvalidDataException) { }
        if (rad is { Length: >= 3 }) { Thermal.Radiated = rad[0]; Thermal.Radiation.Load(rad.AsSpan(1), Count, Statics.Count); }
        try { Thermal.HeatIn = r.ReadDoubles("heat.in")[0]; } catch (InvalidDataException) { Thermal.HeatIn = 0; }   // 液体から受け取った熱 (S09-T05)
        if (Clouds.Count > 0)
        {
            var ca = r.ReadDoubles("cloud");
            if (ca.Length != Clouds.Count * 6) throw new InvalidDataException("粒子群の質点の数がスナップショットと合いません");
            for (int i = 0; i < Clouds.Count; i++)
            {
                Clouds.X[i] = new(ca[6 * i], ca[6 * i + 1], ca[6 * i + 2]);
                Clouds.V[i] = new(ca[6 * i + 3], ca[6 * i + 4], ca[6 * i + 5]);
            }
        }
        if (Soft.NodeCount > 0)
        {
            var sa = r.ReadDoubles("soft");
            if (sa.Length != Soft.NodeCount * 6) throw new InvalidDataException("変形体の頂点の数がスナップショットと合いません");
            for (int i = 0; i < Soft.NodeCount; i++)
            {
                Soft.X[i] = new(sa[6 * i], sa[6 * i + 1], sa[6 * i + 2]);
                Soft.V[i] = new(sa[6 * i + 3], sa[6 * i + 4], sa[6 * i + 5]);
            }
        }
    }

    /// <summary>万有引力の GPU 版に使う装置 (null なら CPU)。</summary>
    public ILGPU.Runtime.Accelerator? GravityAccelerator;
    public GpuBarnesHut? GpuGravity { get; internal set; }
    public GpuDirectGravity? GpuDirect { get; internal set; }
    /// <summary>直前に求めた万有引力の加速度と、そのときの質点 (S13-T04。同じ位置なら使い回す)。状態の一部ではない。</summary>
    internal (Vec3d[] X, double[] M, Vec3d[] A, double G, double Softening)? GravityCache;

    public void Dispose() { GpuGravity?.Dispose(); GpuGravity = null; GpuDirect?.Dispose(); GpuDirect = null; GravityCache = null; }
}

/// <summary>
/// XPBD のステップ (設計 05 §3.1、Müller ら 2020)。1 ステップを n_sub 回のサブステップに分け、各サブステップで
/// 予測 → 拘束の解決 → 速度の更新 → 速度の補正 を行う。一様重力はシーン設定の重力 (環境、01 §4)。
/// 速度をステップの間だけ半サブステップずらして持つ (リープフロッグ) ので、拘束がなければ自由落下は丸め誤差まで厳密 (V05-1)。
/// 処理は添字の順で行い、同じ入力なら同じ結果 (V05-9)。
/// </summary>
internal sealed class BodiesStepper(SceneSettings settings) : IModuleStepper
{
    public const int DefaultSubsteps = 20;
    public int Substeps { get; init; } = DefaultSubsteps;
    /// <summary>安定条件の刻みに掛ける倍率 (精密再計算で 1 未満)。</summary>
    public double StableDtScale { get; init; } = 1;
    /// <summary>一様重力 (ステップの初めに環境から読む。S13-T07)。</summary>
    public Vec3d Gravity { get; private set; } = settings.Gravity;
    public string Route { get; } = settings.IntegrationRoute;

    private Vec3d[] _xOld = [], _vOld = [], _wOld = [];
    private Quatd[] _qOld = [];
    private Vec3d[] _sxOld = [];
    private double? _softHmax;
    private bool[] _corrected = [];
    private Vec3d[] _gR = [], _gS = [], _gC = [];
    private Vec3d[] _fE = [], _fC = [], _fE1 = [], _fC1 = [], _xStart = [];
    private IElectromagneticFieldSource? _field;
    /// <summary>電荷を公開するほかのモジュール (荷電粒子)。ステップの初めの写しを読む (S13-T08)。</summary>
    private readonly List<ChargeSnapshot> _others = [];
    private bool _rigidCoulomb;
    private double _time;

    /// <summary>電荷を持つ剛体があり、外部の電磁場があればその提供元。ほかのモジュールの電荷の写しを _others に集める。</summary>
    private IElectromagneticFieldSource? FieldSource(BodiesState b, StepContext ctx)
    {
        _others.Clear();
        if (!b.HasCharges) return null;
        IElectromagneticFieldSource? field = null;
        foreach (var m in ctx.State.Modules.Values)
        {
            if (field is null && m is IElectromagneticFieldSource { HasField: true } f) field = f;
            if (!ReferenceEquals(m, b) && m is IChargeSource { HasCharges: true } cs && cs.Coupling.Count > 0) _others.Add(cs.Coupling);
        }
        return field;
    }

    private Vec3d[] _fitX = [], _fitV = [];

    /// <summary>連成の量の写し (S13-T08): 電荷を持つ剛体の、ステップの初めの重心・速度・電荷。</summary>
    public void PrepareCoupling(IModuleState s, StepContext ctx)
    {
        var b = (BodiesState)s;
        b.Coupling.Begin(ctx.Time);
        // 流体と連成する剛体の写し (S09-T03): 動く剛体の重心・形状の向き・速度・角速度
        b.RigidCoupling.Begin(ctx.Time);
        for (int i = 0; i < b.Count; i++)
        {
            if (!(b.InvMass[i] > 0)) continue;
            var (_, q) = b.Pose(i);
            b.RigidCoupling.Add(b.Ids[i], b.Position[i], q, b.Com[i], b.Velocity[i], b.AngularVelocity[i], b.Thermal.RigidT.Length > i ? b.Thermal.RigidT[i] : 0, b.Mass[i]);
        }
        // 変形体の写し (S09-T10): 頂点の位置・速度・温度
        var soft = b.Soft;
        if (soft.Bodies.Length > 0 && ctx.State.Modules.Values.Any(m => m is IRigidCouplingSink { CoupledBodies: > 0 }))
        {
            if (b.SoftCoupling.Count != soft.Bodies.Length || !ReferenceEquals(b.SoftCoupling.Tets, soft.Tets))
                b.SoftCoupling.Define([.. soft.Bodies.Select(x => x.Entity)], [.. soft.Bodies.Select(x => x.NodeStart)], [.. soft.Bodies.Select(x => x.NodeCount)],
                    [.. soft.Bodies.Select(x => x.TetStart)], [.. soft.Bodies.Select(x => x.TetCount)], soft.Rest, soft.Tets);
            // 液体には 2 次の変形の空間へ当てはめた位置・速度を渡す (力積も同じ空間へ射影して受け取るので、仕事率がちょうど合う)
            if (_fitX.Length != soft.NodeCount) { _fitX = new Vec3d[soft.NodeCount]; _fitV = new Vec3d[soft.NodeCount]; }
            foreach (var body in soft.Bodies)
            {
                b.SoftModesOf(body, settings.BaseDt).Fit(soft, _fitX, _fitV);
            }
            b.SoftCoupling.Capture(ctx.Time, _fitX, _fitV, b.Thermal.NodeT);
        }
        if (!b.HasCharges) return;
        for (int i = 0; i < b.Count; i++) if (b.Charge[i] != 0) b.Coupling.Add(b.Position[i], b.Velocity[i], b.Charge[i]);
    }

    /// <summary>
    /// 電荷を持つ剛体への力を加速度に足す (重心の位置・速度で): 外からの場 (外部の場と粒子のクーロン場) のローレンツ力 q(E + v×B) と、
    /// 剛体どうしのクーロン力 (直接総和。内力なので位置エネルギーに数える)。work が 1 ならステップの初め、2 なら終わりの、外からの電場の力とほかのモジュールの電荷の力を仕事の計算のために残す
    /// (保存系の物体は台形則 (初め + 終わり)/2 × 変位、それ以外は初めの力 × 変位。S13-T08)。
    /// </summary>
    private void AddLorentz(BodiesState b, IElectromagneticFieldSource? f, double t, int work)
    {
        if (_fE.Length != b.Count) { _fE = new Vec3d[b.Count]; _fC = new Vec3d[b.Count]; _fE1 = new Vec3d[b.Count]; _fC1 = new Vec3d[b.Count]; _xStart = new Vec3d[b.Count]; }
        var fE = work == 2 ? _fE1 : _fE; var fC = work == 2 ? _fC1 : _fC;
        bool recordWork = work != 0;
        for (int i = 0; i < b.Count; i++)
        {
            double q = b.Charge[i];
            if (recordWork) { fE[i] = Vec3d.Zero; fC[i] = Vec3d.Zero; }
            if (q == 0) continue;
            var force = Vec3d.Zero;
            if (f is not null)
            {
                f.Field(b.Position[i], t, out var e, out var bf);
                force = q * (e + Vec3d.Cross(b.Velocity[i], bf));
                if (recordWork) fE[i] = q * e;
            }
            // ほかのモジュールの電荷 (荷電粒子): ステップの初めの写しを時刻 t へ外挿した位置のクーロン場 (S13-T08)
            foreach (var o in _others)
            {
                var fc = q * o.FieldAt(b.Position[i], t, b.CoulombK);
                force += fc;
                if (recordWork) fC[i] += fc;
            }
            for (int j = 0; j < b.Count; j++)
            {
                if (j == i || b.Charge[j] == 0) continue;
                var r = b.Position[i] - b.Position[j]; double r2 = r.LengthSquared;
                if (r2 > 0) force += r * (b.CoulombK * q * b.Charge[j] / (r2 * Math.Sqrt(r2)));
            }
            _gR[i] += force * b.InvMass[i];
        }
    }
    private readonly ContactSolver _contacts = new();
    private readonly SoftContacts _softContacts = new();

    /// <summary>直近のサブステップの接触の数 (確認用)。</summary>
    public int ContactCount => _contacts.ContactCount;

    /// <summary>直近のサブステップで接していた変形体の頂点の数 (確認用)。</summary>
    public int SoftContactCount => _softContacts.ContactCount;

    /// <summary>1 サブステップで物体の大きさの半分より多く動かない刻み (05 §3.1)。</summary>
    public double MaxStableDt(IModuleState s)
    {
        var b = (BodiesState)s;
        double dt = double.PositiveInfinity;
        for (int i = 0; i < b.Count; i++)
        {
            double size = b.Size(i), speed = b.Velocity[i].Length + b.AngularVelocity[i].Length * size;
            if (speed > 0) dt = Math.Min(dt, Substeps * 0.5 * size / speed);
        }
        if (b.Soft.Bodies.Length > 0)
        {
            _softHmax ??= b.Soft.MaxSubstep();   // 基準形状から 1 度だけ求める
            dt = Math.Min(dt, Substeps * _softHmax.Value);
        }
        return dt * StableDtScale;
    }

    /// <summary>
    /// 変形の速度だけを減衰させる (Müller ら 2007 の PBD の減衰)。重心の並進と全体の回転を除いた残りに exp(−h·c) をかけるので、
    /// 減衰は空気抵抗にならず、滑りや落下の速さを変えない。
    /// </summary>
    private static void DampDeformation(SoftBodies soft, SoftBodies.Body body, double h)
    {
        if (body.Damping <= 0) return;
        double damp = Math.Exp(-h * body.Damping);
        int a = body.NodeStart, e = body.NodeStart + body.NodeCount;
        double m = 0; Vec3d xc = Vec3d.Zero, vc = Vec3d.Zero;
        for (int i = a; i < e; i++)
        {
            if (soft.InvMass[i] <= 0)
            {
                // 固定した頂点があれば全体の動きは拘束されているので、速度をそのまま減衰させる
                for (int j = a; j < e; j++) soft.V[j] *= damp;
                return;
            }
            double mi = 1 / soft.InvMass[i];
            m += mi; xc += soft.X[i] * mi; vc += soft.V[i] * mi;
        }
        xc *= 1 / m; vc *= 1 / m;
        Vec3d L = Vec3d.Zero;
        double i00 = 0, i01 = 0, i02 = 0, i11 = 0, i12 = 0, i22 = 0;
        for (int i = a; i < e; i++)
        {
            double mi = 1 / soft.InvMass[i];
            var r = soft.X[i] - xc;
            L += Vec3d.Cross(r, soft.V[i] - vc) * mi;
            i00 += mi * (r.Y * r.Y + r.Z * r.Z); i11 += mi * (r.X * r.X + r.Z * r.Z); i22 += mi * (r.X * r.X + r.Y * r.Y);
            i01 -= mi * r.X * r.Y; i02 -= mi * r.X * r.Z; i12 -= mi * r.Y * r.Z;
        }
        var I = new Mat3d(i00, i01, i02, i01, i11, i12, i02, i12, i22);
        var w = I.Determinant > 1e-300 ? I.Inverse() * L : Vec3d.Zero;
        for (int i = a; i < e; i++)
        {
            var rigid = vc + Vec3d.Cross(w, soft.X[i] - xc);
            soft.V[i] = rigid + (soft.V[i] - rigid) * damp;
        }
    }

    /// <summary>
    /// 剛体ごとに経路を決める (設計 06 §2)。auto では、広域判定で接触の候補がなく、引っ張られておらず、
    /// 変形体の範囲とも重ならない剛体を保存系にする。状態 (位置・向き・速度・角速度) はそのまま引き継ぐ。
    /// </summary>
    private bool[] ChooseRoutes(BodiesState b, double dt)
    {
        int n = b.Count;
        if (b.Conservative.Length != n) b.Conservative = new bool[n];
        var free = b.Conservative;
        if (Route == "contact") { Array.Fill(free, false); return free; }
        for (int i = 0; i < n; i++)
        {
            var inv = b.InvInertia[i];
            free[i] = b.InvMass[i] > 0 && inv.X > 0 && inv.Y > 0 && inv.Z > 0;   // 慣性が有限の物体だけ
        }
        if (Route == "conservative") { _contacts.ClearPairs(); return free; }
        foreach (var (a, c) in _contacts.Pairs)
        {
            if (c < 0 && b.Statics[-1 - c].Shape.Kind == "plane")
            {
                // 無限平面は広域判定の箱が無限なので、平面までの距離で決める (法線は姿勢の +y)
                var st = b.Statics[-1 - c];
                var nrm = st.Rotation.Rotate(new Vec3d(0, 1, 0));
                double dist = Vec3d.Dot(b.Position[a] - st.Position, nrm);
                if (dist > b.Size(a) * 1.1 + b.Velocity[a].Length * dt) continue;
            }
            free[a] = false;
            if (c >= 0) free[c] = false;
        }
        if (b.Drag is { Rigid: >= 0 } d) free[d.Rigid] = false;
        if (b.Soft.NodeCount > 0)
        {
            var lo = b.Soft.X[0]; var hi = lo;
            foreach (var x in b.Soft.X)
            {
                lo = new Vec3d(Math.Min(lo.X, x.X), Math.Min(lo.Y, x.Y), Math.Min(lo.Z, x.Z));
                hi = new Vec3d(Math.Max(hi.X, x.X), Math.Max(hi.Y, x.Y), Math.Max(hi.Z, x.Z));
            }
            for (int i = 0; i < n; i++)
            {
                double r = b.Size(i) * 1.1 + b.Velocity[i].Length * 0.1;
                var p = b.Position[i];
                if (p.X + r >= lo.X && p.X - r <= hi.X && p.Y + r >= lo.Y && p.Y - r <= hi.Y && p.Z + r >= lo.Z && p.Z - r <= hi.Z) free[i] = false;
            }
        }
        return free;
    }

    /// <summary>
    /// 保存系 (経路 B) の剛体を dt だけ進める。並進は速度ベルレ (一様重力では厳密)、回転は分割法 (06 §4、RigidRotation)。
    /// </summary>
    private void StepConservative(BodiesState b, bool[] free, double dt)
    {
        for (int i = 0; i < b.Count; i++)
        {
            if (!free[i]) continue;
            b.Velocity[i] += (0.5 * dt) * _gR[i];
            b.Position[i] += dt * b.Velocity[i];
        }
        // 粒子群も同じく (いつも保存系)
        var cl = b.Clouds;
        for (int i = 0; i < cl.Count; i++)
        {
            cl.V[i] += (0.5 * dt) * _gC[i];
            cl.X[i] += dt * cl.V[i];
        }
        // 動いた後の位置で加速度を求め直す (速度ベルレ)
        if (b.MutualGravity)
        {
            var aS = new Vec3d[b.Soft.NodeCount];
            Gravitation.Accelerations(b, _gR, aS, _gC);
            for (int i = 0; i < b.Count; i++) _gR[i] += Gravity + _aCouple[i];
            for (int i = 0; i < cl.Count; i++) _gC[i] += Gravity;
            if (_field is not null || _others.Count > 0 || _rigidCoulomb) AddLorentz(b, _field, _time + dt, work: 2);
        }
        else if (_field is not null || _others.Count > 0 || _rigidCoulomb)
        {
            for (int i = 0; i < b.Count; i++) _gR[i] = Gravity + _aCouple[i];
            AddLorentz(b, _field, _time + dt, work: 2);
        }
        for (int i = 0; i < cl.Count; i++) cl.V[i] += (0.5 * dt) * _gC[i];
        for (int i = 0; i < b.Count; i++)
        {
            if (!free[i]) continue;
            b.Velocity[i] += (0.5 * dt) * _gR[i];
            var q = b.Rotation[i];
            var inv = b.InvInertia[i];
            var inertia = new Vec3d(1 / inv.X, 1 / inv.Y, 1 / inv.Z);
            var wl = q.Conjugate.Rotate(b.AngularVelocity[i]);
            var pi = new Vec3d(inertia.X * wl.X, inertia.Y * wl.Y, inertia.Z * wl.Z);
            RigidRotation.Free(ref q, ref pi, inertia, dt);
            b.Rotation[i] = q;
            b.AngularVelocity[i] = q.Rotate(RigidRotation.AngularVelocityBody(pi, inertia));
        }
    }

    private Vec3d[] _aCouple = [], _fCouple = [], _tCouple = [], _xCouple0 = [], _wCouple0 = [];

    /// <summary>流体が前のステップで書いた力積と角力積 (ForceAccumulator の今の面) を読む。重心の加速度を _aCouple に。あれば true。</summary>
    private bool CouplingForces(BodiesState b, StepContext ctx)
    {
        int n = b.Count;
        if (_aCouple.Length != n) { _aCouple = new Vec3d[n]; _fCouple = new Vec3d[n]; _tCouple = new Vec3d[n]; _xCouple0 = new Vec3d[n]; _wCouple0 = new Vec3d[n]; }
        Array.Clear(_aCouple);
        if (!ctx.Accumulated.HasCurrent) { Array.Clear(_fCouple); Array.Clear(_tCouple); return false; }
        bool any = false;
        for (int i = 0; i < n; i++)
        {
            var (jc, lc) = b.InvMass[i] > 0 ? ctx.Accumulated.CurrentImpulse(b.Ids[i]) : default;
            // 渡された力積・角力積を、このステップの刻みの間一定の力・トルクとして与える (運動量・角運動量がちょうど渡る)
            _fCouple[i] = b.InvMass[i] > 0 ? ctx.Accumulated.Current(b.Ids[i]) + jc / ctx.Dt : Vec3d.Zero;
            _tCouple[i] = lc / ctx.Dt;
            _aCouple[i] = b.InvMass[i] * _fCouple[i];
            _xCouple0[i] = b.Position[i]; _wCouple0[i] = b.AngularVelocity[i];
            any |= _fCouple[i] != Vec3d.Zero || _tCouple[i] != Vec3d.Zero;
        }
        return any;
    }

    private Vec3d[] _fSoft = [], _sxCouple0 = [];

    /// <summary>
    /// 液体が前のステップで書いた変形体の頂点ごとの力積 (S09-T10) を、このステップの間一定の力 J/Δt として頂点の加速度 (_gS) に足す。
    /// 固定した頂点 (質量が無限) は受け取らない。あれば true。
    /// </summary>
    private bool SoftCouplingForces(BodiesState b, StepContext ctx)
    {
        var soft = b.Soft;
        int sn = soft.NodeCount;
        if (_fSoft.Length != sn) { _fSoft = new Vec3d[sn]; _sxCouple0 = new Vec3d[sn]; }
        Array.Clear(_fSoft);
        if (!ctx.Accumulated.HasCurrentNodes) return false;
        bool any = false;
        foreach (var body in soft.Bodies)
        {
            if (ctx.Accumulated.CurrentNodes(body.Entity) is not { } a || a.Length != 4 * body.NodeCount) continue;
            var jn = b.SoftModesOf(body, settings.BaseDt).ProjectImpulses(soft, a);
            for (int j = 0; j < body.NodeCount; j++)
            {
                int i = body.NodeStart + j;
                if (!(soft.InvMass[i] > 0)) continue;
                var f = jn[j] * (1 / ctx.Dt);
                if (f == Vec3d.Zero) continue;
                _fSoft[i] = f; _sxCouple0[i] = soft.X[i];
                _gS[i] += soft.InvMass[i] * f;
                any = true;
            }
        }
        return any;
    }

    /// <summary>流体のトルクの角力積を h だけ与える (ω += h I⁻¹ τ、I は今の向きの世界座標の慣性テンソル)。ステップの初めと終わりに半分ずつ。</summary>
    private void ApplyCouplingTorque(BodiesState b, double h)
    {
        for (int i = 0; i < b.Count; i++)
        {
            if (_tCouple[i] == Vec3d.Zero) continue;
            var q = b.Rotation[i]; var inv = b.InvInertia[i];
            var tl = q.Conjugate.Rotate(_tCouple[i]);
            b.AngularVelocity[i] += h * q.Rotate(new Vec3d(inv.X * tl.X, inv.Y * tl.Y, inv.Z * tl.Z));
        }
    }

    public void Step(IModuleState s, StepContext ctx)
    {
        if (ctx.Environment is { } environment) Gravity = environment.Gravity;
        var b = (BodiesState)s;
        int n = b.Count;
        var soft = b.Soft;
        int sn = soft.NodeCount;
        int cn = b.Clouds.Count;
        if (n == 0 && sn == 0 && cn == 0) return;
        if (_sxOld.Length != sn) _sxOld = new Vec3d[sn];
        if (_xOld.Length != n) { _xOld = new Vec3d[n]; _vOld = new Vec3d[n]; _wOld = new Vec3d[n]; _qOld = new Quatd[n]; _corrected = new bool[n]; }
        double h = ctx.Dt / Substeps;
        double e0 = b.Drag is not null ? BodiesMonitoring.TotalEnergy(b) : 0;
        bool dragged = b.Drag is not null;
        _contacts.Broadphase(b, ctx.Dt);
        var free = ChooseRoutes(b, ctx.Dt);
        // 外からの加速度 = 一様重力 + 万有引力 (ステップの初めの位置で。経路 B は終わりの位置でも求め直す)
        if (_gR.Length != n) _gR = new Vec3d[n];
        if (_gS.Length != sn) _gS = new Vec3d[sn];
        if (_gC.Length != cn) _gC = new Vec3d[cn];
        Gravitation.Accelerations(b, _gR, _gS, _gC);
        for (int i = 0; i < n; i++) _gR[i] += Gravity;
        for (int i = 0; i < sn; i++) _gS[i] += Gravity;
        for (int i = 0; i < cn; i++) _gC[i] += Gravity;
        // 流体からの力とトルク (S09-T03、受け渡し型: 前のステップで流体が書いた値をこのステップの間一定に使う。1 ステップ遅れ)
        bool coupled = CouplingForces(b, ctx);
        for (int i = 0; i < n; i++) _gR[i] += _aCouple[i];
        // 変形体の頂点への液体の力積 (S09-T10、受け渡し型): このステップの間一定の力 J/Δt として頂点の加速度に足す
        bool softCoupled = SoftCouplingForces(b, ctx);
        if (coupled) ApplyCouplingTorque(b, 0.5 * ctx.Dt);
        // 外部の電磁場 (電荷を持つ剛体だけ。07 §2)
        _time = ctx.Time;
        _field = FieldSource(b, ctx);
        bool fieldActs = _field is not null || _others.Count > 0;
        _rigidCoulomb = b.Charge.Count(q => q != 0) >= 2;
        if (fieldActs || _rigidCoulomb) { AddLorentz(b, _field, ctx.Time, work: 1); for (int i = 0; i < n; i++) _xStart[i] = b.Position[i]; }
        // 速度は半サブステップずらして持つ (リープフロッグ)。こうすると通常の XPBD (v += h g; x += h v) が等加速度で厳密になる
        for (int i = 0; i < n; i++) if (!free[i]) b.Velocity[i] -= (0.5 * h) * _gR[i];
        for (int i = 0; i < sn; i++) if (soft.InvMass[i] > 0) soft.V[i] -= (0.5 * h) * _gS[i];
        for (int sub = 0; sub < Substeps; sub++)
        {
            // 変形体: 予測 → 弾性 → 速度の更新 → 減衰
            for (int i = 0; i < sn; i++)
            {
                _sxOld[i] = soft.X[i];
                if (soft.InvMass[i] <= 0) continue;
                soft.V[i] += h * _gS[i];
                soft.X[i] += h * soft.V[i];
            }
            soft.SolveElastic(h);
            // 1. 予測
            for (int i = 0; i < n; i++)
            {
                _xOld[i] = b.Position[i]; _qOld[i] = b.Rotation[i];
                _vOld[i] = b.Velocity[i]; _wOld[i] = b.AngularVelocity[i];
                _corrected[i] = false;
                if (free[i]) continue;   // 保存系の物体はサブステップの外で進める
                b.Velocity[i] += h * _gR[i];
                b.Position[i] += h * b.Velocity[i];
                // 回転: 主軸系でのオイラーの式 (ジャイロ項) で角速度を進め、四元数を積分する
                var q = b.Rotation[i];
                var wl = q.Conjugate.Rotate(b.AngularVelocity[i]);
                var inv = b.InvInertia[i];
                var I = new Vec3d(inv.X > 0 ? 1 / inv.X : 0, inv.Y > 0 ? 1 / inv.Y : 0, inv.Z > 0 ? 1 / inv.Z : 0);
                var gyro = Vec3d.Cross(wl, new Vec3d(I.X * wl.X, I.Y * wl.Y, I.Z * wl.Z));
                wl -= h * new Vec3d(inv.X * gyro.X, inv.Y * gyro.Y, inv.Z * gyro.Z);
                var w = q.Rotate(wl);
                b.AngularVelocity[i] = w;
                var dq = new Quatd(w.X, w.Y, w.Z, 0) * q;
                b.Rotation[i] = new Quatd(q.X + 0.5 * h * dq.X, q.Y + 0.5 * h * dq.Y, q.Z + 0.5 * h * dq.Z, q.W + 0.5 * h * dq.W).Normalized();
            }
            DragSolver.Solve(b, h, _corrected);   // 引っ張り (05 §3.4)
            // 2-3. 接触の検出と位置の拘束
            _contacts.Narrowphase(b, _vOld, _wOld, _xOld, _qOld);
            _contacts.SolvePositions(b, _xOld, _qOld, _corrected, h);
            if (sn > 0)
            {
                _softContacts.Solve(b, _sxOld, _xOld, _qOld, _corrected);
                for (int i = 0; i < sn; i++)
                    if (soft.InvMass[i] > 0) soft.V[i] = (soft.X[i] - _sxOld[i]) * (1 / h);
                foreach (var body in soft.Bodies) DampDeformation(soft, body, h);
            }
            // 4. 速度の更新 (位置を直した物体だけ位置の変化から。直していなければ予測どおり)
            for (int i = 0; i < n; i++)
            {
                if (!_corrected[i]) continue;
                b.Velocity[i] = (b.Position[i] - _xOld[i]) * (1 / h);
                var dq = b.Rotation[i] * _qOld[i].Conjugate;
                var w = new Vec3d(dq.X, dq.Y, dq.Z) * (2 / h);
                b.AngularVelocity[i] = dq.W >= 0 ? w : -w;
            }
            DragSolver.Damp(b, h);
            // 5. 速度の補正 (動摩擦・反発)
            _contacts.SolveVelocities(b, h, Gravity);
        }
        for (int i = 0; i < n; i++) if (!free[i]) b.Velocity[i] += (0.5 * h) * _gR[i];
        for (int i = 0; i < sn; i++) if (soft.InvMass[i] > 0) soft.V[i] += (0.5 * h) * _gS[i];
        StepConservative(b, free, ctx.Dt);
        if (softCoupled)
            for (int i = 0; i < sn; i++)
                if (_fSoft[i] != Vec3d.Zero) b.CouplingWork += Vec3d.Dot(_fSoft[i], soft.X[i] - _sxCouple0[i]);
        if (coupled)
        {
            ApplyCouplingTorque(b, 0.5 * ctx.Dt);
            // 流体の力とトルクがした仕事 (連成の仕事。力 × 変位 + トルク × 回転角 (初めと終わりの角速度の平均))
            for (int i = 0; i < n; i++)
            {
                if (_fCouple[i] == Vec3d.Zero && _tCouple[i] == Vec3d.Zero) continue;
                b.CouplingWork += Vec3d.Dot(_fCouple[i], b.Position[i] - _xCouple0[i]) + Vec3d.Dot(_tCouple[i], 0.5 * ctx.Dt * (_wCouple0[i] + b.AngularVelocity[i]));
            }
        }
        // 熱浴と容器 (08 §3): 粒子群に摩擦と揺らぎ、壁での跳ね返り。与えたエネルギーは外からの仕事
        bool thermal = false;
        if (cn > 0 && ctx.State.Modules.Values.OfType<IThermalEnvironment>().FirstOrDefault() is { } env && (env.HasBath || env.HasWalls))
        {
            thermal = true;
            var cl = b.Clouds;
            foreach (var c in cl.Items)
            {
                if (env.HasBath) b.ExternalWork += env.ApplyBath(c.Entity, ctx.Step.Value, ctx.Dt, cl.X, cl.V, c.Start, c.Count, i => cl.M[i]);
                if (env.HasWalls) b.ExternalWork += env.ApplyWalls(c.Entity, ctx.Step.Value, cl.X, cl.V, c.Start, c.Count, i => cl.M[i]);
            }
        }
        // 物体の温度と熱伝導 (08 §4): 直近のサブステップの接触と熱浴の熱伝達で、温度を陰解法で進める
        // 液体から受け取る熱 (S09-T05、受け渡し型: 前のステップで液体が書いた量をこのステップで受け取る)
        // 変形体の頂点が受け取る熱 (S09-T10) は剛体の後ろ (未知数の並びと同じ)
        double[]? heatIn = null;
        if (ctx.Accumulated.HasCurrentHeat || ctx.Accumulated.HasCurrentNodes)
        {
            heatIn = new double[n + sn];
            for (int i = 0; i < n; i++) heatIn[i] = ctx.Accumulated.CurrentHeat(b.Ids[i]);
            foreach (var body in soft.Bodies)
                if (ctx.Accumulated.CurrentNodes(body.Entity) is { } a && a.Length == 4 * body.NodeCount)
                    for (int j = 0; j < body.NodeCount; j++) heatIn[n + body.NodeStart + j] = a[4 * j + 3];
        }
        b.Thermal.Step(b, ctx.Dt, ctx.State.Modules.Values.OfType<IThermalEnvironment>().FirstOrDefault(),
            _contacts.ContactList, _softContacts.HeatContacts, _softContacts.SoftSoftHeat, (ulong)settings.Seed, heatIn);
        // 熱膨張 (08 §6): 新しい温度で変形体の静止形状を決め直す。弾性エネルギーの変化は外からの仕事
        b.ExternalWork += b.Thermal.UpdateExpansion(b);
        // 電場がした仕事 (力 × 変位。磁場は仕事をしない)。エネルギーの収支で外からの仕事に数える
        if (fieldActs)
            for (int i = 0; i < n; i++)
            {
                if (b.Charge[i] == 0) continue;
                var dx = b.Position[i] - _xStart[i];
                // 保存系の物体は終わりの力も求めているので台形則 (2 次の精度)。XPBD の物体は初めの力
                var fe = free[i] ? 0.5 * (_fE[i] + _fE1[i]) : _fE[i];
                b.ExternalWork += Vec3d.Dot(fe, dx);
                if (_others.Count > 0) b.CouplingWork += Vec3d.Dot(free[i] ? 0.5 * (_fC[i] + _fC1[i]) : _fC[i], dx);   // ほかのモジュールの電荷がした仕事 (S13-T08)
            }
        // 保存系だけの間 (すべての剛体・粒子群が経路 B) か。外部の電磁場が働く間は外力があるので対象外
        bool allB = !fieldActs && !thermal && !coupled && b.Soft.NodeCount == 0 && b.Drag is null && (b.Count > 0 || cn > 0) && b.Conservative.All(c => c);
        // エネルギーの収支 (05 §5): 引っ張り中の増減は外からの仕事、それ以外の減少は散逸。
        // 保存系だけが続く間は散逸がないので求めない (多体では位置エネルギーが重いため)
        bool needEnergy = dragged || b.Drag is not null || !allB || !b.ConservedActive;
        if (needEnergy)
        {
            double e1 = BodiesMonitoring.TotalEnergy(b);
            if (!dragged && b.Drag is not null) { dragged = true; e0 = e1; }   // このステップで始まった引っ張りは次から数える
            // 散逸量は「初期エネルギー − これまでの最小」(つめ車式)。減った分は散逸とみなし、最小から増えた分だけが誤差として残る。
            // ステップごとの減少だけを足すと、弾性と運動の間の細かな行き来の増えた側が積み上がって、誤差を過大に見積もるため
            if (dragged) b.ExternalWork += e1 - e0;
            if (!allB) b.Dissipated = Math.Max(b.Dissipated, b.InitialEnergy - (e1 - b.ExternalWork - b.CouplingWork));
            if (allB && !b.ConservedActive) b.ConservedRef = e1;
        }
        // 運動量: 引っ張りが終わったら、その時点を新しい基準にする
        b.Elapsed += ctx.Dt;
        if (dragged || fieldActs || thermal || coupled) b.MomentumReset = true;
        else if (b.MomentumReset) { b.MomentumReset = false; b.MomentumRef = BodiesMonitoring.Momentum(b); BodiesMonitoring.ResetReferences(b); }
        b.ConservedActive = allB;
    }
}
