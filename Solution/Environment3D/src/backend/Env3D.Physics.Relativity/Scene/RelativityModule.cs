using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Physics.Classical.Orbits;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Relativity.Integration;
using Env3D.Physics.Relativity.Spacetime;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Relativity.Scene;

/// <summary>
/// 一般相対性理論のモジュール (設計 10 §2)。シーンに BlackHole が 1 個あると、剛体 (Body の rigid) をカー時空の中で動かす
/// (物体のモジュールはそれらを持たない)。
/// <list type="bullet">
/// <item>ブラックホールの重力: 測地線の方程式 (厳密)。全物体とブラックホールの運動を 1 つの連立方程式にし、座標時刻 t で DOP853 (倍精度・誤差制御) で積む。</item>
/// <item>物体どうしの重力: ニュートンの重力 (物体の大きさで軟化) を 4 元加速度として測地線の方程式に加える (物体の場は弱い)。</item>
/// <item>ブラックホールの運動: ブラックホールの重力が物体に与えた運動量の反作用で動く (弱い場ではニュートン)。物体はブラックホールの静止系 (加速系) で計算し、見かけの力 −A を受ける。</item>
/// <item>衝突: 刻みの終わりに形の距離関数で接触を探し、接触点の局所慣性系 (2 物体の重心の 4 元速度を時間軸にした正規直交系) でニュートンの撃力
/// (反発係数・クーロン摩擦) を与えて 4 元速度に戻す。近づいた物体の組では刻みを細かくしてすり抜けを防ぐ。</item>
/// <item>吸い込み: 地平線を越えた物体を止め、その質量・エネルギー (m E)、運動量、角運動量 (軌道 + 自転) をブラックホールに加えて、質量・スピン・向き・速度を更新する。</item>
/// </list>
/// 単位: 長さ L = GM/c²、時間 T = L/c の幾何学単位で計算し、世界の SI に戻す。一様重力 (シーン設定) は使わない (ブラックホールのそばに地上の重力はない)。
/// </summary>
public sealed class RelativityModule(Func<string, MeshAsset>? loadMesh = null, double tolerance = 1e-12) : IPhysicsModule, IRefinable
{
    public static readonly ModuleId ModuleIdValue = new("relativity");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "一般相対性理論";
    public IReadOnlyList<IComponentSchema> Components => [BlackHoleComponent.Schema];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => RelativityApproximations.All;
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];
    /// <summary>積分の相対許容誤差 (絶対許容誤差はその 1/100)。</summary>
    public double Tolerance => tolerance;

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => RelativityState.Build(scene, loadMesh, tolerance);
    public IModuleStepper CreateStepper(ModuleContext ctx) => new RelativityStepper();

    public IReadOnlyList<IInvariant> Invariants(IModuleState s)
    {
        var r = (RelativityState)s;
        if (r.Count == 0) return [];
        return [new NormalizationInvariant(), new EnergyInvariant(), new AngularMomentumInvariant(),
            .. (r.Spacetime!.A != 0 ? (IInvariant[])[new CarterInvariant()] : [])];
    }

    /// <summary>精密再計算: 積分の許容誤差を TimeFactor² 分の 1 に (下限 1e-14)。物体の配置は変えない。</summary>
    public IPhysicsModule Refined(Refinement r) => new RelativityModule(loadMesh, Math.Max(1e-14, tolerance / (r.TimeFactor * r.TimeFactor)));
    public void RefineScene(SceneDocument scene, Refinement r) { }

    /// <summary>規格化 g_μν u^μ u^ν + 1 (動いている物体の最大)。</summary>
    private sealed class NormalizationInvariant : IInvariant
    {
        public string Key => "gr.normalization";
        public string DisplayName => "4 元速度の規格化 g_μν u^μ u^ν + 1";
        public InvariantKind Kind => InvariantKind.Constraint;
        public double Scale(IModuleState s) => 1;
        public double Evaluate(IModuleState s)
        {
            var r = (RelativityState)s;
            double worst = 0;
            for (int i = 0; i < r.Count; i++) if (!r.Captured[i]) worst = Math.Max(worst, Math.Abs(r.Invariants(i).Norm + 1));
            return worst;
        }
    }

    /// <summary>
    /// エネルギーの収支 (kg、÷c²): Σ m E (無限遠から見たエネルギー。吸い込まれた物体は止めた時の値) + 自転 + 物体どうしの重力のエネルギー
    /// + ブラックホールの運動エネルギー + 衝突で失った分。
    /// </summary>
    private sealed class EnergyInvariant : IInvariant
    {
        public string Key => "gr.energy";
        public string DisplayName => "エネルギーの収支 (m E の和 + 物体どうしの重力 + 衝突で失った分、÷c²)";
        public InvariantKind Kind => InvariantKind.Balance;
        public double Scale(IModuleState s)
        {
            var r = (RelativityState)s;
            double sum = 0;
            for (int i = 0; i < r.Count; i++) sum += r.Mass[i] * Math.Max(1, Math.Abs(r.Invariants(i).E));
            return sum;
        }
        public double Evaluate(IModuleState s) => ((RelativityState)s).TotalEnergy() + ((RelativityState)s).Dissipated;
    }

    /// <summary>スピンの軸まわりの角運動量 (kg·L·c): Σ m L_z + 自転 + ブラックホールの軌道の角運動量 (吸い込まれた物体は止めた時の値)。</summary>
    private sealed class AngularMomentumInvariant : IInvariant
    {
        public string Key => "gr.angularMomentum";
        public string DisplayName => "角運動量 (スピンの軸まわり、軌道 + 自転)";
        public InvariantKind Kind => InvariantKind.Conserved;
        public double Scale(IModuleState s)
        {
            var r = (RelativityState)s;
            double sum = 0;
            for (int i = 0; i < r.Count; i++) sum += r.Mass[i] * Math.Max(1, Math.Abs(r.Invariants(i).Lz));
            return sum;
        }
        public double Evaluate(IModuleState s) => ((RelativityState)s).TotalLz();
    }

    /// <summary>カーター定数の物体の和 (単位質量あたり)。物体が 1 個で衝突のない間だけ (相互作用があると保存しない)。</summary>
    private sealed class CarterInvariant : IInvariant
    {
        public string Key => "gr.carter";
        public string DisplayName => "カーター定数 Q (単位質量あたり、(GM/c)²)";
        public InvariantKind Kind => InvariantKind.Conserved;
        public bool IsApplicable(IModuleState s) => s is RelativityState { Count: 1, Collisions: 0 };
        public double Scale(IModuleState s)
        {
            var r = (RelativityState)s;
            double sum = 0;
            for (int i = 0; i < r.Count; i++) sum += Math.Max(1, Math.Abs(r.Invariants(i).Q));
            return sum;
        }
        public double Evaluate(IModuleState s)
        {
            var r = (RelativityState)s;
            double sum = 0;
            for (int i = 0; i < r.Count; i++) sum += r.Invariants(i).Q;
            return sum;
        }
    }
}

/// <summary>相対論のモジュールの状態。全物体とブラックホールを 1 つの連立方程式 (座標時刻) で持つ。</summary>
public sealed class RelativityState : IModuleState, IPoseState, IKinematicsState, IIntegratingState, ISurfaceState
{
    /// <summary>物体 1 個あたりの変数: x, y, z, u^t, u^x, u^y, u^z, τ。</summary>
    public const int Stride = 8;

    public ModuleId Module => RelativityModule.ModuleIdValue;
    /// <summary>ブラックホール (幾何学単位、M = 1)。シーンになければ null。</summary>
    public KerrSchild? Spacetime;
    public EntityId BlackHole;
    /// <summary>
    /// ブラックホールの座標の原点 (世界、m。ブラックホールが動くと、今の位置は Origin + Frame (L X_bh))。
    /// Frame はブラックホールの座標 (z がスピンの向き) から世界への回転。
    /// </summary>
    public Vec3d Origin;
    public Quatd Frame = Quatd.Identity;
    /// <summary>ブラックホールの質量 (kg)、長さの単位 L = GM/c² (m)、時間の単位 T = L/c (s)、光速 (m/s)、万有引力定数。</summary>
    public double BlackHoleMass, LengthUnit = 1, TimeUnit = 1, C = 1, G = 1;
    public double Tolerance = 1e-12;

    public EntityId[] Ids = [];
    public double[] Mass = [];
    public ShapeComponent[] Shapes = [];
    public PhysicalMaterialComponent[] Materials = [];
    public MeshAsset?[] Meshes = [];
    /// <summary>主慣性モーメント、主軸の向き (形の局所座標)、重心 (形の局所座標)、外接球の半径 (m)。</summary>
    public Vec3d[] Inertia = [];
    public Quatd[] PrincipalFrame = [];
    public Vec3d[] Com = [];
    public double[] Size = [];
    /// <summary>固定物 (世界に固定。衝突の相手)。</summary>
    public List<StaticCollider> Statics = [];

    /// <summary>連立方程式: 物体ごとに Stride 個 (ブラックホールの座標、幾何学単位)、最後にブラックホールの位置・速度 6 個 (座標の原点から、幾何学単位)。</summary>
    public Dop853? Ode;
    /// <summary>主軸系の向き (世界) と主軸系の角運動量 (kg·m²/s)。</summary>
    public Quatd[] Rotation = [];
    public Vec3d[] AngularMomentum = [];
    /// <summary>地平線を越えたか (以後は止めて描かない)。</summary>
    public bool[] Captured = [];
    /// <summary>衝突で失ったエネルギー (kg、÷c²)、衝突の回数、直近の衝突の最大の相対速度 (c 単位)。</summary>
    public double Dissipated;
    public long Collisions;
    public double LastCollisionSpeed;
    /// <summary>吸い込みで時空を取り直したときの角運動量の基準の変化 (kg·L·c。監視を続けるための補正)。</summary>
    public double LzOffset;

    public int Count => Ids.Length;
    public IReadOnlyList<EntityId> Entities => Ids;
    public IEnumerable<EntityId> IntegratedEntities => Ids;

    private ReadOnlySpan<double> Y => Ode!.Y;
    /// <summary>今の物体の状態 (x, y, z, u^t, u^x, u^y, u^z, τ を物体ごと、幾何学単位) の写し。</summary>
    public double[] Now => Ode is null ? [] : Ode.Y.AsSpan(0, Stride * Count).ToArray();
    /// <summary>今の固有時 (幾何学単位) の写し。</summary>
    public double[] Tau { get { var t = new double[Count]; for (int i = 0; i < Count; i++) t[i] = Ode!.Y[Stride * i + 7]; return t; } }
    /// <summary>今の座標時刻 (幾何学単位)。</summary>
    public double CoordinateTime => Ode?.T ?? 0;

    public Vec3d GeometricPosition(int i) => new(Y[Stride * i], Y[Stride * i + 1], Y[Stride * i + 2]);
    public ReadOnlySpan<double> FourVelocity(int i) => Y.Slice(Stride * i + 3, 4);
    public Vec3d BlackHolePosition => new(Y[Stride * Count], Y[Stride * Count + 1], Y[Stride * Count + 2]);
    public Vec3d BlackHoleVelocity => new(Y[Stride * Count + 3], Y[Stride * Count + 4], Y[Stride * Count + 5]);
    public (double E, double Lz, double Q, double Norm) Invariants(int i) => KerrInvariants.Of(Spacetime!, GeometricPosition(i), FourVelocity(i));

    /// <summary>ブラックホールの今の位置 (世界、m)。</summary>
    public Vec3d Center => Origin + Frame.Rotate(LengthUnit * BlackHolePosition);
    /// <summary>重心の世界の位置 (m)。</summary>
    public Vec3d WorldPosition(int i) => Center + Frame.Rotate(LengthUnit * GeometricPosition(i));
    /// <summary>重心の世界の速度 (座標時刻あたり、m/s)。</summary>
    public Vec3d WorldVelocity(int i)
    {
        var u = FourVelocity(i);
        return Frame.Rotate(C * (new Vec3d(u[1], u[2], u[3]) / u[0] + BlackHoleVelocity));
    }
    /// <summary>ブラックホールの中心からの距離 (ボイヤー・リンキストの r、幾何学単位)。</summary>
    public double Radius(int i) => Spacetime!.R(GeometricPosition(i));

    /// <summary>エンティティの原点の姿勢 (世界)。</summary>
    public (Vec3d Position, Quatd Rotation) Pose(int i)
    {
        var q = (Rotation[i] * PrincipalFrame[i].Conjugate).Normalized();
        return (WorldPosition(i) - q.Rotate(Com[i]), q);
    }

    public void ReadPoses(Action<EntityId, Vec3d, Quatd> sink)
    {
        for (int i = 0; i < Count; i++) { var (p, q) = Pose(i); sink(Ids[i], p, q); }
    }

    public Vec3d WorldAngularVelocity(int i) => Rotation[i].Rotate(RigidRotation.AngularVelocityBody(AngularMomentum[i], Inertia[i]));

    public void ReadKinematics(Action<EntityId, Vec3d, Vec3d, Vec3d> sink)
    {
        for (int i = 0; i < Count; i++)
            sink(Ids[i], WorldPosition(i), Captured[i] ? Vec3d.Zero : WorldVelocity(i), Captured[i] ? Vec3d.Zero : WorldAngularVelocity(i));
    }

    /// <summary>吸い込まれた物体は空の表面にして描かない (表面のない物体は置いたときの形状も描かれない)。</summary>
    public void ReadSurfaces(Action<EntityId, Vec3d[], int[]> sink)
    {
        for (int i = 0; i < Count; i++) if (Captured[i]) sink(Ids[i], [], []);
    }

    // ---- 監視量 ----

    /// <summary>物体どうしの重力の位置エネルギー (kg、÷c²)。G m_i m_j φ / (c² ) を、幾何学単位の φ (1/r) で m_i (m_j/M) φ。軟化はステップと同じ。</summary>
    public double PairPotential()
    {
        double u = 0;
        for (int i = 0; i < Count; i++)
            for (int j = i + 1; j < Count; j++)
            {
                if (Captured[i] || Captured[j]) continue;
                var d = GeometricPosition(j) - GeometricPosition(i);
                SplineSoftening.Pair(d.LengthSquared, (Size[i] + Size[j]) / LengthUnit, out _, out double phi);
                u += Mass[i] * Mass[j] / BlackHoleMass * phi;
            }
        return u;
    }

    /// <summary>Σ m E + 自転 + 物体どうしの重力 + ブラックホールの運動エネルギー (kg、÷c²)。</summary>
    public double TotalEnergy()
    {
        double e = PairPotential() + 0.5 * BlackHoleMass * BlackHoleVelocity.LengthSquared;
        for (int i = 0; i < Count; i++) e += Mass[i] * Invariants(i).E;
        for (int i = 0; i < Count; i++) if (!Captured[i]) e += RotationalEnergy(i);
        return e;
    }

    /// <summary>自転のエネルギー (kg、÷c²)。</summary>
    public double RotationalEnergy(int i) => RigidRotation.Energy(AngularMomentum[i], Inertia[i]) / (C * C);

    /// <summary>スピンの軸まわりの角運動量 (kg·L·c)。</summary>
    public double TotalLz()
    {
        double l = LzOffset;
        for (int i = 0; i < Count; i++) l += Mass[i] * Invariants(i).Lz;
        for (int i = 0; i < Count; i++) if (!Captured[i]) l += SpinGeometric(i).Z;
        var x = BlackHolePosition; var v = BlackHoleVelocity;
        return l + BlackHoleMass * (x.X * v.Y - x.Y * v.X);
    }

    /// <summary>自転の角運動量をブラックホールの座標の軸で、kg·L·c の単位で。</summary>
    public Vec3d SpinGeometric(int i) => Frame.Conjugate.Rotate(Rotation[i].Rotate(AngularMomentum[i])) / (LengthUnit * C);

    // ---- 作る ----

    public static RelativityState Build(SceneDocument scene, Func<string, MeshAsset>? loadMesh, double tolerance)
    {
        var s = new RelativityState { Tolerance = tolerance };
        var holes = scene.Entities.Where(e => e.Components.ContainsKey(BlackHoleComponent.Name)).ToList();
        if (holes.Count == 0) return s;
        if (holes.Count > 1) throw new ArgumentException("ブラックホールは 1 個だけ置けます (連星はまだ扱えません)");
        var bhEntity = holes[0];
        var bh = bhEntity.GetComponent<BlackHoleComponent>(BlackHoleComponent.Name)!;
        if (!(bh.Mass > 0 && double.IsFinite(bh.Mass))) throw new ArgumentException($"エンティティ {bhEntity.Id}: ブラックホールの質量は正にしてください");
        if (!(bh.Spin >= 0 && bh.Spin < 1)) throw new ArgumentException($"エンティティ {bhEntity.Id}: スピンは 0 以上 1 未満にしてください");
        if (!(bh.SpinAxis.Length > 0)) throw new ArgumentException($"エンティティ {bhEntity.Id}: スピンの向きが 0 です");
        var k = scene.Settings.Constants;
        s.BlackHole = bhEntity.Id;
        s.C = k.C; s.G = k.G;
        s.SetUnits(bh.Mass);
        s.Origin = SceneGraph.WorldTransform(scene, bhEntity).Position;
        s.Frame = FromZ(bh.SpinAxis.Normalized());
        s.Spacetime = new KerrSchild(1, bh.Spin);

        var ids = new List<EntityId>(); var mass = new List<double>(); var inertia = new List<Vec3d>(); var frames = new List<Quatd>();
        var com = new List<Vec3d>(); var size = new List<double>(); var y = new List<double>(); var shapes = new List<ShapeComponent>();
        var mats = new List<PhysicalMaterialComponent>(); var meshes = new List<MeshAsset?>();
        var rot = new List<Quatd>(); var pi = new List<Vec3d>();
        foreach (var e in scene.Entities)
        {
            if (e.Id == bhEntity.Id) continue;
            foreach (var other in (string[])["ParticleCloud", "ParticleSet", "FluidVolume"])
                if (e.Components.ContainsKey(other)) throw new ArgumentException($"エンティティ {e.Id}: ブラックホールのあるシーンでは、まだ剛体だけを動かせます ({other} は未対応)");
            var shape0 = e.GetComponent<ShapeComponent>(CommonComponents.Shape);
            if (shape0 is null || shape0.AtInfinity) continue;
            var pm = e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial) ?? new PhysicalMaterialComponent();
            var body = e.GetComponent<BodyComponent>(BodyComponent.Name);
            if (body is null && !pm.Fixed) continue;
            var w = SceneGraph.WorldTransform(scene, e);
            var shape = MassProperties.Scaled(shape0, w.Scale);
            MeshAsset? mesh = null;
            if (shape.Kind == "mesh")
            {
                if (loadMesh is null || string.IsNullOrEmpty(shape.MeshPath)) throw new ArgumentException($"エンティティ {e.Id}: メッシュを読めません");
                mesh = BodiesState.ScaleMesh(loadMesh(shape.MeshPath), w.Scale);
            }
            if (pm.Fixed || shape.Kind == "plane")
            {
                // 世界に固定した物 (静止した観測者)。エルゴ領域の中には静止できない
                var xs = s.Frame.Conjugate.Rotate(w.Position - s.Origin) / s.LengthUnit;
                if (shape.Kind != "plane" && !StaticAllowed(s.Spacetime, xs))
                    throw new ArgumentException($"エンティティ {e.Id}: 固定物はエルゴ領域の中には置けません (静止できない)");
                s.Statics.Add(new StaticCollider(e.Id, shape, w.Position, w.Rotation, pm, mesh));
                continue;
            }
            if (body!.Kind != "rigid") throw new ArgumentException($"エンティティ {e.Id}: ブラックホールのあるシーンでは、まだ剛体だけを動かせます (変形体は未対応)");
            if (e.GetComponent<ChargeComponent>(ChargeComponent.Name) is { Value: not 0 })
                throw new ArgumentException($"エンティティ {e.Id}: ブラックホールのあるシーンの電荷を持つ剛体はまだ扱えません");
            var rm = RigidMass.Of(shape, pm, mesh);
            if (!rm.IsFinite) throw new ArgumentException($"エンティティ {e.Id}: 質量が求まりません (密度か質量を正にしてください)");
            var xw = w.Position + w.Rotation.Rotate(rm.CenterOfMass);
            var x = s.Frame.Conjugate.Rotate(xw - s.Origin) / s.LengthUnit;
            if (s.Spacetime.R(x) <= s.Spacetime.HorizonRadius) throw new ArgumentException($"エンティティ {e.Id}: 地平線の内側には置けません");
            var v = s.Frame.Conjugate.Rotate(body.Velocity) / s.C;
            double[] u;
            try { u = Geodesic.FourVelocity(s.Spacetime, x, v); }
            catch (ArgumentException ex) { throw new ArgumentException($"エンティティ {e.Id}: {ex.Message}"); }
            ids.Add(e.Id); mass.Add(rm.Mass); inertia.Add(rm.PrincipalInertia); frames.Add(rm.PrincipalFrame); com.Add(rm.CenterOfMass);
            size.Add(BodySize(shape, mesh)); shapes.Add(shape); mats.Add(pm); meshes.Add(mesh);
            y.AddRange([x.X, x.Y, x.Z, u[0], u[1], u[2], u[3], 0]);
            var q = (w.Rotation * rm.PrincipalFrame).Normalized();
            rot.Add(q);
            var wb = q.Conjugate.Rotate(body.AngularVelocity);
            pi.Add(new Vec3d(rm.PrincipalInertia.X * wb.X, rm.PrincipalInertia.Y * wb.Y, rm.PrincipalInertia.Z * wb.Z));
        }
        s.Ids = [.. ids]; s.Mass = [.. mass]; s.Inertia = [.. inertia]; s.PrincipalFrame = [.. frames]; s.Com = [.. com]; s.Size = [.. size];
        s.Shapes = [.. shapes]; s.Materials = [.. mats]; s.Meshes = [.. meshes];
        s.Rotation = [.. rot]; s.AngularMomentum = [.. pi];
        s.Captured = new bool[ids.Count];
        y.AddRange([0, 0, 0, 0, 0, 0]);
        s.Ode = new Dop853(y.Count, s.Rhs, 0, y.ToArray()) { RelativeTolerance = tolerance, AbsoluteTolerance = tolerance / 100 };
        return s;
    }

    private void SetUnits(double mass)
    {
        BlackHoleMass = mass;
        LengthUnit = G * mass / (C * C);
        TimeUnit = LengthUnit / C;
    }

    private static bool StaticAllowed(KerrSchild st, Vec3d x)
    {
        Span<double> g = stackalloc double[16];
        st.Metric(x, g);
        return g[0] < 0;
    }

    /// <summary>z 軸を向き n に回す回転。</summary>
    internal static Quatd FromZ(Vec3d n)
    {
        var z = new Vec3d(0, 0, 1);
        double c = Math.Clamp(Vec3d.Dot(z, n), -1, 1);
        var axis = Vec3d.Cross(z, n);
        if (axis.Length < 1e-15) return c > 0 ? Quatd.Identity : Quatd.FromAxisAngle(new Vec3d(1, 0, 0), Math.PI);
        return Quatd.FromAxisAngle(axis.Normalized(), Math.Acos(c));
    }

    private static double BodySize(ShapeComponent s, MeshAsset? mesh) => s.Kind switch
    {
        "sphere" => s.Radius,
        "box" => s.HalfExtents.Length,
        "cylinder" => Math.Sqrt(s.Radius * s.Radius + s.HalfHeight * s.HalfHeight),
        "capsule" => s.Radius + s.HalfHeight,
        "mesh" when mesh is not null => mesh.Vertices.Max(v => v.Length),
        _ => 1,
    };

    // ---- 運動方程式 (独立変数は座標時刻 t) ----

    /// <summary>各物体の測地線の加速度 du^μ/dτ (作業用)。</summary>
    private double[] _geo = [];

    /// <summary>
    /// 運動方程式。ブラックホールの加速度は、ブラックホールの重力が物体に与える運動量の変化 (座標時刻あたりの du^i/dt、反変成分) の反作用
    /// A = −Σ μ_j (du^i_j/dt)_測地線 とする (弱い場ではニュートンの Σ μ_j x_j/r_j³ と同じ)。こうすると全体の運動量 V + Σ μ (u^i + u^t V) が
    /// 強い場でも保たれ、吸い込みの後にブラックホールに余分な速度が残らない。物体はブラックホールの静止系で、見かけの力 −A を受ける。
    /// </summary>
    internal void Rhs(double t, ReadOnlySpan<double> y, Span<double> dy)
    {
        int n = Count, b = Stride * n;
        if (_geo.Length != 4 * n) _geo = new double[4 * n];
        Span<double> low = stackalloc double[4];
        var aBh = Vec3d.Zero;
        for (int j = 0; j < n; j++)
        {
            if (Captured[j]) continue;
            int o = Stride * j;
            var xj = new Vec3d(y[o], y[o + 1], y[o + 2]);
            var g4 = _geo.AsSpan(4 * j, 4);
            Spacetime!.GeodesicAcceleration(xj, y.Slice(o + 3, 4), g4);
            double ut = y[o + 3], mu = Mass[j] / BlackHoleMass;
            aBh -= mu / ut * new Vec3d(g4[1], g4[2], g4[3]);
        }
        for (int i = 0; i < n; i++)
        {
            int o = Stride * i;
            if (Captured[i]) { dy.Slice(o, Stride).Clear(); continue; }
            var x = new Vec3d(y[o], y[o + 1], y[o + 2]);
            var u = y.Slice(o + 3, 4);
            double ut = u[0];
            dy[o] = u[1] / ut; dy[o + 1] = u[2] / ut; dy[o + 2] = u[3] / ut;
            // ニュートンの加速度 (物体どうし + ブラックホールの加速の見かけの力)
            var g = -aBh;
            for (int j = 0; j < n; j++)
            {
                if (j == i || Captured[j]) continue;
                var d = new Vec3d(y[Stride * j], y[Stride * j + 1], y[Stride * j + 2]) - x;
                SplineSoftening.Pair(d.LengthSquared, (Size[i] + Size[j]) / LengthUnit, out double f, out _);
                g += d * (Mass[j] / BlackHoleMass * f);
            }
            // 4 元加速度: 空間成分 (u^t)² g、時間成分は u·a = 0 から
            Spacetime!.Lower(x, u, low);
            double ax = ut * ut * g.X, ay = ut * ut * g.Y, az = ut * ut * g.Z;
            double at = -(low[1] * ax + low[2] * ay + low[3] * az) / low[0];
            dy[o + 3] = (_geo[4 * i] + at) / ut;
            dy[o + 4] = (_geo[4 * i + 1] + ax) / ut;
            dy[o + 5] = (_geo[4 * i + 2] + ay) / ut;
            dy[o + 6] = (_geo[4 * i + 3] + az) / ut;
            dy[o + 7] = 1 / ut;
        }
        dy[b] = y[b + 3]; dy[b + 1] = y[b + 4]; dy[b + 2] = y[b + 5];
        dy[b + 3] = aBh.X; dy[b + 4] = aBh.Y; dy[b + 5] = aBh.Z;
    }

    // ---- 吸い込み: ブラックホールに質量・運動量・角運動量を加える ----

    /// <summary>
    /// 物体 i が地平線を越えた: ブラックホールの質量に m E、運動量に m u^i (慣性系)、角運動量に m (x × u_i) と自転を加え、
    /// 新しい質量・スピン・向き・速度の時空に、ほかの物体の位置・速度 (世界の値) を移す (瞬時に変わるとする近似)。
    /// </summary>
    internal void Absorb(int i)
    {
        double lzBefore = TotalLz();
        double mu = Mass[i] / BlackHoleMass;
        var x = GeometricPosition(i);
        Span<double> low = stackalloc double[4];
        Spacetime!.Lower(x, FourVelocity(i), low);
        double e = -low[0];
        // 角運動量は共変成分 (L_z はキリング・ベクトルの保存量)。運動量は慣性系の速度 (反変成分 + ブラックホールの速度) で:
        // ブラックホールに引かれて動いたブラックホールの運動量と打ち消し合い、全体の運動量がニュートンの極限で保たれる
        var u = FourVelocity(i);
        var p = new Vec3d(u[1], u[2], u[3]) + u[0] * BlackHoleVelocity;
        double mNew = 1 + mu * e;
        var j = new Vec3d(0, 0, Spacetime.A) + mu * Vec3d.Cross(x, new Vec3d(low[1], low[2], low[3])) + mu * SpinGeometric(i);
        var pBh = BlackHoleVelocity + mu * p;
        Captured[i] = true;
        // 世界の値に戻してから、新しい時空に移す
        int n = Count;
        var worldX = new Vec3d[n]; var worldV = new Vec3d[n];
        for (int k = 0; k < n; k++) { worldX[k] = WorldPosition(k); worldV[k] = Captured[k] ? Vec3d.Zero : WorldVelocity(k); }
        var center = Center;
        var oldFrame = Frame;
        var vBhWorld = oldFrame.Rotate(pBh / mNew) * C;
        var newFrame = FromZ(oldFrame.Rotate(j).Normalized());
        double spin = Math.Min(j.Length / (mNew * mNew), 0.999999);
        SetUnits(BlackHoleMass * mNew);
        Frame = newFrame;
        Origin = center;
        Spacetime = new KerrSchild(1, spin);
        var y = Ode!.Y.ToArray();
        int b = Stride * n;
        var vNew = Frame.Conjugate.Rotate(vBhWorld) / C;
        y[b] = y[b + 1] = y[b + 2] = 0;
        y[b + 3] = vNew.X; y[b + 4] = vNew.Y; y[b + 5] = vNew.Z;
        for (int k = 0; k < n; k++)
        {
            int o = Stride * k;
            var xk = Frame.Conjugate.Rotate(worldX[k] - center) / LengthUnit;
            y[o] = xk.X; y[o + 1] = xk.Y; y[o + 2] = xk.Z;
            if (Captured[k]) continue;
            var vk = Frame.Conjugate.Rotate(worldV[k] - vBhWorld) / C;
            var uk = Geodesic.FourVelocity(Spacetime, xk, vk);
            for (int m = 0; m < 4; m++) y[o + 3 + m] = uk[m];
        }
        Ode.Reset(Ode.T, y);
        // 角運動量の基準の取り直し (軸の向き・単位が変わる分): 監視を続けるため、変わった分を補正として持つ
        LzOffset += lzBefore - TotalLz();
    }

    // ---- 複製・保存 ----

    public void CopyTo(IModuleState destination)
    {
        var d = (RelativityState)destination;
        d.Spacetime = Spacetime; d.BlackHole = BlackHole; d.Origin = Origin; d.Frame = Frame;
        d.BlackHoleMass = BlackHoleMass; d.LengthUnit = LengthUnit; d.TimeUnit = TimeUnit; d.C = C; d.G = G; d.Tolerance = Tolerance;
        d.Ids = Ids; d.Mass = Mass; d.Inertia = Inertia; d.PrincipalFrame = PrincipalFrame; d.Com = Com; d.Size = Size;
        d.Shapes = Shapes; d.Materials = Materials; d.Meshes = Meshes; d.Statics = Statics;
        d.Rotation = [.. Rotation]; d.AngularMomentum = [.. AngularMomentum]; d.Captured = [.. Captured];
        d.Dissipated = Dissipated; d.Collisions = Collisions; d.LastCollisionSpeed = LastCollisionSpeed; d.LzOffset = LzOffset;
        if (Ode is null) { d.Ode = null; return; }
        d.Ode ??= new Dop853(Ode.Y.Length, d.Rhs, 0, Ode.Y) { RelativeTolerance = Tolerance, AbsoluteTolerance = Tolerance / 100 };
        var buf = new double[Ode.SavedLength];
        Ode.Save(buf);
        d.Ode.Load(buf);
    }

    public IModuleState CreateEmptyLike() => new RelativityState();

    public void WriteSnapshot(ISnapshotWriter w)
    {
        w.Write("captured", Captured.Select(c => c ? 1L : 0L).ToArray());
        w.Write("rot", Rotation.SelectMany(q => new[] { q.X, q.Y, q.Z, q.W }).ToArray());
        w.Write("pi", AngularMomentum.SelectMany(p => new[] { p.X, p.Y, p.Z }).ToArray());
        w.Write("bh", [BlackHoleMass, Spacetime?.A ?? 0, Origin.X, Origin.Y, Origin.Z, Frame.X, Frame.Y, Frame.Z, Frame.W, Dissipated, Collisions, LastCollisionSpeed, LzOffset]);
        var ode = new double[Ode?.SavedLength ?? 0];
        Ode?.Save(ode);
        w.Write("ode", ode);
    }

    public void ReadSnapshot(ISnapshotReader r)
    {
        var cap = r.ReadLongs("captured");
        if (cap.Length != Count) throw new InvalidDataException("相対論のモジュールの物体の数がシーンと合いません");
        for (int i = 0; i < Count; i++) Captured[i] = cap[i] != 0;
        var q = r.ReadDoubles("rot"); var p = r.ReadDoubles("pi");
        for (int i = 0; i < Count; i++)
        {
            Rotation[i] = new Quatd(q[4 * i], q[4 * i + 1], q[4 * i + 2], q[4 * i + 3]);
            AngularMomentum[i] = new Vec3d(p[3 * i], p[3 * i + 1], p[3 * i + 2]);
        }
        var bh = r.ReadDoubles("bh");
        if (Spacetime is null) return;
        SetUnits(bh[0]);
        Spacetime = new KerrSchild(1, bh[1]);
        Origin = new Vec3d(bh[2], bh[3], bh[4]);
        Frame = new Quatd(bh[5], bh[6], bh[7], bh[8]);
        Dissipated = bh[9]; Collisions = (long)bh[10]; LastCollisionSpeed = bh[11]; LzOffset = bh[12];
        Ode!.Load(r.ReadDoubles("ode"));
    }

    public void Dispose() { }
}

/// <summary>
/// 相対論のモジュールのステップ: 連立方程式を座標時刻 (t + Δt)/T まで誤差制御の刻みで進める。各刻みのあとに、自転をその刻みの固有時だけ進め、
/// 地平線を越えた物体を吸い込ませ、衝突を探して撃力を与える。近づいた物体の組では刻みを細かくする (RelativityContacts.StepLimit)。
/// </summary>
public sealed class RelativityStepper : IModuleStepper
{
    /// <summary>自由回転の 1 小段の回転角の上限 (rad)。</summary>
    public const double MaxRotationAngle = 0.01;

    public double MaxStableDt(IModuleState s) => double.PositiveInfinity;

    public void Step(IModuleState st, StepContext ctx)
    {
        var s = (RelativityState)st;
        if (s.Count == 0 || s.Ode is null) return;
        var ode = s.Ode;
        double tEnd = (ctx.Time + ctx.Dt) / s.TimeUnit;
        var tauOld = s.Tau;
        for (int guard = 0; ode.T < tEnd; guard++)
        {
            if (guard > 50_000_000) throw new Env3D.Simulation.Control.SimulationFaultException("相対論のモジュール: 刻みの数が多すぎます");
            ode.MaxStep = RelativityContacts.StepLimit(s);
            if (!ode.Step(tEnd)) throw new Env3D.Simulation.Control.SimulationFaultException("相対論のモジュール: 刻みが小さくなりすぎました");
            for (int i = 0; i < s.Count; i++)
                if (!double.IsFinite(ode.Y[RelativityState.Stride * i]))
                    throw new Env3D.Simulation.Control.SimulationFaultException($"エンティティ {s.Ids[i]} の測地線が発散しました");
            // 自転 (その刻みの固有時)
            var tau = s.Tau;
            for (int i = 0; i < s.Count; i++)
            {
                if (s.Captured[i]) continue;
                double h = (tau[i] - tauOld[i]) * s.TimeUnit;
                var q = s.Rotation[i]; var pi = s.AngularMomentum[i];
                double angle = RigidRotation.AngularVelocityBody(pi, s.Inertia[i]).Length * h;
                int n = (int)Math.Clamp(Math.Ceiling(angle / MaxRotationAngle), 1, 1_000_000);
                for (int k = 0; k < n; k++) RigidRotation.Free(ref q, ref pi, s.Inertia[i], h / n);
                s.Rotation[i] = q; s.AngularMomentum[i] = pi;
            }
            tauOld = tau;
            // 吸い込み
            for (int i = 0; i < s.Count; i++)
                if (!s.Captured[i] && s.Radius(i) <= s.Spacetime!.HorizonRadius * (1 + 1e-9)) s.Absorb(i);
            // 衝突
            RelativityContacts.Resolve(s);
            tauOld = s.Tau;
        }
    }
}

/// <summary>相対論のモジュールの近似 (設計 10 §7)。</summary>
public static class RelativityApproximations
{
    public const double TestParticleRatio = 1e-3;
    public const double TidalSizeRatio = 0.01;
    public const double CollisionSpeed = 0.1;

    private static bool HasBodies(IModuleState? s) => s is RelativityState { Count: > 0 };

    public static readonly ApproximationDescriptor TestParticle = new("gr.testParticle", "テスト粒子近似 (物体の重力は弱い場)",
        "時空の計量はブラックホールだけで決め、物体どうしの重力はニュートン近似で測地線の方程式に力として加える。ブラックホールは物体に引かれて動き、" +
        "吸い込んだ物体の質量・運動量・角運動量でその場で質量・スピン・速度を変える。物体が自分の軌道に及ぼす効果 (自己力) と重力波は無視",
        $"物体の質量 / ブラックホールの質量 < {TestParticleRatio:G}",
        st =>
        {
            if (st is not RelativityState s) return ValidityResult.Ok;
            var bad = Enumerable.Range(0, s.Count).Where(i => s.Mass[i] / s.BlackHoleMass >= TestParticleRatio).Select(i => s.Ids[i]).ToArray();
            return bad.Length == 0 ? ValidityResult.Ok : ValidityResult.Out("ブラックホールに比べて重い物体がある (連星として扱う必要がある)", bad);
        }, HasBodies);

    public static readonly ApproximationDescriptor Rotation = new("gr.rigidRotation", "剛体の回転 (潮汐トルクの無視)",
        "重心だけを測地線に乗せ、回転は固有時でニュートンの自由回転にする。潮汐トルク・スピンと曲率の結合 (Mathisson-Papapetrou)・測地的歳差を無視する",
        $"物体の大きさ < {TidalSizeRatio:G} × ブラックホールからの距離",
        st =>
        {
            if (st is not RelativityState s) return ValidityResult.Ok;
            var bad = Enumerable.Range(0, s.Count).Where(i => !s.Captured[i] && s.Size[i] >= TidalSizeRatio * s.Radius(i) * s.LengthUnit).Select(i => s.Ids[i]).ToArray();
            return bad.Length == 0 ? ValidityResult.Ok : ValidityResult.Out("ブラックホールに近すぎて潮汐の効果が大きい", bad);
        }, HasBodies);

    public static readonly ApproximationDescriptor LocalCollision = new("gr.localCollision", "衝突は局所慣性系のニュートンの撃力",
        "衝突は接触点の局所慣性系 (2 物体の重心の 4 元速度を時間軸にした正規直交系) で、反発係数とクーロン摩擦の撃力として与える。" +
        "相対速度の相対論的な効果と、物体の大きさの範囲の時空の曲がりを無視する。衝突で失った運動エネルギーは熱にせず失われた量として数える",
        $"衝突の相対速度 < {CollisionSpeed:G} c",
        st =>
        {
            if (st is not RelativityState s || s.LastCollisionSpeed < CollisionSpeed) return ValidityResult.Ok;
            return ValidityResult.Out($"相対速度 {s.LastCollisionSpeed:F2} c の衝突があった");
        }, st => st is RelativityState { Count: > 0 } s && (s.Count > 1 || s.Statics.Count > 0));

    public static readonly IReadOnlyList<ApproximationDescriptor> All = [TestParticle, Rotation, LocalCollision];
}
