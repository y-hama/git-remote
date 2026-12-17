using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 物体モジュール (設計 05)。Body の付いた物体 (剛体・変形体) と、固定物 (PhysicalMaterial.fixed) を扱う。
/// </summary>
public sealed class BodiesModule(Func<string, MeshAsset>? loadMesh = null) : IPhysicsModule
{
    public static readonly ModuleId ModuleIdValue = new("bodies");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "物体 (剛体・変形体)";
    public IReadOnlyList<IComponentSchema> Components => [BodyComponent.Schema];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => [];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => BodiesState.Build(scene, loadMesh);
    public IModuleStepper CreateStepper(ModuleContext ctx) => new BodiesStepper(ctx.Scene.Settings);
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];
}

/// <summary>固定物 (動かない形。接触の相手)。</summary>
public sealed record StaticCollider(EntityId Entity, ShapeComponent Shape, Vec3d Position, Quatd Rotation, PhysicalMaterialComponent Material, MeshAsset? Mesh);

/// <summary>
/// 物体の状態 (SoA)。剛体の Position は重心 (世界)、Rotation は主軸系の向き (世界)。
/// エンティティの原点の姿勢は Rotation·Frame⁻¹ と Position − (その回転)·Com で戻す。
/// </summary>
public sealed class BodiesState : IModuleState, IPoseState, IIntegratingState
{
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
    public List<StaticCollider> Statics = [];
    /// <summary>累積の散逸 (J)。監視の収支に使う。</summary>
    public double Dissipated;

    public int Count => Ids.Length;
    public IReadOnlyList<EntityId> Entities => Ids;
    public IEnumerable<EntityId> IntegratedEntities => Ids;

    public static BodiesState Build(SceneDocument scene, Func<string, MeshAsset>? loadMesh)
    {
        var s = new BodiesState();
        var ids = new List<EntityId>(); var shapes = new List<ShapeComponent>(); var mats = new List<PhysicalMaterialComponent>(); var meshes = new List<MeshAsset?>();
        var pos = new List<Vec3d>(); var vel = new List<Vec3d>(); var ang = new List<Vec3d>(); var rot = new List<Quatd>();
        var im = new List<double>(); var ii = new List<Vec3d>(); var fr = new List<Quatd>(); var com = new List<Vec3d>(); var mass = new List<double>();
        foreach (var e in scene.Entities)
        {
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
            if (body!.Kind != "rigid") continue;   // 変形体は S05-T02 以降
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
        }
        s.Ids = [.. ids]; s.Shapes = [.. shapes]; s.Materials = [.. mats]; s.Meshes = [.. meshes];
        s.Position = [.. pos]; s.Velocity = [.. vel]; s.AngularVelocity = [.. ang]; s.Rotation = [.. rot];
        s.InvMass = [.. im]; s.InvInertia = [.. ii]; s.Frame = [.. fr]; s.Com = [.. com]; s.Mass = [.. mass];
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

    private static MeshAsset ScaleMesh(MeshAsset m, Vec3d k)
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
    }

    public void Dispose() { }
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
    public Vec3d Gravity { get; } = settings.Gravity;

    private Vec3d[] _xOld = [], _vOld = [], _wOld = [];
    private Quatd[] _qOld = [];
    private bool[] _corrected = [];
    private readonly ContactSolver _contacts = new();

    /// <summary>直近のサブステップの接触の数 (確認用)。</summary>
    public int ContactCount => _contacts.ContactCount;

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
        return dt;
    }

    public void Step(IModuleState s, StepContext ctx)
    {
        var b = (BodiesState)s;
        int n = b.Count;
        if (n == 0) return;
        if (_xOld.Length != n) { _xOld = new Vec3d[n]; _vOld = new Vec3d[n]; _wOld = new Vec3d[n]; _qOld = new Quatd[n]; _corrected = new bool[n]; }
        double h = ctx.Dt / Substeps;
        _contacts.Broadphase(b, ctx.Dt);
        // 速度は半サブステップずらして持つ (リープフロッグ)。こうすると通常の XPBD (v += h g; x += h v) が等加速度で厳密になる
        for (int i = 0; i < n; i++) b.Velocity[i] -= (0.5 * h) * Gravity;
        for (int sub = 0; sub < Substeps; sub++)
        {
            // 1. 予測
            for (int i = 0; i < n; i++)
            {
                _xOld[i] = b.Position[i]; _qOld[i] = b.Rotation[i];
                _vOld[i] = b.Velocity[i]; _wOld[i] = b.AngularVelocity[i];
                _corrected[i] = false;
                b.Velocity[i] += h * Gravity;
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
            // 2-3. 接触の検出と位置の拘束
            _contacts.Narrowphase(b, _vOld, _wOld, _xOld, _qOld);
            _contacts.SolvePositions(b, _xOld, _qOld, _corrected, h);
            // 4. 速度の更新 (位置を直した物体だけ位置の変化から。直していなければ予測どおり)
            for (int i = 0; i < n; i++)
            {
                if (!_corrected[i]) continue;
                b.Velocity[i] = (b.Position[i] - _xOld[i]) * (1 / h);
                var dq = b.Rotation[i] * _qOld[i].Conjugate;
                var w = new Vec3d(dq.X, dq.Y, dq.Z) * (2 / h);
                b.AngularVelocity[i] = dq.W >= 0 ? w : -w;
            }
            // 5. 速度の補正 (動摩擦・反発)
            _contacts.SolveVelocities(b, h, Gravity);
        }
        for (int i = 0; i < n; i++) b.Velocity[i] += (0.5 * h) * Gravity;
    }
}
