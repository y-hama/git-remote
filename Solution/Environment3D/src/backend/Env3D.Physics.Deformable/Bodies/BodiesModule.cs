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

/// <summary>ステップ (S05-T03 で XPBD を実装)。</summary>
internal sealed class BodiesStepper(SceneSettings settings) : IModuleStepper
{
    private readonly SceneSettings _settings = settings;
    public SceneSettings Settings => _settings;
    public double MaxStableDt(IModuleState s) => double.PositiveInfinity;
    public void Step(IModuleState s, StepContext ctx) { }
}
