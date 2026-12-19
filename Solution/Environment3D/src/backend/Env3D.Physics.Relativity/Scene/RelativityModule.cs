using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Physics.Classical.Orbits;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Relativity.Spacetime;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Relativity.Scene;

/// <summary>
/// 一般相対性理論のモジュール (設計 10 §2)。シーンに BlackHole が 1 個あると、剛体 (Body の rigid) の重心をカー時空の測地線に乗せて動かす
/// (物体のモジュールはそれらを持たない)。積分は固有時 τ で DOP853 (倍精度・誤差制御)、表示とほかのモジュールとの同期は座標時刻 t。
/// 回転は固有時で S06 の自由回転。地平線を越えた物体は吸い込まれたとして止め、描かない。
/// 単位: 長さ L = GM/c²、時間 T = L/c の幾何学単位で計算し、世界の SI に戻す。一様重力 (シーン設定) は使わない。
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
    /// <summary>測地線の積分の相対許容誤差 (絶対許容誤差はその 1/100)。</summary>
    public double Tolerance => tolerance;

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => RelativityState.Build(scene, loadMesh, tolerance);
    public IModuleStepper CreateStepper(ModuleContext ctx) => new RelativityStepper();

    public IReadOnlyList<IInvariant> Invariants(IModuleState s)
    {
        var r = (RelativityState)s;
        if (r.Count == 0) return [];
        return [new NormalizationInvariant(), new ConservedInvariant("gr.energy", "エネルギー E (単位質量あたり、mc²)", 0),
            new ConservedInvariant("gr.angularMomentum", "角運動量 L_z (単位質量あたり、GM/c)", 1),
            .. (r.Spacetime!.A != 0 ? (IInvariant[])[new ConservedInvariant("gr.carter", "カーター定数 Q (単位質量あたり、(GM/c)²)", 2)] : [])];
    }

    /// <summary>精密再計算: 積分の許容誤差を TimeFactor² 分の 1 に (下限 1e-14)。物体の配置は変えない。</summary>
    public IPhysicsModule Refined(Refinement r) => new RelativityModule(loadMesh, Math.Max(1e-14, tolerance / (r.TimeFactor * r.TimeFactor)));
    public void RefineScene(SceneDocument scene, Refinement r) { }

    /// <summary>規格化 g_μν u^μ u^ν + 1 (物体ごとの最大)。</summary>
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
            for (int i = 0; i < r.Count; i++) worst = Math.Max(worst, Math.Abs(r.Invariants(i).Norm + 1));
            return worst;
        }
    }

    /// <summary>E・L_z・Q の物体の和 (吸い込まれた物体は止めた時の値のまま)。which: 0 = E、1 = L_z、2 = Q。</summary>
    private sealed class ConservedInvariant(string key, string name, int which) : IInvariant
    {
        public string Key => key;
        public string DisplayName => name;
        public InvariantKind Kind => InvariantKind.Conserved;
        private double Value(RelativityState r, int i)
        {
            var v = r.Invariants(i);
            return which switch { 0 => v.E, 1 => v.Lz, _ => v.Q };
        }
        /// <summary>物体ごとの |値| (1 を下限: L_z = 0 の落下などで分母が 0 にならないように) の和。</summary>
        public double Scale(IModuleState s)
        {
            var r = (RelativityState)s;
            double sum = 0;
            for (int i = 0; i < r.Count; i++) sum += Math.Max(1, Math.Abs(Value(r, i)));
            return sum;
        }
        public double Evaluate(IModuleState s)
        {
            var r = (RelativityState)s;
            double sum = 0;
            for (int i = 0; i < r.Count; i++) sum += Value(r, i);
            return sum;
        }
    }
}

/// <summary>相対論のモジュールの状態。物体の添字ごとに測地線の積分器・座標時刻の今の状態・固有時・回転を持つ。</summary>
public sealed class RelativityState : IModuleState, IPoseState, IKinematicsState, IIntegratingState, ISurfaceState
{
    public ModuleId Module => RelativityModule.ModuleIdValue;
    /// <summary>ブラックホール (幾何学単位、M = 1)。シーンになければ null。</summary>
    public KerrSchild? Spacetime;
    public EntityId BlackHole;
    /// <summary>ブラックホールの位置 (世界、m) と、ブラックホールの座標 (z がスピンの向き) から世界への回転。</summary>
    public Vec3d Center;
    public Quatd Frame = Quatd.Identity;
    /// <summary>ブラックホールの質量 (kg)、長さの単位 L = GM/c² (m)、時間の単位 T = L/c (s)、光速 (m/s)。</summary>
    public double BlackHoleMass, LengthUnit = 1, TimeUnit = 1, C = 1;
    public double Tolerance = 1e-12;
    /// <summary>固定物があるか (物体との接触は計算しない: 近似の判定に使う)。</summary>
    public bool HasStatics;

    public EntityId[] Ids = [];
    public double[] Mass = [];
    /// <summary>主慣性モーメント、主軸の向き (形の局所座標)、重心 (形の局所座標)、外接球の半径 (m)。</summary>
    public Vec3d[] Inertia = [];
    public Quatd[] PrincipalFrame = [];
    public Vec3d[] Com = [];
    public double[] Size = [];
    /// <summary>測地線 (固有時で積分する。座標時刻の今より先まで進んでいる)。</summary>
    public Geodesic[] Paths = [];
    /// <summary>今の座標時刻の状態 (t, x, y, z, u^t, u^x, u^y, u^z) を 8 個ずつ (幾何学単位)。</summary>
    public double[] Now = [];
    /// <summary>今の座標時刻の固有時 (幾何学単位)。</summary>
    public double[] Tau = [];
    /// <summary>主軸系の向き (世界) と主軸系の角運動量 (kg·m²/s)。</summary>
    public Quatd[] Rotation = [];
    public Vec3d[] AngularMomentum = [];
    /// <summary>地平線を越えたか (以後は止めて描かない)。</summary>
    public bool[] Captured = [];

    public int Count => Ids.Length;
    public IReadOnlyList<EntityId> Entities => Ids;
    public IEnumerable<EntityId> IntegratedEntities => Ids;

    public Vec3d GeometricPosition(int i) => new(Now[8 * i + 1], Now[8 * i + 2], Now[8 * i + 3]);
    public ReadOnlySpan<double> FourVelocity(int i) => Now.AsSpan(8 * i + 4, 4);
    public (double E, double Lz, double Q, double Norm) Invariants(int i) => KerrInvariants.Of(Spacetime!, GeometricPosition(i), FourVelocity(i));

    /// <summary>重心の世界の位置 (m)。</summary>
    public Vec3d WorldPosition(int i) => Center + Frame.Rotate(LengthUnit * GeometricPosition(i));
    /// <summary>重心の世界の速度 (座標時刻あたり、m/s)。</summary>
    public Vec3d WorldVelocity(int i)
    {
        var u = FourVelocity(i);
        return Frame.Rotate(C / u[0] * new Vec3d(u[1], u[2], u[3]));
    }
    /// <summary>ブラックホールの中心からの距離 (ボイヤー・リンキストの r、幾何学単位)。</summary>
    public double Radius(int i) => Spacetime!.R(GeometricPosition(i));

    public (Vec3d Position, Quatd Rotation) Pose(int i)
    {
        var q = (Rotation[i] * PrincipalFrame[i].Conjugate).Normalized();
        return (WorldPosition(i) - q.Rotate(Com[i]), q);
    }

    public void ReadPoses(Action<EntityId, Vec3d, Quatd> sink)
    {
        for (int i = 0; i < Count; i++) { var (p, q) = Pose(i); sink(Ids[i], p, q); }
    }

    public void ReadKinematics(Action<EntityId, Vec3d, Vec3d, Vec3d> sink)
    {
        for (int i = 0; i < Count; i++)
            sink(Ids[i], WorldPosition(i), Captured[i] ? Vec3d.Zero : WorldVelocity(i),
                Captured[i] ? Vec3d.Zero : Rotation[i].Rotate(RigidRotation.AngularVelocityBody(AngularMomentum[i], Inertia[i])));
    }

    /// <summary>吸い込まれた物体は空の表面にして描かない (表面のない物体は置いたときの形状も描かれない)。</summary>
    public void ReadSurfaces(Action<EntityId, Vec3d[], int[]> sink)
    {
        for (int i = 0; i < Count; i++) if (Captured[i]) sink(Ids[i], [], []);
    }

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
        s.BlackHoleMass = bh.Mass;
        s.C = k.C;
        s.LengthUnit = k.G * bh.Mass / (k.C * k.C);
        s.TimeUnit = s.LengthUnit / k.C;
        s.Center = SceneGraph.WorldTransform(scene, bhEntity).Position;
        s.Frame = FromZ(bh.SpinAxis.Normalized());
        s.Spacetime = new KerrSchild(1, bh.Spin);

        var ids = new List<EntityId>(); var mass = new List<double>(); var inertia = new List<Vec3d>(); var frames = new List<Quatd>();
        var com = new List<Vec3d>(); var size = new List<double>(); var paths = new List<Geodesic>(); var now = new List<double>();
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
            if (pm.Fixed || shape0.Kind == "plane") { s.HasStatics = true; continue; }
            if (body is null) continue;
            if (body.Kind != "rigid") throw new ArgumentException($"エンティティ {e.Id}: ブラックホールのあるシーンでは、まだ剛体だけを動かせます (変形体は未対応)");
            if (e.GetComponent<ChargeComponent>(ChargeComponent.Name) is { Value: not 0 })
                throw new ArgumentException($"エンティティ {e.Id}: ブラックホールのあるシーンの電荷を持つ剛体はまだ扱えません");
            var w = SceneGraph.WorldTransform(scene, e);
            var shape = MassProperties.Scaled(shape0, w.Scale);
            MeshAsset? mesh = null;
            if (shape.Kind == "mesh")
            {
                if (loadMesh is null || string.IsNullOrEmpty(shape.MeshPath)) throw new ArgumentException($"エンティティ {e.Id}: メッシュを読めません");
                mesh = BodiesState.ScaleMesh(loadMesh(shape.MeshPath), w.Scale);
            }
            var rm = RigidMass.Of(shape, pm, mesh);
            if (!rm.IsFinite) throw new ArgumentException($"エンティティ {e.Id}: 質量が求まりません (密度か質量を正にしてください)");
            // 重心をブラックホールの座標 (幾何学単位) へ
            var xw = w.Position + w.Rotation.Rotate(rm.CenterOfMass);
            var x = s.Frame.Conjugate.Rotate(xw - s.Center) / s.LengthUnit;
            if (s.Spacetime.R(x) <= s.Spacetime.HorizonRadius) throw new ArgumentException($"エンティティ {e.Id}: 地平線の内側には置けません");
            var v = s.Frame.Conjugate.Rotate(body.Velocity) / s.C;
            double[] u;
            try { u = Geodesic.FourVelocity(s.Spacetime, x, v); }
            catch (ArgumentException ex) { throw new ArgumentException($"エンティティ {e.Id}: {ex.Message}"); }
            ids.Add(e.Id); mass.Add(rm.Mass); inertia.Add(rm.PrincipalInertia); frames.Add(rm.PrincipalFrame); com.Add(rm.CenterOfMass);
            size.Add(BodySize(shape, mesh));
            paths.Add(new Geodesic(s.Spacetime, 0, x, u, tolerance, tolerance / 100));
            now.AddRange([0, x.X, x.Y, x.Z, u[0], u[1], u[2], u[3]]);
            var q = (w.Rotation * rm.PrincipalFrame).Normalized();
            rot.Add(q);
            var wb = q.Conjugate.Rotate(body.AngularVelocity);
            pi.Add(new Vec3d(rm.PrincipalInertia.X * wb.X, rm.PrincipalInertia.Y * wb.Y, rm.PrincipalInertia.Z * wb.Z));
        }
        s.Ids = [.. ids]; s.Mass = [.. mass]; s.Inertia = [.. inertia]; s.PrincipalFrame = [.. frames]; s.Com = [.. com]; s.Size = [.. size];
        s.Paths = [.. paths]; s.Now = [.. now]; s.Tau = new double[ids.Count]; s.Rotation = [.. rot]; s.AngularMomentum = [.. pi];
        s.Captured = new bool[ids.Count];
        return s;
    }

    /// <summary>z 軸を向き n に回す回転。</summary>
    private static Quatd FromZ(Vec3d n)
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
        "mesh" when mesh is not null => (mesh.Bounds.Max - mesh.Bounds.Min).Length / 2,
        _ => 1,
    };

    public void CopyTo(IModuleState destination)
    {
        var d = (RelativityState)destination;
        d.Spacetime = Spacetime; d.BlackHole = BlackHole; d.Center = Center; d.Frame = Frame;
        d.BlackHoleMass = BlackHoleMass; d.LengthUnit = LengthUnit; d.TimeUnit = TimeUnit; d.C = C; d.Tolerance = Tolerance; d.HasStatics = HasStatics;
        d.Ids = Ids; d.Mass = Mass; d.Inertia = Inertia; d.PrincipalFrame = PrincipalFrame; d.Com = Com; d.Size = Size;
        d.Now = [.. Now]; d.Tau = [.. Tau]; d.Rotation = [.. Rotation]; d.AngularMomentum = [.. AngularMomentum]; d.Captured = [.. Captured];
        if (d.Paths.Length != Paths.Length)
            d.Paths = [.. Paths.Select((_, i) => new Geodesic(Spacetime!, 0, GeometricPosition(i), FourVelocity(i), Tolerance, Tolerance / 100))];
        double[] buf = [];
        for (int i = 0; i < Paths.Length; i++)
        {
            if (buf.Length != Paths[i].SavedLength) buf = new double[Paths[i].SavedLength];
            Paths[i].Save(buf);
            d.Paths[i].Load(buf);
        }
    }

    public IModuleState CreateEmptyLike() => new RelativityState();

    public void WriteSnapshot(ISnapshotWriter w)
    {
        w.Write("captured", Captured.Select(c => c ? 1L : 0L).ToArray());
        w.Write("now", Now);
        w.Write("tau", Tau);
        w.Write("rot", Rotation.SelectMany(q => new[] { q.X, q.Y, q.Z, q.W }).ToArray());
        w.Write("pi", AngularMomentum.SelectMany(p => new[] { p.X, p.Y, p.Z }).ToArray());
        int n = Paths.Length == 0 ? 0 : Paths[0].SavedLength;
        var ode = new double[n * Paths.Length];
        for (int i = 0; i < Paths.Length; i++) Paths[i].Save(ode.AsSpan(i * n, n));
        w.Write("ode", ode);
    }

    public void ReadSnapshot(ISnapshotReader r)
    {
        var cap = r.ReadLongs("captured");
        if (cap.Length != Count) throw new InvalidDataException("相対論のモジュールの物体の数がシーンと合いません");
        for (int i = 0; i < Count; i++) Captured[i] = cap[i] != 0;
        r.ReadDoubles("now").CopyTo(Now, 0);
        r.ReadDoubles("tau").CopyTo(Tau, 0);
        var q = r.ReadDoubles("rot"); var p = r.ReadDoubles("pi");
        for (int i = 0; i < Count; i++)
        {
            Rotation[i] = new Quatd(q[4 * i], q[4 * i + 1], q[4 * i + 2], q[4 * i + 3]);
            AngularMomentum[i] = new Vec3d(p[3 * i], p[3 * i + 1], p[3 * i + 2]);
        }
        var ode = r.ReadDoubles("ode");
        int n = Paths.Length == 0 ? 0 : Paths[0].SavedLength;
        for (int i = 0; i < Paths.Length; i++) Paths[i].Load(ode.AsSpan(i * n, n));
    }

    public void Dispose() { }
}

/// <summary>
/// 相対論のモジュールのステップ: 各物体の測地線を座標時刻 (t + Δt)/T まで進め、その時刻の状態を密な出力から取る。
/// 回転は、その間に進んだ固有時だけ自由回転させる。物体は互いに独立なので並列に進める (結果は順に依らない)。
/// 刻みは誤差制御で積分器が自分で選ぶので、安定条件の制限はない。
/// </summary>
public sealed class RelativityStepper : IModuleStepper
{
    /// <summary>自由回転の 1 小段の回転角の上限 (rad)。分割法の位相の誤差を 1 rad あたり 1e-5 程度に抑える。</summary>
    public const double MaxRotationAngle = 0.01;

    public double MaxStableDt(IModuleState s) => double.PositiveInfinity;

    public void Step(IModuleState st, StepContext ctx)
    {
        var s = (RelativityState)st;
        if (s.Count == 0) return;
        double tEnd = (ctx.Time + ctx.Dt) / s.TimeUnit;
        Parallel.For(0, s.Count, i =>
        {
            if (s.Captured[i]) return;
            var now = s.Now.AsSpan(8 * i, 8);
            if (!s.Paths[i].AdvanceToCoordinateTime(tEnd, now, out double tau))
            {
                // 地平線を越えた: 越えた刻みの終わりの状態で止める
                s.Captured[i] = true;
                s.Paths[i].State.CopyTo(now);
                tau = s.Paths[i].Tau;
            }
            double h = (tau - s.Tau[i]) * s.TimeUnit;
            s.Tau[i] = tau;
            var q = s.Rotation[i]; var pi = s.AngularMomentum[i];
            double angle = RigidRotation.AngularVelocityBody(pi, s.Inertia[i]).Length * h;
            int n = (int)Math.Clamp(Math.Ceiling(angle / MaxRotationAngle), 1, 1_000_000);
            for (int k = 0; k < n; k++) RigidRotation.Free(ref q, ref pi, s.Inertia[i], h / n);
            s.Rotation[i] = q; s.AngularMomentum[i] = pi;
        });
        for (int i = 0; i < s.Count; i++)
            if (!double.IsFinite(s.Now[8 * i + 1]))
                throw new Env3D.Simulation.Control.SimulationFaultException($"エンティティ {s.Ids[i]} の測地線が発散しました");
    }
}

/// <summary>相対論のモジュールの近似 (設計 10 §7)。</summary>
public static class RelativityApproximations
{
    public const double TestParticleRatio = 1e-3;
    public const double TidalSizeRatio = 0.01;

    private static bool HasBodies(IModuleState? s) => s is RelativityState { Count: > 0 };

    public static readonly ApproximationDescriptor TestParticle = new("gr.testParticle", "テスト粒子近似",
        "物体はブラックホールの時空を変えない (物体の重力、吸い込まれた物体の質量・角運動量を時空に加えない)。ブラックホールは動かない",
        $"物体の質量 / ブラックホールの質量 < {TestParticleRatio:G}",
        st =>
        {
            if (st is not RelativityState s) return ValidityResult.Ok;
            var bad = Enumerable.Range(0, s.Count).Where(i => s.Mass[i] / s.BlackHoleMass >= TestParticleRatio).Select(i => s.Ids[i]).ToArray();
            return bad.Length == 0 ? ValidityResult.Ok : ValidityResult.Out("ブラックホールに比べて重い物体がある", bad);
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

    public static readonly ApproximationDescriptor NoInteraction = new("gr.noInteraction", "物体どうしの相互作用なし",
        "ブラックホールのあるシーンでは、物体どうしの衝突・万有引力と固定物との接触を計算しない (一様重力も使わない)",
        "物体どうしが離れている (外接球が重ならない)",
        st =>
        {
            if (st is not RelativityState s) return ValidityResult.Ok;
            var bad = new List<EntityId>();
            for (int i = 0; i < s.Count; i++)
                for (int j = i + 1; j < s.Count; j++)
                    if (!s.Captured[i] && !s.Captured[j] && (s.WorldPosition(i) - s.WorldPosition(j)).Length < s.Size[i] + s.Size[j]) { bad.Add(s.Ids[i]); bad.Add(s.Ids[j]); }
            return bad.Count == 0 ? ValidityResult.Ok : ValidityResult.Out("物体どうしが重なっている (衝突を計算しない)", [.. bad.Distinct()]);
        }, st => st is RelativityState { Count: > 0 } s && (s.Count > 1 || s.HasStatics));

    public static readonly IReadOnlyList<ApproximationDescriptor> All = [TestParticle, Rotation, NoInteraction];
}
