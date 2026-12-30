using ILGPU;
using ILGPU.Runtime;
using ILGPU.Runtime.CPU;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>画面の剛体と関節を、たくさんの世界を動かす計算（<see cref="RigidBatch{T,TReal}"/>）の1世界で動かす。</summary>
public sealed class ScreenBatch : IRigidBodies
{
    // 1世界だけなので、GPU に送るより CPU で解く方が速い。倍精度で解く。
    private static readonly Lazy<(Context Context, Accelerator Accelerator)> device = new(() =>
    {
        var context = Context.Create(b => b.CPU());
        return (context, context.CreateCPUAccelerator(0));
    });

    internal static Accelerator Device => device.Value.Accelerator;

    private readonly RigidBatch<double, Fp64> batch;
    private readonly (RigidGeometry Shape, bool Moves)[] parts;
    private readonly Vector3D gravity;

    /// <exception cref="BatchException">この計算では、まだ扱えない。</exception>
    public ScreenBatch(IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<int> group, Vector3D gravity, IReadOnlyList<RigidJoint> joints, IReadOnlyList<BodyRule>? rules = null, Medium? medium = null, IReadOnlyList<double>? cellSizes = null, double naturalTime = double.PositiveInfinity, (Vector3D Low, Vector3D High) gridded = default, bool heated = false)
    {
        // 画面は1世界なので、触れる点の上限は大きく取る。超えると計算を止める。
        batch = new(device.Value.Accelerator, 1, bodies, group, gravity, joints, contacts: 64 + 40 * bodies.Count, rules: rules, medium: medium, gridded: gridded, heated: heated);
        KeepsHeat = heated;
        batch.Settle();
        batch.KeepTally();
        groups = [.. group];
        jointed = joints.Count > 0 || bodies.Any(b => b.Pivot is not null);
        var still = group.Where((_, i) => bodies[i].Fixed).ToHashSet();
        parts = [.. bodies.Select((b, i) => (RigidGeometry.Of(b, cellSizes?[i] ?? 1), !still.Contains(group[i])))];
        (RigidGeometry, ContinuumBody)[] Whole(int g) => [.. bodies.Select((b, i) => (parts[i].Shape, Body: b)).Where((_, i) => group[i] == g)];
        held = [.. group.Select(g => RigidSolver.Held(Whole(g)))];
        wet = [.. group.Select(g => RigidSolver.Unpinned(Whole(g)))];
        this.gravity = gravity;
        NaturalTime = naturalTime;
        // 条件を初めに当てはめる時の置き直しは、時刻0の状態の一部。
        (entered, driven) = batch.Exchanged(0);
        walls = batch.FromWalls(0);
    }

    private readonly (Vector3D Momentum, Vector3D Angular) walls;
    private readonly ConservedTotals entered, driven;
    private (Vector3D Momentum, Vector3D Angular) weighed;
    private readonly int[] groups;
    private readonly (Vector3D Center, double Lightness, Matrix Turning, bool Moves)[] held, wet;
    private IRemoteForces? remote;
    /// <summary>まとまりごとの、今の離れた所からの力と、重心のまわりのモーメント。動かない物の分も持つ。</summary>
    private Dictionary<int, (Vector3D Force, Vector3D Moment)> acting = [];
    /// <summary>シーンの物体でない所（気体の容器など）が受ける力。</summary>
    private (Vector3D Force, Vector3D Moment) borne;
    private readonly bool jointed;

    /// <summary>外から働かせ続けている力とトルク。</summary>
    private readonly Dictionary<int, (Vector3D Force, Vector3D Torque)> loads = [];
    private double pushed;

    public IReadOnlyList<(Vector3D Arm, double Force)> Supports() => batch.Supports(0);

    /// <summary>固定した物から受けた力積の積み上げ。「一体」グループは、初めの物だけが持つ（二重に数えないため）。</summary>
    public (double Normal, double Friction, double Slip) Tally(int body) => Array.IndexOf(groups, groups[body]) == body ? batch.Tally(0, body) : default;

    public bool Movable(int body) => parts[body].Moves;

    public void SetLoad(int body, Vector3D push, Vector3D torque)
    {
        if (!parts[body].Moves)
            return;
        loads[groups[body]] = (push, torque);
        Load(groups[body]);
    }

    /// <summary>外から働かせる力と、離れた所からの力を合わせて、カーネルに渡す。</summary>
    private void Load(int group)
    {
        var body = Array.IndexOf(groups, group);
        if (!parts[body].Moves)
            return;
        var (load, far) = (loads.GetValueOrDefault(group), acting.GetValueOrDefault(group));
        batch.SetLoad(0, body, load.Force + far.Force, load.Torque + far.Moment);
    }

    public IRemoteForces? Remote
    {
        get => remote;
        set
        {
            remote = value;
            Apply(Find(0));
        }
    }

    public (Vector3D Center, double Lightness, Matrix Turning, bool Moves) Hold(int body) => held[body];
    public (Vector3D Center, double Lightness, Matrix Turning, bool Moves) Wet(int body) => wet[body];

    public Attractor Member(int body)
    {
        var placed = Placement(body);
        var shape = parts[body].Shape;
        var center = placed.Transform(shape.MassCenter);
        return new(body, shape.Mass, center, VelocityAt(body, center), shape.Inertia.Turned(placed.Rotation), shape.Radius) { Angular = Speed(body).Angular };
    }

    public bool Together(int a, int b) => groups[a] == groups[b];

    public double Distance(int body, Vector3D p) => parts[body].Shape.Look(Placement(body).Inverse().Transform(p)).Distance;

    /// <summary>今の配置で、離れた所からの力を、まとまりごとに重心のまわりで集める。</summary>
    private Dictionary<int, (Vector3D Force, Vector3D Moment)> Find(double elapsed)
    {
        var found = new Dictionary<int, (Vector3D Force, Vector3D Moment)>();
        borne = default;
        foreach (var (body, push, at, twist) in remote?.Act(elapsed) ?? [])
        {
            if (body == RemoteForces.Outside)
            {
                borne = (borne.Force + push, borne.Moment + twist + Vector3D.Cross(at, push));
                continue;
            }
            var sum = found.GetValueOrDefault(groups[body]);
            found[groups[body]] = (sum.Force + push, sum.Moment + twist + Vector3D.Cross(at - MassCenter(groups[body]), push));
        }
        return found;
    }

    private Vector3D MassCenter(int group)
    {
        var (sum, mass) = (Vector3D.Zero, 0.0);
        for (var i = 0; i < parts.Length; i++)
        {
            if (groups[i] != group)
                continue;
            sum += Placement(i).Transform(parts[i].Shape.MassCenter) * parts[i].Shape.Mass;
            mass += parts[i].Shape.Mass;
        }
        return sum * (1 / mass);
    }

    private void Apply(Dictionary<int, (Vector3D Force, Vector3D Moment)> found)
    {
        var all = acting.Keys.Union(found.Keys).ToArray();
        acting = found;
        foreach (var g in all)
            Load(g);
    }

    public void Push(int body, Vector3D impulse, Vector3D at, Vector3D turn)
    {
        if (parts[body].Moves)
        {
            if (!jointed)
            {
                batch.Push(0, body, impulse, at, turn);
                return;
            }
            // 支点や動かない物につないだ関節は、力積の一部を受け止める。受け止めた分は、系の外へ出る。
            var before = Sum();
            batch.Push(0, body, impulse, at, turn);
            var after = Sum();
            weighed = (weighed.Momentum + after.Momentum - before.Momentum - impulse,
                weighed.Angular + after.Angular - before.Angular - (Vector3D.Cross(at, impulse) + turn));
            return;
        }
        // 動かない物が受けた力積は、系の外へ出る。
        weighed = (weighed.Momentum - impulse, weighed.Angular - (Vector3D.Cross(at, impulse) + turn));
    }

    private (Vector3D Momentum, Vector3D Angular) Sum()
    {
        var sum = (Momentum: Vector3D.Zero, Angular: Vector3D.Zero);
        var totals = Totals();
        for (var i = 0; i < totals.Length; i++)
            if (parts[i].Moves)
                sum = (sum.Momentum + totals[i].Momentum, sum.Angular + totals[i].AngularMomentum);
        return sum;
    }

    public bool Linked => jointed;

    public void Respond(IReadOnlyList<int> bodies, ReadOnlySpan<Vector3D> impulses, ReadOnlySpan<Vector3D> turns, Span<Vector3D> velocity, Span<Vector3D> angular, double time) =>
        batch.Respond(0, bodies, impulses, turns, velocity, angular, time);

    public Vector3D VelocityAt(int body, Vector3D point)
    {
        if (!parts[body].Moves)
            return default;
        var (velocity, angular) = Speed(body);
        return velocity + Vector3D.Cross(angular, point - Placement(body).Transform(parts[body].Shape.MassCenter));
    }

    public IReadOnlyList<Attractor> Attractors() =>
        [.. Enumerable.Range(0, parts.Length).Where(i => parts[i].Moves && Present(i)).DistinctBy(i => groups[i]).Select(i => batch.Attractor(0, i))];

    /// <summary>条件のきまりは「一体」グループの1つに付くので、仲間の分も調べる。</summary>
    public bool Present(int body)
    {
        for (var i = 0; i < groups.Length; i++)
            if (groups[i] == groups[body] && !batch.Present(0, i))
                return false;
        return true;
    }
    public BatchFailure Failure => batch.Failure(0);
    /// <summary>重力も関節も無いシーンで、時間の進め方を決めるために呼ぶ側が渡す、最も速い動きが目に見えて進む時間。</summary>
    public double NaturalTime { get; }
    public double Attraction => 0;
    public double DeepestPotential => 0;
    public double Heat => batch.Heat(0);
    public bool KeepsHeat { get; set; }
    private List<(int First, int Second, Vector3D Point, double Heat)> warmed = [];

    public IReadOnlyList<(int First, int Second, Vector3D Point, double Heat)> TakeHeat()
    {
        var taken = warmed;
        warmed = [];
        return taken;
    }

    public (Vector3D Center, double Radius) Bounds(int body) => (Placement(body).Transform(parts[body].Shape.Center), parts[body].Shape.Radius);
    public (long Unsettled, double Worst, long Cut) Unfinished => batch.Unfinished(0);
    public double Work => batch.Work(0) + pushed;

    /// <summary>一様な重力、外から働かせた力、動かない物体や支点から受けた、運動量と原点のまわりの角運動量。物どうしの力は打ち消し合う。</summary>
    public (Vector3D Momentum, Vector3D Angular) Outside
    {
        get
        {
            var (momentum, angular) = batch.FromWalls(0);
            return (momentum - walls.Momentum + weighed.Momentum, angular - walls.Angular + weighed.Angular);
        }
    }

    public (ConservedTotals Entered, ConservedTotals Driven) Exchanged
    {
        get
        {
            var (now, moved) = batch.Exchanged(0);
            return (now - entered, moved - driven);
        }
    }

    public void Run(double time)
    {
        if (remote is null)
        {
            Advance(time);
            return;
        }
        // 離れた所からの力は、進む前と後の平均が働いたようにする（速度ベルレ法）。進む間は前の力をかけ、後で差の半分の力積を加える。
        for (var remaining = time; remaining > time * 1e-9;)
        {
            var step = Math.Min(remaining, remote.LongestStep);
            remaining -= step;
            var (before, borneBefore) = (acting, borne);
            Advance(step);
            var after = Find(step);
            // 動かない物と、シーンの物体でない所が受けた力は、外が支える。
            var leaving = (Force: borne.Force + borneBefore.Force, Moment: borne.Moment + borneBefore.Moment);
            foreach (var g in before.Keys.Union(after.Keys))
            {
                var body = Array.IndexOf(groups, g);
                var (old, now) = (before.GetValueOrDefault(g), after.GetValueOrDefault(g));
                if (parts[body].Moves)
                {
                    Push(body, (now.Force - old.Force) * (step / 2), MassCenter(g), (now.Moment - old.Moment) * (step / 2));
                    continue;
                }
                var force = old.Force + now.Force;
                leaving = (leaving.Force + force, leaving.Moment + old.Moment + now.Moment + Vector3D.Cross(MassCenter(g), force));
            }
            weighed = (weighed.Momentum - leaving.Force * (step / 2), weighed.Angular - leaving.Moment * (step / 2));
            Apply(after);
        }
    }

    private void Advance(double time)
    {
        var before = loads.Keys.ToDictionary(g => g, g => Moving(Array.IndexOf(groups, g)));
        batch.Step(time);
        if (KeepsHeat)
            warmed.AddRange(batch.TakeHeat(0));
        foreach (var (g, (push, torque)) in loads)
        {
            // 力がした仕事と与えた運動量は、進む前後の平均の速度と位置で数える。
            var (from, to) = (before[g], Moving(Array.IndexOf(groups, g)));
            var (center, velocity, angular) = ((from.Center + to.Center) * 0.5, (from.Velocity + to.Velocity) * 0.5, (from.Angular + to.Angular) * 0.5);
            pushed += (Vector3D.Dot(push, velocity) + Vector3D.Dot(torque, angular)) * time;
            weighed = (weighed.Momentum + push * time, weighed.Angular + (Vector3D.Cross(center, push) + torque) * time);
        }
        for (var i = 0; i < parts.Length; i++)
        {
            if (!parts[i].Moves || !Present(i))
                continue;
            // 進む間の重心は、終わりの位置から、半分の時間だけ戻した所で代表する。
            var center = Placement(i).Transform(parts[i].Shape.MassCenter) - Speed(i).Velocity * (time / 2);
            var weight = gravity * (parts[i].Shape.Mass * time);
            weighed = (weighed.Momentum + weight, weighed.Angular + Vector3D.Cross(center, weight));
        }
    }

    /// <summary>物体の属するまとまりの、重心の位置と速度、角速度。</summary>
    private (Vector3D Center, Vector3D Velocity, Vector3D Angular) Moving(int body)
    {
        var (velocity, angular) = Speed(body);
        return (Placement(body).Transform(parts[body].Shape.MassCenter), velocity, angular);
    }

    public void SetMotor(int joint, JointMotor? motor, double brake) => batch.SetMotor(0, joint, motor, brake);
    public Pose Placement(int body) => batch.Placement(0, body);
    public (Vector3D Velocity, Vector3D Angular) Speed(int body) => batch.Speed(0, body);
    public JointState JointAt(int joint) => batch.JointAt(0, joint);
    public double StrongestImpact(int body) => batch.StrongestImpact(0, body);

    Vector3D IRigidMotion.MassCenter(int body) => Placement(body).Transform(parts[body].Shape.MassCenter);

    public ConservedTotals[] Totals() => [.. parts.Select((p, i) =>
    {
        if (!Present(i))
            return default;
        var placed = Placement(i);
        var center = placed.Transform(p.Shape.MassCenter);
        var (velocity, turning) = Speed(i);
        var q = placed.Rotation;
        var spin = q.Rotate(p.Shape.Inertia * q.Conjugate().Rotate(turning));
        return new ConservedTotals(p.Shape.Mass, velocity * p.Shape.Mass, Vector3D.Cross(center, velocity) * p.Shape.Mass + spin,
            (p.Shape.Mass * Vector3D.Dot(velocity, velocity) + Vector3D.Dot(turning, spin)) / 2, 0)
        {
            Potential = p.Moves ? -p.Shape.Mass * Vector3D.Dot(gravity, center) : 0,
        };
    })];

    public void Dispose() => batch.Dispose();
}
