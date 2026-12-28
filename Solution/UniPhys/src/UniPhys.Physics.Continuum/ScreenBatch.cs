using ILGPU;
using ILGPU.Runtime;
using ILGPU.Runtime.CPU;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>画面の剛体と関節を、たくさんの世界を動かす計算（<see cref="RigidBatch{T,TReal}"/>）の1世界で動かす。</summary>
public sealed class ScreenBatch : IRigidMotion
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
    public ScreenBatch(IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<int> group, Vector3D gravity, IReadOnlyList<RigidJoint> joints, IReadOnlyList<BodyRule>? rules = null, Medium? medium = null)
    {
        // 画面は1世界なので、触れる点の上限は大きく取る。超えると計算を止める。
        batch = new(device.Value.Accelerator, 1, bodies, group, gravity, joints, contacts: 64 + 40 * bodies.Count, rules: rules, medium: medium);
        batch.Settle();
        groups = [.. group];
        jointed = joints.Count > 0 || bodies.Any(b => b.Pivot is not null);
        var still = group.Where((_, i) => bodies[i].Fixed).ToHashSet();
        parts = [.. bodies.Select((b, i) => (RigidGeometry.Of(b, 1), !still.Contains(group[i])))];
        this.gravity = gravity;
        // 条件を初めに当てはめる時の置き直しは、時刻0の状態の一部。
        (entered, driven) = batch.Exchanged(0);
        walls = batch.FromWalls(0);
    }

    private readonly (Vector3D Momentum, Vector3D Angular) walls;
    private readonly ConservedTotals entered, driven;
    private (Vector3D Momentum, Vector3D Angular) weighed;
    private readonly int[] groups;
    private readonly bool jointed;

    /// <summary>外から働かせ続けている力とトルク。</summary>
    private readonly Dictionary<int, (Vector3D Force, Vector3D Torque)> loads = [];
    private double pushed;

    public IReadOnlyList<(Vector3D Arm, double Force)> Supports() => batch.Supports(0);

    public bool Movable(int body) => parts[body].Moves;

    public void SetLoad(int body, Vector3D push, Vector3D torque)
    {
        if (!parts[body].Moves)
            return;
        batch.SetLoad(0, body, push, torque);
        loads[groups[body]] = (push, torque);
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
    public double NaturalTime => double.PositiveInfinity;
    public double Attraction => 0;
    public double DeepestPotential => 0;
    public double Heat => batch.Heat(0);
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
        var before = loads.Keys.ToDictionary(g => g, g => Moving(Array.IndexOf(groups, g)));
        batch.Step(time);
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
