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
        batch = new(device.Value.Accelerator, 1, bodies, group, gravity, joints, rules: rules, medium: medium);
        batch.Settle();
        groups = [.. group];
        var still = group.Where((_, i) => bodies[i].Fixed).ToHashSet();
        parts = [.. bodies.Select((b, i) => (RigidGeometry.Of(b, 1), !still.Contains(group[i])))];
        this.gravity = gravity;
        // 支点と、空間や動かない物につないだ関節が受ける力は測っていないので、その時は運動量を確かめない。
        bool Held(int body) => body == RigidJoint.Space || still.Contains(group[body]);
        Measured = !bodies.Any(b => b.Pivot is not null) && !joints.Any(j => Held(j.First) || Held(j.Second));
        // 条件を初めに当てはめる時の置き直しは、時刻0の状態の一部。
        (entered, driven) = batch.Exchanged(0);
        walls = batch.FromWalls(0);
    }

    private readonly (Vector3D Momentum, Vector3D Angular) walls;
    private readonly ConservedTotals entered, driven;
    private (Vector3D Momentum, Vector3D Angular) weighed;
    private readonly int[] groups;

    /// <summary>系の外から受けた力を、すべて測れるか。</summary>
    public bool Measured { get; }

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
    public double Work => batch.Work(0);

    /// <summary>一様な重力と、動かない物体から受けた、運動量と原点のまわりの角運動量。物どうしの力は打ち消し合う。</summary>
    public (Vector3D Momentum, Vector3D Angular) Outside
    {
        get
        {
            if (!Measured)
                return (new(double.NaN, double.NaN, double.NaN), new(double.NaN, double.NaN, double.NaN));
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
        batch.Step(time);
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
