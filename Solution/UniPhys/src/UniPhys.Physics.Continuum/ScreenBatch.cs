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
    private readonly Vector3D momentum, angular;

    /// <exception cref="BatchException">この計算では、まだ扱えない。</exception>
    public ScreenBatch(IReadOnlyList<ContinuumBody> bodies, IReadOnlyList<int> group, Vector3D gravity, IReadOnlyList<RigidJoint> joints, IReadOnlyList<BodyRule>? rules = null)
    {
        batch = new(device.Value.Accelerator, 1, bodies, group, gravity, joints, rules: rules);
        batch.Settle();
        // 条件で動かす物と、その「一体」の仲間は、保存する量に数えない。
        ruled = [.. (rules ?? []).Select(r => group[r.Body])];
        groups = [.. group];
        this.gravity = gravity;
        var still = group.Where((_, i) => bodies[i].Fixed).ToHashSet();
        parts = [.. bodies.Select((b, i) => (RigidGeometry.Of(b, 1), !still.Contains(group[i])))];
        var first = Totals();
        (momentum, angular) = (Sum(first, t => t.Momentum), Sum(first, t => t.AngularMomentum));
    }

    private static Vector3D Sum(ConservedTotals[] all, Func<ConservedTotals, Vector3D> of) => all.Aggregate(Vector3D.Zero, (sum, t) => sum + of(t));

    private readonly HashSet<int> ruled;
    private readonly int[] groups;
    public bool Present(int body) => batch.Present(0, body);
    public BatchFailure Failure => batch.Failure(0);
    public double NaturalTime => double.PositiveInfinity;
    public double Attraction => 0;
    public double DeepestPotential => 0;
    public double Heat => batch.Heat(0);
    public double Work => batch.Work(0);

    /// <summary>一様な重力、動かない物体、支点から受けた、運動量と原点のまわりの角運動量。物どうしの力は打ち消し合う。</summary>
    public (Vector3D Momentum, Vector3D Angular) Outside
    {
        get
        {
            var now = Totals();
            return (Sum(now, t => t.Momentum) - momentum, Sum(now, t => t.AngularMomentum) - angular);
        }
    }

    public void Run(double time) => batch.Step(time);
    public void SetMotor(int joint, JointMotor? motor, double brake) => batch.SetMotor(0, joint, motor, brake);
    public Pose Placement(int body) => batch.Placement(0, body);
    public (Vector3D Velocity, Vector3D Angular) Speed(int body) => batch.Speed(0, body);
    public JointState JointAt(int joint) => batch.JointAt(0, joint);
    public double StrongestImpact(int body) => batch.StrongestImpact(0, body);

    public ConservedTotals[] Totals() => [.. parts.Select((p, i) =>
    {
        if (ruled.Contains(groups[i]))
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
