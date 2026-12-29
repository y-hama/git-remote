using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;

namespace UniPhys.Learning;

/// <summary>ユニットの物を動かす計算。たくさんの世界（<see cref="BatchPhysics"/>）か、実際の流体と解く1つの世界（<see cref="FluidPhysics"/>）。</summary>
internal interface IUnitPhysics : IDisposable
{
    void Step();
    void WriteStates(ArrayView<float> to);
    void WritePoses(ArrayView<float> to);
    void Reset(ArrayView<int> marked);
    Action<ArrayView<JointGoal>> Commander(IReadOnlyList<(Guid Joint, JointControl Control, double Fastest, double Most)> goals);
    Action<ArrayView<float>, int> Pusher(IReadOnlyList<(Guid Body, int Action, PushForce Swing, PushForce Middle, bool World, RotorSpec? Rotor)> pushes);
    /// <summary>印の付いた世界の、物と関節の性質を変えるもの。</summary>
    Action<ArrayView<int>, ArrayView<float>> Scaler(IReadOnlyList<(Guid? Body, Guid? Joint, ScaledProperty Property)> slots);
    /// <summary>1つ目の世界の、物と「一体」グループの位置と向き。</summary>
    IEnumerable<(Guid Id, Pose Pose)> Poses();
    /// <summary>確かめに使う、物ごとの速度、質量、床から受けた力を数える。数えられない計算では、空を返す。</summary>
    IEnumerable<(Guid Id, BodyReport Report)> Reports() => [];
    void KeepTally() { }
}

internal sealed class BatchPhysics(SceneBatch batch) : IUnitPhysics
{
    public void Step() => batch.Step();
    public void WriteStates(ArrayView<float> to) => batch.WriteStates(to);
    public void WritePoses(ArrayView<float> to) => batch.WritePoses(to);
    public void Reset(ArrayView<int> marked) => batch.Reset(marked);
    public Action<ArrayView<JointGoal>> Commander(IReadOnlyList<(Guid Joint, JointControl Control, double Fastest, double Most)> goals) => batch.Commander(goals);
    public Action<ArrayView<float>, int> Pusher(IReadOnlyList<(Guid Body, int Action, PushForce Swing, PushForce Middle, bool World, RotorSpec? Rotor)> pushes) => batch.Pusher(pushes);
    public IEnumerable<(Guid Id, Pose Pose)> Poses() => batch.Poses(0);
    public IEnumerable<(Guid Id, BodyReport Report)> Reports() => batch.Reports(0);
    public void KeepTally() => batch.KeepTally();
    public Action<ArrayView<int>, ArrayView<float>> Scaler(IReadOnlyList<(Guid? Body, Guid? Joint, ScaledProperty Property)> slots) => batch.Scaler(slots);
    public void Dispose()
    {
    }
}

/// <summary>
/// 水を格子で解きながら、1つのユニットを動かす。状態は、たくさんの世界と同じ並び（StateLayout）で書くので、同じコードで観測を作れる。
/// 触れている力は 0 とする。やり直す時は、シーンの初めから作り直す。
/// </summary>
internal sealed class FluidPhysics : IUnitPhysics
{
    private SceneWorld world;
    private readonly Func<SceneWorld> create;
    private bool moved;
    private readonly SceneBatch like;
    private double owed;

    /// <param name="like">同じシーンから作った、たくさんの世界。物と関節の並びを合わせる。</param>
    public FluidPhysics(Scene scene, Accelerator accelerator, Func<string, Mesh?> meshes, SceneBatch like)
    {
        this.like = like;
        create = () => new(scene, accelerator, meshes);
        world = create();
    }

    public void Dispose() => world.Dispose();

    public void Step()
    {
        for (owed += like.TimeStep; owed >= world.TimeStep / 2; owed -= world.TimeStep)
            world.Step();
        moved = true;
        if (world.Halt is { } why)
            throw new BatchException(why.Ja);
    }

    private IEnumerable<(Vector3D Center, QuaternionD Turn, Vector3D Velocity, Vector3D Angular)> Bodies() => like.Bodies.Select(b => world.Motion(b.Id));

    public void WriteStates(ArrayView<float> to)
    {
        var values = new float[StateLayout.Size(like.Bodies.Count, like.Joints.Count)];
        var at = 0;
        foreach (var (center, turn, velocity, angular) in Bodies())
        {
            double[] own = [center.X, center.Y, center.Z, turn.X, turn.Y, turn.Z, turn.W, velocity.X, velocity.Y, velocity.Z, angular.X, angular.Y, angular.Z, 0];
            foreach (var v in own)
                values[at++] = (float)v;
        }
        foreach (var id in like.Joints)
        {
            var joint = world.Joint(id);
            (values[at], values[at + StateLayout.Rate], values[at + StateLayout.Effort]) = ((float)joint.Value, (float)joint.Speed, (float)joint.Effort);
            at += StateLayout.Joint;
        }
        to.SubView(0, values.Length).CopyFromCPU(values);
    }

    public void WritePoses(ArrayView<float> to)
    {
        float[] values = [.. Bodies().SelectMany(b => new[] { b.Center.X, b.Center.Y, b.Center.Z, b.Turn.X, b.Turn.Y, b.Turn.Z, b.Turn.W }).Select(v => (float)v)];
        if (values.Length > 0)
            to.SubView(0, values.Length).CopyFromCPU(values);
    }

    public void Reset(ArrayView<int> marked)
    {
        if (!moved || marked.SubView(0, 1).GetAsArray()[0] == 0)
            return;
        world.Dispose();
        world = create();
        (owed, moved) = (0, false);
    }

    public Action<ArrayView<JointGoal>> Commander(IReadOnlyList<(Guid Joint, JointControl Control, double Fastest, double Most)> goals) => view =>
    {
        var wanted = view.SubView(0, goals.Count).GetAsArray();
        foreach (var (goal, (joint, control, fastest, most)) in wanted.Zip(goals))
        {
            // BatchExchange.Command と同じ決まり。
            var torque = Math.Clamp(goal.Torque, -most, most);
            world.Drive(joint, control == JointControl.Torque ? new JointMotor.Pushing(torque) : new JointMotor.Placing(goal.Angle, fastest, Math.Max(torque, 0)));
        }
    };

    /// <summary>決まりは BatchExchange.Push と同じ。行動は ±1 にそろえ、物の向きの力は判断の時の向きで世界の向きに直し、同じ物への力は合計する。</summary>
    public Action<ArrayView<float>, int> Pusher(IReadOnlyList<(Guid Body, int Action, PushForce Swing, PushForce Middle, bool World, RotorSpec? Rotor)> pushes)
    {
        if (pushes.Any(p => !world.Loadable(p.Body)))
            throw new BatchException("動かない物には、力を加えられません");
        if (pushes.Any(p => p.Rotor is not null))
            throw new BatchException("「流体で学ぶ」では、回る羽根（actions.Rotor）は、まだ使えません");
        var bodies = pushes.GroupBy(p => p.Body).ToArray();
        return (actions, stride) =>
        {
            var chosen = actions.SubView(0, stride).GetAsArray();
            foreach (var body in bodies)
            {
                var turn = world.Motion(body.Key).Turn;
                var (force, torque) = (Vector3D.Zero, Vector3D.Zero);
                foreach (var push in body)
                {
                    var value = chosen[push.Action];
                    double share = float.IsNaN(value) ? 0 : Math.Clamp(value, -1f, 1f);
                    var (f, m) = (push.Middle.Force + push.Swing.Force * share, push.Middle.Moment + push.Swing.Moment * share);
                    (force, torque) = (force + (push.World ? f : turn.Rotate(f)), torque + (push.World ? m : turn.Rotate(m)));
                }
                world.Load(body.Key, force, torque);
            }
        };
    }

    public Action<ArrayView<int>, ArrayView<float>> Scaler(IReadOnlyList<(Guid? Body, Guid? Joint, ScaledProperty Property)> slots) =>
        throw new BatchException("「流体で学ぶ」では、物と関節の性質のばらつきは、まだ使えません");

    public IEnumerable<(Guid Id, Pose Pose)> Poses() => world.Look().Poses.Select(p => (p.Key, p.Value));
}
