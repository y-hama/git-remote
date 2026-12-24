using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Learning.Tests;

public sealed class TaskWorldTests : IDisposable
{
    private static readonly Guid robot = Id(9), leftHip = Id(18), foot = Id(17);
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static Guid Id(int n) => new($"a0000003-0000-0000-0000-{n:D12}");

    private static Scene Quadruped()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "m2-quadruped.uniphys.json"), out _);
    }

    private TaskWorld World(TaskSettings settings, int worlds = 2, int seed = 1) => new(Accelerator, new SceneBatch(Quadruped(), Accelerator, _ => null, worlds), settings, seed);

    private static TaskSettings Task(IReadOnlyList<ObservedItem> seen, IReadOnlyList<RewardedItem> rewards, IReadOnlyList<EndingItem>? endings = null, Variation? variation = null, CommandRange? command = null, double time = 20) =>
        new(robot, [new(leftHip, JointControl.Angle, 0.3, 45)], seen, [new(Observed.Moving, robot)], rewards, endings ?? [], variation ?? new(), command, time);

    private (float[] Rewards, int[] Ends) Act(TaskWorld world, float action)
    {
        using var actions = Accelerator.Allocate1D(Enumerable.Repeat(action, world.Worlds * world.Actions).ToArray());
        using var rewards = Accelerator.Allocate1D<float>(world.Worlds);
        using var ends = Accelerator.Allocate1D<int>(world.Worlds);
        world.Act(actions.View, rewards.View, ends.View);
        return (rewards.GetAsArray1D(), ends.GetAsArray1D());
    }

    private (float[] Own, float[] Teacher) See(TaskWorld world)
    {
        using var own = Accelerator.Allocate1D<float>(world.Worlds * world.Observations);
        using var teacher = Accelerator.Allocate1D<float>(world.Worlds * world.States);
        world.Observe(own.View, teacher.View);
        return (own.GetAsArray1D(), teacher.GetAsArray1D());
    }

    /// <summary>状態から手で計算した値と、観測と報酬を比べる。</summary>
    [Fact]
    public void Observations_and_rewards_match_the_state()
    {
        ObservedItem[] seen = [new(Observed.Down, robot), new(Observed.Turning, robot, Scale: 2), new(Observed.Height, robot), new(Observed.Where, robot, foot), new(Observed.Joint, leftHip),
            new(Observed.JointCircle, leftHip), new(Observed.JointRate, leftHip), new(Observed.Touch, foot), new(Observed.Actions), new(Observed.Command)];
        RewardedItem[] rewards = [new(Rewarded.FollowSpeed, 1, robot, Scale: 0.5), new(Rewarded.FollowTurn, 2, robot, Scale: 0.7), new(Rewarded.Bobbing, -3, robot), new(Rewarded.Rocking, -4, robot),
            new(Rewarded.Tilt, -5, robot), new(Rewarded.JointAim, 6, leftHip, Aim: 0.4), new(Rewarded.JointRate, -7, leftHip), new(Rewarded.JointShift, -8, leftHip), new(Rewarded.Effort, -9e-3),
            new(Rewarded.ActionChange, -10), new(Rewarded.Touch, 11, foot), new(Rewarded.Near, 12, robot, foot, 0.8), new(Rewarded.Alive, 13)];
        using var world = World(Task(seen, rewards, variation: new(Joint: 0.2, Lift: 0.05, Speed: 0.5), command: new((-1, 1), (-0.5, 0.5), (-1, 1), 0)));
        world.Restart(together: true);
        var first = See(world);
        Act(world, 0.5f);
        for (var i = 0; i < 20; i++)
            Act(world, -0.5f);
        var (reward, ends) = Act(world, 0.7f);
        Assert.All(ends, e => Assert.Equal(0, e));
        var (own, teacher) = See(world);
        float[] state = world.Now.GetAsArray(), command = world.Commands.GetAsArray();
        using var still = new SceneBatch(Quadruped(), Accelerator, _ => null, 1);
        var size = state.Length / 2;
        int body = Enumerable.Range(0, still.Bodies.Count).First(i => still.Bodies[i].Id == robot), toe = Enumerable.Range(0, still.Bodies.Count).First(i => still.Bodies[i].Id == foot);
        var joint = still.Bodies.Count * StateLayout.Body + Enumerable.Range(0, still.Joints.Count).First(i => still.Joints[i] == leftHip) * StateLayout.Joint;
        for (var w = 0; w < 2; w++)
        {
            double S(int i) => state[w * size + i];
            Vector3D V(int i) => new(S(i), S(i + 1), S(i + 2));
            var at = body * StateLayout.Body;
            var turn = new QuaternionD(S(at + 3), S(at + 4), S(at + 5), S(at + 6)).Normalized();
            Vector3D Local(Vector3D v) => turn.Conjugate().Rotate(v);
            Vector3D velocity = V(at + StateLayout.Velocity), angular = V(at + StateLayout.Angular), up = turn.Rotate(Vector3D.UnitZ), between = V(toe * StateLayout.Body) - V(at);
            double[] asked = [command[w * 3], command[w * 3 + 1], command[w * 3 + 2]];
            var touches = S(toe * StateLayout.Body + StateLayout.Touch) > 1 ? 1 : 0;
            static double[] Values(Vector3D v) => [v.X, v.Y, v.Z];
            double[] expected = [.. Values(Local(-Vector3D.UnitZ)), .. Values(Local(angular) * 2), S(at + 2) - still.Bodies[body].Start.Position.Z, .. Values(Local(between)), S(joint),
                Math.Cos(S(joint)), Math.Sin(S(joint)), S(joint + 1), touches, 0.7, .. asked];
            for (var i = 0; i < expected.Length; i++)
                Assert.Equal(expected[i], own[w * world.Observations + i], 1e-4);
            for (var i = 0; i < 3; i++)
                Assert.Equal(Values(Local(velocity))[i], teacher[w * world.States + expected.Length + i], 1e-4);
            var front = turn.Rotate(Vector3D.UnitX) with { Z = 0 };
            front *= 1 / front.Length;
            double ahead = Vector3D.Dot(velocity, front) - asked[0], side = Vector3D.Dot(velocity, new(-front.Y, front.X, 0)) - asked[1];
            var sum = Math.Exp(-(ahead * ahead + side * side) / 0.25) + 2 * Math.Exp(-Math.Pow((angular.Z - asked[2]) / 0.7, 2)) - 3 * velocity.Z * velocity.Z - 4 * (angular.X * angular.X + angular.Y * angular.Y)
                - 5 * (up.X * up.X + up.Y * up.Y) + 6 * Math.Cos(S(joint) - 0.4) - 7 * S(joint + 1) * S(joint + 1) - 8 * S(joint) * S(joint) - 9e-3 * S(joint + 2) * S(joint + 2)
                - 10 * 1.2 * 1.2 + 11 * touches + 12 * Math.Exp(-Vector3D.Dot(between, between) / 0.64) + 13;
            Assert.Equal(sum * world.Time, reward[w], 1e-3 * Math.Max(1, Math.Abs(sum * world.Time)));
        }
        // ばらつきは、世界ごとに違う。
        Assert.NotEqual(first.Teacher.Take(world.States), first.Teacher.Skip(world.States));
    }

    [Fact]
    public void Time_limit_and_falling_restart_only_that_world()
    {
        using var timed = World(Task([new(Observed.Joint, leftHip)], [new(Rewarded.Alive, 1)], time: 0.25));
        timed.Restart(together: true);
        for (var i = 1; i <= 24; i++)
        {
            var (reward, ends) = Act(timed, 0);
            Assert.All(ends, e => Assert.Equal(i % 12 == 0 ? (int)WorldEnd.TimedOut : 0, e));
            Assert.All(reward, r => Assert.Equal(timed.Time, r, 1e-6));
        }
        // 足は初めから地面にあるので、触れたら終わりにすると、すぐに終わる。胴は触れない。
        using var touching = World(Task([new(Observed.Joint, leftHip)], [], [new(Ending.Touch, foot)]));
        Assert.All(Act(touching, 0).Ends, e => Assert.Equal((int)WorldEnd.Ended, e));
        using var standing = World(Task([new(Observed.Joint, leftHip)], [], [new(Ending.Touch, robot), new(Ending.Tilt, robot, 0.5), new(Ending.Below, robot, 0.2)]));
        Assert.All(Act(standing, 0).Ends, e => Assert.Equal(0, e));
    }

    [Fact]
    public void Same_seed_gives_the_same_course()
    {
        float[] Run(int seed)
        {
            using var world = World(Task([new(Observed.Down, robot, Noise: 0.1), new(Observed.Command)], [], variation: new(0.2, 0.02, 0.3, 0.5, 0.1), command: new((-1, 1), (0, 0), (-1, 1), Time: 0.1), time: 0.2), seed: seed);
            for (var i = 0; i < 15; i++)
                Act(world, 0.3f);
            return [.. See(world).Own, .. world.Now.GetAsArray()];
        }
        Assert.Equal(Run(4), Run(4));
        Assert.NotEqual(Run(4), Run(5));
    }
}
