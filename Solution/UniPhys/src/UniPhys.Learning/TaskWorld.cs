using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;

namespace UniPhys.Learning;

/// <summary>カーネルに渡す、課題の大きさと、すべての項目に共通の値。</summary>
public struct TaskLayout
{
    public int Worlds, Bodies, Joints, Actions, Moved, State, Rewards, Endings, Memory;
    public int LastSteps, CommandSteps, PushSteps;
    public uint Seed;
    /// <summary>1回の判断の時間 [s]。</summary>
    public float Time;
    public float VaryJoint, VaryLift, VarySpeed, VaryPush;
    public int BodyAt(int world, int body) => world * State + body * StateLayout.Body;
    public int JointAt(int world, int joint) => world * State + Bodies * StateLayout.Body + joint * StateLayout.Joint;
}

/// <summary>観測の値1つ。</summary>
public struct TaskSight
{
    public int Kind, Of, To, Part;
    public float Scale, Noise;
}

/// <summary>報酬か、終わる条件の1つ。</summary>
public struct TaskTerm
{
    public int Kind, Of, To;
    public float Weight, Scale, Aim;
}

/// <summary>関節1つの動かし方。</summary>
public struct TaskMove
{
    public int Joint, Action, SoftAction, Control;
    public float Reach, Most;
}

/// <summary>課題のカーネルに渡す、デバイスのメモリの組。</summary>
public struct TaskViews
{
    /// <summary>今の状態と、時刻0の1つの世界の状態。並びは StateLayout。</summary>
    public ArrayView<float> States, First;
    /// <summary>選んだ行動と、その前の回の行動。[世界][行動]。</summary>
    public ArrayView<float> Actions, Before;
    /// <summary>指示。[世界][3]。</summary>
    public ArrayView<float> Commands;
    /// <summary>報酬の項目ごとに覚える値。[世界][項目]。</summary>
    public ArrayView<float> Memory;
    /// <summary>試しが始まってからの判断の数と、始まった試しの数。[世界][2]。</summary>
    public ArrayView<int> Ages;
    public ArrayView<TaskMove> Moves;
}

/// <summary>シーンの剛体と関節に、観測、行動、報酬、終わる条件を付けて、学ぶ相手にする。</summary>
/// <remarks>世界の状態から決まる計算は、すべてカーネルで行い、CPU を通らない。乱数は、種、世界、回数だけから決まる。</remarks>
public sealed class TaskWorld : ILearningWorld
{
    private readonly SceneBatch scene;
    private readonly TaskSettings settings;
    private readonly TaskLayout layout;
    private readonly TaskViews views;
    private readonly List<MemoryBuffer> buffers = [];
    private readonly ArrayView<TaskSight> sights, teacherSights;
    private readonly ArrayView<TaskTerm> rewardTerms, endingTerms;
    private readonly ArrayView<JointGoal> goals;
    private readonly ArrayView<int> marks, changed;
    private readonly ArrayView<float> changes;
    private readonly Action<ArrayView<JointGoal>> command;
    private readonly Action<ArrayView<int>, ArrayView<float>> change;
    private readonly Action<Index1D, TaskLayout, TaskViews, uint, ArrayView<TaskSight>, ArrayView<float>> see;
    private readonly Action<Index1D, TaskLayout, TaskViews, ArrayView<float>, ArrayView<JointGoal>> aim;
    private readonly Action<Index1D, TaskLayout, TaskViews, ArrayView<TaskTerm>, ArrayView<TaskTerm>, ArrayView<float>, ArrayView<int>> judge;
    private readonly Action<Index1D, TaskLayout, TaskViews, TaskCommands, ArrayView<int>, ArrayView<int>, ArrayView<float>> renew;
    private readonly TaskCommands commands;
    private uint looks;

    /// <param name="scene">この TaskWorld が受け取り、Dispose で捨てる。</param>
    /// <exception cref="ArgumentException">シーンに無い物や、動かない物を指している。</exception>
    public TaskWorld(Accelerator accelerator, SceneBatch scene, TaskSettings settings, int seed = 1)
    {
        (this.scene, this.settings) = (scene, settings);
        if (settings.Joints.Count == 0 || settings.Observations.Count == 0 || settings.Every < 1 || settings.Time <= 0)
            throw new ArgumentException("動かす関節、観測、時間が要ります");
        var step = settings.Every * scene.TimeStep;
        int Steps(double time) => Math.Max(1, (int)Math.Round(time / step));
        Actions = settings.Joints.Sum(j => j.Softness && j.Control == JointControl.Angle ? 2 : 1);
        layout = new()
        {
            Worlds = scene.Worlds, Bodies = scene.Bodies.Count, Joints = scene.Joints.Count, Actions = Actions, Moved = settings.Joints.Count,
            State = StateLayout.Size(scene.Bodies.Count, scene.Joints.Count), Rewards = settings.Rewards.Count, Endings = settings.Endings.Count, Memory = Math.Max(1, settings.Rewards.Count),
            LastSteps = Steps(settings.Time), CommandSteps = Steps(settings.Command?.Time ?? settings.Time), PushSteps = Steps(settings.Variation.PushTime), Seed = (uint)seed, Time = (float)step,
            VaryJoint = (float)settings.Variation.Joint, VaryLift = (float)settings.Variation.Lift, VarySpeed = (float)settings.Variation.Speed, VaryPush = (float)settings.Variation.Push,
        };
        var r = settings.Command;
        commands = r is null ? default : new()
        {
            Low0 = (float)r.Forward.Low, High0 = (float)r.Forward.High, Low1 = (float)r.Side.Low, High1 = (float)r.Side.High, Low2 = (float)r.Turn.Low, High2 = (float)r.Turn.High, Still = (float)r.Still,
        };
        var moves = new List<TaskMove>();
        foreach (var j in settings.Joints)
        {
            var at = moves.Sum(m => m.SoftAction >= 0 ? 2 : 1);
            moves.Add(new() { Joint = Joint(j.Joint), Action = at, SoftAction = j.Softness && j.Control == JointControl.Angle ? at + 1 : -1, Control = (int)j.Control, Reach = (float)j.Reach, Most = (float)j.Most });
        }

        ArrayView<TItem> Keep<TItem>(IEnumerable<TItem> values) where TItem : unmanaged
        {
            var all = values.DefaultIfEmpty().ToArray();
            var buffer = accelerator.Allocate1D(all);
            buffers.Add(buffer);
            return buffer.View;
        }
        ArrayView<TItem> Take<TItem>(int count) where TItem : unmanaged => Keep(Enumerable.Repeat(default(TItem), count));
        views = new()
        {
            States = Take<float>(Worlds * layout.State), First = Take<float>(layout.State), Actions = Take<float>(Worlds * Actions), Before = Take<float>(Worlds * Actions),
            Commands = Take<float>(Worlds * 3), Memory = Take<float>(Worlds * layout.Memory), Ages = Take<int>(Worlds * 2), Moves = Keep(moves),
        };
        var own = settings.Observations.SelectMany(o => Sights(o, true)).ToArray();
        var all = settings.Observations.Concat(settings.Teacher).SelectMany(o => Sights(o, false)).ToArray();
        (Observations, States) = (own.Length, all.Length);
        (sights, teacherSights) = (Keep(own), Keep(all));
        rewardTerms = Keep(settings.Rewards.Select(t => new TaskTerm
        {
            Kind = (int)t.Kind, Weight = (float)(t.Weight * step), Scale = (float)t.Scale, Aim = (float)t.Aim,
            Of = t.Kind is Rewarded.Alive or Rewarded.Effort or Rewarded.ActionChange ? 0 : t.Kind is Rewarded.JointAim or Rewarded.JointRate or Rewarded.JointShift ? Joint(t.Of) : Body(t.Of),
            To = t.Kind == Rewarded.Near ? Body(t.To) : 0,
        }));
        endingTerms = Keep(settings.Endings.Select(t => new TaskTerm { Kind = (int)t.Kind, Of = Body(t.Of), Aim = (float)(t.Kind == Ending.Tilt ? Math.Cos(t.Limit) : t.Limit) }));
        (goals, marks, changed) = (Take<JointGoal>(Worlds * layout.Moved), Take<int>(Worlds), Take<int>(Worlds));
        changes = Take<float>(Worlds * (ChangeLayout.Joints + layout.Moved));
        command = scene.Commander([.. settings.Joints.Select(j => (j.Joint, j.Control, j.Fastest, j.Most))]);
        change = scene.Changer(settings.Body, [.. settings.Joints.Select(j => j.Joint)]);
        var launcher = new Launcher(accelerator, false);
        see = launcher.Load<TaskLayout, TaskViews, uint, ArrayView<TaskSight>, ArrayView<float>>(SeeKernel);
        aim = launcher.Load<TaskLayout, TaskViews, ArrayView<float>, ArrayView<JointGoal>>(AimKernel);
        judge = launcher.Load<TaskLayout, TaskViews, ArrayView<TaskTerm>, ArrayView<TaskTerm>, ArrayView<float>, ArrayView<int>>(JudgeKernel);
        renew = launcher.Load<TaskLayout, TaskViews, TaskCommands, ArrayView<int>, ArrayView<int>, ArrayView<float>>(RenewKernel);
        scene.WriteStates(views.States);
        views.States.SubView(0, layout.State).CopyTo(views.First);
        Restart();
    }

    public int Worlds => scene.Worlds;
    public int Observations { get; }
    public int States { get; }
    public int Actions { get; }
    /// <summary>1回の判断の時間 [s]。</summary>
    public double Time => layout.Time;
    /// <summary>今の状態。[世界] ごとに StateLayout の並び。</summary>
    public ArrayView<float> Now => views.States;
    /// <summary>世界ごとの指示。[世界][3]。</summary>
    public ArrayView<float> Commands => views.Commands;

    public void Dispose()
    {
        scene.Dispose();
        foreach (var buffer in buffers)
            buffer.Dispose();
    }

    /// <summary>すべての世界を、新しい試しの初めに戻す。学習では、試しの終わりが重ならないように、残りの時間をばらつかせる。</summary>
    /// <param name="together">true なら、どの世界も同じ時に始める。</param>
    public void Restart(bool together = false)
    {
        marks.CopyFromCPU(Enumerable.Repeat(1, Worlds).ToArray());
        Renew();
        if (!together)
        {
            var ages = views.Ages.GetAsArray();
            for (var w = 0; w < Worlds; w++)
                ages[w * 2] = (int)(Randomness.Mix(layout.Seed, (uint)w, 77) % (uint)layout.LastSteps);
            views.Ages.CopyFromCPU(ages);
        }
    }

    public void Observe(ArrayView<float> observations, ArrayView<float> states)
    {
        see(Worlds * Observations, layout, views, looks++, sights, observations);
        see(Worlds * States, layout, views, looks++, teacherSights, states);
    }

    public void Act(ArrayView<float> actions, ArrayView<float> rewards, ArrayView<int> ends)
    {
        aim(Worlds * layout.Moved, layout, views, actions, goals);
        views.Actions.CopyTo(views.Before);
        actions.SubView(0, Worlds * Actions).CopyTo(views.Actions);
        command(goals);
        for (var i = 0; i < settings.Every; i++)
            scene.Step();
        scene.WriteStates(views.States);
        judge(Worlds, layout, views, rewardTerms, endingTerms, rewards, ends);
        ends.SubView(0, Worlds).CopyTo(marks);
        Renew();
    }

    /// <summary>印の付いた世界を初めに戻し、ばらつき、急な押し、新しい指示を加える。</summary>
    private void Renew()
    {
        scene.Reset(marks);
        renew(Worlds, layout, views, commands, marks, changed, changes);
        change(changed, changes);
        scene.WriteStates(views.States);
    }

    private int Body(Guid id) => Enumerable.Range(0, scene.Bodies.Count).Where(i => scene.Bodies[i].Id == id).DefaultIfEmpty(-1).First() is >= 0 and var i ? i : throw new ArgumentException("課題が、シーンに無い物か、動かない物を指しています");
    private int Joint(Guid id) => Enumerable.Range(0, scene.Joints.Count).Where(i => scene.Joints[i] == id).DefaultIfEmpty(-1).First() is >= 0 and var i ? i : throw new ArgumentException("課題が、シーンに無い関節を指しています");

    private IEnumerable<TaskSight> Sights(ObservedItem o, bool noisy)
    {
        var parts = o.Kind switch
        {
            Observed.Down or Observed.Turning or Observed.Moving or Observed.Where or Observed.Command => 3,
            Observed.JointCircle => 2,
            Observed.Actions => Actions,
            _ => 1,
        };
        var of = o.Kind is Observed.Actions or Observed.Command ? 0 : o.Kind is Observed.Joint or Observed.JointCircle or Observed.JointRate ? Joint(o.Of) : Body(o.Of);
        var to = o.Kind == Observed.Where ? Body(o.To) : 0;
        return Enumerable.Range(0, parts).Select(p => new TaskSight { Kind = (int)o.Kind, Of = of, To = to, Part = p, Scale = (float)o.Scale, Noise = noisy ? (float)o.Noise : 0 });
    }

    // ---- カーネル ----

    private static Vec3<float> Vector(ArrayView<float> from, int at) => new(from[at], from[at + 1], from[at + 2]);
    private static Quat<float> Turn(ArrayView<float> from, int body) => new(from[body + StateLayout.Turn], from[body + StateLayout.Turn + 1], from[body + StateLayout.Turn + 2], from[body + StateLayout.Turn + 3]);
    private static float Part(Vec3<float> v, int i) => i == 0 ? v.X : i == 1 ? v.Y : v.Z;
    /// <summary>触れているとみなす力 [N]。</summary>
    private const float touching = 1;
    private static float Touches(ArrayView<float> from, int body) => from[body + StateLayout.Touch] > touching ? 1 : 0;

    private static void SeeKernel(Index1D index, TaskLayout t, TaskViews v, uint look, ArrayView<TaskSight> sights, ArrayView<float> to)
    {
        int count = sights.IntLength, world = index / count;
        var s = sights[index % count];
        int body = t.BodyAt(world, s.Of), joint = t.JointAt(world, s.Of);
        var value = 0f;
        if (s.Kind == (int)Observed.Down)
            value = Part(Turn(v.States, body).Conjugate().Rotate(new(0, 0, -1)), s.Part);
        else if (s.Kind == (int)Observed.Turning)
            value = Part(Turn(v.States, body).Conjugate().Rotate(Vector(v.States, body + StateLayout.Angular)), s.Part);
        else if (s.Kind == (int)Observed.Moving)
            value = Part(Turn(v.States, body).Conjugate().Rotate(Vector(v.States, body + StateLayout.Velocity)), s.Part);
        else if (s.Kind == (int)Observed.Height)
            value = v.States[body + 2] - v.First[t.BodyAt(0, s.Of) + 2];
        else if (s.Kind == (int)Observed.Where)
            value = Part(Turn(v.States, body).Conjugate().Rotate(Vector(v.States, t.BodyAt(world, s.To)) - Vector(v.States, body)), s.Part);
        else if (s.Kind == (int)Observed.Joint)
            value = v.States[joint] - v.First[t.JointAt(0, s.Of)];
        else if (s.Kind == (int)Observed.JointCircle)
            value = s.Part == 0 ? XMath.Cos(v.States[joint]) : XMath.Sin(v.States[joint]);
        else if (s.Kind == (int)Observed.JointRate)
            value = v.States[joint + StateLayout.Rate];
        else if (s.Kind == (int)Observed.Touch)
            value = Touches(v.States, body);
        else if (s.Kind == (int)Observed.Actions)
            value = v.Actions[world * t.Actions + s.Part];
        else if (s.Kind == (int)Observed.Command)
            value = v.Commands[world * 3 + s.Part];
        if (s.Noise > 0)
            value += s.Noise * (2 * Randomness.Uniform(Randomness.Mix(t.Seed + 1, look, (uint)(int)index)) - 1);
        to[index] = value * s.Scale;
    }

    private static void AimKernel(Index1D index, TaskLayout t, TaskViews v, ArrayView<float> actions, ArrayView<JointGoal> goals)
    {
        int world = index / t.Moved, at = world * t.Actions;
        var m = v.Moves[index % t.Moved];
        var action = actions[at + m.Action];
        if (m.Control == (int)JointControl.Torque)
            goals[index] = new() { Torque = action * m.Reach };
        else
            // 強さの行動は、−1 で上限の 0 倍、1 で 1 倍とする。
            goals[index] = new() { Angle = v.First[t.JointAt(0, m.Joint)] + action * m.Reach, Torque = m.Most * (m.SoftAction < 0 ? 1 : XMath.Clamp(0.5f + 0.5f * actions[at + m.SoftAction], 0f, 1f)) };
    }

    private static void JudgeKernel(Index1D world, TaskLayout t, TaskViews v, ArrayView<TaskTerm> rewards, ArrayView<TaskTerm> endings, ArrayView<float> reward, ArrayView<int> ends)
    {
        var state = world * t.State;
        // 計算が止まった世界は、報酬を渡さずに終える。数でない値が残っていれば、和も数でなくなる。
        var all = 0f;
        for (var i = 0; i < t.State; i++)
            all += v.States[state + i];
        if (v.States[state + t.State - 1] != 0 || !(all - all == 0))
        {
            reward[world] = 0;
            ends[world] = (int)WorldEnd.Ended;
            return;
        }
        var ended = false;
        for (var i = 0; i < t.Endings; i++)
        {
            var e = endings[i];
            var body = t.BodyAt(world, e.Of);
            if (e.Kind == (int)Ending.Tilt)
                ended |= Turn(v.States, body).Rotate(new(0, 0, 1)).Z < e.Aim;
            else if (e.Kind == (int)Ending.Touch)
                ended |= Touches(v.States, body) > 0;
            else if (e.Kind == (int)Ending.Below)
                ended |= v.States[body + 2] < v.First[t.BodyAt(0, e.Of) + 2] - e.Aim;
        }
        var sum = 0f;
        for (var i = 0; i < t.Rewards; i++)
            sum += rewards[i].Weight * Value(world, t, v, rewards[i], world * t.Memory + i);
        reward[world] = sum;
        var age = v.Ages[world * 2] + 1;
        v.Ages[world * 2] = age;
        ends[world] = ended ? (int)WorldEnd.Ended : age >= t.LastSteps ? (int)WorldEnd.TimedOut : (int)WorldEnd.None;
    }

    private static float Value(int world, TaskLayout t, TaskViews v, TaskTerm r, int memory)
    {
        int body = t.BodyAt(world, r.Of), joint = t.JointAt(world, r.Of), command = world * 3;
        if (r.Kind == (int)Rewarded.Alive)
            return 1;
        if (r.Kind == (int)Rewarded.FollowSpeed)
        {
            // 体の前の向きを、水平に倒して測る。体が傾いても、水平の速さを比べる。
            var front = Turn(v.States, body).Rotate(new(1, 0, 0));
            var length = XMath.Sqrt(front.X * front.X + front.Y * front.Y) + 1e-6f;
            float x = front.X / length, y = front.Y / length;
            var move = Vector(v.States, body + StateLayout.Velocity);
            float ahead = move.X * x + move.Y * y - v.Commands[command], side = move.Y * x - move.X * y - v.Commands[command + 1];
            return XMath.Exp(-(ahead * ahead + side * side) / (r.Scale * r.Scale));
        }
        if (r.Kind == (int)Rewarded.FollowTurn)
        {
            var off = (v.States[body + StateLayout.Angular + 2] - v.Commands[command + 2]) / r.Scale;
            return XMath.Exp(-off * off);
        }
        if (r.Kind == (int)Rewarded.Bobbing)
            return v.States[body + StateLayout.Velocity + 2] * v.States[body + StateLayout.Velocity + 2];
        if (r.Kind == (int)Rewarded.Rocking)
            return v.States[body + StateLayout.Angular] * v.States[body + StateLayout.Angular] + v.States[body + StateLayout.Angular + 1] * v.States[body + StateLayout.Angular + 1];
        if (r.Kind == (int)Rewarded.Tilt)
        {
            var up = Turn(v.States, body).Rotate(new(0, 0, 1));
            return up.X * up.X + up.Y * up.Y;
        }
        if (r.Kind == (int)Rewarded.JointAim)
            return XMath.Cos(v.States[joint] - r.Aim);
        if (r.Kind == (int)Rewarded.JointRate)
            return v.States[joint + StateLayout.Rate] * v.States[joint + StateLayout.Rate];
        if (r.Kind == (int)Rewarded.JointShift)
        {
            var off = v.States[joint] - v.First[t.JointAt(0, r.Of)];
            return off * off;
        }
        if (r.Kind == (int)Rewarded.Effort)
        {
            var sum = 0f;
            for (var i = 0; i < t.Moved; i++)
            {
                var effort = v.States[t.JointAt(world, v.Moves[i].Joint) + StateLayout.Effort];
                sum += effort * effort;
            }
            return sum;
        }
        if (r.Kind == (int)Rewarded.ActionChange)
        {
            var sum = 0f;
            for (var i = 0; i < t.Actions; i++)
            {
                var off = v.Actions[world * t.Actions + i] - v.Before[world * t.Actions + i];
                sum += off * off;
            }
            return sum;
        }
        if (r.Kind == (int)Rewarded.Touch)
            return Touches(v.States, body);
        if (r.Kind == (int)Rewarded.AirTime)
        {
            var away = v.Memory[memory];
            var touches = Touches(v.States, body) > 0;
            v.Memory[memory] = touches ? 0 : away + t.Time;
            var asked = XMath.Abs(v.Commands[command]) + XMath.Abs(v.Commands[command + 1]) + XMath.Abs(v.Commands[command + 2]) > 0.05f;
            // 1回だけの報酬なので、1秒あたりに直して返す。
            return touches && away > 0 && asked ? (away - r.Scale) / t.Time : 0;
        }
        if (r.Kind == (int)Rewarded.Near)
        {
            var off = Vector(v.States, t.BodyAt(world, r.To)) - Vector(v.States, body);
            return XMath.Exp(-Vec3<float>.Dot(off, off) / (r.Scale * r.Scale));
        }
        return 0;
    }

    private static void RenewKernel(Index1D world, TaskLayout t, TaskViews v, TaskCommands c, ArrayView<int> marks, ArrayView<int> changed, ArrayView<float> changes)
    {
        var starts = marks[world] != 0;
        if (starts)
        {
            v.Ages[world * 2] = 0;
            v.Ages[world * 2 + 1]++;
            for (var i = 0; i < t.Memory; i++)
                v.Memory[world * t.Memory + i] = 0;
            for (var i = 0; i < t.Actions; i++)
                v.Actions[world * t.Actions + i] = 0;
        }
        int age = v.Ages[world * 2], size = ChangeLayout.Joints + t.Moved, at = world * size;
        var seed = Randomness.Mix(t.Seed + 2, (uint)(int)world, Randomness.Mix((uint)v.Ages[world * 2 + 1]) + (uint)age);
        if (starts || age % t.CommandSteps == 0)
        {
            var moves = Randomness.Uniform(Randomness.Mix(seed, 0, 1)) >= c.Still ? 1f : 0f;
            v.Commands[world * 3] = moves * (c.Low0 + (c.High0 - c.Low0) * Randomness.Uniform(Randomness.Mix(seed, 1, 1)));
            v.Commands[world * 3 + 1] = moves * (c.Low1 + (c.High1 - c.Low1) * Randomness.Uniform(Randomness.Mix(seed, 2, 1)));
            v.Commands[world * 3 + 2] = moves * (c.Low2 + (c.High2 - c.Low2) * Randomness.Uniform(Randomness.Mix(seed, 3, 1)));
        }
        var pushed = !starts && t.VaryPush > 0 && age % t.PushSteps == 0;
        changed[world] = starts || pushed ? 1 : 0;
        if (!starts && !pushed)
            return;
        for (var i = 0; i < size; i++)
        {
            var one = 2 * Randomness.Uniform(Randomness.Mix(seed, (uint)i, 2)) - 1;
            changes[at + i] = i == ChangeLayout.Lift ? starts ? 0.5f * (one + 1) * t.VaryLift : 0
                : i < ChangeLayout.Angular ? one * (starts ? t.VarySpeed : i < ChangeLayout.Velocity + 2 ? t.VaryPush : 0)
                : i < ChangeLayout.Joints ? 0
                : starts ? one * t.VaryJoint : 0;
        }
    }
}

/// <summary>指示の範囲。順に、前、左、左回り。</summary>
public struct TaskCommands
{
    public float Low0, High0, Low1, High1, Low2, High2, Still;
}
