using UniPhys.Compute;
using System.Collections.Immutable;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;
using UniPhys.Rendering;

namespace UniPhys.Learning;

/// <summary>ユニットを並べた世界に、画面で書いたコードの観測、報酬、打ち切る条件を付けて、学ぶ相手にする。</summary>
public sealed class UserWorld : ILearningWorld
{
    private readonly SceneBatch scene;
    private readonly IUnitPhysics physics;
    private CameraBatch? cameras;
    private Func<CameraBatch>? eyesFor;
    private Scene lit = null!;
    /// <summary>試しを打ち切らず、ばらつきも加えずに動かし続ける。</summary>
    private readonly bool free;
    /// <summary>物の世界をほかと共有していて、捨てるのは持ち主。</summary>
    private readonly bool guest;
    private readonly IUserKernels code;
    private readonly List<MemoryBuffer> buffers = [];
    private readonly UnitLayout layout;
    private readonly Unit unit;
    private readonly int lastSteps, every, imageSize, seed;
    private readonly ArrayView<float> poses, depths, observed;
    private readonly ArrayView<uint> color;
    private readonly ArrayView<int> marks, featureCounts, observationCounts;
    private readonly ArrayView<JointGoal> goals;
    private readonly ArrayView<float> changes;
    private readonly Action<ArrayView<JointGoal>>? command;
    /// <summary>物に力を出させる行動。無ければ null。</summary>
    private readonly Action<ArrayView<float>, int>? push;
    /// <summary>画面に出すための、力の行動の一覧。</summary>
    private readonly IReadOnlyList<(Guid Body, int Action, Setup.Thrust Thrust, QuaternionD Start, float Most)> thrusts = [];
    private readonly int jointActions;
    private readonly Action<ArrayView<int>, ArrayView<float>>? change;
    private readonly Action<Index1D, Counts, int, ArrayView<Move>, ArrayView<float>, ArrayView<float>, ArrayView<JointGoal>> aim;
    private readonly Action<Index1D, Restarts, ArrayView<int>, ArrayView<int>, ArrayView<float>, ArrayView<float>> renew;
    private readonly Action<Index1D, int, int, int, ArrayView<float>, ArrayView<float>, ArrayView<float>> join;
    private readonly ArrayView<Move> moves;
    private readonly List<(Action<ArrayView<int>, ArrayView<float>> Change, int Set, float X, float Y)> scatters = [];
    private readonly Action<Index1D, uint, uint, int, float, float, ArrayView<float>> strew;
    private readonly Action<Index1D, int, int, float, ArrayView<float>, ArrayView<float>, ArrayView<float>> average;
    private readonly ArrayView<float> started, judged;
    private readonly ArrayView<float> shifts;
    private readonly (float Joint, float Lift, float Speed, float Turn) vary;
    private uint restarts;
    private readonly Action<Index1D, Draws, ArrayView<int>, ArrayView<float>, ArrayView<float>>? draw;
    private readonly ArrayView<float> ranges;
    private readonly int period;
    /// <summary>雑音、遅れ、モーターの特性のばらつき。無ければ null で、今までと同じ計算になる。</summary>
    private Disturbance? disturbance;

    /// <param name="scene">ユニットのシーン。</param>
    /// <exception cref="UserCodeException">コードをコンパイルできないか、設定が正しくない。</exception>
    /// <exception cref="BatchException">まだ同時に動かせない物がある。</exception>
    public UserWorld(Accelerator accelerator, Scene scene, string source, LearningProperties properties, Func<string, MeshBvh?> meshBvh, Func<string, Mesh?> mesh, int worlds, bool free = false, bool fluid = false,
        IReadOnlyDictionary<Guid, string>? own = null, UserWorld? host = null, IReadOnlyList<Variation>? variations = null)
    {
        this.free = free;
        guest = host is not null;
        if (properties.Units < 1 || properties.TrialTime <= 0 || properties.Every < 1 || properties.ImageSize is < 4 or > 256)
            throw new UserCodeException("ユニット数、試しの長さ、判断の間隔、画像の大きさを確かめてください");
        if (fluid && worlds != 1)
            throw new ArgumentException("実際の流体で解けるのは、1つの世界だけ");
        this.scene = host?.scene ?? new(scene, accelerator, mesh, worlds);
        try
        {
            physics = host?.physics ?? (fluid ? new FluidPhysics(scene, accelerator, mesh, this.scene) : new BatchPhysics(this.scene));
            (every, imageSize, seed) = (properties.Every, properties.ImageSize, properties.Seed);
            var step = every * this.scene.TimeStep;
            lastSteps = Math.Max(1, (int)Math.Round(properties.TrialTime / step));
            var objects = scene.InTreeOrder().OfType<SceneObject>().ToList();
            var eyes = objects.Where(n => n.Trait(TraitKeys.Camera) is not null).Select(n => n.Id).ToList();
            var joints = this.scene.Joints;
            var names = Names(scene, this.scene, own);
            code = UserCode.Compile(source, names, free);
            var setup = new Setup();
            code.Setup(setup);
            if (setup.Moves.Count == 0)
                throw new UserCodeException("Actions で、動かす関節を1つ以上決めてください（actions.Angle か actions.Torque）");
            int Named(IReadOnlyList<string> list, string name, string kind) =>
                names.Find(list, name) is [var one] ? one : throw new UserCodeException($"「{name}」という{kind}が、ユニットに1つだけある必要があります。あるのは: {string.Join("、", list)}");
            var chosen = setup.Moves.Index().Where(e => e.Item.Thrust is null).Select(e => new Move
            {
                Joint = Named(names.Joints, e.Item.Target, "関節"), Action = e.Index, Torque = e.Item.Torque ? 1 : 0, Reach = e.Item.Reach, Most = e.Item.Most,
            }).ToArray();
            var pushes = setup.Moves.Index().Where(e => e.Item.Thrust is not null)
                .Select(e => (Body: Named(names.Bodies, e.Item.Target, "物"), Action: e.Index, Thrust: e.Item.Thrust!, e.Item.Most)).ToArray();
            (Actions, jointActions) = (setup.Moves.Count, chosen.Length);
            foreach (var p in pushes)
            {
                var (d, a) = (p.Thrust.Direction, p.Thrust.At);
                if (!(d.X * d.X + d.Y * d.Y + d.Z * d.Z > 1e-12f) || !float.IsFinite(d.X + d.Y + d.Z + a.X + a.Y + a.Z + p.Most + p.Thrust.Least) || p.Thrust.Least > p.Most)
                    throw new UserCodeException("Push と Spin の向き、点、大きさを確かめてください（向きは 0 にできません）");
                if (p.Thrust.Blades is { } r && (!(r.Diameter > 0 && r.Ct > 0 && r.Cp >= 0 && r.Advance > (float)RotorSpec.Flat) || r.Turn is not (1 or -1) || p.Most <= 0))
                    throw new UserCodeException("Rotor の大きさ、直径、係数、回る向き（1 か -1）を確かめてください");
                if (p.Thrust.World && (a.X != 0 || a.Y != 0 || a.Z != 0))
                    throw new UserCodeException("力を加える点（atX、atY、atZ）は、物と一緒に回る力（world を付けない）にだけ指定できます");
            }
            var commands = setup.Commands;
            if (commands.Count > CommandSpec.Most || commands.Select(c => c.Name).Distinct().Count() != commands.Count)
                throw new UserCodeException($"Commands の指示は、違う名前で {CommandSpec.Most} 個までにしてください");
            if (commands.FirstOrDefault(c => !(c.Low.X <= c.High.X && c.Low.Y <= c.High.Y && float.IsFinite(c.Low.X + c.Low.Y + c.Low.Z + c.High.X + c.High.Y + c.High.Z))) is { } wrong)
                throw new UserCodeException($"指示「{wrong.Name}」の範囲を確かめてください");
            Commands = [.. commands];
            ActionJoints = [.. setup.Moves.Select((m, i) => m.Thrust is { } t
                ? Deed(names.Bodies[pushes.First(p => p.Action == i).Body], t)
                : names.Joints[chosen.First(c => c.Action == i).Joint])];
            ActionBodies = [.. chosen.Select(m => (Guid?)names.JointIds[m.Joint]).Concat(pushes.Select(p => (Guid?)names.BodyIds[p.Body])).Take(1)];
            thrusts = [.. pushes.Select(p => (names.BodyIds[p.Body], p.Action, p.Thrust, scene.WorldPose(names.BodyIds[p.Body]).Rotation, p.Most))];

            IReadOnlyList<Variation> varied = free ? [] : variations ?? [];
            Reserve = Disturbance.ReserveOf(varied);
            var launcher = new Launcher(accelerator, false);
            code.Load(launcher);
            aim = launcher.Load<Counts, int, ArrayView<Move>, ArrayView<float>, ArrayView<float>, ArrayView<JointGoal>>(AimKernel);
            renew = launcher.Load<Restarts, ArrayView<int>, ArrayView<int>, ArrayView<float>, ArrayView<float>>(RenewKernel);
            join = launcher.Load<int, int, int, ArrayView<float>, ArrayView<float>, ArrayView<float>>(JoinKernel);
            strew = launcher.Load<uint, uint, int, float, float, ArrayView<float>>(StrewKernel);

            ArrayView<T> Take<T>(long count) where T : unmanaged
            {
                var buffer = accelerator.AllocateZeroed<T>(Math.Max(1, count));
                buffer.MemSetToZero();
                buffers.Add(buffer);
                return buffer.View;
            }
            var state = StateLayout.Size(this.scene.Bodies.Count, joints.Count);
            (started, judged) = (Take<float>((long)worlds * state), Take<float>((long)worlds * state));
            average = launcher.Load<int, int, float, ArrayView<float>, ArrayView<float>, ArrayView<float>>(AverageKernel);
            moves = Take<Move>(jointActions);
            if (jointActions > 0)
                moves.CopyFromCPU(chosen);
            (marks, goals) = (Take<int>(worlds), Take<JointGoal>((long)worlds * jointActions));
            var given = Take<float>((long)worlds * commands.Count * 3);
            var keys = Take<int>(commands.Count);
            if (commands.Count > 0)
            {
                keys.CopyFromCPU(commands.Select(c => UserCode.GroupKey(c.Name)).ToArray());
                ranges = Take<float>(commands.Count * 6);
                ranges.CopyFromCPU(commands.SelectMany(c => new[] { c.Low.X, c.Low.Y, c.Low.Z, c.High.X, c.High.Y, c.High.Z }).ToArray());
                period = setup.ChangeSeconds > 0 ? Math.Max(1, (int)Math.Round(setup.ChangeSeconds / step)) : 0;
                if (!free)
                    draw = launcher.Load<Draws, ArrayView<int>, ArrayView<float>, ArrayView<float>>(DrawKernel);
            }
            var size = imageSize * imageSize;
            if (eyes.Count > 0)
            {
                lit = scene;
                eyesFor = () => new(accelerator, lit, this.scene.Bodies, eyes, worlds, imageSize, imageSize, meshBvh);
                cameras = eyesFor();
                (color, depths, poses) = (Take<uint>(cameras.Length), Take<float>(cameras.Length), Take<float>((long)worlds * this.scene.Bodies.Count * 7));
            }
            layout = new()
            {
                Bodies = this.scene.Bodies.Count, Joints = joints.Count, State = state, Actions = Actions, Cameras = eyes.Count, Features = Features.Most, Time = (float)step, Commands = commands.Count,
            };
            unit = new()
            {
                States = Take<float>((long)worlds * state), First = Take<float>(state), Actions = Take<float>((long)worlds * Actions), Before = Take<float>((long)worlds * Actions),
                Seen = Take<float>((long)worlds * eyes.Count * Features.Most), Ages = Take<int>((long)worlds * 2), Layout = layout, Given = given, CommandKeys = keys,
            };
            featureCounts = Take<int>((long)worlds * eyes.Count);
            observed = Take<float>((long)worlds * Observation.Most * 2);
            observationCounts = Take<int>(worlds);

            if (jointActions > 0)
                command = physics.Commander([.. chosen.Select(m => (joints[m.Joint], m.Torque != 0 ? JointControl.Torque : JointControl.Angle, 20.0, (double)m.Most * Reserve))]);
            if (pushes.Length > 0)
                push = physics.Pusher([.. pushes.Select(p =>
                {
                    var unit = new Vector3D(p.Thrust.Direction.X, p.Thrust.Direction.Y, p.Thrust.Direction.Z).Normalized();
                    var at = new Vector3D(p.Thrust.At.X, p.Thrust.At.Y, p.Thrust.At.Z);
                    // 行動の 0 で出す力（middle）と、±1 で足し引きする力。
                    var half = unit * ((p.Most - p.Thrust.Least) / 2.0 * Reserve);
                    var middle = unit * ((p.Most + p.Thrust.Least) / 2.0 * Reserve);
                    PushForce Of(Vector3D d) => p.Thrust.Spin ? new(Vector3D.Zero, d) : new(d, Vector3D.Cross(at, d));
                    var rotor = p.Thrust.Blades is { } r ? new RotorSpec(r.Diameter, r.Ct, r.Cp, r.Advance, Math.Sign(r.Turn), r.Ground, at) : null;
                    return (names.BodyIds[p.Body], p.Action, Of(half), Of(middle), p.Thrust.World, rotor);
                })]);
            // 実際の流体では、始まりのばらつきは使わず、毎回シーンの初めから試す。
            if (!free && !fluid && setup.Variation is { } v)
            {
                var body = this.scene.Bodies[Named(names.Bodies, v.Body, "物")].Id;
                change = this.scene.Changer(body, [.. chosen.Select(m => joints[m.Joint])]);
                changes = Take<float>((long)worlds * (ChangeLayout.Joints + jointActions));
                vary = (v.Joint, v.Lift, v.Speed, v.Turn);
            }
            if (!free && !fluid)
            {
                foreach (var (set, (bodies, x, y)) in setup.Scatters.Index())
                    foreach (var name in bodies)
                        scatters.Add((this.scene.Changer(this.scene.Bodies[Named(names.Bodies, name, "物")].Id, []), set, x, y));
                if (scatters.Count > 0)
                    shifts = Take<float>((long)worlds * ChangeLayout.Joints);
            }
            if (free)
                foreach (var command in Commands)
                    Give(command.Name, command.Default);
            physics.WriteStates(unit.States);
            unit.States.SubView(0, state).CopyTo(unit.First);
            Restart();
            See();
            var counts = observationCounts.GetAsArray();
            // See が無ければ、画像は使わないので描かない。
            if (cameras is not null && featureCounts.GetAsArray().Max() == 0)
            {
                cameras.Dispose();
                (cameras, eyesFor) = (null, null);
            }
            Observations = counts[0];
            if (Observations is 0 or > Observation.Most)
                throw new UserCodeException(Observations == 0 ? "Observe で、方策に見せる値を1つ以上 Add してください" : $"Observe の値は {Observation.Most} 個までです");
            if (eyes.Count > 0 && featureCounts.GetAsArray().Max() > Features.Most)
                throw new UserCodeException($"See で取り出す値は、画像ごとに {Features.Most} 個までです");
            if (varied.Count > 0)
            {
                var groups = observed.SubView((long)worlds * Observation.Most, Observations).GetAsArray().Select(g => (int)g).ToHashSet();
                foreach (var one in varied)
                    if (one.Target.Length > 0 && VariedQuantities.Find(one.Quantity)?.Part == VariedPart.Sensor && !groups.Contains(UserCode.GroupKey(one.Target)))
                        throw new UserCodeException($"ばらつきの対象「{one.Target}」という観測のまとまりがありません。Observe で observation.Group(\"{one.Target}\") と名前を付けてください");
                // 物と関節の性質がかかる所。対象が空なら、動く物すべて（摩擦は接触すべて）か、関節すべて。
                IReadOnlyList<(Guid? Body, Guid? Joint, ScaledProperty Property)> Places(Variation v)
                {
                    switch (v.Quantity)
                    {
                        case VariedQuantities.BodyMass:
                            return v.Target.Length > 0 ? [(names.BodyIds[Named(names.Bodies, v.Target, "物")], null, ScaledProperty.Mass)]
                                : [.. this.scene.Bodies.Select(b => ((Guid?)b.Id, (Guid?)null, ScaledProperty.Mass))];
                        case VariedQuantities.BodyFriction:
                            return [(v.Target.Length > 0 ? names.BodyIds[Named(names.Bodies, v.Target, "物")] : null, null, ScaledProperty.Grip)];
                        default:
                            var property = v.Quantity == VariedQuantities.JointFriction ? ScaledProperty.JointFriction : ScaledProperty.Speed;
                            return v.Target.Length > 0 ? [(null, names.JointIds[Named(names.Joints, v.Target, "関節")], property)]
                                : [.. names.JointIds.Select(j => ((Guid?)null, (Guid?)j, property))];
                    }
                }
                disturbance = new(accelerator, varied, seed, worlds, Observations, Observation.Most, ActionJoints, [.. chosen.Select(m => m.Action)], every, this.scene.TimeStep,
                    Places, physics.Scaler);
                // 性質を引き直すために、初めの試しを始め直す。
                Restart();
            }
        }
        catch
        {
            Dispose();
            throw;
        }
    }

    /// <summary>モーターと力の上限に掛けて登録する倍率（モーターの強さのばらつきの最大）。</summary>
    private readonly double Reserve = 1;

    private static UnitNames Names(Scene scene, SceneBatch batch, IReadOnlyDictionary<Guid, string>? own = null)
    {
        Guid[] bodies = [.. batch.Bodies.Select(b => b.Id)], joints = [.. batch.Joints],
            eyes = [.. scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Camera) is not null).Select(n => n.Id)];
        // 自分の体は、学んだ時の名前で指す。
        string[] Full(Guid[] ids) => [.. ids.Select(id => own?.GetValueOrDefault(id) ?? CodeNames.Full(scene, id))];
        return new(Full(bodies), Full(joints), Full(eyes)) { BodyIds = bodies, JointIds = joints, CameraIds = eyes, Own = own?.Keys.ToHashSet() };
    }

    /// <summary>コードで指せる物、関節、カメラの名前。</summary>
    /// <exception cref="BatchException">まだ同時に動かせない物がある。</exception>
    public static UnitNames NamesOf(Accelerator accelerator, Scene scene, Func<string, Mesh?> mesh)
    {
        using var batch = new SceneBatch(scene, accelerator, mesh, 1);
        return Names(scene, batch);
    }

    /// <summary>
    /// 方策に見せる値の呼び名。値の順。引き継ぐ時は、同じ呼び名の値を対応づける。
    /// 呼び名は、まとまりの番号とその中の順。前の行動は、関節の名前。
    /// </summary>
    public IReadOnlyList<string> ObservationNames()
    {
        var keys = observed.SubView((long)Worlds * Observation.Most, Observations).GetAsArray();
        var seen = new Dictionary<int, int>();
        return [.. keys.Select(key =>
        {
            var group = (int)key;
            var at = seen.GetValueOrDefault(group);
            seen[group] = at + 1;
            return group == Observation.LastActions ? $"@{ActionJoints[at % Actions]}#{at / Actions}" : $"{group}#{at}";
        })];
    }

    /// <summary>力の行動の呼び名。引き継ぐ時は、物の名前と力の向きが同じ行動を対応づける。</summary>
    private static string Deed(string body, Setup.Thrust t) =>
        FormattableString.Invariant($"{body}|{(t.Spin ? "回す" : "押す")}({t.Direction.X:0.###}, {t.Direction.Y:0.###}, {t.Direction.Z:0.###})")
        + (t.At.X != 0 || t.At.Y != 0 || t.At.Z != 0 ? FormattableString.Invariant($"@({t.At.X:0.###}, {t.At.Y:0.###}, {t.At.Z:0.###})") : "")
        + (t.World ? "・世界の向き" : "");

    /// <summary>行動の呼び名の中の、物か関節の名前を置き換える。</summary>
    internal static string Renamed(string action, Func<string, string> name) =>
        action.IndexOf('|') is var at and >= 0 ? name(action[..at]) + action[at..] : name(action);

    /// <summary>1つ目の世界で、今出している力。画面に出す。</summary>
    /// <returns>物、向き（世界の向き、長さは行動の大きさ 0〜1）、物の重心からの作用点（世界の向き）、回す力か。</returns>
    public IReadOnlyList<PushMark> Pushes()
    {
        if (thrusts.Count == 0)
            return [];
        var actions = unit.Actions.SubView(0, Actions).GetAsArray();
        var turns = physics.Poses().ToDictionary(p => p.Id, p => p.Pose.Rotation);
        return [.. thrusts.Select(t =>
        {
            // 始まりからの回転。
            var turn = turns.TryGetValue(t.Body, out var now) ? now * t.Start.Conjugate() : QuaternionD.Identity;
            var direction = new Vector3D(t.Thrust.Direction.X, t.Thrust.Direction.Y, t.Thrust.Direction.Z).Normalized()
                * ((t.Most + t.Thrust.Least + Math.Clamp(actions[t.Action], -1f, 1f) * (t.Most - t.Thrust.Least)) / 2 / Math.Max(Math.Abs(t.Most), Math.Max(Math.Abs(t.Thrust.Least), 1e-6f)));
            var at = new Vector3D(t.Thrust.At.X, t.Thrust.At.Y, t.Thrust.At.Z);
            return new PushMark(t.Body, t.Thrust.World ? direction : turn.Rotate(direction), turn.Rotate(at), t.Thrust.Spin);
        })];
    }

    /// <summary>方策が動かす関節を持つ物。向きの指示の印を、その上に出す。</summary>
    public IEnumerable<Guid?> MovedBodies => ActionBodies;
    private IReadOnlyList<Guid?> ActionBodies = [];
    /// <summary>コードが決めた指示。</summary>
    public IReadOnlyList<CommandSpec> Commands { get; private set; } = [];

    /// <summary>すべての世界に、指示を与える。学習の相手では、次に選び直すまで。</summary>
    public void Give(string name, (float X, float Y, float Z) value)
    {
        var slot = Commands.Select(c => c.Name).ToList().IndexOf(name);
        if (slot < 0)
            return;
        var all = unit.Given.SubView(0, (long)Worlds * Commands.Count * 3).GetAsArray();
        for (var w = 0; w < Worlds; w++)
            (all[(w * Commands.Count + slot) * 3], all[(w * Commands.Count + slot) * 3 + 1], all[(w * Commands.Count + slot) * 3 + 2]) = value;
        unit.Given.SubView(0, all.Length).CopyFromCPU(all);
    }

    /// <summary>1つ目の世界の、指示の今の値。</summary>
    public IReadOnlyList<(float X, float Y, float Z)> Given()
    {
        if (Commands.Count == 0)
            return [];
        var first = unit.Given.SubView(0, (long)Commands.Count * 3).GetAsArray();
        return [.. Commands.Select((_, i) => (first[i * 3], first[i * 3 + 1], first[i * 3 + 2]))];
    }

    public int Worlds => scene.Worlds;
    /// <summary>方策が動かす関節の名前。行動の番号の順。</summary>
    public IReadOnlyList<string> ActionJoints { get; private set; } = [];
    public int Observations { get; }
    /// <summary>評価する側には、見せる値に加えて、状態のすべてを渡す。</summary>
    public int States => Observations + layout.State;
    public int Actions { get; }
    /// <summary>1回の判断の時間 [s]。</summary>
    public double Time => layout.Time;

    public void Dispose()
    {
        cameras?.Dispose();
        disturbance?.Dispose();
        if (!guest)
        {
            physics?.Dispose();
            scene?.Dispose();
        }
        foreach (var buffer in buffers)
            buffer.Dispose();
    }

    /// <summary>動く物はそのままで、明かりなど、見え方だけが変わったシーンに合わせる。</summary>
    public void Relight(Scene next)
    {
        if (eyesFor is null)
            return;
        lit = next;
        cameras!.Dispose();
        cameras = eyesFor();
    }

    /// <summary>すべての世界を、新しい試しの初めに戻す。</summary>
    public void Restart()
    {
        marks.CopyFromCPU(Enumerable.Repeat(1, Worlds).ToArray());
        Renew();
    }

    public void Observe(ArrayView<float> observations, ArrayView<float> states)
    {
        See();
        // 学習の時に評価する側（states）には、ずれの無い値を渡す。
        if (disturbance is { Senses: true } sensors)
        {
            sensors.Sense(observed, unit.Ages);
            join(Worlds * Observations, Observations, Observations, 0, sensors.Seen, default, observations);
        }
        else
            join(Worlds * Observations, Observations, Observation.Most, 0, observed, default, observations);
        join(Worlds * States, Observations, Observation.Most, layout.State, observed, unit.States, states);
    }

    public void Act(ArrayView<float> actions, ArrayView<float> rewards, ArrayView<int> ends)
    {
        if (disturbance is { Acts: true } through)
        {
            // 方策が覚えている「前の行動」は、選んだ行動そのもの。届くまでのずれは、物を動かす側にだけかける。
            unit.Actions.CopyTo(unit.Before);
            actions.SubView(0, Worlds * Actions).CopyTo(unit.Actions);
            through.Remember(unit.Actions, unit.Ages);
            Mark();
            for (var i = 0; i < every; i++)
            {
                through.Send(i, unit.Ages);
                if (command is not null)
                {
                    aim(Worlds * jointActions, new(jointActions, Actions), layout.Bodies * StateLayout.Body, moves, unit.First, through.Sent, goals);
                    through.Weaken(goals);
                    command(goals);
                }
                push?.Invoke(through.Loaded, Actions);
                Tick();
            }
        }
        else
        {
            Apply(actions);
            for (var i = 0; i < every; i++)
                Tick();
        }
        Finish(rewards, ends);
        if (free)
            return;
        ends.SubView(0, Worlds).CopyTo(marks);
        Renew();
    }

    /// <summary>判断の間隔（物の計算の回数）。</summary>
    internal int Every => every;

    /// <summary>行動をモーターへの指示にする。物は進めない。</summary>
    internal void Apply(ArrayView<float> actions)
    {
        if (command is not null)
            aim(Worlds * jointActions, new(jointActions, Actions), layout.Bodies * StateLayout.Body, moves, unit.First, actions, goals);
        Mark();
        unit.Actions.CopyTo(unit.Before);
        actions.SubView(0, Worlds * Actions).CopyTo(unit.Actions);
        command?.Invoke(goals);
        push?.Invoke(unit.Actions, Actions);
    }

    /// <summary>物を1回分進める。共有している世界は、すべて一緒に進む。</summary>
    internal void Tick() => physics.Step();

    /// <summary>今の状態を読む。</summary>
    internal void Sense() => physics.WriteStates(unit.States);

    /// <summary>判断の間隔が終わった。状態を読み、報酬と打ち切りを調べる。</summary>
    internal void Finish(ArrayView<float> rewards, ArrayView<int> ends)
    {
        Sense();
        // 採点に使う速度は、判断の区切りの間の平均にする。区切りの瞬間の値だけを数えると、区切りに合わせた小刻みな動きが、
        // 実際の進みより大きく採点される。観測（次の Observe）は、今の瞬間の値のまま。
        // 学んだ動きで動かすだけの時（free）は採点しないので、求めない。
        var scored = unit;
        if (!free)
        {
            average(Worlds * layout.Bodies, layout.Bodies, layout.State, layout.Time, started, unit.States, judged);
            scored.States = judged;
        }
        code.Judge(Worlds, scored, new() { Rewards = rewards, Ends = ends, LastSteps = lastSteps });
    }

    /// <summary>判断の区切りの始まりの状態を残す。</summary>
    private void Mark()
    {
        if (!free)
            unit.States.SubView(0, started.Length).CopyTo(started);
    }

    internal void KeepTally() => physics.KeepTally();

    /// <summary>1つ目の世界の、確かめに使う今の状態。</summary>
    internal WorldView View() => new(Poses().ToImmutableDictionary(p => p.Id, p => p.Pose), physics.Reports().ToImmutableDictionary(r => r.Id, r => r.Report), new WorldReport(0, 0, 0, 0, 0, 0, 0));

    /// <summary>1つ目の世界の、今の様子。画面に出す。</summary>
    public IEnumerable<(Guid Id, Pose Pose)> Poses() => physics.Poses();

    /// <summary>流体の物があるユニットか。ある時は、たくさんの世界では水を式で表す。</summary>
    public bool Wet => scene.Underwater is not null;

    /// <summary>1つ目の世界の、動く物の中心の平均と、1つ目の動く物の向き。2つの計算の違いを比べる時に使う。</summary>
    public (Vector3D Center, QuaternionD Turn) Posture()
    {
        var states = unit.States.SubView(0, (long)scene.Bodies.Count * StateLayout.Body).GetAsArray();
        var count = scene.Bodies.Count;
        var (center, turn) = (Vector3D.Zero, QuaternionD.Identity);
        for (var b = 0; b < count; b++)
        {
            var at = b * StateLayout.Body;
            center += new Vector3D(states[at], states[at + 1], states[at + 2]) * (1.0 / count);
            if (b == 0)
                turn = new QuaternionD(states[at + StateLayout.Turn], states[at + StateLayout.Turn + 1], states[at + StateLayout.Turn + 2], states[at + StateLayout.Turn + 3]).Normalized();
        }
        return (center, turn);
    }

    /// <summary>1つ目の世界の、観測と、画像から取り出した値。</summary>
    public (float[] Observations, float[][] Features) Look()
    {
        See();
        var seen = observed.SubView(0, Observations).GetAsArray();
        if (cameras is null)
            return (seen, []);
        var all = unit.Seen.SubView(0, (long)layout.Cameras * Features.Most).GetAsArray();
        var counts = featureCounts.SubView(0, layout.Cameras).GetAsArray();
        return (seen, [.. counts.Select((n, i) => all.Skip(i * Features.Most).Take(n).ToArray())]);
    }

    private void See()
    {
        if (cameras is not null)
        {
            physics.WritePoses(poses);
            cameras.Render(poses.Cast<BodyPose>(), color, depths);
            code.Image(Worlds * layout.Cameras, new() { Color = color, Depths = depths, To = unit.Seen, Counts = featureCounts, Width = imageSize, Height = imageSize, Cameras = layout.Cameras });
        }
        code.Observe(Worlds, unit, observed, observationCounts);
    }

    private void Renew()
    {
        physics.Reset(marks);
        var about = new Restarts { Actions = unit.Layout.Actions, Joints = jointActions, Seed = (uint)seed, Time = restarts++, Joint = vary.Joint, Lift = vary.Lift, Speed = vary.Speed, Turn = vary.Turn, Vary = change is null ? 0 : 1 };
        renew(Worlds, about, marks, unit.Ages, unit.Actions, change is null ? unit.Before : changes);
        disturbance?.Redraw(marks, unit.Ages);
        change?.Invoke(marks, changes);
        foreach (var (move, set, x, y) in scatters)
        {
            // 同じ組の物は、同じ乱数を使うので、並びが保たれる。
            strew(Worlds, Randomness.Mix((uint)seed, (uint)set, 0x5CA7), restarts, ChangeLayout.Joints, x, y, shifts);
            move(marks, shifts);
        }
        scene.Settle();
        physics.WriteStates(unit.States);
        // 試しを始めた世界と、選び直す時が来た世界の指示を選ぶ。
        draw?.Invoke(Worlds * Commands.Count, new() { Count = Commands.Count, Period = period, Seed = Randomness.Mix((uint)seed, 0xC0DE, 1) }, unit.Ages, ranges, unit.Given);
    }

    // ---- カーネル ----

    /// <summary>物の速度と関節の速さを、区切りの間に進んだ量 ÷ 時間に置き換えた状態を作る。</summary>
    private static void AverageKernel(Index1D index, int bodies, int state, float time, ArrayView<float> started, ArrayView<float> states, ArrayView<float> to)
    {
        int world = index / bodies, body = index % bodies;
        long from = (long)world * state;
        // 世界の最初の物が、関節などの残りの値も写し、関節の速さも区切りの間の平均にする。
        if (body == 0)
        {
            for (var i = bodies * StateLayout.Body; i < state; i++)
                to[from + i] = states[from + i];
            for (var i = bodies * StateLayout.Body; i + StateLayout.Joint < state; i += StateLayout.Joint)
            {
                var moved = states[from + i] - started[from + i];
                // 置き直された関節は、動いた量が速さにならないので、今の値のままにする。
                var reach = 2 * XMath.Max(XMath.Abs(started[from + i + StateLayout.Rate]), XMath.Abs(states[from + i + StateLayout.Rate])) * time + 0.05f;
                if (XMath.Abs(moved) <= reach)
                    to[from + i + StateLayout.Rate] = moved / time;
            }
        }
        var at = from + body * StateLayout.Body;
        for (var i = 0; i < StateLayout.Body; i++)
            to[at + i] = states[at + i];
        float x = states[at] - started[at], y = states[at + 1] - started[at + 1], z = states[at + 2] - started[at + 2];
        var v = at + StateLayout.Velocity;
        float fastest = XMath.Max(
            started[v] * started[v] + started[v + 1] * started[v + 1] + started[v + 2] * started[v + 2],
            states[v] * states[v] + states[v + 1] * states[v + 1] + states[v + 2] * states[v + 2]);
        // 条件の動きで置き直された物は、進んだ距離が速度にならないので、今の値のままにする。
        var most = 2 * XMath.Sqrt(fastest) * time + 0.02f;
        if (x * x + y * y + z * z > most * most)
            return;
        to[v] = x / time;
        to[v + 1] = y / time;
        to[v + 2] = z / time;
    }

    private static void AimKernel(Index1D index, Counts n, int jointsAt, ArrayView<Move> moves, ArrayView<float> first, ArrayView<float> chosen, ArrayView<JointGoal> goals)
    {
        var m = moves[index % n.Joints];
        var action = XMath.Clamp(chosen[index / n.Joints * n.Actions + m.Action], -1f, 1f);
        if (m.Torque != 0)
            goals[index] = new() { Torque = action * m.Reach };
        else
            goals[index] = new() { Angle = first[jointsAt + m.Joint * StateLayout.Joint] + action * m.Reach, Torque = m.Most };
    }

    private static void RenewKernel(Index1D world, Restarts r, ArrayView<int> marks, ArrayView<int> ages, ArrayView<float> actions, ArrayView<float> changes)
    {
        if (marks[world] == 0)
            return;
        ages[world * 2] = 0;
        ages[world * 2 + 1]++;
        for (var i = 0; i < r.Actions; i++)
            actions[world * r.Actions + i] = 0;
        if (r.Vary == 0)
            return;
        var size = ChangeLayout.Joints + r.Joints;
        var seed = Randomness.Mix(r.Seed, (uint)(int)world, r.Time);
        for (var i = 0; i < size; i++)
        {
            var one = Randomness.Uniform(Randomness.Mix(seed, (uint)i, 2));
            var both = 2 * one - 1;
            changes[world * size + i] = i == ChangeLayout.Lift ? one * r.Lift
                : i >= ChangeLayout.Joints ? both * r.Joint
                : i == ChangeLayout.Turn ? both * r.Turn
                : i < ChangeLayout.Velocity + 2 ? both * r.Speed : 0;
        }
    }

    private static void DrawKernel(Index1D index, Draws d, ArrayView<int> ages, ArrayView<float> ranges, ArrayView<float> to)
    {
        int world = index / d.Count, command = index % d.Count, age = ages[world * 2];
        if (age != 0 && (d.Period == 0 || age % d.Period != 0))
            return;
        var at = Randomness.Mix(Randomness.Mix(d.Seed, (uint)world, (uint)ages[world * 2 + 1]), (uint)command, (uint)age);
        for (var i = 0; i < 3; i++)
        {
            float low = ranges[command * 6 + i], high = ranges[command * 6 + 3 + i];
            to[index * 3 + i] = low + Randomness.Uniform(Randomness.Mix(at, (uint)i, 7)) * (high - low);
        }
    }

    private static void StrewKernel(Index1D world, uint seed, uint time, int size, float x, float y, ArrayView<float> changes)
    {
        var at = Randomness.Mix(seed, (uint)(int)world, time);
        for (var i = 0; i < size; i++)
            changes[world * size + i] = 0;
        changes[world * size + ChangeLayout.Shift] = (2 * Randomness.Uniform(Randomness.Mix(at, 0, 2)) - 1) * x;
        changes[world * size + ChangeLayout.Shift + 1] = (2 * Randomness.Uniform(Randomness.Mix(at, 1, 2)) - 1) * y;
    }

    /// <summary>世界ごとに、見せる値と、状態を並べる。</summary>
    private static void JoinKernel(Index1D index, int seen, int stride, int state, ArrayView<float> observed, ArrayView<float> states, ArrayView<float> to)
    {
        int width = seen + state, world = index / width, i = index % width;
        to[index] = i < seen ? observed[world * stride + i] : states[world * state + i - seen];
    }

    public struct Move
    {
        public int Joint, Action, Torque;
        public float Reach, Most;
    }

    public struct Counts(int joints, int actions)
    {
        public int Joints = joints, Actions = actions;
    }

    public struct Draws
    {
        public int Count, Period;
        public uint Seed;
    }

    public struct Restarts
    {
        public int Actions, Joints, Vary;
        public uint Seed, Time;
        public float Joint, Lift, Speed, Turn;
    }
}
