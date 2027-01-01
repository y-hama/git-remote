using System.Diagnostics;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics;
using UniPhys.Rendering;

namespace UniPhys.Learning;

/// <summary>学習の進み具合。</summary>
/// <param name="Rounds">学習した回数。</param>
/// <param name="Reward">最後の回の、1回の判断で得た報酬の平均。</param>
/// <param name="Ratio">1つの世界の実時間比。</param>
public sealed record LearningProgress(long Rounds = 0, double Reward = 0, double Ratio = 0, string Error = "");

/// <summary>
/// 学習世界を裏で回し続ける。見ている間は、別の1つの世界（実行世界）を実時間で動かし、最新の方策を写して使う。
/// </summary>
public sealed class LearningRun : IDisposable
{
    private readonly CancellationTokenSource stop = new();
    private readonly Accelerator training, showing;
    private readonly UserWorld world, shown;
    private readonly ITrainer trainer, follower;
    private readonly Thread learning, acting;
    private readonly ManualResetEventSlim watched = new();
    private readonly Scene unit;
    private readonly LearningSetup setup;
    private volatile Latest? latest;
    private volatile Scene? placed;
    private volatile LearningProgress progress = new();

    private sealed record Latest(float[] Weights, float[] Statistics, long Round);

    /// <param name="moved">実行世界が動くたびに呼ぶ。</param>
    /// <param name="from">引き継いで学習を始める、前の段階の学習結果。無ければ初めから学ぶ。</param>
    /// <exception cref="UserCodeException">コードをコンパイルできないか、設定が正しくないか、引き継ぐ学習結果と合わない。</exception>
    /// <exception cref="UniPhys.Physics.Continuum.BatchException">まだ同時に動かせない物がある。</exception>
    public LearningRun(ComputeDevices devices, LearningSetup setup, Func<string, MeshBvh?> meshes, Action moved, string? records = null, int recordEvery = RecordEvery, LearnedPolicy? from = null, long limit = long.MaxValue)
    {
        (folder, this.records) = (records, records is null ? null : new(records));
        this.recordEvery = Math.Max(1, recordEvery);
        (this.setup, unit, Units) = (setup, setup.Unit, setup.Properties.Fluid ? 1 : setup.Properties.Units);
        var p = setup.Properties;
        try
        {
            training = devices.CreateAccelerator(DeviceRole.Physics);
            showing = devices.CreateCpuAccelerator();
            world = new(training, unit, setup.Code, p, meshes, f => meshes(f)?.Mesh, Units, fluid: p.Fluid, variations: setup.Variations);
            if (p.Fluid && !world.Wet)
                throw new UserCodeException("「流体で学ぶ」は、流体の物があるユニットでだけ使えます");
            // 実際の流体は世界が1つなので、1回に長めに経験を集め、ゆっくり変える（PPO の時）。
            trainer = p.Fluid && p.Method == LearningMethods.Ppo
                ? new PpoTrainer(training, world, new(Seed: p.Seed, Steps: FluidSteps, Rate: 3e-4))
                : p.Fluid
                ? new SacTrainer(training, world, new(Seed: p.Seed, Steps: FluidSteps, Start: 512))
                : Trainers.Create(training, world, p.Method, p.Seed);
            shown = new(showing, unit, setup.Code, p, meshes, f => meshes(f)?.Mesh, 1);
            follower = Trainers.Follower(showing, shown, p.Method, p.Seed);
            Commands.Offer(shown.Commands.Select(c => ("", c)));
            // 引き継ぐ学習結果を指定しなければ、動かす体が持つ、学んだ動きから始める。
            Func<string, string>? trained = null;
            if (from is null && Skills.Inherit(showing, unit, setup.Code, f => meshes(f)?.Mesh) is { } own)
                (from, trained, Inherited) = (own.Policy, own.Trained, own.Title);
            if (from is not null)
            {
                if (trained is not null && from.Setup.Properties.Method != p.Method)
                    throw new UserCodeException($"体が持つ「{Inherited}」は {LearningMethods.Title(from.Setup.Properties.Method)} で学んだ動きです。手法を合わせるか、体の「学んだ動きを外す」を選んでから、学習してください");
                Transfer.Continue(trainer, world, showing, from, meshes, p.Method, trained);
                var (weights, statistics) = trainer.Export();
                latest = new(weights, statistics, 0);
            }
        }
        catch
        {
            Release();
            throw;
        }
        this.limit = limit;
        learning = new(() => Guard(() => Learn(p.Speed, trainer.Steps))) { IsBackground = true, Name = "Learning", Priority = ThreadPriority.BelowNormal };
        acting = new(() => Guard(() => Act(moved))) { IsBackground = true, Name = "LearnedWorld" };
        learning.Start();
        acting.Start();
    }

    /// <summary>何回学習するごとに、学習結果を記録するか。</summary>
    public const int RecordEvery = 10;

    private readonly LearningRecords? records;
    private readonly string? folder;
    private readonly int recordEvery;
    private readonly long limit;
    private double rewards;
    private int unrecorded;
    private long rounds;
    private volatile bool recorded;

    public int Units { get; }
    /// <summary>進捗表示の体に、人が与える指示。</summary>
    public CommandBoard Commands { get; } = new();
    /// <summary>体が持つ学んだ動きから学習を始めた時の、その説明。</summary>
    public string Inherited { get; } = "";
    /// <summary>決めた回数の学習を終えたか。</summary>
    public bool Finished => progress.Rounds >= limit;
    /// <summary>流体で学ぶ時に、1回の学習で集める判断の数。</summary>
    private const int FluidSteps = 64;
    /// <summary>学習する世界の水を、式で表しているか。</summary>
    public bool FormulaWater => world.Wet && !setup.Properties.Fluid;
    /// <summary>学習結果を記録したか。</summary>
    public bool Recorded => recorded;
    /// <summary>今までに学習した結果。まだ1回も学習していなければ null。</summary>
    public LearnedPolicy? Result => latest is { } l ? new(setup, l.Weights, l.Statistics) { Round = l.Round } : null;
    public LearningProgress Progress => progress;

    /// <summary>実行世界を動かすか。</summary>
    public bool Watching
    {
        get => watched.IsSet;
        set
        {
            if (value)
                watched.Set();
            else
            {
                watched.Reset();
                placed = null;
            }
        }
    }

    /// <summary>実行世界の今のシーン。見ていない時は null。</summary>
    public Scene? Placed => watched.IsSet ? placed : null;

    public void Dispose()
    {
        stop.Cancel();
        learning.Join();
        acting.Join();
        // 止める時に、まだ記録していない分を残す。
        Guard(Record);
        Release();
    }

    private void Release()
    {
        follower?.Dispose();
        trainer?.Dispose();
        shown?.Dispose();
        world?.Dispose();
        showing?.Dispose();
        training?.Dispose();
    }

    private void Guard(Action loop)
    {
        try
        {
            loop();
        }
        catch (OperationCanceledException) when (stop.IsCancellationRequested)
        {
        }
        catch (Exception e)
        {
            progress = progress with { Error = e.Message };
        }
    }

    private void Learn(double speed, int steps)
    {
        var clock = Stopwatch.StartNew();
        while (!stop.IsCancellationRequested && trainer.Round < limit)
        {
            clock.Restart();
            trainer.Learn();
            var read = trainer.Read();
            var (weights, statistics) = trainer.Export();
            latest = new(weights, statistics, rounds = trainer.Round);
            rewards += read.Reward;
            if (folder is not null)
                LearningComparison.Append(folder, new(rounds, read.Reward, read.Ended));
            if (++unrecorded >= recordEvery)
                Record();
            var simulated = steps * world.Time;
            if (speed > 0)
                stop.Token.WaitHandle.WaitOne(TimeSpan.FromSeconds(Math.Max(0, simulated / speed - clock.Elapsed.TotalSeconds)));
            progress = progress with { Rounds = trainer.Round, Reward = read.Reward, Ratio = simulated / clock.Elapsed.TotalSeconds };
        }
    }

    private void Record()
    {
        if (records is null || unrecorded == 0 || Result is not { } result)
            return;
        records.Add(result, rounds, rewards / unrecorded);
        (rewards, unrecorded, recorded) = (0, 0, true);
    }

    private void Act(Action moved)
    {
        using var observed = showing.AllocateZeroed<float>(shown.Observations);
        using var states = showing.AllocateZeroed<float>(shown.States);
        using var actions = showing.AllocateZeroed<float>(shown.Actions);
        using var rewards = showing.AllocateZeroed<float>(1);
        using var ends = showing.AllocateZeroed<int>(1);
        Latest? used = null;
        var clock = Stopwatch.StartNew();
        var due = 0.0;
        while (!stop.IsCancellationRequested)
        {
            if (!watched.IsSet)
            {
                watched.Wait(stop.Token);
                shown.Restart();
                due = clock.Elapsed.TotalSeconds;
            }
            if (latest is { } now && now != used)
                follower.Import(((used = now).Weights, now.Statistics));
            Commands.Apply(shown, "");
            shown.Observe(observed.View, states.View);
            follower.Decide(observed.View, actions.View, 1);
            shown.Act(actions.View, rewards.View, ends.View);
            showing.Synchronize();
            placed = Placement.Of(unit, shown.Poses(), shown.Commands.Zip(shown.Given(), (spec, value) => (spec, value, shown.MovedBodies.FirstOrDefault())), shown.Pushes());
            moved();
            due = Math.Max(due + shown.Time, clock.Elapsed.TotalSeconds - 0.25);
            stop.Token.WaitHandle.WaitOne(TimeSpan.FromSeconds(Math.Max(0, due - clock.Elapsed.TotalSeconds)));
        }
    }

}

public static class Placement
{
    /// <summary>物体と「一体」グループを、今の位置と向きに置いたシーン。指示があれば、印を足す。印は画面に出すだけで、学習や方策の目には入らない。</summary>
    public static Scene Of(Scene unit, IEnumerable<(Guid Id, Pose Pose)> poses,
        IEnumerable<(CommandSpec Spec, (float X, float Y, float Z) Value, Guid? Body)>? commands = null,
        IEnumerable<PushMark>? pushes = null, Func<string, Mesh?>? meshes = null)
    {
        var nodes = unit.Nodes.ToBuilder();
        foreach (var (id, pose) in poses)
        {
            var node = unit.Nodes[id];
            nodes[id] = node with { Pose = node.Parent is { } parent ? unit.WorldPose(parent).Inverse() * pose : pose };
        }
        var placed = unit with { Nodes = nodes.ToImmutable() };
        foreach (var (spec, value, body) in commands ?? [])
        {
            // 場所は球。向きは、指示を受ける体の上に出す矢印（棒と先の球）。数の指示は、画面の欄にだけ出る。
            if (spec.Kind == CommandKind.Point)
                placed = Mark(placed, "sphere", new(value.X, value.Y, value.Z), QuaternionD.Identity, 0.09, 0);
            else if (spec.Kind == CommandKind.Direction && body is { } id && placed.Nodes.ContainsKey(id))
            {
                var along = new Vector3D(Math.Cos(value.X), Math.Sin(value.X), 0);
                var from = placed.WorldPose(id).Position + new Vector3D(0, 0, 0.45);
                var turn = QuaternionD.FromAxisAngle(Vector3D.Cross(Vector3D.UnitZ, along), Math.PI / 2);
                placed = Mark(placed, "cylinder", from + along * 0.3, turn, 0.035, 0.6);
                placed = Mark(placed, "sphere", from + along * 0.64, QuaternionD.Identity, 0.09, 0);
            }
        }
        foreach (var push in pushes ?? [])
        {
            var strength = push.Strength.Length;
            if (strength < 0.05 || !placed.Nodes.ContainsKey(push.Body))
                continue;
            // 力の矢印は、物の外から力の向きへ伸びる。長さは行動の大きさ。回す力は、軸の矢印を物の上に出す。
            var along = push.Strength * (1 / strength);
            var (middle, radius) = Around(placed, push.Body, meshes);
            var length = 0.45 * strength;
            var from = push.Spin ? middle + Vector3D.UnitZ * (radius + 0.08) : middle + push.At + along * radius;
            var color = push.Spin ? new Vector3D(1, 0.25, 0.8) : new Vector3D(0.1, 0.85, 1);
            var turn = Vector3D.Cross(Vector3D.UnitZ, along) is { Length: > 1e-6 } axis
                ? QuaternionD.FromAxisAngle(axis, Math.Acos(Math.Clamp(along.Z, -1, 1)))
                : along.Z > 0 ? QuaternionD.Identity : QuaternionD.FromAxisAngle(Vector3D.UnitX, Math.PI);
            placed = Mark(placed, "cylinder", from + along * (length / 2), turn, 0.022, length, color);
            placed = Mark(placed, "cone", from + along * (length + 0.06), turn, 0.06, 0.12, color);
        }
        return placed;
    }

    /// <summary>物か「一体」グループを囲む箱の中心と、外へ出るまでのおおよその距離。</summary>
    private static (Vector3D Middle, double Radius) Around(Scene scene, Guid id, Func<string, Mesh?>? meshes)
    {
        var shapes = scene.Subtree(id).OfType<SceneObject>().Select(o => BodyShape.Of(o, scene.WorldPose(o.Id), meshes ?? (_ => null))).OfType<BodyShape>().ToList();
        if (shapes.Count == 0)
            return (scene.WorldPose(id).Position, 0.1);
        var (low, high) = (shapes[0].Min, shapes[0].Max);
        foreach (var s in shapes)
            (low, high) = (new(Math.Min(low.X, s.Min.X), Math.Min(low.Y, s.Min.Y), Math.Min(low.Z, s.Min.Z)), new(Math.Max(high.X, s.Max.X), Math.Max(high.Y, s.Max.Y), Math.Max(high.Z, s.Max.Z)));
        var size = high - low;
        return ((low + high) * 0.5, Math.Max(size.X, Math.Max(size.Y, size.Z)) / 2);
    }

    private static Scene Mark(Scene scene, string kind, Vector3D at, QuaternionD turn, double radius, double height, Vector3D? color = null)
    {
        static Trait Make(string key) => SchemaCatalog.Find(key)!.CreateDefault();
        var shape = Make(TraitKeys.Shape).With("kind", new PropertyValue.Text(kind)).With("radius", new PropertyValue.Real(radius));
        if (height > 0)
            shape = shape.With("height", new PropertyValue.Real(height));
        var mark = new SceneObject(Guid.NewGuid(), "")
        {
            Pose = new(at, turn),
            Traits = [shape, Make(TraitKeys.Appearance).With("material", new PropertyValue.Text("veil")).With("color", new PropertyValue.Vector(color ?? new(1, 0.55, 0.1)))],
        };
        return scene with { Nodes = scene.Nodes.Add(mark.Id, mark), Roots = scene.Roots.Add(mark.Id) };
    }
}
