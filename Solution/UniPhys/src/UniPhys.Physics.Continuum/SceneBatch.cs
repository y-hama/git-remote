using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つのシーンを写した世界を、たくさん同時に動かす。操作は世界ごとに変えられる。</summary>
public sealed class SceneBatch : IDisposable
{
    /// <summary>これより強い、物体どうしの引力による加速度 [m/s²] があるシーンは、引力を省けないので扱わない。</summary>
    internal const double Pull = 1e-6;

    private readonly RigidBatch<float, Fp32> solver;
    private readonly (SceneObject Node, int Joint)[] joints;
    private readonly (Guid Id, Pose Pose, int Body)[] movers;
    /// <summary>物体ごとの、ID、質量、「一体」グループの初めの物か。</summary>
    private readonly (Guid Id, double Mass, bool First)[] reported;
    private readonly Action<ArrayView<float>> writePoses;
    private readonly Action<ArrayView<float>> writeStates;
    private readonly Controls[] wanted, acting;

    /// <param name="contacts">1つの世界で同時に触れる点の数の上限。0 なら、物の数から決める。</param>
    /// <exception cref="BatchException">まだ同時に動かせない物がある。</exception>
    /// <exception cref="WorldException">つなげない物を指す関節がある。</exception>
    public SceneBatch(Scene scene, Accelerator accelerator, Func<string, Mesh?> meshes, int worlds, int contacts = 0, bool together = false, int groupSize = -1, int rounds = 0)
    {
        var water = Water(scene, meshes);
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            if (node.Trait(TraitKeys.Dynamics) is { } dynamics && dynamics.Text("model") is not ("rigid" or "fixed" or "fluid"))
                throw new BatchException($"「{node.Name}」の「変形」を「剛体」にしてください。同時に動かせるのは、まだ剛体だけです");
            if (SceneMagnets.Is(node) || node.Trait(TraitKeys.Gas) is not null || node.Trait(TraitKeys.Heat) is not null)
                throw new BatchException($"「{node.Name}」にある、磁石、気体、温度の計算は、まだ同時に動かせません");
        }
        var items = scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Dynamics)?.Text("model") != "fluid").Select(n => SceneWorld.Read(scene, n, meshes)).OfType<SceneWorld.Item>().ToArray();
        var keys = items.Select(i => i.Group ?? i.Node.Id).ToList();
        var links = SceneJoints.Read(scene, [.. items.Select(i => (i.Node.Id, i.Group))]);
        List<ContinuumBody> list = [.. items.Select(i => i.Body)];
        CheckPull([.. list], [.. keys.Select(k => keys.IndexOf(k))]);
        var rules = SceneRules.Read(scene, [.. items.Select(i => i.Node.Id)], keys, list, timed: true);
        ContinuumBody[] bodies = [.. list];
        var order = keys.Distinct().ToList();
        int[] group = [.. keys.Select(k => order.IndexOf(k))];
        solver = new(accelerator, worlds, bodies, group, scene.Gravity, [.. links.Select(l => l.Joint)], contacts, together: together, groupSize: groupSize, rounds: rounds, water: water, rules: rules, medium: scene.Medium);
        solver.Settle();
        Underwater = water;
        joints = [.. links.Select((l, i) => (l.Node, i))];
        reported = [.. items.Select((item, i) => (item.Node.Id, RigidGeometry.Of(item.Body, 1).Mass, keys.IndexOf(keys[i]) == i))];
        movers = [.. order.Select(id => (id, scene.WorldPose(id), keys.IndexOf(id)))];
        var moving = movers.Where(m => !Enumerable.Range(0, bodies.Length).Any(i => keys[i] == m.Id && bodies[i].Fixed)).ToArray();
        Bodies = [.. moving.Select(m => (m.Id, new Pose(solver.Center(m.Body), QuaternionD.Identity)))];
        writePoses = moving.Length == 0 ? _ => { } : solver.PoseWriter([.. moving.Select(m => m.Body)]);
        Joints = [.. joints.Select(j => j.Node.Id)];
        writeStates = solver.StateWriter([.. moving.Select(m => m.Body)], [.. joints.Select(j => j.Joint)]);
        (wanted, acting) = (new Controls[worlds], new Controls[worlds]);
    }

    /// <summary>流体の物があるシーンで使う、式の水。無ければ null。</summary>
    public BatchWater? Underwater { get; }

    /// <summary>流体の物を囲む直方体を、式の水にする。実際の流体の計算と違い、水は動かない。</summary>
    private static BatchWater? Water(Scene scene, Func<string, Mesh?> meshes)
    {
        var liquids = scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Dynamics)?.Text("model") == "fluid").ToList();
        if (liquids.Count == 0)
            return null;
        if (liquids.Count > 1)
            throw new BatchException($"「{liquids[1].Name}」を計算できません。流体は、1つのシーンに1つだけ置けます");
        var shape = BodyShape.Of(liquids[0], scene.WorldPose(liquids[0].Id), meshes) ?? throw new BatchException($"「{liquids[0].Name}」には「形状」が必要です");
        return new(shape.Min, shape.Max, liquids[0].Trait(TraitKeys.Dynamics)!.Real("density"));
    }

    public int Worlds => solver.Worlds;
    public long BytesPerWorld => solver.BytesPerWorld;
    /// <summary>1つの世界で同時に触れる点の数の上限。</summary>
    public int ContactLimit => solver.ContactLimit;
    public double TimeStep => SimulationSession.IdleTimeStep;

    public void Dispose() => solver.Dispose();

    /// <summary>関節に伝える操作を変える。シーンを画面で動かす時と同じく、少しずつ効く。</summary>
    public void Operate(int world, Controls controls) => wanted[world] = controls;

    /// <summary>すべての世界を時刻0に戻し、操作も離す。</summary>
    public void Restart()
    {
        for (var w = 0; w < Worlds; w++)
        {
            solver.Reset(w);
            (wanted[w], acting[w]) = (default, default);
        }
        solver.Settle();
    }

    /// <inheritdoc cref="RigidBatch{T, TReal}.Tally"/>
    public (int SubSteps, int Bounces, int Sweeps) Tally(int world) => solver.Tally(world);
    public (long Unsettled, double Worst, long Cut) Unfinished(int world) => solver.Unfinished(world);

    /// <summary>すべての世界を1ステップ進める。GPU では、終わるのを待たない。</summary>
    public void Step()
    {
        for (var w = 0; w < Worlds; w++)
        {
            if (acting[w] == wanted[w])
                continue;
            acting[w] = SceneWorld.Follow(acting[w], wanted[w], TimeStep);
            foreach (var (node, joint) in joints)
                solver.SetMotor(w, joint, SceneJoints.Motor(node.Trait(TraitKeys.Joint)!, acting[w]), SceneJoints.Brake(node.Trait(TraitKeys.Joint)!, acting[w]));
        }
        solver.Step(TimeStep);
    }

    /// <summary>動く物の ID と、WritePoses が書く座標系の、時刻0での姿勢（重心の位置。回転は無い）。</summary>
    public IReadOnlyList<(Guid Id, Pose Start)> Bodies { get; }

    /// <summary>Bodies の順の今の姿勢を、[世界][物] の順に float 7個ずつ、デバイスのメモリに書く。終わるのを待たない。</summary>
    public void WritePoses(ArrayView<float> to) => writePoses(to);

    /// <summary>関節の ID。WriteStates が書く順。</summary>
    public IReadOnlyList<Guid> Joints { get; }

    /// <summary>世界ごとに、Bodies と Joints の順の状態を、StateLayout の並びで書く。終わるのを待たない。</summary>
    public void WriteStates(ArrayView<float> to) => writeStates(to);

    /// <summary>印の付いた世界で、物 body とつながった物すべての、姿勢と動きを変えるもの。[世界] ごとに ChangeLayout の並び（関節は joints の順）で渡す。</summary>
    public Action<ArrayView<int>, ArrayView<float>> Changer(Guid body, IReadOnlyList<Guid> joints) =>
        solver.Changer(movers.First(m => m.Id == body).Body, [.. joints.Select(id => this.joints.First(j => j.Node.Id == id).Joint)]);

    /// <summary>印（0 以外）の付いた世界を、時刻0に戻す。終わるのを待たない。</summary>
    public void Reset(ArrayView<int> marked) => solver.Reset(marked);

    /// <summary>関節ごとの行動を、モーターへの指示にするもの。Operate と同じ関節には使わないこと。</summary>
    public Action<ArrayView<JointGoal>> Commander(IReadOnlyList<(Guid Joint, JointControl Control, double Fastest, double Most)> goals) =>
        solver.Commander([.. goals.Select(g => (joints.First(j => j.Node.Id == g.Joint).Joint, g.Control, g.Fastest, g.Most))]);

    /// <summary>行動を、物体や「一体」グループに加える力の指示にするもの。<see cref="RigidBatch{T, TReal}.Pusher"/> を参照。</summary>
    public Action<ArrayView<float>, int> Pusher(IReadOnlyList<(Guid Body, int Action, PushForce Swing, PushForce Middle, bool World, RotorSpec? Rotor)> pushes) =>
        solver.Pusher([.. pushes.Select(p => (movers.First(m => m.Id == p.Body).Body, p.Action, p.Swing, p.Middle, p.World, p.Rotor))]);

    /// <summary>印の付いた世界の性質を変えるもの。<see cref="RigidBatch{T, TReal}.Scaler"/> を参照。物と関節は ID で指し、物が null の Grip は全体。</summary>
    public Action<ArrayView<int>, ArrayView<float>> Scaler(IReadOnlyList<(Guid? Body, Guid? Joint, ScaledProperty Property)> slots) =>
        solver.Scaler([.. slots.Select(s => (s.Body is { } body ? movers.First(m => m.Id == body).Body : -1,
            s.Joint is { } joint ? joints.First(j => j.Node.Id == joint).Joint : -1, s.Property))]);

    /// <summary>世界を戻したり、物を置き直したりした後に、条件で現れる・動く物を合わせる。</summary>
    public void Settle() => solver.Settle();

    /// <summary>頼んだ計算がすべて終わるまで待つ。</summary>
    public void Wait() => solver.Wait();

    /// <summary>速さの内訳を測る時だけ使う。1 は姿勢と質量の行列まで、2 は触れる点を探すまでで止める。0 で普通に戻る。</summary>
    public int Stage { set => solver.Stage = value; }

    /// <summary>固定した物から受けた力の積み上げを数え始める。確かめ（床の支える力、摩擦、滑り）に使う。</summary>
    public void KeepTally() => solver.KeepTally();

    /// <summary>
    /// 物体ごとの今の速度、質量と、固定した物から受けた力積の積み上げ（KeepTally の後だけ）。
    /// 「一体」グループの力積は、初めの物だけが持つ（二重に数えないため）。
    /// </summary>
    public IEnumerable<(Guid Id, BodyReport Report)> Reports(int world) => reported.Select((b, i) =>
    {
        var (velocity, angular) = solver.Speed(world, i);
        return (b.Id, new BodyReport(velocity, angular, b.Mass, 0, 0) { Ground = b.First ? solver.Tally(world, i) : default });
    });

    /// <summary>物体と「一体」グループの、今の位置と向き。</summary>
    public IEnumerable<(Guid Id, Pose Pose)> Poses(int world) => movers.Select(m => (m.Id, solver.Placement(world, m.Body) * m.Pose));

    /// <summary>関節の、今の角度か距離。</summary>
    public double Joint(int world, Guid id) => solver.JointAt(world, joints.First(j => j.Node.Id == id).Joint).Value;

    /// <summary>計算を止めた世界の理由をまとめたもの。</summary>
    public BatchFailure Failure => Enumerable.Range(0, Worlds).Aggregate(BatchFailure.None, (all, w) => all | solver.Failure(w));
    /// <summary>今までに、1つの世界で同時に触れた点の数の最大。</summary>
    public int MostContacts => Enumerable.Range(0, Worlds).Max(solver.MostContacts);
    /// <summary>今までの衝突で、ばねの計算を繰り返した回数の最大。</summary>
    public int MostBounces => Enumerable.Range(0, Worlds).Max(solver.MostBounces);

    /// <summary>動けるまとまりどうしの引力が、省けないほど強いか。形によらず、今の質量と位置で調べる。</summary>
    internal static bool Pulls(IReadOnlyList<Attractor> bodies) => bodies.Any(a => bodies.Any(b => b.Body != a.Body &&
        Newton.Constant * b.Mass / Math.Pow(Math.Max((a.Center - b.Center).Length, a.Radius + b.Radius), 2) > Pull));

    internal static void CheckPull(ContinuumBody[] bodies, int[] group)
    {
        for (var a = 0; a < bodies.Length; a++)
            for (var b = 0; b < bodies.Length; b++)
            {
                // 固定した物体は、引力を及ぼさない（仕様08）。
                if (group[a] == group[b] || bodies[a].Fixed || bodies[b].Fixed || bodies[a].Exact is not { } own || bodies[b].Exact is not { } other)
                    continue;
                var far = Math.Max((own.Pose.Position - other.Pose.Position).Length, own.Shape.Scale + other.Shape.Scale);
                if (Newton.Constant * bodies[a].Material.Density * own.Shape.Volume / (far * far) > Pull)
                    throw new BatchException("物体どうしの引力が効くシーンは、まだ同時に動かせません");
            }
    }
}
