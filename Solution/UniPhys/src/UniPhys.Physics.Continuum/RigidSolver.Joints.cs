using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

// 関節の条件と、その力積。
public sealed partial class RigidSolver
{
    /// <summary>範囲の端に着いたとみなす残り。角度 [rad]。Slide では、物体の大きさとの比。</summary>
    private const double endTouch = 1e-5;
    /// <summary>1ステップの後の位置が関節の条件を満たすまで、力積を直す回数の上限。</summary>
    private const int maxCorrections = 12;

    /// <summary>まとまりをつなぐ関節。空間に留める側の番号は groups.Length。</summary>
    private sealed class Joint
    {
        public required RigidJoint Setup { get; init; }
        public required int A { get; init; }
        public required int B { get; init; }
        /// <summary>関節から見た、つないだ物の大きさ。角度のずれを長さに直して、位置のずれと同じ細かさで合わせる。</summary>
        public required double Reach { get; init; }
        /// <summary>軸と、それに垂直な2つの向き。時刻0のもの。</summary>
        public required Vector3D Axis { get; init; }
        public required Vector3D U { get; init; }
        public required Vector3D V { get; init; }
        /// <summary>傾きを測る、B の側の軸。</summary>
        public required Vector3D Mate { get; init; }
        /// <summary>今の角度か距離。何回も回った時は、回った数だけ増える。</summary>
        public double Value;
        public (double Force, double Torque) Load;
        public JointMotor? Motor;
        public double Brake;
        /// <summary>振れるモーターの位相 [rad]。周期を途中で変えても、角度が飛ばないように足し込む。</summary>
        public double Clock;
        /// <summary>前のステップでの、モーター、範囲の両端、ブレーキの力。次のステップの反復を、ここから始める。</summary>
        public readonly double[] Held = new double[4];
    }

    /// <summary>Damping と、強さに余裕のある Motor は、関節の条件と一緒に直接解く。ほかは、触れ合いの力積と同じ反復で求める。</summary>
    private enum DriveKind { Motor, Brake, Damping, End }

    /// <summary>関節が動ける向きに働く、抵抗、モーター、範囲の端の力積。</summary>
    private sealed class Drive
    {
        public required DriveKind Kind { get; init; }
        public required Lever Lever { get; init; }
        /// <summary>前のステップの力を覚えておく所。Joint.Held の番号。</summary>
        public (Joint Joint, int Slot)? Memory { get; init; }
        /// <summary>力積1つで変わる速さ。</summary>
        public double Softness { get; init; }
        /// <summary>ステップの始めの速さ。</summary>
        public required double Start { get; init; }
        /// <summary>Motor では目指す速さ（トルクを決めたモーターでは無限大）、End では許す速さ。Brake では 0。</summary>
        public double Aim { get; init; }
        /// <summary>Motor と Brake が1ステップに出せる力積の上限。</summary>
        public double Most { get; init; }
        /// <summary>収束を調べる時の、力積の大きさの目安。</summary>
        public double Scale { get; init; }
        public double Push;

        /// <summary>今の速さ now から、力積を条件に合う値へ直したもの。</summary>
        public double Next(double now) => Kind switch
        {
            DriveKind.Motor or DriveKind.Brake => Math.Clamp(Push + (Aim - now) / Softness, -Most, Most),
            _ => Math.Max(0, Push - (now + Aim) / Softness),
        };
    }

    /// <summary>関節のモーターとブレーキを変える。次のステップから効く。</summary>
    public void SetMotor(int joint, JointMotor? motor, double brake)
    {
        (joints[joint].Motor, joints[joint].Brake) = (motor, brake);
        responding = null;
    }

    /// <summary>動く物をつなぐ関節があるか。</summary>
    public bool Jointed => islands.Length > 0;
    bool IRigidBodies.Linked => Jointed || groups.Any(g => g.Pinned);

    /// <summary>Respond で使う、今の配置の関節の組と、それを求めた時間刻み。</summary>
    private (Linkage[] Links, double Time)? responding;

    /// <summary>
    /// 物体の属するまとまりの中心に、力積と角力積を同時に加えた時の、速度と角速度の変化を、関節で伝わる分まで含めて求める。物は動かさない。
    /// 強さに余裕のあるモーターは、その速さを保つとみなす。
    /// </summary>
    /// <remarks>支点の物の力積と速度も、重心でのものとする。</remarks>
    /// <param name="bodies">力積を受けるまとまりの中の、物体の番号。まとまりごとに1つ。</param>
    public void Respond(IReadOnlyList<int> bodies, ReadOnlySpan<Vector3D> impulses, ReadOnlySpan<Vector3D> turns, Span<Vector3D> velocity, Span<Vector3D> angular, double time)
    {
        if (responding is not { } known || Math.Abs(known.Time - time) > 0.05 * time)
            responding = known = (Damped(time, weak).Links, time);
        var places = Places();
        var (v, w) = (new Vector3D[places.Length], new Vector3D[places.Length]);
        for (var i = 0; i < bodies.Count; i++)
        {
            var g = parts[bodies[i]].Group;
            (v[g], w[g]) = (impulses[i] * places[g].Lightness, places[g].Inverse * (turns[i] + Vector3D.Cross(Arm(g), impulses[i])));
        }
        var speeds = new Speeds(places, Chains(known.Links), v, w);
        foreach (var links in known.Links)
            speeds.Aim(links, null);
        for (var i = 0; i < bodies.Count; i++)
        {
            var g = parts[bodies[i]].Group;
            (velocity[i], angular[i]) = (v[g] + Vector3D.Cross(w[g], Arm(g)), w[g]);
        }
    }

    /// <summary>支点の物の、支点から重心まで。ほかは 0（中心が重心）。</summary>
    private Vector3D Arm(int group) => groups[group] is { Pinned: true } g ? g.Place(g.MassCenter) - g.Motion.Position : default;

    /// <summary>関節でつながって一緒に動く、まとまりと関節の番号の組。Depth は、輪が無い時の、まとまりごとの根からの深さ。</summary>
    private sealed record Island(int[] Members, int[] Joints, int[]? Depth);

    /// <summary>前のステップで強さが足りなかったモーター。</summary>
    private HashSet<Joint> weak = [];

    private Joint MakeJoint(RigidJoint setup)
    {
        var (a, b) = (setup.First == RigidJoint.Space ? groups.Length : parts[setup.First].Group, setup.Second == RigidJoint.Space ? groups.Length : parts[setup.Second].Group);
        if (a == b)
            throw new ArgumentException("関節の両側が、同じまとまりになっている");
        double Size(int g) => g < groups.Length && groups[g].Moves ? (setup.Point - groups[g].Origin).Length + groups[g].Radius : double.PositiveInfinity;
        var axis = setup.Axis.Normalized();
        var u = Vector3D.Cross(axis, Math.Abs(axis.X) < 0.7 ? Vector3D.UnitX : Vector3D.UnitY).Normalized();
        var reach = Math.Min(Size(a), Size(b));
        var mate = setup.SecondAxis?.Normalized() ?? axis;
        return new() { Setup = setup, A = a, B = b, Reach = double.IsFinite(reach) ? reach : 1, Axis = axis, U = u, V = Vector3D.Cross(axis, u), Mate = mate,
            Value = setup.Kind == JointKind.Ball ? Math.Atan2(Vector3D.Cross(axis, mate).Length, Vector3D.Dot(axis, mate)) : setup.Start, Motor = setup.Motor, Brake = setup.Brake };
    }

    /// <summary>関節の両側の物が、今あるか。</summary>
    private bool Exists(Joint j) => (j.A == groups.Length || !groups[j.A].Absent) && (j.B == groups.Length || !groups[j.B].Absent);

    private Island[] FindIslands()
    {
        var root = Enumerable.Range(0, groups.Length).ToArray();
        int Root(int g) => root[g] == g ? g : root[g] = Root(root[g]);
        bool Moves(int g) => g < groups.Length && groups[g].Moves;
        foreach (var j in joints)
            if (Exists(j) && Moves(j.A) && Moves(j.B))
                root[Root(j.A)] = Root(j.B);
        // 動かない物どうしをつないだ関節は、何もしない。
        return [.. joints.Index().Where(j => Exists(j.Item) && (Moves(j.Item.A) || Moves(j.Item.B))).GroupBy(j => Root(Moves(j.Item.A) ? j.Item.A : j.Item.B))
            .Select(i =>
            {
                int[] members = [.. Enumerable.Range(0, groups.Length).Where(g => Moves(g) && Root(g) == i.Key)];
                return new Island(members, [.. i.Select(j => j.Index)], Depths(members, [.. i.Select(j => j.Item)]));
            })];

        // 動く物どうしが輪にならず、動かない物とのつながりも1つまでなら、条件は互いに独立になる。
        int[]? Depths(int[] members, Joint[] own)
        {
            var anchors = own.Where(j => !Moves(j.A) || !Moves(j.B)).ToArray();
            if (own.Length - anchors.Length != members.Length - 1 || anchors.Length > 1 || members.Any(m => groups[m].Pinned))
                return null;
            var depth = new int[groups.Length + 1];
            var next = new Queue<int>([anchors is [var a] ? Moves(a.A) ? a.A : a.B : members[0]]);
            depth[next.Peek()] = 1;
            while (next.TryDequeue(out var at))
                foreach (var j in own.Where(j => j.A == at || j.B == at))
                    if ((j.A == at ? j.B : j.A) is var other && Moves(other) && depth[other] == 0)
                    {
                        depth[other] = depth[at] + 1;
                        next.Enqueue(other);
                    }
            return depth;
        }
    }

    private Linkage.Place[] Places() => [.. groups.Select(g => new Linkage.Place(g.Motion.Position, g.Motion.Orientation, g.Lightness, g.Moves ? g.InverseInertia.Turned(g.Motion.Orientation) : new())), Linkage.Place.Space];

    /// <summary>今の配置での、関節の組。</summary>
    private Linkage[] Links()
    {
        if (links is not null)
            return links;
        if (islands.Length == 0)
            return links = [];
        var places = Places();
        return links = [.. islands.Select(i => new Linkage(places, i.Members, [.. i.Joints.SelectMany(j => Levers(joints[j]))], depth: i.Depth))];
    }

    private Linkage?[] Chains(Linkage[] now)
    {
        var made = new Linkage?[groups.Length + 1];
        for (var i = 0; i < islands.Length; i++)
            foreach (var m in islands[i].Members)
                made[m] = now[i];
        return made;
    }

    /// <summary>今の速度。</summary>
    private Speeds Now() => Now(Links());

    private Speeds Now(Linkage[] own, IReadOnlySet<int>? watch = null) => new(Places(), Chains(own), [.. groups.Select(g => g.Moves ? g.Velocity : Vector3D.Zero), Vector3D.Zero], [.. groups.Select(g => g.Moves ? g.Angular : Vector3D.Zero), Vector3D.Zero], watch);

    /// <summary>関節の条件と一緒に直接解く、抵抗とモーター。Aim は、モーターが目指す速さ。</summary>
    private readonly record struct Row(DriveKind Kind, Joint Joint, Lever Lever, double Aim);

    /// <summary>関節の条件に、time の間に働く抵抗と、強さに余裕のあるモーターを加えたもの。抵抗は、ステップの前後の速さの平均に比例する。</summary>
    /// <param name="weak">強さが足りないので、直接は解かないモーター。</param>
    private (Linkage[] Links, Row[][] Rows) Damped(double time, HashSet<Joint> weak)
    {
        var hard = Links();
        var rows = islands.Select(_ => Array.Empty<Row>()).ToArray();
        if (joints.All(j => j.Setup.Damping == 0 && j.Motor is null))
            return (hard, rows);
        var places = Places();
        return ([.. islands.Select((island, i) =>
        {
            var made = new List<(Row Row, double Give)>();
            foreach (var j in island.Joints.Select(k => joints[k]))
            {
                if (j.Setup.Damping > 0)
                {
                    Lever[] ways = j.Setup.Kind == JointKind.Ball
                        ? [.. new[] { Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ }.Select(axis => LeverOf(j, PointOf(j.B, j.Setup.Point), default, axis))] : [Way(j)!.Value];
                    made.AddRange(ways.Select(w => (new Row(DriveKind.Damping, j, w, 0), 2 / (j.Setup.Damping * time))));
                }
                if (island.Depth is not null && !weak.Contains(j) && Firm(j, time) is { } motor)
                    made.Add((motor, 0));
            }
            rows[i] = [.. made.Select(m => m.Row)];
            return made.Count == 0 ? hard[i] : new Linkage(places, island.Members, [.. hard[i].Levers, .. rows[i].Select(r => r.Lever)], [.. made.Select(m => m.Give)], island.Depth);
        })], rows);
    }

    /// <summary>関節をたどって a から b へ行く道の、モーターの付いた関節。つながっていないか、輪があれば無し。</summary>
    private IEnumerable<Joint> MotorsBetween(int a, int b)
    {
        if (islands.FirstOrDefault(i => i.Members.Contains(a) && i.Members.Contains(b)) is not { Depth: { } depth } island)
            yield break;
        while (a != b)
        {
            // 根から遠い方を、根へ1つ戻す。
            if (depth[a] < depth[b])
                (a, b) = (b, a);
            var up = island.Joints.Select(k => joints[k]).First(j => j.A == a && depth[j.B] == depth[a] - 1 || j.B == a && depth[j.A] == depth[a] - 1);
            if (up.Motor is not null)
                yield return up;
            a = up.A == a ? up.B : up.A;
        }
    }

    /// <summary>モーターが目指す速さ。無負荷の速さは超えない。</summary>
    private static double Limited(Joint j, double aim) => j.Setup.NoLoadSpeed > 0 ? Math.Clamp(aim, -j.Setup.NoLoadSpeed, j.Setup.NoLoadSpeed) : aim;

    /// <summary>速さ rate で回るモーターが aim に向けて出せるトルク。BatchStep.Available と同じ決まり。</summary>
    private static double Available(Joint j, double rate, double aim) =>
        j.Motor!.Most * (j.Setup.NoLoadSpeed > 0 && rate * (aim - rate) > 0 ? Math.Max(0, 1 - Math.Abs(rate) / j.Setup.NoLoadSpeed) : 1);

    /// <summary>速さを決めるモーターで、範囲の端にもブレーキにも邪魔されないもの。</summary>
    private Row? Firm(Joint j, double time)
    {
        if (j.Setup.Kind == JointKind.Ball || j.Brake + j.Setup.Friction > 0 || j.Motor is not { Most: > 0 } motor || motor is JointMotor.Pushing || Way(j) is not { } way)
            return null;
        var aim = Limited(j, motor.Aim(j.Value, j.Clock));
        var travel = 2 * (Math.Abs(Rate(way)) + Math.Abs(aim)) * time + EndGap(j);
        return j.Setup.Range is { } range && (j.Value - travel < range.Low || j.Value + travel > range.High) ? null : new(DriveKind.Motor, j, way, aim);
    }

    private Vector3D CenterOf(int group) => group < groups.Length ? groups[group].Motion.Position : Vector3D.Zero;
    private QuaternionD TurnOf(int group) => group < groups.Length ? groups[group].Motion.Orientation : QuaternionD.Identity;
    private Vector3D PointOf(int group, Vector3D p) => group < groups.Length ? groups[group].Place(p) : p;

    private Lever LeverOf(Joint j, Vector3D at, Vector3D force, Vector3D torque) => Lever.Of(j.A, CenterOf(j.A), j.B, CenterOf(j.B), at, force, torque);

    /// <summary>関節が許さない動きの成分。Misses と同じ並びにする。</summary>
    private IEnumerable<Lever> Levers(Joint j)
    {
        var (turnA, turnB, at) = (TurnOf(j.A), TurnOf(j.B), PointOf(j.B, j.Setup.Point));
        switch (j.Setup.Kind)
        {
            case JointKind.Slide:
                yield return LeverOf(j, at, turnA.Rotate(j.U), default);
                yield return LeverOf(j, at, turnA.Rotate(j.V), default);
                foreach (var axis in new[] { Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ })
                    yield return LeverOf(j, at, default, turnA.Rotate(axis) * j.Reach);
                break;
            default:
                foreach (var axis in new[] { Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ })
                    yield return LeverOf(j, at, axis, default);
                if (j.Setup.Kind != JointKind.Hinge)
                    break;
                var along = turnB.Rotate(j.Axis);
                yield return LeverOf(j, at, default, Vector3D.Cross(along, turnA.Rotate(j.U)) * j.Reach);
                yield return LeverOf(j, at, default, Vector3D.Cross(along, turnA.Rotate(j.V)) * j.Reach);
                break;
        }
    }

    /// <summary>関節の条件からのずれ [m]。</summary>
    private double[] Misses(int[] own) => [.. own.SelectMany(k =>
    {
        var j = joints[k];
        var (turnA, turnB) = (TurnOf(j.A), TurnOf(j.B));
        var apart = PointOf(j.B, j.Setup.Point) - PointOf(j.A, j.Setup.Point);
        if (j.Setup.Kind == JointKind.Slide)
        {
            var q = turnA.Conjugate() * turnB;
            var twice = q.W < 0 ? -2 * j.Reach : 2 * j.Reach;
            return new[] { Vector3D.Dot(apart, turnA.Rotate(j.U)), Vector3D.Dot(apart, turnA.Rotate(j.V)), twice * q.X, twice * q.Y, twice * q.Z };
        }
        if (j.Setup.Kind == JointKind.Ball)
            return [apart.X, apart.Y, apart.Z];
        var along = turnB.Rotate(j.Axis);
        return [apart.X, apart.Y, apart.Z, j.Reach * Vector3D.Dot(along, turnA.Rotate(j.U)), j.Reach * Vector3D.Dot(along, turnA.Rotate(j.V))];
    })];

    /// <summary>動ける向きの、今の値。</summary>
    private double Measure(Joint j)
    {
        var (turnA, turnB) = (TurnOf(j.A), TurnOf(j.B));
        switch (j.Setup.Kind)
        {
            case JointKind.Slide:
                return j.Setup.Start + Vector3D.Dot(PointOf(j.B, j.Setup.Point) - PointOf(j.A, j.Setup.Point), turnA.Rotate(j.Axis));
            case JointKind.Ball:
                var (from, to) = (turnA.Rotate(j.Axis), turnB.Rotate(j.Mate));
                return Math.Atan2(Vector3D.Cross(from, to).Length, Vector3D.Dot(from, to));
            default:
                var q = turnA.Conjugate() * turnB;
                var angle = j.Setup.Start + 2 * Math.Atan2(q.X * j.Axis.X + q.Y * j.Axis.Y + q.Z * j.Axis.Z, q.W);
                // 前の値に最も近い回転の数を選ぶ。
                return angle + 2 * Math.PI * Math.Round((j.Value - angle) / (2 * Math.PI));
        }
    }

    private void FollowJoints()
    {
        foreach (var j in joints)
            j.Value = Measure(j);
    }

    /// <summary>動ける向き。Ball では、傾きが増える向き。傾いていなければ null。</summary>
    private Lever? Way(Joint j)
    {
        var at = PointOf(j.B, j.Setup.Point);
        var axis = TurnOf(j.A).Rotate(j.Axis);
        if (j.Setup.Kind == JointKind.Slide)
            return LeverOf(j, at, axis, default);
        if (j.Setup.Kind == JointKind.Hinge)
            return LeverOf(j, at, default, axis);
        var tilt = Vector3D.Cross(axis, TurnOf(j.B).Rotate(j.Mate));
        return tilt.Length < 1e-9 ? null : LeverOf(j, at, default, tilt.Normalized());
    }

    /// <summary>範囲の端までの残りと、端から離れる向き。</summary>
    private IEnumerable<(Joint Joint, int Slot, Lever Lever, double Gap)> Ends()
    {
        foreach (var (_, own, _) in islands)
        foreach (var j in own.Select(k => joints[k]))
            if (j.Setup.Range is { } range && Way(j) is { } way)
            {
                if (j.Setup.Kind != JointKind.Ball)
                    yield return (j, 1, way, j.Value - range.Low);
                yield return (j, 2, way.Reversed(), range.High - j.Value);
            }
    }

    private double SpeedOf(Joint j) => Way(j) is { } way ? Rate(way) : 0;

    private double EndGap(Joint j) => j.Setup.Kind == JointKind.Slide ? endTouch * j.Reach : endTouch;

    private double Rate(in Lever l)
    {
        Vector3D Velocity(int g) => g < groups.Length && groups[g].Moves ? groups[g].Velocity : Vector3D.Zero;
        Vector3D Angular(int g) => g < groups.Length && groups[g].Moves ? groups[g].Angular : Vector3D.Zero;
        return Vector3D.Dot(l.Force, Velocity(l.Second) - Velocity(l.First)) + Vector3D.Dot(l.TurnSecond, Angular(l.Second)) - Vector3D.Dot(l.TurnFirst, Angular(l.First));
    }

    private void Push(in Lever l, double push)
    {
        if (l.First < groups.Length)
            Push(groups[l.First], l.Force * -push, l.TurnFirst * -push);
        if (l.Second < groups.Length)
            Push(groups[l.Second], l.Force * push, l.TurnSecond * push);
    }

    private void PushAll(Linkage own, double[] push, double share)
    {
        for (var i = 0; i < push.Length; i++)
            Push(own.Levers[i], push[i] * share);
    }

    private void Account(Linkage own, double[] push, double share)
    {
        foreach (var (l, p) in own.Levers.Zip(push))
            Account(l.First, l.Second, l.Force * (p * share), l.At, l.At, l.Torque * (p * share));
    }

    /// <summary>関節の力積を加えて、許さない動きの成分を target にする。加えた力積を返す。</summary>
    private double[] Close(Linkage own, double[]? target)
    {
        var push = own.Solve([.. own.Levers.Select((l, i) => (target?[i] ?? 0) - Rate(l))]);
        PushAll(own, push, 1);
        return push;
    }

    /// <summary>今の配置で、関節が許さない速度を無くす。</summary>
    private double[][] CloseSpeeds() => [.. Links().Select(own =>
    {
        var push = Close(own, null);
        Account(own, push, 1);
        return push;
    })];

    /// <summary>
    /// 支える力積、モーターなどの力積、関節の力積を求めて加える。関節の力積は、動いた後の位置が関節の条件を満たすように決める。
    /// 食い込みを戻す移動と回転と、関節の力積を返す。
    /// </summary>
    /// <param name="own">関節の条件と、rows の抵抗とモーター。求めた rows の力積は、drives に加える。</param>
    private (Vector3D[] Move, Vector3D[] Turn, double[][] Bonds) Solve(Linkage[] own, Row[][] rows, List<Support> held, List<Drive> drives, double time, (Motion Motion, Vector3D Velocity, Vector3D Angular)[] start)
    {
        if (islands.Length == 0)
        {
            Hold(own, held, drives, [], true);
            var (move, turn) = Separate(held);
            return (move, turn, []);
        }
        var pushed = groups.Select(g => g.Motion).ToArray();
        // ステップの前後の平均の速度で動くので、後の速度を2倍だけ直すと、位置がその分だけ直る。
        var targets = own.Select((l, i) =>
        {
            var miss = Misses(islands[i].Joints);
            return l.Levers.Select((lever, k) => k >= l.Hard && rows[i][k - l.Hard] is { Kind: DriveKind.Motor } motor ? motor.Aim : (k < l.Hard ? -2 * miss[k] / time : 0) - StartRate(lever)).ToArray();
        }).ToArray();
        double StartRate(in Lever l)
        {
            Vector3D Velocity(int g) => g < groups.Length && groups[g].Moves ? start[g].Velocity : Vector3D.Zero;
            Vector3D Angular(int g) => g < groups.Length && groups[g].Moves ? start[g].Angular : Vector3D.Zero;
            return Vector3D.Dot(l.Force, Velocity(l.Second) - Velocity(l.First)) + Vector3D.Dot(l.TurnSecond, Angular(l.Second)) - Vector3D.Dot(l.TurnFirst, Angular(l.First));
        }
        for (var round = 0; ; round++)
        {
            Hold(own, held, drives, targets, round == 0);
            var bonds = own.Select((l, i) => Close(l, targets[i])).ToArray();
            var (move, turn) = Separate(held);
            var ended = groups.Select(g => g.Motion).ToArray();
            for (var i = 0; i < groups.Length; i++)
                if (groups[i].Moves)
                    groups[i].Motion = Moved(i, start[i].Motion, move[i], turn[i], time);
            var misses = islands.Select(i => Misses(i.Joints)).ToArray();
            for (var i = 0; i < groups.Length; i++)
                groups[i].Motion = ended[i];
            var good = Enumerable.Range(0, islands.Length).All(i => own[i].Largest(misses[i]) <= 1e-11 * islands[i].Joints.Max(k => joints[k].Reach));
            if (good || round == maxCorrections)
            {
                for (var i = 0; i < own.Length; i++)
                    for (var k = own[i].Hard; k < bonds[i].Length; k++)
                    {
                        var (kind, joint, lever, _) = rows[i][k - own[i].Hard];
                        drives.Add(new() { Kind = kind, Lever = lever, Start = StartRate(lever), Push = bonds[i][k], Memory = kind == DriveKind.Motor ? (joint, 0) : null, Most = kind == DriveKind.Motor ? Available(joint, Rate(lever), Limited(joint, joint.Motor!.Aim(joint.Value, joint.Clock))) * time : 0 });
                    }
                return (move, turn, [.. bonds.Select((b, i) => b[..own[i].Hard])]);
            }
            for (var i = 0; i < groups.Length; i++)
                groups[i].Motion = pushed[i];
            for (var i = 0; i < islands.Length; i++)
                for (var k = 0; k < own[i].Hard; k++)
                    targets[i][k] -= 2 * misses[i][k] / time;
        }
    }

    /// <param name="near">遠く見えたが、このステップで着くと分かった範囲の端。</param>
    private List<Drive> MakeDrives(Linkage[] damped, Row[][] rows, double time, HashSet<(Joint, int)> near)
    {
        var firm = rows.SelectMany(r => r).Where(r => r.Kind == DriveKind.Motor).Select(r => r.Joint).ToHashSet();
        var made = new List<Drive>();
        if (islands.Length == 0)
            return made;
        var now = Now(damped);
        var before = Before();
        void Add(DriveKind kind, Joint joint, int slot, Lever lever, double aim, double most = 0)
        {
            var softness = now.Softness(lever);
            // ほかの関節に止められて、動けない向き。
            if (!(softness > 1e-12 * (now.Free(lever))))
                return;
            made.Add(new()
            {
                Kind = kind, Lever = lever, Softness = softness, Start = before.Rate(lever), Aim = aim, Most = most, Scale = most > 0 ? most : Math.Abs(before.Rate(lever)) / softness * 1e-3,
                Memory = (joint, slot), Push = most > 0 ? Math.Clamp(joint.Held[slot] * time, -most, most) : joint.Held[slot] * time,
            });
        }
        foreach (var (_, own, _) in islands)
        foreach (var j in own.Select(k => joints[k]))
        {
            if (j.Setup.Kind == JointKind.Ball || Way(j) is not { } way)
                continue;
            if (j.Motor is { Most: > 0 } motor && !firm.Contains(j))
                Add(DriveKind.Motor, j, 0, way, Limited(j, motor.Aim(j.Value, j.Clock)), Available(j, before.Rate(way), Limited(j, motor.Aim(j.Value, j.Clock))) * time);
            if (j.Brake + j.Setup.Friction > 0)
                Add(DriveKind.Brake, j, 3, way, 0, (j.Brake + j.Setup.Friction) * time);
        }
        foreach (var (joint, slot, lever, gap) in Ends().Where(e => near.Contains((e.Joint, e.Slot)) || e.Gap <= Soon(e.Joint, e.Lever, time)))
            // 速く近づく時は、端に着く時刻までしか進めないので、ここでは残りを超えない速さだけを決める。
            Add(DriveKind.End, joint, slot, lever, Math.Max(0, 2 * gap / time + before.Rate(lever)));
        return made;
    }

    /// <summary>この残りより近い端だけを、初めから条件に入れる。</summary>
    private double Soon(Joint joint, in Lever lever, double time) => 3 * Math.Abs(Rate(lever)) * time + 10 * EndGap(joint);

    /// <summary>条件に入れなかった範囲の端のうち、このステップで通り過ぎるもの。</summary>
    private IEnumerable<(Joint, int)> Passed(List<Drive> drives, double time)
    {
        var before = Before();
        var kept = drives.Where(d => d.Kind == DriveKind.End).Select(d => (d.Memory!.Value.Joint, d.Memory.Value.Slot)).ToHashSet();
        return Ends().Where(e => !kept.Contains((e.Joint, e.Slot)) && (before.Rate(e.Lever) + Rate(e.Lever)) / 2 * time < -e.Gap).Select(e => (e.Joint, e.Slot));
    }

    /// <summary>力を加える前の速度。このステップの始めのもの。</summary>
    private Speeds Before() => new(Places(), new Linkage?[groups.Length + 1], [.. startSpeeds.Select(s => s.Velocity), Vector3D.Zero], [.. startSpeeds.Select(s => s.Angular), Vector3D.Zero]);

    private (Vector3D Velocity, Vector3D Angular)[] startSpeeds = [];

    /// <summary>範囲の端に当たった動きを、跳ね返さずに止める。</summary>
    private void StopAtEnds(List<Lever> ends)
    {
        var energy = Kinetic();
        var pinned = PinnedTotals();
        var now = Now();
        var push = new double[ends.Count];
        for (var sweep = 0; sweep < maxDrivenSweeps; sweep++)
        {
            var most = 0.0;
            for (var i = 0; i < ends.Count; i++)
            {
                var softness = now.Softness(ends[i]);
                if (!(softness > 1e-12 * now.Free(ends[i])))
                    continue;
                var next = Math.Max(0, push[i] - now.Rate(ends[i]) / softness);
                now.Kick(ends[i], next - push[i]);
                most = Math.Max(most, Math.Abs(next - push[i]) / Math.Max(next, double.Epsilon));
                push[i] = next;
            }
            if (most < 1e-10)
                break;
        }
        for (var i = 0; i < ends.Count; i++)
        {
            Push(ends[i], push[i]);
            Account(ends[i].First, ends[i].Second, ends[i].Force * push[i], ends[i].At, ends[i].At, ends[i].Torque * push[i]);
        }
        CloseSpeeds();
        AccountPinned(pinned);
        Heat += energy - Kinetic();
    }

    /// <summary>関節が受けた力を、ステップの力積から求める。</summary>
    /// <param name="early">ステップの始めの配置で求めた力積。later は、動いた後の配置で加えた分。</param>
    private void Weigh(int island, double[] early, double[] later, double time)
    {
        var at = 0;
        var own = Links()[island];
        foreach (var k in islands[island].Joints)
        {
            var (force, torque) = (Vector3D.Zero, Vector3D.Zero);
            for (var count = joints[k].Setup.Kind == JointKind.Ball ? 3 : 5; count > 0; count--, at++)
            {
                var push = (early[at] / 2 + later[at]) / time;
                (force, torque) = (force + own.Levers[at].Force * push, torque + own.Levers[at].Torque * push);
            }
            joints[k].Load = (force.Length, torque.Length);
        }
    }
}
