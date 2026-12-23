using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>関節でつながった物の組。1つの物が動くと、ほかの物は、関節が許す向きに、範囲の中だけで付いてくる。</summary>
/// <remarks>
/// 根から木の形にたどった関節の角度と距離を未知数にするので、関節の位置と軸は必ず合い、範囲も必ず守られる。
/// 輪を閉じる関節だけは、条件として合わせる。位置はすべてワールド座標で、始めの配置からの移動で表す。
/// </remarks>
internal sealed class PoseSolver
{
    /// <summary>物どうしをつなぐ関節。Frame は、関節の位置と、Z を軸とする向き。</summary>
    /// <param name="Value">始めの角度 [rad] か距離 [m]。玉では使わない。</param>
    /// <param name="Lean">玉の、1つ目の物から見た2つ目の物の向き。関節の座標で表す。</param>
    internal sealed record Link(string Kind, int First, int Second, Pose Frame, double Value, QuaternionD Lean, (double Low, double High)? Range)
    {
        public Vector3D Axis => Frame.Rotation.Rotate(Vector3D.UnitZ);
    }

    /// <summary>掴んだ所の目標。Link は、値を合わせる関節の番号。</summary>
    internal readonly record struct Goal(Vector3D? Position, QuaternionD? Turn, (int Link, double Value)? Joint = null);

    /// <summary>木の中の関節。Child は、根から遠い側の物。</summary>
    private sealed record Branch(int Link, int Parent, int Child, double Sign, int Dof, int Count);

    /// <summary>関節ごとの、始めからの動き。Slip は角度か距離、Turn は玉の回転。</summary>
    private sealed record State(double[] Slip, QuaternionD[] Turn, Pose[] Bodies);

    /// <summary>条件の1成分。物 B の点 AtB と、物 A の点 AtA の、向かい合う動き。Error は、動かしたい量。</summary>
    private readonly record struct Row(int A, int B, Vector3D AtA, Vector3D AtB, Vector3D Force, Vector3D Torque, double Error);

    private const double close = 1e-11;
    private readonly Link[] links;
    private readonly int bodies, grip;
    private readonly Vector3D at;
    private readonly double reach;
    private readonly Branch[] branches;
    private readonly int[] chords;
    private readonly bool[] moves;
    private readonly bool[][] above;
    private readonly int dofs;
    private readonly double[] costs;
    /// <summary>掴んだ物から数えて、向きを変える時に動かし始める順番。輪に入っている関節は、初めから動かす。</summary>
    private readonly int[] ranks;

    /// <param name="grip">掴んだ物。</param>
    /// <param name="at">掴んだ点。</param>
    /// <param name="size">掴んだ物の大きさ。</param>
    /// <param name="turning">向きを変える操作か。その時は、掴んだ物に近い関節から先に動かす。輪がある時は、全部を同時に動かす。</param>
    /// <param name="only">値を決める関節。</param>
    public PoseSolver(Link[] links, int bodies, int root, int grip, Vector3D at, double size, bool turning, int? only = null)
    {
        (this.links, this.bodies, this.grip, this.at) = (links, bodies, grip, at);
        // 根から近い順に木を作り、残りを輪を閉じる関節とする。
        var parent = new int[bodies];
        Array.Fill(parent, -1);
        var (made, seen, next) = (new List<(int Link, int Parent, int Child, double Sign)>(), new HashSet<int> { root }, new Queue<int>([root]));
        while (next.TryDequeue(out var b))
            foreach (var (i, l) in links.Index().Where(l => l.Item.First == b || l.Item.Second == b))
                if ((l.First == b ? l.Second : l.First) is var other && seen.Add(other))
                {
                    parent[other] = made.Count;
                    made.Add((i, b, other, l.First == b ? 1 : -1));
                    next.Enqueue(other);
                }
        chords = [.. Enumerable.Range(0, links.Length).Except(made.Select(m => m.Link))];
        above = [.. Enumerable.Range(0, bodies).Select(b =>
        {
            var row = new bool[made.Count];
            for (var k = parent[b]; k >= 0; k = parent[made[k].Parent])
                row[k] = true;
            return row;
        })];
        // 掴んだ物から根までの関節と、輪に入っている関節だけを動かす。ほかの関節は、今の角度を保つ。
        moves = [.. made.Select((m, k) => only is { } o ? m.Link == o : above[grip][k])];
        foreach (var c in chords)
            for (var k = 0; k < made.Count; k++)
                moves[k] |= above[links[c].First][k] != above[links[c].Second][k];
        reach = Math.Max(size, made.Where((_, k) => above[grip][k]).Select(m => (links[m.Link].Frame.Position - at).Length).DefaultIfEmpty(0).Max());
        // 車輪のように、ほぼ中心で回る物は、引いても回さない。
        if (!turning && only is null && chords.Length == 0)
            foreach (var (k, m) in made.Index())
                if (links[m.Link] is { Kind: not "slide" } l && (at - l.Frame.Position) is var arm && (l.Kind == "ball" ? arm : arm - l.Axis * Vector3D.Dot(arm, l.Axis)).Length < 0.03 * size)
                    moves[k] = false;
        var total = 0;
        branches = [.. made.Select((m, k) =>
        {
            var count = !moves[k] ? 0 : links[m.Link].Kind == "ball" ? 3 : 1;
            return new Branch(m.Link, m.Parent, m.Child, m.Sign, total += count, count);
        }).Select(b => b with { Dof = b.Dof - b.Count })];
        dofs = total;
        costs = new double[dofs];
        foreach (var b in branches)
            for (var i = 0; i < b.Count; i++)
                costs[b.Dof + i] = links[b.Link].Kind == "slide" ? 1 : reach * reach;
        var looped = chords.Length > 0;
        ranks = [.. branches.Select((_, k) => turning && !looped && above[grip][k] ? branches.Where((x, j) => j > k && above[grip][j] && links[x.Link].Kind != "slide").Count() : 0)];
        state = Follow(new double[made.Count], [.. made.Select(_ => QuaternionD.Identity)]);
    }

    private State state;
    /// <summary>物ごとの、始めの配置からの動き。</summary>
    public IReadOnlyList<Pose> Bodies => state.Bodies;
    /// <summary>掴んだ物の向きを変えられる関節があるか。</summary>
    public bool Turns => branches.Where((b, k) => above[grip][k] && links[b.Link].Kind != "slide").Any();

    /// <summary>関節の、今の角度か距離と、玉の向き。</summary>
    public (double Value, QuaternionD Lean) Now(int link)
    {
        var l = links[link];
        var relative = (Rotation(l.First).Conjugate() * Rotation(l.Second)).Normalized();
        var branch = branches.Index().FirstOrDefault(b => b.Item.Link == link);
        var value = branch.Item is not null ? l.Value + state.Slip[branch.Index] : Measure(state, link);
        return (value, (l.Frame.Rotation.Conjugate() * relative * l.Frame.Rotation * l.Lean).Normalized());
        QuaternionD Rotation(int b) => state.Bodies[b].Rotation;
    }

    /// <summary>目標まで、少しずつ動かす。関節の範囲や輪に止められた所からは、目標に最も近い所にとどまる。</summary>
    /// <param name="goal">0〜1 の途中の目標。</param>
    public void Go(Func<double, Goal> goal, double distance, double angle)
    {
        if (dofs == 0)
            return;
        var start = state;
        var steps = Math.Clamp((int)Math.Ceiling(Math.Max(distance / (0.2 * reach), Math.Abs(angle) / 0.2)), 1, 120);
        for (var i = 1; i <= steps; i++)
        {
            var to = goal((double)i / steps);
            // 半回転より先は、逆の側から近づく方が近くなる。範囲の反対の端へ飛ばないよう、そこで止める。
            if (to.Turn is { } turn && Log(turn * state.Bodies[grip].Rotation.Conjugate()).Length > 2.9)
                break;
            var next = Settle(Relax(state, to));
            if (next is null)
                break;
            state = next;
        }
        // まっすぐ伸びた腕を縮める時は、どちらへ曲がるかが決まらず動けない。少し曲げてから、もう一度試す。
        var last = goal(1);
        if (last.Position is null || last.Turn is not null)
            return;
        var miss = Miss(state, last);
        if (!(miss > 1e-6 * reach))
            return;
        foreach (var way in new[] { 1, -1 })
        {
            var (slip, turn) = ((double[])start.Slip.Clone(), (QuaternionD[])start.Turn.Clone());
            foreach (var (k, b) in branches.Index())
                if (b.Count == 1 && links[b.Link].Kind == "hinge")
                    slip[k] += way * (k % 2 == 0 ? 0.15 : -0.1);
                else if (b.Count == 3)
                    turn[k] = QuaternionD.FromAxisAngle(new(1, 0.7, 0.4), way * (k % 2 == 0 ? 0.15 : -0.1)) * turn[k];
            if (Settle(Relax(Follow(Clamp(slip), Clamp(turn)), last)) is { } bent && Miss(bent, last) < 0.98 * miss)
                (state, miss) = (bent, Miss(bent, last));
        }
    }

    private double Miss(State s, in Goal goal) => goal.Position is { } p ? (s.Bodies[grip].Transform(at) - p).Length : 0;

    private double[] Clamp(double[] slip)
    {
        foreach (var (k, b) in branches.Index())
            if (links[b.Link] is { Range: { } r, Kind: not "ball" } l && b.Count > 0)
                slip[k] = Math.Clamp(slip[k], Math.Min(r.Low - l.Value, 0), Math.Max(r.High - l.Value, 0));
        return slip;
    }

    private QuaternionD[] Clamp(QuaternionD[] turn)
    {
        foreach (var (k, b) in branches.Index())
            if (links[b.Link] is { Range: { } r, Kind: "ball" } l && b.Count > 0)
            {
                var relative = b.Sign > 0 ? turn[k] : turn[k].Conjugate();
                var from = Second(l);
                var most = Math.Max(r.High, Tilt(l.Axis, from).Angle);
                var (angle, axis) = Tilt(l.Axis, relative.Rotate(from));
                if (angle > most)
                {
                    relative = (QuaternionD.FromAxisAngle(axis, most - angle) * relative).Normalized();
                    turn[k] = b.Sign > 0 ? relative : relative.Conjugate();
                }
            }
        return turn;
    }

    /// <summary>始めの配置での、玉の2つ目の物の軸。</summary>
    private static Vector3D Second(Link l) => (l.Frame.Rotation * l.Lean).Rotate(Vector3D.UnitZ);

    private static (double Angle, Vector3D Axis) Tilt(Vector3D from, Vector3D to)
    {
        var turn = Vector3D.Cross(from, to);
        if (turn.Length < 1e-12)
            turn = Vector3D.Cross(from, Math.Abs(from.X) < 0.7 ? Vector3D.UnitX : Vector3D.UnitY);
        return (Math.Atan2(Vector3D.Cross(from, to).Length, Vector3D.Dot(from, to)), turn.Normalized());
    }

    private State Follow(double[] slip, QuaternionD[] turn)
    {
        var made = new Pose[bodies];
        Array.Fill(made, Pose.Identity);
        foreach (var (k, b) in branches.Index())
        {
            var l = links[b.Link];
            var step = l.Kind switch
            {
                "slide" => new Pose(l.Axis * (b.Sign * slip[k]), QuaternionD.Identity),
                "ball" => About(l.Frame.Position, turn[k]),
                _ => About(l.Frame.Position, QuaternionD.FromAxisAngle(l.Axis, b.Sign * slip[k])),
            };
            made[b.Child] = made[b.Parent] * step;
        }
        return new(slip, turn, made);
    }

    /// <summary>点 point のまわりの回転。</summary>
    internal static Pose About(Vector3D point, QuaternionD turn) => new(point - turn.Rotate(point), turn);

    /// <summary>回転の、軸 × 角度。</summary>
    internal static Vector3D Log(QuaternionD q)
    {
        q = q.W < 0 ? new(-q.X, -q.Y, -q.Z, -q.W) : q;
        var axis = new Vector3D(q.X, q.Y, q.Z);
        var sine = axis.Length;
        return axis * (sine < 1e-12 ? 2 : 2 * Math.Atan2(sine, q.W) / sine);
    }

    /// <summary>輪を閉じる関節も含めた、今の値。</summary>
    private double Measure(State s, int link)
    {
        var l = links[link];
        var (a, b) = (s.Bodies[l.First], s.Bodies[l.Second]);
        if (l.Kind == "slide")
            return l.Value + Vector3D.Dot(b.Transform(l.Frame.Position) - a.Transform(l.Frame.Position), a.Rotation.Rotate(l.Axis));
        if (l.Kind == "ball")
            return Tilt(a.Rotation.Rotate(l.Axis), b.Rotation.Rotate(Second(l))).Angle;
        var q = a.Rotation.Conjugate() * b.Rotation;
        return l.Value + Math.IEEERemainder(2 * Math.Atan2(Vector3D.Dot(new(q.X, q.Y, q.Z), l.Axis), q.W), 2 * Math.PI);
    }

    private List<Row> Rows(State s, in Goal goal)
    {
        var rows = new List<Row>();
        Span<Vector3D> axes = [Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ];
        if (goal.Position is { } to)
        {
            var now = s.Bodies[grip].Transform(at);
            foreach (var e in axes)
                rows.Add(new(-1, grip, now, now, e, default, Vector3D.Dot(e, to - now)));
        }
        if (goal.Turn is { } turn)
        {
            var left = Log(turn * s.Bodies[grip].Rotation.Conjugate());
            foreach (var e in axes)
                rows.Add(new(-1, grip, default, default, default, e * reach, Vector3D.Dot(e, left) * reach));
        }
        if (goal.Joint is var (link, value))
            rows.Add(Along(s, link, value - Measure(s, link)));
        // 輪が開かないことを、目標より優先する。
        const double firm = 30;
        foreach (var c in chords)
        {
            var l = links[c];
            var (a, b) = (s.Bodies[l.First], s.Bodies[l.Second]);
            var (pa, pb) = (a.Transform(l.Frame.Position), b.Transform(l.Frame.Position));
            var (u, v) = (a.Rotation.Rotate(l.Frame.Rotation.Rotate(Vector3D.UnitX)), a.Rotation.Rotate(l.Frame.Rotation.Rotate(Vector3D.UnitY)));
            if (l.Kind == "slide")
            {
                foreach (var e in new[] { u, v })
                    rows.Add(new(l.First, l.Second, pb, pb, e * firm, default, -firm * Vector3D.Dot(e, pb - pa)));
                var off = Log(b.Rotation * a.Rotation.Conjugate());
                foreach (var e in axes)
                    rows.Add(new(l.First, l.Second, default, default, default, e * (firm * reach), -firm * reach * Vector3D.Dot(e, off)));
            }
            else
                foreach (var e in axes)
                    rows.Add(new(l.First, l.Second, pa, pb, e * firm, default, -firm * Vector3D.Dot(e, pb - pa)));
            if (l.Kind == "hinge")
            {
                var axis = b.Rotation.Rotate(l.Axis);
                foreach (var e in new[] { u, v })
                    rows.Add(new(l.First, l.Second, default, default, default, Vector3D.Cross(axis, e) * (firm * reach), -firm * reach * Vector3D.Dot(axis, e)));
            }
            if (Over(s, c) is var over && over != 0)
                rows.Add(Along(s, c, -over, firm));
        }
        return rows;
    }

    /// <summary>輪を閉じる関節が、範囲からはみ出した量。</summary>
    private double Over(State s, int link)
    {
        var l = links[link];
        if (l.Range is not { } r)
            return 0;
        var (now, from) = (Measure(s, link), l.Kind == "ball" ? Tilt(l.Axis, Second(l)).Angle : l.Value);
        var (low, high) = (l.Kind == "ball" ? 0 : Math.Min(r.Low, from), Math.Max(r.High, from));
        return now < low ? now - low : now > high ? now - high : 0;
    }

    /// <summary>関節の値が増える向き。</summary>
    private Row Along(State s, int link, double error, double weight = 1)
    {
        var l = links[link];
        var axis = s.Bodies[l.First].Rotation.Rotate(l.Axis);
        var point = s.Bodies[l.Second].Transform(l.Frame.Position);
        if (l.Kind == "slide")
            return new(l.First, l.Second, point, point, axis * weight, default, error * weight);
        if (l.Kind == "ball")
            axis = Tilt(axis, s.Bodies[l.Second].Rotation.Rotate(Second(l))).Axis;
        return new(l.First, l.Second, default, default, default, axis * (weight * reach), error * weight * reach);
    }

    /// <summary>輪を閉じ、範囲に収める。できなければ null。</summary>
    private State? Settle(State s)
    {
        if (chords.Length == 0)
            return s;
        s = Relax(s, default);
        return Rows(s, default).All(r => Math.Abs(r.Error) < 1e-7 * reach) ? s : null;
    }

    /// <summary>条件のずれの2乗の和が最も小さくなる所へ動かす。関節の動きは、なるべく小さくする。</summary>
    private State Relax(State s, in Goal goal)
    {
        // 向きを変える時は、最も近い関節だけで試し、足りない分だけを次の関節に回す。
        for (var rank = 0; rank <= ranks.DefaultIfEmpty(0).Max(); rank++)
            if (ranks.Contains(rank))
                s = Relax(s, goal, rank);
        return s;
    }

    private State Relax(State s, in Goal goal, int rank)
    {
        var rows = Rows(s, goal);
        var error = rows.Sum(r => r.Error * r.Error);
        var damping = 1e-6;
        for (var round = 0; round < 80 && error > close * close * reach * reach; round++)
        {
            var step = Step(s, rows, damping, rank);
            var (slip, turn) = ((double[])s.Slip.Clone(), (QuaternionD[])s.Turn.Clone());
            foreach (var (k, b) in branches.Index())
                if (b.Count == 1)
                    slip[k] += step[b.Dof];
                else if (b.Count == 3 && new Vector3D(step[b.Dof], step[b.Dof + 1], step[b.Dof + 2]) is { Length: > 1e-300 } way)
                    turn[k] = (QuaternionD.FromAxisAngle(way, way.Length) * turn[k]).Normalized();
            var next = Follow(Clamp(slip), Clamp(turn));
            var after = Rows(next, goal);
            var left = after.Sum(r => r.Error * r.Error);
            if (left < error)
            {
                var done = error - left < 1e-10 * error;
                (s, rows, error, damping) = (next, after, left, Math.Max(damping * 0.1, 1e-14));
                if (done)
                    break;
            }
            else if ((damping *= 10) > 1e6)
                break;
        }
        return s;
    }

    private double[] Step(State s, List<Row> rows, double damping, int rank)
    {
        var jacobian = new double[rows.Count, dofs];
        foreach (var (k, b) in branches.Index())
            for (var i = 0; i < b.Count; i++)
            {
                var l = links[b.Link];
                var from = s.Bodies[b.Parent];
                var axis = from.Rotation.Rotate(b.Count == 3 ? i switch { 0 => Vector3D.UnitX, 1 => Vector3D.UnitY, _ => Vector3D.UnitZ } : l.Axis * b.Sign);
                var point = from.Transform(l.Frame.Position);
                for (var r = 0; r < rows.Count; r++)
                {
                    var row = rows[r];
                    double Side(int body, Vector3D place) => body < 0 || !above[body][k] ? 0
                        : l.Kind == "slide" ? Vector3D.Dot(row.Force, axis)
                        : Vector3D.Dot(row.Force, Vector3D.Cross(axis, place - point)) + Vector3D.Dot(row.Torque, axis);
                    jacobian[r, b.Dof + i] = Side(row.B, row.AtB) - Side(row.A, row.AtA);
                }
            }
        // 範囲の端にいて、さらに外へ動こうとする関節は止めて、残りの関節だけで解き直す。
        var held = new bool[dofs];
        foreach (var (k, b) in branches.Index())
            for (var i = 0; i < b.Count; i++)
                held[b.Dof + i] = ranks[k] > rank;
        while (true)
        {
            var step = Solve(jacobian, rows, held, damping);
            var stopped = false;
            foreach (var (k, b) in branches.Index())
                if (b.Count == 1 && !held[b.Dof] && links[b.Link] is { Range: { } r } l)
                {
                    var (low, high) = (Math.Min(r.Low - l.Value, 0), Math.Max(r.High - l.Value, 0));
                    if (step[b.Dof] > 0 && s.Slip[k] >= high || step[b.Dof] < 0 && s.Slip[k] <= low)
                        held[b.Dof] = stopped = true;
                }
            if (stopped)
                continue;
            // 1回に大きく動かすと、向きの変わり方を追えない。
            var most = branches.SelectMany(b => Enumerable.Range(b.Dof, b.Count).Select(d => Math.Abs(step[d]) / (links[b.Link].Kind == "slide" ? reach : 1))).DefaultIfEmpty(0).Max();
            return most <= 0.3 ? step : [.. step.Select(x => x * 0.3 / most)];
        }
    }

    /// <summary>(JᵀJ + damping・costs) x = Jᵀ e を解く。</summary>
    private double[] Solve(double[,] jacobian, List<Row> rows, bool[] held, double damping)
    {
        var free = Enumerable.Range(0, dofs).Where(d => !held[d]).ToArray();
        var n = free.Length;
        var (k, x) = (new double[n, n], new double[n]);
        for (var i = 0; i < n; i++)
        {
            for (var r = 0; r < rows.Count; r++)
                x[i] += jacobian[r, free[i]] * rows[r].Error;
            for (var j = 0; j <= i; j++)
                for (var r = 0; r < rows.Count; r++)
                    k[i, j] += jacobian[r, free[i]] * jacobian[r, free[j]];
            k[i, i] += damping * costs[free[i]] + 1e-300;
        }
        for (var i = 0; i < n; i++)
        {
            for (var j = 0; j <= i; j++)
            {
                var sum = k[i, j];
                for (var m = 0; m < j; m++)
                    sum -= k[i, m] * k[j, m];
                k[i, j] = i == j ? Math.Sqrt(Math.Max(sum, 1e-16 * k[i, i] + 1e-300)) : sum / k[j, j];
            }
            for (var m = 0; m < i; m++)
                x[i] -= k[i, m] * x[m];
            x[i] /= k[i, i];
        }
        for (var i = n - 1; i >= 0; i--)
        {
            for (var m = i + 1; m < n; m++)
                x[i] -= k[m, i] * x[m];
            x[i] /= k[i, i];
        }
        var step = new double[dofs];
        for (var i = 0; i < n; i++)
            step[free[i]] = x[i];
        return step;
    }
}
