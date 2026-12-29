using System.Buffers;
using System.Numerics;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>関節の動き方。</summary>
public enum JointKind
{
    /// <summary>1本の軸のまわりにだけ回る。</summary>
    Hinge,
    /// <summary>1点のまわりに、どの向きにも回る。</summary>
    Ball,
    /// <summary>1本の軸に沿ってだけ動く。</summary>
    Slide,
}

/// <summary>関節の軸を動かすモーター。角度は Hinge のもので、Slide では距離と力に読み替える。</summary>
/// <param name="Most">出せるトルク [N·m] か力 [N] の上限。</param>
public abstract record JointMotor(double Most)
{
    /// <summary>角度を合わせるモーターが、残りの角度を 1/e まで縮める時間 [s]。</summary>
    internal const double Settling = 0.05;

    /// <summary>決めた速さ [rad/s] で動かす。</summary>
    public sealed record Turning(double Speed, double Most) : JointMotor(Most);
    /// <summary>決めた角度 [rad] まで、Fastest [rad/s] 以下の速さで動かし、そこで保つ。</summary>
    public sealed record Placing(double Angle, double Fastest, double Most) : JointMotor(Most);
    /// <summary>角度 Middle を中心に、Reach [rad] の幅で、Period [s] ごとに往復させる。</summary>
    /// <param name="Phase">周期の中での遅れ [rad]。同じ周期の関節どうしは、この差を保って動く。</param>
    /// <param name="OneSided">Reach の側にだけ振り、残りの半周期は Middle で止まる。</param>
    public sealed record Swinging(double Middle, double Reach, double Period, double Phase, bool OneSided, double Fastest, double Most) : JointMotor(Most);
    /// <summary>決めたトルク [N·m] を加え続ける。速さは、釣り合うまで上がる。</summary>
    public sealed record Pushing(double Torque) : JointMotor(Math.Abs(Torque));

    /// <summary>今の角度 value から、1ステップの後に目指す速さ。</summary>
    /// <param name="clock">振れる動きの、時刻0からの位相 [rad]。</param>
    internal double Aim(double value, double clock) => this switch
    {
        Turning t => t.Speed,
        Placing p => Math.Clamp((p.Angle - value) / Settling, -p.Fastest, p.Fastest),
        Swinging s => Swing(s, value, clock),
        Pushing p => p.Torque >= 0 ? double.PositiveInfinity : double.NegativeInfinity,
        _ => throw new ArgumentOutOfRangeException(nameof(value)),
    };

    private static double Swing(Swinging s, double value, double clock)
    {
        var (sin, cos) = Math.SinCos(clock - s.Phase);
        var (at, speed) = s.OneSided && sin <= 0 ? (s.Middle, 0) : (s.Middle + s.Reach * sin, s.Reach * cos * 2 * Math.PI / s.Period);
        return Math.Clamp(speed + (at - value) / Settling, -s.Fastest, s.Fastest);
    }
}

/// <summary>2つの物体をつなぐ関節。位置と軸は、時刻0のワールド座標。</summary>
/// <param name="First">1つ目の物体の番号。空間に留める時は RigidJoint.Space。Second も同じ。</param>
public sealed record RigidJoint(JointKind Kind, int First, int Second, Vector3D Point, Vector3D Axis)
{
    public const int Space = -1;

    /// <summary>動ける範囲。Hinge では角度 [rad]、Slide では距離 [m]。0 は、時刻0から Start だけ戻った所。Ball では High だけを使い、軸が傾ける角度とする。null なら限らない。</summary>
    public (double Low, double High)? Range { get; init; }
    /// <summary>時刻0の角度か距離。Ball では使わない。</summary>
    public double Start { get; init; }
    /// <summary>Ball で傾きを測る時の、Second の側の軸。時刻0のもの。null なら Axis と同じで、傾いていない。</summary>
    public Vector3D? SecondAxis { get; init; }
    /// <summary>動きに比例する抵抗。Hinge と Ball では [N·m·s]、Slide では [N·s/m]。</summary>
    public double Damping { get; init; }
    /// <summary>初めのモーター。動いている間も RigidSolver.SetMotor で変えられる。Ball には無い。</summary>
    public JointMotor? Motor { get; init; }
    /// <summary>動きを止めるブレーキの、トルク [N·m] か力 [N] の上限。これも RigidSolver.SetMotor で変えられる。</summary>
    public double Brake { get; init; }
    /// <summary>関節の乾いた摩擦のトルク [N·m]。回っていなければ、この大きさまで止めておける。Hinge だけ。</summary>
    public double Friction { get; init; }
    /// <summary>モーターの無負荷の速さ [rad/s]。出せるトルクは速さとともに直線で減り、この速さで 0 になる。0 なら限らない。Hinge だけ。</summary>
    public double NoLoadSpeed { get; init; }
    /// <summary>つないだ物体どうしを、ぶつからせるか。</summary>
    public bool Collides { get; init; }
}

/// <summary>関節の今の状態。</summary>
/// <param name="Value">RigidJoint.Range と同じ 0 から測った、角度 [rad] か距離 [m]。Ball では、軸の傾き。</param>
/// <param name="Force">関節の点が受けている力 [N]。</param>
/// <param name="Torque">関節が、動ける向きのほかに受けている力のモーメント [N·m]。</param>
public readonly record struct JointState(double Value, double Force, double Torque)
{
    /// <summary>モーターが出しているトルク [N·m] か力 [N]。</summary>
    public double Effort { get; init; }
    /// <summary>Second の、First から見た速さ [rad/s] か [m/s]。Ball では、軸が傾く速さ。</summary>
    public double Speed { get; init; }
}

/// <summary>2つのまとまりの、向かい合う動きの1成分。点 At に、向き Force の力と Torque のモーメントを、Second には正、First には負の向きに加える。</summary>
internal readonly record struct Lever(int First, int Second, Vector3D At, Vector3D Force, Vector3D Torque, Vector3D TurnFirst, Vector3D TurnSecond)
{
    public static Lever Of(int first, Vector3D centerFirst, int second, Vector3D centerSecond, Vector3D at, Vector3D force, Vector3D torque) =>
        new(first, second, at, force, torque, Vector3D.Cross(at - centerFirst, force) + torque, Vector3D.Cross(at - centerSecond, force) + torque);

    public Lever Reversed() => new(First, Second, At, -Force, -Torque, -TurnFirst, -TurnSecond);
}

/// <summary>今の配置での、関節でつながった物体の組。</summary>
/// <remarks>
/// 関節が許さない動きの成分 J v を、決めた値にする力積を、すべての関節について同時に、直接解く。
/// 組の1つに力積を加えた時の全体の動きも、関節を通して伝わる分まで含めて求める。
/// </remarks>
internal sealed class Linkage
{
    /// <summary>まとまりの動きの中心、向き、1 ÷ 質量、慣性モーメントの逆。</summary>
    internal readonly record struct Place(Vector3D Center, QuaternionD Turn, double Lightness, Matrix Inverse)
    {
        /// <summary>空間に固定した、動かない相手。</summary>
        public static readonly Place Space = new(Vector3D.Zero, QuaternionD.Identity, 0, new());
    }

    /// <summary>力積を1つ加えた時の、まとまりごとの速度と角速度の変化。</summary>
    private readonly record struct Move(Vector3D Velocity, Vector3D Angular);

    private readonly Place[] places;
    private readonly int[] members;
    private readonly Lever[] levers;
    private readonly (Move First, Move Second)[] moves;
    private readonly Dictionary<int, Move[][]> replies = [];
    // 対角を 1 にそろえた K = J M⁻¹ Jᵀ を L Lᵀ に分けたもの。order は、条件を消していく順番。
    private readonly double[] scale;
    private readonly int[] order;
    /// <summary>L の列。Rows は、対角より下で 0 でない行（order での番号）。</summary>
    private readonly (double Pivot, int[] Rows, double[] Values)[] columns;
    /// <summary>まとまりごとの、力を及ぼす条件の番号。</summary>
    private readonly Dictionary<int, List<int>> touching;

    /// <param name="places">すべてのまとまり。最後は Place.Space。</param>
    /// <param name="members">この組で動くまとまりの番号。</param>
    /// <param name="levers">関節が許さない動き。後ろに、抵抗を受ける動きと、モーターが速さを決める動きを続ける。</param>
    /// <param name="give">後ろに続けた動きの、力積1つで残る速さ。抵抗が無限に強ければ 0 で、許さない動きと同じになる。</param>
    /// <param name="depth">つなぎ方に輪が無い時の、まとまりごとの、根から数えた関節の数。輪があれば null。</param>
    public Linkage(Place[] places, int[] members, Lever[] levers, double[]? give = null, int[]? depth = null)
    {
        (this.places, this.members, this.levers) = (places, members, levers);
        Hard = levers.Length - (give?.Length ?? 0);
        var n = levers.Length;
        // それぞれの条件の単位の力積で、両側のまとまりが動く速さ。
        moves = [.. levers.Select(l => (Of(l.First, l.Force, l.TurnFirst), Of(l.Second, l.Force, l.TurnSecond)))];
        Move Of(int g, Vector3D force, Vector3D turn) => new(force * places[g].Lightness, places[g].Inverse * turn);
        touching = members.ToDictionary(m => m, _ => new List<int>());
        for (var i = 0; i < n; i++)
        {
            touching.GetValueOrDefault(levers[i].First)?.Add(i);
            touching.GetValueOrDefault(levers[i].Second)?.Add(i);
        }
        double Stiff(int i, int j) => Free(i, j) + (i == j && i >= Hard ? give![i - Hard] : 0);
        scale = [.. Enumerable.Range(0, n).Select(i => Stiff(i, i) is > 0 and var k ? 1 / Math.Sqrt(k) : 0)];
        order = [.. Enumerable.Range(0, n)];
        columns = new (double, int[], double[])[n];
        for (var i = 0; i < n; i++)
            columns[i] = (0, [], []);
        var full = ArrayPool<double>.Shared.Rent(n * n);
        try
        {
            if (depth is null)
                Pivoted(Stiff, full);
            else
                Tree(Stiff, full, depth);
        }
        finally
        {
            ArrayPool<double>.Shared.Return(full);
        }
    }

    /// <summary>つなぎ方に輪が無い時。先の関節から順に消せば、隣り合う関節の条件どうしの所だけが 0 でなく、条件の数に比例する手間で済む。</summary>
    private void Tree(Func<int, int, double> stiff, double[] full, int[] depth)
    {
        var n = levers.Length;
        int Far(in Lever l) => depth[l.First] > depth[l.Second] ? l.First : l.Second;
        Array.Sort([.. order.Select(i => (-depth[Far(levers[i])], i))], order);
        var place = new int[n];
        for (var i = 0; i < n; i++)
            place[order[i]] = i;
        for (var i = 0; i < n; i++)
        {
            // 先の側のまとまりにつながる関節は、もう消えている。残りは、根の側で隣り合うものだけ。
            var l = levers[order[i]];
            var far = Far(l);
            var near = far == l.First ? l.Second : l.First;
            int[] rows = [.. touching[touching.ContainsKey(near) ? near : far].Select(k => place[k]).Where(k => k > i).Order()];
            columns[i] = (0, rows, new double[rows.Length]);
            full[i * n + i] = stiff(order[i], order[i]) * scale[order[i]] * scale[order[i]];
            foreach (var r in rows)
                full[r * n + i] = stiff(order[r], order[i]) * scale[order[r]] * scale[order[i]];
        }
        for (var i = 0; i < n; i++)
        {
            var (_, rows, values) = columns[i];
            if (!(full[i * n + i] > 1e-12))
            {
                columns[i] = (0, [], []);
                continue;
            }
            var pivot = Math.Sqrt(full[i * n + i]);
            for (var a = 0; a < rows.Length; a++)
            {
                values[a] = full[rows[a] * n + i] / pivot;
                for (var b = 0; b <= a; b++)
                    full[rows[a] * n + rows[b]] -= values[a] * values[b];
            }
            columns[i] = (pivot, rows, values);
        }
    }

    /// <summary>輪になったつなぎ方では、条件の一部が重なる。軸を選びながら分け、重なった条件は省く。</summary>
    private void Pivoted(Func<int, int, double> stiff, double[] full)
    {
        var n = levers.Length;
        for (var i = 0; i < n; i++)
            for (var j = 0; j <= i; j++)
                full[i * n + j] = full[j * n + i] = stiff(i, j);
        var lower = order.Select(_ => new double[n]).ToArray();
        var rest = scale.Select(s => s > 0 ? 1.0 : 0).ToArray();
        for (var rank = 0; rank < n; rank++)
        {
            var best = rank;
            for (var i = rank + 1; i < n; i++)
                if (rest[order[i]] > rest[order[best]])
                    best = i;
            if (rest[order[best]] < 1e-9)
                break;
            (order[rank], order[best]) = (order[best], order[rank]);
            (lower[rank], lower[best]) = (lower[best], lower[rank]);
            var (p, own) = (order[rank], lower[rank]);
            var pivot = own[rank] = Math.Sqrt(rest[p]);
            for (var i = rank + 1; i < n; i++)
            {
                var (q, row) = (order[i], lower[i]);
                row[rank] = (full[p * n + q] * scale[p] * scale[q] - Dot(own, row, rank)) / pivot;
                rest[q] -= row[rank] * row[rank];
            }
        }
        for (var c = 0; c < n && lower[c][c] > 0; c++)
        {
            int[] rows = [.. Enumerable.Range(c + 1, n - c - 1).Where(r => lower[r][r] > 0)];
            columns[c] = (lower[c][c], rows, [.. rows.Select(r => lower[r][c])]);
        }
    }

    /// <summary>a と b の、初めの count 個の成分の内積。</summary>
    private static double Dot(double[] a, double[] b, int count)
    {
        var (sum, i, wide) = (Vector<double>.Zero, 0, Vector<double>.Count);
        for (; i <= count - wide; i += wide)
            sum += new Vector<double>(a, i) * new Vector<double>(b, i);
        var total = Vector.Sum(sum);
        for (; i < count; i++)
            total += a[i] * b[i];
        return total;
    }

    public IReadOnlyList<Lever> Levers => levers;
    /// <summary>levers のうち、関節が許さない動きの数。</summary>
    public int Hard { get; }
    public IReadOnlyList<int> Members => members;

    /// <summary>独立な条件だけの、最も大きい値。</summary>
    public double Largest(double[] values) => Enumerable.Range(0, order.Length).Where(i => columns[i].Pivot > 0 && order[i] < Hard).Select(i => Math.Abs(values[order[i]])).DefaultIfEmpty(0).Max();

    /// <summary>関節が無いとした時の、条件 b の単位の力積で動く、条件 a の成分。</summary>
    private double Free(int a, int b)
    {
        var (l, m) = (levers[a], levers[b]);
        var sum = 0.0;
        if (l.First == m.First) sum += Along(l.Force, l.TurnFirst, moves[b].First);
        if (l.First == m.Second) sum -= Along(l.Force, l.TurnFirst, moves[b].Second);
        if (l.Second == m.First) sum -= Along(l.Force, l.TurnSecond, moves[b].First);
        if (l.Second == m.Second) sum += Along(l.Force, l.TurnSecond, moves[b].Second);
        return sum;
    }

    private static double Along(Vector3D force, Vector3D turn, in Move move) => Vector3D.Dot(force, move.Velocity) + Vector3D.Dot(turn, move.Angular);

    /// <summary>K x = right を解く。重なった条件の力積は 0 とする。</summary>
    public double[] Solve(double[] right)
    {
        var n = levers.Length;
        var y = new double[n];
        for (var i = 0; i < n; i++)
            y[i] = right[order[i]] * scale[order[i]];
        for (var i = 0; i < n; i++)
        {
            var (pivot, rows, values) = columns[i];
            if (pivot == 0)
            {
                y[i] = 0;
                continue;
            }
            var x = y[i] /= pivot;
            for (var k = 0; k < rows.Length; k++)
                y[rows[k]] -= values[k] * x;
        }
        for (var i = n - 1; i >= 0; i--)
        {
            var (pivot, rows, values) = columns[i];
            if (pivot == 0)
                continue;
            var x = y[i];
            for (var k = 0; k < rows.Length; k++)
                x -= values[k] * y[rows[k]];
            y[i] = x / pivot;
        }
        var push = new double[n];
        for (var i = 0; i < n; i++)
            push[order[i]] = y[i] * scale[order[i]];
        return push;
    }

    /// <summary>まとまり body の中心に、力積と角力積の単位の成分（X・Y・Z、X・Y・Z の順）を加えた時の、members のそれぞれの動き。</summary>
    private Move[][] Reply(int body)
    {
        if (replies.TryGetValue(body, out var known))
            return known;
        var made = new Move[6][];
        Vector3D[] axes = [Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ];
        for (var i = 0; i < 6; i++)
        {
            var velocity = i < 3 ? axes[i] * places[body].Lightness : Vector3D.Zero;
            var angular = i < 3 ? Vector3D.Zero : places[body].Inverse * axes[i - 3];
            var start = new Move(velocity, angular);
            var right = new double[levers.Length];
            foreach (var k in touching[body])
            {
                var l = levers[k];
                right[k] = (l.First == body ? Along(l.Force, l.TurnFirst, start) : 0) - (l.Second == body ? Along(l.Force, l.TurnSecond, start) : 0);
            }
            var push = Solve(right);
            made[i] = [.. members.Select(m =>
            {
                var (force, turn) = Sum(m, push);
                var (v, w) = (force * places[m].Lightness, places[m].Inverse * turn);
                return m == body ? new Move(v + velocity, w + angular) : new Move(v, w);
            })];
        }
        return replies[body] = made;
    }

    /// <summary>力積の組が、まとまり body に与える力積と、中心のまわりの角力積。</summary>
    public (Vector3D Impulse, Vector3D Turn) Sum(int body, double[] push)
    {
        var (force, turn) = (Vector3D.Zero, Vector3D.Zero);
        foreach (var i in touching[body])
        {
            if (levers[i].First == body)
                (force, turn) = (force - levers[i].Force * push[i], turn - levers[i].TurnFirst * push[i]);
            if (levers[i].Second == body)
                (force, turn) = (force + levers[i].Force * push[i], turn + levers[i].TurnSecond * push[i]);
        }
        return (force, turn);
    }

    /// <summary>まとまり body に力積と角力積を加えた時の動きを、関節を通して動く物も含めて、速度と角速度に足す。</summary>
    /// <param name="watched">速度を足す物の、members での番号。</param>
    public void Kick(int body, Vector3D impulse, Vector3D turn, Vector3D[] velocity, Vector3D[] angular, int[] watched)
    {
        var reply = Reply(body);
        ReadOnlySpan<double> parts = [impulse.X, impulse.Y, impulse.Z, turn.X, turn.Y, turn.Z];
        for (var i = 0; i < 6; i++)
        {
            if (parts[i] == 0)
                continue;
            foreach (var m in watched)
            {
                velocity[members[m]] += reply[i][m].Velocity * parts[i];
                angular[members[m]] += reply[i][m].Angular * parts[i];
            }
        }
    }
}

/// <summary>力積を1つずつ加えながら変わっていく、各まとまりの速度と角速度。向きは変わらないとする。関節でつながった物には、力積がすぐに伝わる。</summary>
internal sealed class Speeds
{
    private readonly Linkage.Place[] places;
    private readonly Linkage?[] chain;
    private readonly Vector3D[] velocity, angular;
    private readonly Dictionary<Linkage, int[]> watched = [];

    /// <param name="places">すべてのまとまり。最後は、空間に固定した相手。</param>
    /// <param name="chain">まとまりごとの、関節でつながった組。無ければ null。</param>
    /// <param name="watch">速度を使うまとまり。省くと、すべての速度を追う。</param>
    public Speeds(Linkage.Place[] places, Linkage?[] chain, Vector3D[] velocity, Vector3D[] angular, IReadOnlySet<int>? watch = null)
    {
        (this.places, this.chain, this.velocity, this.angular) = (places, chain, velocity, angular);
        foreach (var links in chain.OfType<Linkage>().Distinct())
            watched[links] = [.. links.Members.Index().Where(m => watch?.Contains(m.Item) ?? true).Select(m => m.Index)];
    }

    /// <summary>すべての速度を 0 にする。</summary>
    public void Stop()
    {
        Array.Clear(velocity);
        Array.Clear(angular);
    }

    /// <summary>関節が許さない動きの成分が target になるまで、関節の力積を加える。</summary>
    public void Aim(Linkage links, double[]? target)
    {
        var push = links.Solve([.. links.Levers.Select((l, i) => (target?[i] ?? 0) - Rate(l))]);
        foreach (var m in links.Members)
        {
            var (impulse, turn) = links.Sum(m, push);
            velocity[m] += impulse * places[m].Lightness;
            angular[m] += places[m].Inverse * turn;
        }
    }

    /// <summary>まとまり First から見た Second の動きの、この向きの成分。</summary>
    public double Rate(in Lever l) =>
        Vector3D.Dot(l.Force, velocity[l.Second] - velocity[l.First]) + Vector3D.Dot(l.TurnSecond, angular[l.Second]) - Vector3D.Dot(l.TurnFirst, angular[l.First]);

    /// <summary>組 a の点から見た、組 b の点の速度。</summary>
    public Vector3D Slip(int a, Vector3D armA, int b, Vector3D armB) =>
        velocity[b] + Vector3D.Cross(angular[b], armB) - velocity[a] - Vector3D.Cross(angular[a], armA);

    public void Kick(int a, Vector3D armA, int b, Vector3D armB, Vector3D impulse)
    {
        Kick(a, -impulse, Vector3D.Cross(armA, -impulse));
        Kick(b, impulse, Vector3D.Cross(armB, impulse));
    }

    public void Kick(in Lever l, double push)
    {
        Kick(l.First, l.Force * -push, l.TurnFirst * -push);
        Kick(l.Second, l.Force * push, l.TurnSecond * push);
    }

    private void Kick(int body, Vector3D impulse, Vector3D turn)
    {
        if (chain[body] is { } links)
        {
            links.Kick(body, impulse, turn, velocity, angular, watched[links]);
            return;
        }
        velocity[body] += impulse * places[body].Lightness;
        angular[body] += places[body].Inverse * turn;
    }

    /// <summary>触れた点を力積 p で押し合った時に、互いの速度が G p だけ変わる行列 G。</summary>
    public Matrix Give(int a, Vector3D armA, int b, Vector3D armB)
    {
        // 動きの変化は力積に比例するので、止まった状態から1回だけ押してみる。
        var trial = chain[a] is null && chain[b] is null ? null : new Speeds(places, chain, new Vector3D[places.Length], new Vector3D[places.Length], new HashSet<int> { a, b });
        Vector3D Push(Vector3D way)
        {
            if (trial is null)
                return way * (places[a].Lightness + places[b].Lightness) + Vector3D.Cross(places[a].Inverse * Vector3D.Cross(armA, way), armA) + Vector3D.Cross(places[b].Inverse * Vector3D.Cross(armB, way), armB);
            Array.Clear(trial.velocity);
            Array.Clear(trial.angular);
            trial.Kick(a, armA, b, armB, way);
            return trial.Slip(a, armA, b, armB);
        }
        var (x, y, z) = (Push(Vector3D.UnitX), Push(Vector3D.UnitY), Push(Vector3D.UnitZ));
        return new(x.X, y.Y, z.Z, (x.Y + y.X) / 2, (y.Z + z.Y) / 2, (z.X + x.Z) / 2);
    }

    /// <summary>力積1つで変わる速さ。</summary>
    public double Softness(in Lever l)
    {
        if (chain[l.First] is null && chain[l.Second] is null)
            return Free(l);
        var trial = new Speeds(places, chain, new Vector3D[places.Length], new Vector3D[places.Length], new HashSet<int> { l.First, l.Second });
        trial.Kick(l, 1);
        return trial.Rate(l);
    }

    /// <summary>関節が無いとした時の、同じ値。</summary>
    public double Free(in Lever l) => Vector3D.Dot(l.Force, l.Force) * (places[l.First].Lightness + places[l.Second].Lightness)
        + Vector3D.Dot(l.TurnFirst, places[l.First].Inverse * l.TurnFirst) + Vector3D.Dot(l.TurnSecond, places[l.Second].Inverse * l.TurnSecond);
}
