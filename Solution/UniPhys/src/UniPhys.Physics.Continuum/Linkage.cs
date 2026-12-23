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

/// <summary>2つの物体をつなぐ関節。位置と軸は、時刻0のワールド座標。</summary>
/// <param name="First">1つ目の物体の番号。空間に留める時は RigidJoint.Space。Second も同じ。</param>
public sealed record RigidJoint(JointKind Kind, int First, int Second, Vector3D Point, Vector3D Axis)
{
    public const int Space = -1;

    /// <summary>動ける範囲。Hinge では角度 [rad]、Slide では距離 [m]。時刻0を 0 とする。Ball では High だけを使い、軸が傾ける角度とする。null なら限らない。</summary>
    public (double Low, double High)? Range { get; init; }
    /// <summary>動きに比例する抵抗。Hinge と Ball では [N·m·s]、Slide では [N·s/m]。</summary>
    public double Damping { get; init; }
    /// <summary>目指す速さと、出せる力の上限。Hinge では [rad/s] と [N·m]、Slide では [m/s] と [N]。Ball には無い。</summary>
    public (double Speed, double Most)? Motor { get; init; }
    /// <summary>つないだ物体どうしを、ぶつからせるか。</summary>
    public bool Collides { get; init; }
}

/// <summary>関節の今の状態。</summary>
/// <param name="Value">時刻0から動いた角度 [rad] か距離 [m]。Ball では、軸の傾き。</param>
/// <param name="Force">関節の点が受けている力 [N]。</param>
/// <param name="Torque">関節が、動ける向きのほかに受けている力のモーメント [N·m]。</param>
public readonly record struct JointState(double Value, double Force, double Torque);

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
    // 対角を 1 にそろえた K = J M⁻¹ Jᵀ を、軸を選びながら L Lᵀ に分けたもの。
    private readonly double[] scale;
    private readonly int[] order;
    private readonly double[][] lower;
    /// <summary>互いに独立な条件の数。輪になったつなぎ方では、条件の一部が重なる。</summary>
    private readonly int rank;

    /// <param name="places">すべてのまとまり。最後は Place.Space。</param>
    /// <param name="members">この組で動くまとまりの番号。</param>
    /// <param name="levers">関節が許さない動き。後ろに、抵抗を受ける動きを続ける。</param>
    /// <param name="give">抵抗を受ける動きの、力積1つで残る速さ。抵抗が無限に強ければ 0 で、許さない動きと同じになる。</param>
    public Linkage(Place[] places, int[] members, Lever[] levers, double[]? give = null)
    {
        (this.places, this.members, this.levers) = (places, members, levers);
        Hard = levers.Length - (give?.Length ?? 0);
        var n = levers.Length;
        // それぞれの条件の単位の力積で、両側のまとまりが動く速さ。
        moves = [.. levers.Select(l => (Of(l.First, l.Force, l.TurnFirst), Of(l.Second, l.Force, l.TurnSecond)))];
        Move Of(int g, Vector3D force, Vector3D turn) => new(force * places[g].Lightness, places[g].Inverse * turn);
        var k = new double[n][];
        for (var i = 0; i < n; i++)
        {
            k[i] = new double[n];
            for (var j = 0; j <= i; j++)
                k[i][j] = k[j][i] = Free(i, j) + (i == j && i >= Hard ? give![i - Hard] : 0);
        }
        scale = [.. Enumerable.Range(0, n).Select(i => k[i][i] > 0 ? 1 / Math.Sqrt(k[i][i]) : 0)];
        order = [.. Enumerable.Range(0, n)];
        lower = [.. order.Select(i => new double[n])];
        var rest = new double[n];
        for (var i = 0; i < n; i++)
            rest[i] = scale[i] > 0 ? 1 : 0;
        for (; rank < n; rank++)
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
                row[rank] = (k[p][q] * scale[p] * scale[q] - Dot(own, row, rank)) / pivot;
                rest[q] -= row[rank] * row[rank];
            }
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
    public double Largest(double[] values) => Enumerable.Range(0, rank).Where(i => order[i] < Hard).Select(i => Math.Abs(values[order[i]])).DefaultIfEmpty(0).Max();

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
        var y = new double[rank];
        for (var i = 0; i < rank; i++)
            y[i] = (right[order[i]] * scale[order[i]] - Dot(lower[i], y, i)) / lower[i][i];
        for (var i = rank - 1; i >= 0; i--)
        {
            y[i] /= lower[i][i];
            for (var c = 0; c < i; c++)
                y[c] -= lower[i][c] * y[i];
        }
        var x = new double[levers.Length];
        for (var i = 0; i < rank; i++)
            x[order[i]] = y[i] * scale[order[i]];
        return x;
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
            for (var k = 0; k < right.Length; k++)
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
        for (var i = 0; i < levers.Length; i++)
        {
            if (levers[i].First == body)
                (force, turn) = (force - levers[i].Force * push[i], turn - levers[i].TurnFirst * push[i]);
            if (levers[i].Second == body)
                (force, turn) = (force + levers[i].Force * push[i], turn + levers[i].TurnSecond * push[i]);
        }
        return (force, turn);
    }

    /// <summary>まとまり body に力積と角力積を加えた時の動きを、関節を通して動く物も含めて、速度と角速度に足す。</summary>
    public void Kick(int body, Vector3D impulse, Vector3D turn, Vector3D[] velocity, Vector3D[] angular)
    {
        var reply = Reply(body);
        ReadOnlySpan<double> parts = [impulse.X, impulse.Y, impulse.Z, turn.X, turn.Y, turn.Z];
        for (var i = 0; i < 6; i++)
        {
            if (parts[i] == 0)
                continue;
            for (var m = 0; m < members.Length; m++)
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

    /// <param name="places">すべてのまとまり。最後は、空間に固定した相手。</param>
    /// <param name="chain">まとまりごとの、関節でつながった組。無ければ null。</param>
    public Speeds(Linkage.Place[] places, Linkage?[] chain, Vector3D[] velocity, Vector3D[] angular) =>
        (this.places, this.chain, this.velocity, this.angular) = (places, chain, velocity, angular);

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
            links.Kick(body, impulse, turn, velocity, angular);
            return;
        }
        velocity[body] += impulse * places[body].Lightness;
        angular[body] += places[body].Inverse * turn;
    }

    /// <summary>触れた点を力積 p で押し合った時に、互いの速度が G p だけ変わる行列 G。</summary>
    public Matrix Give(int a, Vector3D armA, int b, Vector3D armB)
    {
        // 動きの変化は力積に比例するので、止まった状態から1回だけ押してみる。
        var trial = chain[a] is null && chain[b] is null ? null : new Speeds(places, chain, new Vector3D[places.Length], new Vector3D[places.Length]);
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
        var trial = new Speeds(places, chain, new Vector3D[places.Length], new Vector3D[places.Length]);
        trial.Kick(l, 1);
        return trial.Rate(l);
    }

    /// <summary>関節が無いとした時の、同じ値。</summary>
    public double Free(in Lever l) => Vector3D.Dot(l.Force, l.Force) * (places[l.First].Lightness + places[l.Second].Lightness)
        + Vector3D.Dot(l.TurnFirst, places[l.First].Inverse * l.TurnFirst) + Vector3D.Dot(l.TurnSecond, places[l.Second].Inverse * l.TurnSecond);
}
