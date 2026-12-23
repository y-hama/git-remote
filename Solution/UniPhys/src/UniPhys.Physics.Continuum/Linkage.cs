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
    private readonly Dictionary<int, Move[][]> replies = [];
    // 対角を 1 にそろえた K = J M⁻¹ Jᵀ を、軸を選びながら L Lᵀ に分けたもの。
    private readonly double[] scale;
    private readonly int[] order;
    private readonly double[,] lower;
    /// <summary>互いに独立な条件の数。輪になったつなぎ方では、条件の一部が重なる。</summary>
    private readonly int rank;

    /// <param name="places">すべてのまとまり。最後は Place.Space。</param>
    /// <param name="members">この組で動くまとまりの番号。</param>
    /// <param name="levers">関節が許さない動き。</param>
    public Linkage(Place[] places, int[] members, Lever[] levers)
    {
        (this.places, this.members, this.levers) = (places, members, levers);
        var n = levers.Length;
        var k = new double[n, n];
        for (var i = 0; i < n; i++)
        for (var j = 0; j <= i; j++)
            k[i, j] = k[j, i] = Free(levers[i], levers[j]);
        scale = [.. Enumerable.Range(0, n).Select(i => k[i, i] > 0 ? 1 / Math.Sqrt(k[i, i]) : 0)];
        order = [.. Enumerable.Range(0, n)];
        lower = new double[n, n];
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
            for (var c = 0; c < rank; c++)
                (lower[rank, c], lower[best, c]) = (lower[best, c], lower[rank, c]);
            var p = order[rank];
            var pivot = lower[rank, rank] = Math.Sqrt(rest[p]);
            for (var i = rank + 1; i < n; i++)
            {
                var q = order[i];
                var sum = k[p, q] * scale[p] * scale[q];
                for (var c = 0; c < rank; c++)
                    sum -= lower[rank, c] * lower[i, c];
                lower[i, rank] = sum / pivot;
                rest[q] -= lower[i, rank] * lower[i, rank];
            }
        }
    }

    public IReadOnlyList<Lever> Levers => levers;
    public IReadOnlyList<int> Members => members;

    /// <summary>独立な条件だけの、最も大きい値。</summary>
    public double Largest(double[] values) => Enumerable.Range(0, rank).Select(i => Math.Abs(values[order[i]])).DefaultIfEmpty(0).Max();

    /// <summary>関節が無いとした時の、b の力積で動く a の成分。</summary>
    private double Free(in Lever a, in Lever b)
    {
        double Side(int g, Vector3D force, Vector3D turn, Vector3D other, Vector3D spun) =>
            Vector3D.Dot(force, other) * places[g].Lightness + Vector3D.Dot(turn, places[g].Inverse * spun);
        var sum = 0.0;
        if (a.First == b.First) sum += Side(a.First, a.Force, a.TurnFirst, b.Force, b.TurnFirst);
        if (a.First == b.Second) sum -= Side(a.First, a.Force, a.TurnFirst, b.Force, b.TurnSecond);
        if (a.Second == b.First) sum -= Side(a.Second, a.Force, a.TurnSecond, b.Force, b.TurnFirst);
        if (a.Second == b.Second) sum += Side(a.Second, a.Force, a.TurnSecond, b.Force, b.TurnSecond);
        return sum;
    }

    /// <summary>K x = right を解く。重なった条件の力積は 0 とする。</summary>
    public double[] Solve(double[] right)
    {
        var y = new double[rank];
        for (var i = 0; i < rank; i++)
        {
            var sum = right[order[i]] * scale[order[i]];
            for (var c = 0; c < i; c++)
                sum -= lower[i, c] * y[c];
            y[i] = sum / lower[i, i];
        }
        for (var i = rank - 1; i >= 0; i--)
        {
            for (var r = i + 1; r < rank; r++)
                y[i] -= lower[r, i] * y[r];
            y[i] /= lower[i, i];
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
            var push = Solve([.. levers.Select(l => (l.First == body ? Vector3D.Dot(l.Force, velocity) + Vector3D.Dot(l.TurnFirst, angular) : 0)
                - (l.Second == body ? Vector3D.Dot(l.Force, velocity) + Vector3D.Dot(l.TurnSecond, angular) : 0))]);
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

    /// <summary>触れた点を向き way に単位の力積で押し合った時の、近づく速さの変化。</summary>
    public double Softness(int a, Vector3D armA, int b, Vector3D armB, Vector3D way) => Softness(a, armA, b, armB, way, way);

    /// <summary>向き way の単位の力積で変わる、向き look の速さ。</summary>
    public double Softness(int a, Vector3D armA, int b, Vector3D armB, Vector3D look, Vector3D way) =>
        Softness(new(a, b, default, look, default, Vector3D.Cross(armA, look), Vector3D.Cross(armB, look)), new(a, b, default, way, default, Vector3D.Cross(armA, way), Vector3D.Cross(armB, way)));

    public double Softness(in Lever l) => Softness(l, l);

    /// <summary>関節が無いとした時の、同じ値。</summary>
    public double Free(in Lever l) => Vector3D.Dot(l.Force, l.Force) * (places[l.First].Lightness + places[l.Second].Lightness)
        + Vector3D.Dot(l.TurnFirst, places[l.First].Inverse * l.TurnFirst) + Vector3D.Dot(l.TurnSecond, places[l.Second].Inverse * l.TurnSecond);

    private double Softness(in Lever look, in Lever way)
    {
        if (chain[way.First] is null && chain[way.Second] is null)
            return Vector3D.Dot(look.Force, way.Force) * (places[way.First].Lightness + places[way.Second].Lightness)
                + Vector3D.Dot(look.TurnFirst, places[way.First].Inverse * way.TurnFirst) + Vector3D.Dot(look.TurnSecond, places[way.Second].Inverse * way.TurnSecond);
        // 動きの変化は力積に比例するので、止まった状態から1回だけ押してみる。
        var trial = new Speeds(places, chain, new Vector3D[places.Length], new Vector3D[places.Length]);
        trial.Kick(way, 1);
        return trial.Rate(look);
    }
}
