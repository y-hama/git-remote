using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つずつ直しても解き切れない時に、行どうしの効き方を行列にまとめて解く（半平滑ニュートン法）。</summary>
/// <remarks>
/// 行 j の力積1つで、行 i の速さは A[i, j] だけ変わる。押すか、滑るかを仮に決めると、残りは連立1次方程式になる。解いた答えで決め直し、
/// 変わらなくなれば正確な解である。GPU で解く方（BatchStep）と同じ式である。
/// </remarks>
public sealed partial class RigidSolver
{
    /// <summary>まとめて解く行の数の上限。行列は行の2乗の大きさになる。</summary>
    private const int mostDense = 192;

    /// <summary>解き切れないまま先へ進んだ回数と、その時に残った速さの誤りの最大（m/s）。</summary>
    public (long Count, double Worst) Unsettled { get; private set; }

    /// <summary>
    /// 解き残しを確かめ、残っていればまとめて解く。動く物を介してつながらない点どうしは、力が伝わらないので、組ごとに分けて解く
    /// （床のような動かない物は、組をつながない）。行列が小さくなり、解けていない組だけを解き直せる。
    /// </summary>
    private void Settle(Linkage[] own, Speeds now, List<Support> held, List<Drive> drives)
    {
        var root = Enumerable.Range(0, groups.Length + 1).ToArray();
        int Root(int g) => root[g] == g ? g : root[g] = Root(root[g]);
        bool Moves(int g) => g < groups.Length && groups[g].Moves;
        void Join(int a, int b)
        {
            if (Moves(a) && Moves(b))
                root[Root(a)] = Root(b);
        }
        foreach (var s in held)
            Join(s.A, s.B);
        foreach (var d in drives)
            Join(d.Lever.First, d.Lever.Second);
        foreach (var j in joints)
            Join(j.A, j.B);
        int Key(int a, int b) => Moves(a) ? Root(a) : Moves(b) ? Root(b) : groups.Length;
        var contacts = held.ToLookup(s => Key(s.A, s.B));
        var motors = drives.ToLookup(d => Key(d.Lever.First, d.Lever.Second));
        foreach (var key in contacts.Select(g => g.Key).Union(motors.Select(g => g.Key)))
            if (key < groups.Length)
                SettleIsland(own, now, [.. contacts[key]], [.. motors[key]]);
    }

    private void SettleIsland(Linkage[] own, Speeds now, List<Support> held, List<Drive> drives)
    {
        // 1回直すだけの小さな変化は、解けたことを表さない（収束が遅いと、誤りが大きくても変化は小さい）。速さに残った誤りで調べる。
        // 力積が作る速さの変化に比べて <see cref="BatchSize.Exact"/> まで小さければ、解けている。
        var left = Left(now, held, drives);
        var made = 0.0;
        foreach (var s in held)
            if (s.NormalMass > 0)
                made = Math.Max(made, s.Push / s.NormalMass);
        foreach (var d in drives)
            made = Math.Max(made, Math.Abs(d.Push) * d.Softness);
        if (left <= BatchSize.Exact * made)
            return;
        if (held.Count * 3 + drives.Count <= mostDense && Balance(own, now, held, drives))
            return;
        Unsettled = (Unsettled.Count + 1, Math.Max(Unsettled.Worst, left));
    }

    /// <summary>触れた点とモーターの所の速度だけを追う、止まった状態。</summary>
    private Speeds Still(Linkage[] own, List<Support> held, List<Drive> drives)
    {
        var places = Places();
        var watch = held.SelectMany(s => new[] { s.A, s.B }).Concat(drives.SelectMany(d => new[] { d.Lever.First, d.Lever.Second })).ToHashSet();
        return new(places, Chains(own), new Vector3D[places.Length], new Vector3D[places.Length], watch);
    }

    /// <summary>今の力積をもう1回直すと変わる分を、速さで表した最大。</summary>
    private static double Left(Speeds now, List<Support> held, List<Drive> drives)
    {
        var worst = 0.0;
        foreach (var s in held)
        {
            var slip = now.Slip(s.A, s.ArmA, s.B, s.ArmB);
            var push = Math.Max(0, s.Push - (Vector3D.Dot(slip, s.Normal) + s.Bound) * s.NormalMass);
            if (s.NormalMass > 0)
                worst = Math.Max(worst, Math.Abs(push - s.Push) / s.NormalMass);
            if (s.Friction == 0 || s.SlideMass == 0)
                continue;
            var (u, v) = (s.SlideU - Vector3D.Dot(slip, s.U) * s.SlideMass, s.SlideV - Vector3D.Dot(slip, s.V) * s.SlideMass);
            var (length, limit) = (Math.Sqrt(u * u + v * v), s.Friction * s.Push);
            if (length > limit)
                (u, v) = (u * limit / length, v * limit / length);
            worst = Math.Max(worst, Math.Max(Math.Abs(u - s.SlideU), Math.Abs(v - s.SlideV)) / s.SlideMass);
        }
        foreach (var d in drives)
            worst = Math.Max(worst, Math.Abs(d.Next(now.Rate(d.Lever)) - d.Push) * d.Softness);
        return worst;
    }

    private bool Balance(Linkage[] own, Speeds now, List<Support> held, List<Drive> drives)
    {
        var (count, rows) = (held.Count, held.Count * 3 + drives.Count);
        // 行列 A。止まった状態に、力積を1つずつ加えて求める。
        var trial = Still(own, held, drives);
        var a = new double[rows, rows];
        var push = new double[rows];
        var free = new double[rows];
        double Read(Speeds speeds, int i)
        {
            if (i >= count * 3)
                return speeds.Rate(drives[i - count * 3].Lever);
            var s = held[i / 3];
            return Vector3D.Dot(speeds.Slip(s.A, s.ArmA, s.B, s.ArmB), (i % 3) switch { 0 => s.Normal, 1 => s.U, _ => s.V });
        }
        void Kick(Speeds speeds, int j, double size)
        {
            if (j >= count * 3)
            {
                speeds.Kick(drives[j - count * 3].Lever, size);
                return;
            }
            var s = held[j / 3];
            speeds.Kick(s.A, s.ArmA, s.B, s.ArmB, (j % 3) switch { 0 => s.Normal, 1 => s.U, _ => s.V } * size);
        }
        for (var j = 0; j < rows; j++)
        {
            trial.Stop();
            Kick(trial, j, 1);
            for (var i = 0; i < rows; i++)
                a[i, j] = Read(trial, i);
            push[j] = j >= count * 3 ? drives[j - count * 3].Push : (j % 3) switch { 0 => held[j / 3].Push, 1 => held[j / 3].SlideU, _ => held[j / 3].SlideV };
        }
        var first = push.ToArray();
        // 力積が無い時の速さ。
        for (var i = 0; i < rows; i++)
        {
            free[i] = Read(now, i);
            for (var j = 0; j < rows; j++)
                free[i] -= a[i, j] * push[j];
        }
        var rate = new double[rows];
        void Rates()
        {
            for (var i = 0; i < rows; i++)
            {
                var sum = free[i];
                for (var j = 0; j < rows; j++)
                    sum += a[i, j] * push[j];
                rate[i] = sum;
            }
        }
        var give = Math.Sqrt(double.BitIncrement(1) - 1);
        // 触れた点の柔らかさは、どの点も同じにする（BatchStep.Balance の Stiffness と同じ）。
        var typical = held.Count > 0 ? held.Average(s => s.NormalMass) : 0;
        var stiffness = typical > 0 ? 1 / typical : 0;
        var hardest = held.Count > 0 ? held.Max(s => s.Hardness) : 0;
        var softness = held.Select(s => stiffness * Math.Min(100, hardest / s.Hardness)).ToArray();
        var equation = new double[rows, rows];
        var right = new double[rows];
        void Known(int row, double value)
        {
            for (var j = 0; j < rows; j++)
                equation[row, j] = j == row ? 1 : 0;
            right[row] = value;
        }
        void Aimed(int row, double goal, double mass, bool soft)
        {
            for (var j = 0; j < rows; j++)
                equation[row, j] = a[row, j] * mass;
            equation[row, row] += row < count * 3 ? give * softness[row / 3] * mass : give;
            right[row] = (goal - free[row]) * mass + (soft ? 0 : give * push[row]);
        }
        (double Push, double U, double V, bool Slips) Judged(int i, bool soft)
        {
            var (s, row, keep) = (held[i], i * 3, soft ? 1 - give * softness[i] * held[i].NormalMass : 1);
            var next = Math.Max(0, push[row] * keep - (rate[row] + s.Bound) * s.NormalMass);
            if (!(s.Friction > 0) || s.SlideMass == 0)
                return (next, 0, 0, false);
            keep = soft ? 1 - give * softness[i] * s.SlideMass : 1;
            var (u, v) = (push[row + 1] * keep - rate[row + 1] * s.SlideMass, push[row + 2] * keep - rate[row + 2] * s.SlideMass);
            return (next, u, v, u * u + v * v > s.Friction * next * s.Friction * next);
        }
        void SetContact(int i, bool soft)
        {
            var (s, row) = (held[i], i * 3);
            var (next, u, v, slips) = Judged(i, soft);
            if (next == 0)
            {
                for (var k = 0; k < 3; k++)
                    Known(row + k, 0);
                return;
            }
            Aimed(row, -s.Bound, s.NormalMass, soft);
            if (!(s.Friction > 0) || s.SlideMass == 0)
            {
                Known(row + 1, 0);
                Known(row + 2, 0);
                return;
            }
            if (!slips)
            {
                Aimed(row + 1, 0, s.SlideMass, soft);
                Aimed(row + 2, 0, s.SlideMass, soft);
                return;
            }
            // 滑る点: 摩擦 = 摩擦係数 × 支える力 × 滑りと逆の向き。向きの変わり方も、1次の式で入れる。
            var length = Math.Sqrt(u * u + v * v);
            (u, v) = (u / length, v / length);
            var turn = s.Friction * next / length;
            double uu = turn * v * v, vv = turn * u * u, uv = -turn * u * v;
            for (var j = 0; j < rows; j++)
            {
                double x = s.SlideMass * a[row + 1, j], y = s.SlideMass * a[row + 2, j];
                equation[row + 1, j] = uu * x + uv * y;
                equation[row + 2, j] = uv * x + vv * y;
            }
            equation[row + 1, row] -= s.Friction * u;
            equation[row + 2, row] -= s.Friction * v;
            equation[row + 1, row + 1] += 1 - uu;
            equation[row + 1, row + 2] -= uv;
            equation[row + 2, row + 1] -= uv;
            equation[row + 2, row + 2] += 1 - vv;
            double su = s.SlideMass * free[row + 1], sv = s.SlideMass * free[row + 2];
            right[row + 1] = -(uu * su + uv * sv);
            right[row + 2] = -(uv * su + vv * sv);
        }
        (double Next, bool Free) JudgedDrive(int d)
        {
            var (drive, row) = (drives[d], count * 3 + d);
            var end = drive.Kind == DriveKind.End;
            var next = end ? push[row] - (rate[row] + drive.Aim) / drive.Softness : push[row] + (drive.Aim - rate[row]) / drive.Softness;
            return (end ? Math.Max(0, next) : Math.Clamp(next, -drive.Most, drive.Most), end ? next > 0 : Math.Abs(next) < drive.Most);
        }
        void SetDriven(int d)
        {
            var (drive, row) = (drives[d], count * 3 + d);
            var (next, open) = JudgedDrive(d);
            if (open && drive.Softness > 0)
                Aimed(row, drive.Kind == DriveKind.End ? -drive.Aim : drive.Aim, 1 / drive.Softness, false);
            else
                Known(row, drive.Softness > 0 ? next : 0);
        }
        bool Settled(bool soft)
        {
            var tolerance = soft ? 1e-3 : 1e-7;
            var (change, size) = (0.0, 0.0);
            for (var i = 0; i < count; i++)
            {
                var row = i * 3;
                var (next, u, v, slips) = Judged(i, soft);
                if (slips)
                {
                    var share = held[i].Friction * next / Math.Sqrt(u * u + v * v);
                    (u, v) = (u * share, v * share);
                }
                size = Math.Max(size, next);
                change = Math.Max(change, Math.Max(Math.Abs(next - push[row]), Math.Max(Math.Abs(u - push[row + 1]), Math.Abs(v - push[row + 2]))));
            }
            var settled = change <= tolerance * size;
            for (var d = 0; d < drives.Count; d++)
            {
                var (next, _) = JudgedDrive(d);
                settled &= Math.Abs(next - push[count * 3 + d]) <= tolerance * Math.Max(Math.Abs(next), Math.Max(size, drives[d].Scale));
            }
            return settled;
        }
        Rates();
        var softening = count > 0;
        for (var round = 0; round < 16; round++)
        {
            for (var i = 0; i < count; i++)
                SetContact(i, softening);
            for (var d = 0; d < drives.Count; d++)
                SetDriven(d);
            if (!Eliminate(equation, right, push))
                return false;
            Rates();
            var settled = Settled(softening);
            if (settled && !softening)
            {
                for (var j = 0; j < rows; j++)
                    Kick(now, j, push[j] - first[j]);
                for (var i = 0; i < count; i++)
                    (held[i].Push, held[i].SlideU, held[i].SlideV) = (push[i * 3], push[i * 3 + 1], push[i * 3 + 2]);
                for (var d = 0; d < drives.Count; d++)
                    drives[d].Push = push[count * 3 + d];
                return true;
            }
            softening &= !settled;
        }
        return false;
    }

    /// <summary>軸を選びながら消去して解く。解けなければ偽。equation と right は書き換わる。</summary>
    private static bool Eliminate(double[,] equation, double[] right, double[] solution)
    {
        var rows = right.Length;
        for (var k = 0; k < rows; k++)
        {
            var best = k;
            for (var i = k + 1; i < rows; i++)
                if (Math.Abs(equation[i, k]) > Math.Abs(equation[best, k]))
                    best = i;
            if (!(Math.Abs(equation[best, k]) > 1e-20))
                return false;
            if (best != k)
            {
                for (var j = k; j < rows; j++)
                    (equation[k, j], equation[best, j]) = (equation[best, j], equation[k, j]);
                (right[k], right[best]) = (right[best], right[k]);
            }
            for (var i = k + 1; i < rows; i++)
            {
                var share = equation[i, k] / equation[k, k];
                if (share == 0)
                    continue;
                for (var j = k + 1; j < rows; j++)
                    equation[i, j] -= share * equation[k, j];
                right[i] -= share * right[k];
            }
        }
        for (var i = rows - 1; i >= 0; i--)
        {
            var sum = right[i];
            for (var j = i + 1; j < rows; j++)
                sum -= equation[i, j] * solution[j];
            solution[i] = sum / equation[i, i];
        }
        return true;
    }
}
