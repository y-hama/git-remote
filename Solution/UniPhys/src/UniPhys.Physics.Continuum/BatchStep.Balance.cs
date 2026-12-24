using System.Numerics;
using System.Runtime.CompilerServices;

namespace UniPhys.Physics.Continuum;

/// <summary>力積の行が少ない時に、行どうしの効き方を小さな行列にまとめて解く。</summary>
/// <remarks>
/// 行 j の力積1つで、行 i の速さは A[i, j] だけ変わる。A を先に求めれば、物の動きを毎回計算し直さずに、行の数だけの連立方程式で力積が決まる。
/// </remarks>
internal static partial class BatchStep<T, TReal, TMemory>
{
    /// <summary>連立方程式を解き直す回数の上限。押す点、滑る点の組み合わせが決まるまで繰り返す。</summary>
    private const int maxBalances = 16;

    // 行列 A と、解く途中の行列の後に、行ごとの値を並べる。
    private static int Pair(in BatchCell<T, TMemory> c, int rows, int i, int j) => c.At.PairAt + i * rows + j;
    private static int Solved(in BatchCell<T, TMemory> c, int rows, int i, int j) => c.At.PairAt + (rows + i) * rows + j;
    /// <summary>行ごとの値。0: 力積が無い時の速さ、1: 力積、2: 今の速さ、3: 式の右辺。</summary>
    private static int Line(in BatchCell<T, TMemory> c, int rows, int kind, int i) => c.At.PairAt + (2 * rows + kind) * rows + i;

    /// <summary>行どうしの効き方を、小さな行列で持てるか。</summary>
    private static bool Pairs(in BatchCell<T, TMemory> c, int rows) => rows <= c.At.Dense;

    /// <summary>行 from の力積1つで変わる、行 row の速さ。どの物に加わる行の組でもよい。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static T Coupling(in BatchCell<T, TMemory> c, int row, int from)
    {
        int at = Row(c, row), reply = Row(c, from) + 12, a = c.WI(c.At.RowWhole + from * 2), b = c.WI(c.At.RowWhole + from * 2 + 1);
        var sum = T.Zero;
        for (var side = 0; side < 2; side++)
        {
            var g = c.WI(c.At.RowWhole + row * 2 + side);
            if (!Moves(c, g))
                continue;
            var start = Start(c, g);
            var first = Moves(c, a) && Start(c, a) == start;
            if (!first && !(Moves(c, b) && Start(c, b) == start))
                continue;
            var skip = !first && Moves(c, a) ? End(c, a) - Start(c, a) : 0;
            sum += BatchTree<T, TReal, TMemory>.Along(c, at + side * 6, reply + (skip + g - start) * 6);
        }
        return sum;
    }

    /// <summary>行列 A を求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MakePairs(in BatchCell<T, TMemory> c, int rows)
    {
        for (var i = 0; i < rows; i++)
            for (var j = 0; j <= i; j++)
            {
                var value = Coupling(c, i, j);
                c.W(Pair(c, rows, i, j), value);
                c.W(Pair(c, rows, j, i), value);
            }
    }

    /// <summary>行 i の力積を push だけ増やした時の、すべての行の速さの変化を加える。</summary>
    private static void Spread(in BatchCell<T, TMemory> c, int rows, int kind, int i, T push)
    {
        for (var j = 0; j < rows; j++)
            c.W(Line(c, rows, kind, j), c.W(Line(c, rows, kind, j)) + c.W(Pair(c, rows, i, j)) * push);
    }

    /// <summary>解く時に足す、わずかな柔らかさ。力の配分が1つに決まらない時も、連立方程式が解けるようにする。</summary>
    private static T Give => TReal.Sqrt(TReal.Epsilon);

    /// <summary>
    /// 支える力積、摩擦、モーターなどの力積を、条件をすべて満たすようにまとめて求める（半平滑ニュートン法）。解は Contact と Driven に置く。
    /// SpeedAt に、力積が無い時の速度を置いておく。解けなければ偽を返し、何も変えない。
    /// </summary>
    /// <remarks>
    /// 押しているか、滑っているかを仮に決めると、残りは連立1次方程式になる。解いた答えで決め直し、変わらなくなれば正確な解である。
    /// 硬い物を多くの点で支えると、力の配分は1つに決まらない。初めはわずかに柔らかい物として解き、本物の物体が硬さ → ∞ の極限で落ち着く配分を選ぶ。
    /// 次に、その配分に最も近い、沈まない解へ直す。
    /// </remarks>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Balance(in BatchCell<T, TMemory> c, int count, int drives, bool first)
    {
        var rows = count * 3 + drives;
        for (var i = 0; i < rows; i++)
        {
            c.W(Line(c, rows, 0, i), Rate(c, i, c.At.SpeedAt));
            c.W(Line(c, rows, 1, i), i < count * 3 ? c.W(Contact(c, i / 3) + 15 + i % 3) : c.W(Driven(c, i - count * 3) + 5));
        }
        FindRates(c, rows);
        var soft = first && count > 0;
        for (var round = 0; round < maxBalances; round++)
        {
            for (var i = 0; i < count; i++)
                SetContact(c, rows, i, soft);
            for (var d = 0; d < drives; d++)
                SetDriven(c, rows, count * 3 + d, d);
            if (!Eliminate(c, rows))
                return false;
            FindRates(c, rows);
            var settled = Settled(c, count, drives, rows, soft);
            if (settled && !soft)
            {
                for (var i = 0; i < rows; i++)
                    c.W(i < count * 3 ? Contact(c, i / 3) + 15 + i % 3 : Driven(c, i - count * 3) + 5, c.W(Line(c, rows, 1, i)));
                return true;
            }
            soft &= !settled;
        }
        return false;
    }

    /// <summary>今の力積での、行ごとの速さ。</summary>
    private static void FindRates(in BatchCell<T, TMemory> c, int rows)
    {
        for (var i = 0; i < rows; i++)
        {
            var sum = c.W(Line(c, rows, 0, i));
            for (var j = 0; j < rows; j++)
                sum += c.W(Pair(c, rows, i, j)) * c.W(Line(c, rows, 1, j));
            c.W(Line(c, rows, 2, i), sum);
        }
    }

    /// <summary>力積が決まった値になる式。</summary>
    private static void Known(in BatchCell<T, TMemory> c, int rows, int row, T value)
    {
        for (var j = 0; j < rows; j++)
            c.W(Solved(c, rows, row, j), j == row ? T.One : T.Zero);
        c.W(Line(c, rows, 3, row), value);
    }

    /// <summary>速さが goal になる式。mass を掛けて、ほかの式と大きさをそろえる。</summary>
    private static void Aimed(in BatchCell<T, TMemory> c, int rows, int row, T goal, T mass, T give, bool soft)
    {
        for (var j = 0; j < rows; j++)
            c.W(Solved(c, rows, row, j), c.W(Pair(c, rows, row, j)) * mass);
        c.W(Solved(c, rows, row, row), c.W(Solved(c, rows, row, row)) + give);
        c.W(Line(c, rows, 3, row), (goal - c.W(Line(c, rows, 0, row))) * mass + (soft ? T.Zero : give * c.W(Line(c, rows, 1, row))));
    }

    /// <summary>触れた点の力積を1回直したもの。Sweep と同じ条件を、全体を一度に解く時の判定に使う。</summary>
    private static (T Push, T U, T V, bool Slips) Judged(in BatchCell<T, TMemory> c, int rows, int i, bool soft)
    {
        var (at, row) = (Contact(c, i), i * 3);
        T keep = soft ? T.One - Give : T.One, old = c.W(Line(c, rows, 1, row));
        var push = T.Max(T.Zero, old * keep - (c.W(Line(c, rows, 2, row)) + c.W(at + 10)) * c.W(at + 13));
        if (!(c.W(at + 12) > T.Zero) || c.W(at + 14) == T.Zero)
            return (push, T.Zero, T.Zero, false);
        T u = c.W(Line(c, rows, 1, row + 1)) * keep - c.W(Line(c, rows, 2, row + 1)) * c.W(at + 14), v = c.W(Line(c, rows, 1, row + 2)) * keep - c.W(Line(c, rows, 2, row + 2)) * c.W(at + 14);
        return (push, u, v, u * u + v * v > c.W(at + 12) * push * c.W(at + 12) * push);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SetContact(in BatchCell<T, TMemory> c, int rows, int i, bool soft)
    {
        var (at, row) = (Contact(c, i), i * 3);
        var (push, u, v, slips) = Judged(c, rows, i, soft);
        if (push == T.Zero)
        {
            for (var k = 0; k < 3; k++)
                Known(c, rows, row + k, T.Zero);
            return;
        }
        Aimed(c, rows, row, -c.W(at + 10), c.W(at + 13), Give, soft);
        T friction = c.W(at + 12), mass = c.W(at + 14);
        if (!(friction > T.Zero) || mass == T.Zero)
        {
            Known(c, rows, row + 1, T.Zero);
            Known(c, rows, row + 2, T.Zero);
            return;
        }
        if (!slips)
        {
            Aimed(c, rows, row + 1, T.Zero, mass, Give, soft);
            Aimed(c, rows, row + 2, T.Zero, mass, Give, soft);
            return;
        }
        // 滑る点: 摩擦 = 摩擦係数 × 支える力 × 滑りと逆の向き。向きの変わり方も、1次の式で入れる。
        var length = TReal.Sqrt(u * u + v * v);
        (u, v) = (u / length, v / length);
        var turn = friction * push / length;
        T uu = turn * v * v, vv = turn * u * u, uv = -turn * u * v;
        for (var j = 0; j < rows; j++)
        {
            T a = mass * c.W(Pair(c, rows, row + 1, j)), b = mass * c.W(Pair(c, rows, row + 2, j));
            c.W(Solved(c, rows, row + 1, j), uu * a + uv * b);
            c.W(Solved(c, rows, row + 2, j), uv * a + vv * b);
        }
        c.W(Solved(c, rows, row + 1, row), c.W(Solved(c, rows, row + 1, row)) - friction * u);
        c.W(Solved(c, rows, row + 2, row), c.W(Solved(c, rows, row + 2, row)) - friction * v);
        c.W(Solved(c, rows, row + 1, row + 1), c.W(Solved(c, rows, row + 1, row + 1)) + T.One - uu);
        c.W(Solved(c, rows, row + 1, row + 2), c.W(Solved(c, rows, row + 1, row + 2)) - uv);
        c.W(Solved(c, rows, row + 2, row + 1), c.W(Solved(c, rows, row + 2, row + 1)) - uv);
        c.W(Solved(c, rows, row + 2, row + 2), c.W(Solved(c, rows, row + 2, row + 2)) + T.One - vv);
        T su = mass * c.W(Line(c, rows, 0, row + 1)), sv = mass * c.W(Line(c, rows, 0, row + 2));
        c.W(Line(c, rows, 3, row + 1), -(uu * su + uv * sv));
        c.W(Line(c, rows, 3, row + 2), -(uv * su + vv * sv));
    }

    /// <summary>モーター、ブレーキ、範囲の端の力積を1回直したもの。</summary>
    private static T JudgedDrive(in BatchCell<T, TMemory> c, int rows, int row, int d, out bool free)
    {
        var at = Driven(c, d);
        T mass = c.W(at), most = c.W(at + 3), push = c.W(Line(c, rows, 1, row)), now = c.W(Line(c, rows, 2, row));
        var end = c.WI(DrivenWhole(c, d)) == endDrive;
        var next = end ? push - (now + c.W(at + 2)) * mass : push + (c.W(at + 2) - now) * mass;
        free = end ? next > T.Zero : T.Abs(next) < most;
        return end ? T.Max(T.Zero, next) : T.Max(-most, T.Min(most, next));
    }

    private static void SetDriven(in BatchCell<T, TMemory> c, int rows, int row, int d)
    {
        var at = Driven(c, d);
        var next = JudgedDrive(c, rows, row, d, out var free);
        if (free && c.W(at) != T.Zero)
            Aimed(c, rows, row, c.WI(DrivenWhole(c, d)) == endDrive ? -c.W(at + 2) : c.W(at + 2), c.W(at), Give, false);
        else
            Known(c, rows, row, c.W(at) == T.Zero ? T.Zero : next);
    }

    /// <summary>力積を1回直しても変わらなければ、すべての条件を満たしている。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Settled(in BatchCell<T, TMemory> c, int count, int drives, int rows, bool soft)
    {
        var tolerance = soft ? N(1e-3) : T.Max(N(1e-7), N(64) * TReal.Epsilon);
        var (change, size) = (T.Zero, T.Zero);
        for (var i = 0; i < count; i++)
        {
            var row = i * 3;
            var (push, u, v, slips) = Judged(c, rows, i, soft);
            if (slips)
            {
                var share = c.W(Contact(c, i) + 12) * push / TReal.Sqrt(u * u + v * v);
                (u, v) = (u * share, v * share);
            }
            size = T.Max(size, push);
            change = T.Max(change, T.Max(T.Abs(push - c.W(Line(c, rows, 1, row))), T.Max(T.Abs(u - c.W(Line(c, rows, 1, row + 1))), T.Abs(v - c.W(Line(c, rows, 1, row + 2))))));
        }
        var settled = change <= tolerance * size;
        for (var d = 0; d < drives; d++)
        {
            var row = count * 3 + d;
            var next = JudgedDrive(c, rows, row, d, out _);
            settled &= T.Abs(next - c.W(Line(c, rows, 1, row))) <= tolerance * T.Max(T.Abs(next), T.Max(size, c.W(Driven(c, d) + 4)));
        }
        return settled;
    }

    /// <summary>連立1次方程式を、軸を選びながら消去して解き、力積の行に置く。解けなければ偽。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Eliminate(in BatchCell<T, TMemory> c, int rows)
    {
        for (var k = 0; k < rows; k++)
        {
            var (best, large) = (k, T.Abs(c.W(Solved(c, rows, k, k))));
            for (var i = k + 1; i < rows; i++)
                if (T.Abs(c.W(Solved(c, rows, i, k))) > large)
                    (best, large) = (i, T.Abs(c.W(Solved(c, rows, i, k))));
            if (!(large > N(1e-20)))
                return false;
            if (best != k)
            {
                for (var j = k; j < rows; j++)
                {
                    var kept = c.W(Solved(c, rows, k, j));
                    c.W(Solved(c, rows, k, j), c.W(Solved(c, rows, best, j)));
                    c.W(Solved(c, rows, best, j), kept);
                }
                var last = c.W(Line(c, rows, 3, k));
                c.W(Line(c, rows, 3, k), c.W(Line(c, rows, 3, best)));
                c.W(Line(c, rows, 3, best), last);
            }
            var one = T.One / c.W(Solved(c, rows, k, k));
            for (var i = k + 1; i < rows; i++)
            {
                var share = c.W(Solved(c, rows, i, k)) * one;
                if (share == T.Zero)
                    continue;
                for (var j = k + 1; j < rows; j++)
                    c.W(Solved(c, rows, i, j), c.W(Solved(c, rows, i, j)) - share * c.W(Solved(c, rows, k, j)));
                c.W(Line(c, rows, 3, i), c.W(Line(c, rows, 3, i)) - share * c.W(Line(c, rows, 3, k)));
            }
        }
        for (var i = rows - 1; i >= 0; i--)
        {
            var sum = c.W(Line(c, rows, 3, i));
            for (var j = i + 1; j < rows; j++)
                sum -= c.W(Solved(c, rows, i, j)) * c.W(Line(c, rows, 1, j));
            c.W(Line(c, rows, 1, i), sum / c.W(Solved(c, rows, i, i)));
        }
        return true;
    }
}
