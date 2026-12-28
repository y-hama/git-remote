using System.Numerics;
using System.Runtime.CompilerServices;

namespace UniPhys.Physics.Continuum;

/// <summary>力積の行が少ない時に、行どうしの効き方を小さな行列にまとめて解く。</summary>
/// <remarks>
/// 行 j の力積1つで、行 i の速さは A[i, j] だけ変わる。A を先に求めれば、速さを毎回計算し直さずに、行の数だけの連立方程式で力積が決まる。
/// </remarks>
internal static partial class BatchStep<T, TReal, TMemory>
{
    /// <summary>連立方程式を解き直す回数の上限。押す点、滑る点の組み合わせが決まるまで繰り返す。</summary>
    private const int maxBalances = 16;

    // 行列 A と、解く途中の行列の後に、行ごとの値を並べる。
    private static int Pair(in BatchCell<T, TMemory> c, int rows, int i, int j) => c.At.PairAt + i * rows + j;
    private static int Equation(in BatchCell<T, TMemory> c, int rows, int i, int j) => c.At.PairAt + (rows + i) * rows + j;
    /// <summary>行ごとの値。0: 力積が無い時の速さ、1: 力積、2: 今の速さ、3: 式の右辺。</summary>
    private static int Line(in BatchCell<T, TMemory> c, int rows, int kind, int i) => c.At.PairAt + (2 * rows + kind) * rows + i;

    /// <summary>行どうしの効き方を、小さな行列で持てるか。</summary>
    private static bool Pairs(in BatchCell<T, TMemory> c, int rows) => rows <= c.At.Dense;

    /// <summary>行列 A を求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void MakePairs(in BatchCell<T, TMemory> c, int rows)
    {
        for (var i = 0; i < rows; i++)
            for (var j = 0; j <= i; j++)
            {
                var value = Softness(c, c.WI(c.At.RowMapAt + i), c.WI(c.At.RowMapAt + j));
                c.W(Pair(c, rows, i, j), value);
                c.W(Pair(c, rows, j, i), value);
            }
    }

    /// <summary>解く時に足す、わずかな柔らかさ。力の配分が1つに決まらない時も、連立方程式が解けるようにする。</summary>
    private static T Give => TReal.Sqrt(TReal.Epsilon);

    /// <summary>
    /// 支える力積、摩擦、モーターなどの力積を、条件をすべて満たすようにまとめて求める（半平滑ニュートン法）。解く行は RowMapAt の順で、
    /// 触れた点 own 個（3行ずつ）の後にモーターなど moved 個。all は触れた点の全部の数。始めの値は Contact と Driven の力積で、解けたら書き直し、
    /// RateAt の速さに加える。kicked なら、始めの力積は RateAt に加え終えている。解けなければ偽を返し、何も変えない。
    /// </summary>
    /// <remarks>
    /// 押しているか、滑っているかを仮に決めると、残りは連立1次方程式になる。解いた答えで決め直し、変わらなくなれば正確な解である。
    /// 硬い物を多くの点で支えると、力の配分は1つに決まらない。初めはわずかに柔らかい物として解き、本物の物体が硬さ → ∞ の極限で落ち着く配分を選ぶ。
    /// 次に、その配分に最も近い、沈まない解へ直す。
    /// </remarks>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Balance(in BatchCell<T, TMemory> c, int own, int moved, int all, bool kicked)
    {
        var rows = own * 3 + moved;
        for (var i = 0; i < rows; i++)
            c.W(Line(c, rows, 1, i), c.W(Impulse(c, i, own, all)));
        for (var i = 0; i < rows; i++)
        {
            var free = Rate(c, c.WI(c.At.RowMapAt + i), c.At.RateAt);
            if (kicked)
                for (var j = 0; j < rows; j++)
                    free -= c.W(Pair(c, rows, i, j)) * c.W(Line(c, rows, 1, j));
            c.W(Line(c, rows, 0, i), free);
        }
        FindRates(c, rows);
        var soft = own > 0;
        var stiffness = Stiffness(c, own);
        for (var i = 0; i < own; i++)
        {
            var at = Contact(c, c.WI(c.At.RowMapAt + i * 3) / 3);
            c.W(at + 20, stiffness * Softer(c, own, c.W(at + 19)));
        }
        for (var round = 0; round < maxBalances; round++)
        {
            for (var i = 0; i < own; i++)
                SetContact(c, rows, i, soft);
            for (var d = 0; d < moved; d++)
                SetDriven(c, rows, own * 3 + d, c.WI(c.At.RowMapAt + own * 3 + d) - all * 3);
            if (!Eliminate(c, rows))
                return false;
            FindRates(c, rows);
            var settled = Settled(c, own, moved, all, soft);
            if (settled && !soft)
            {
                for (var i = 0; i < rows; i++)
                {
                    var at = Impulse(c, i, own, all);
                    var push = c.W(Line(c, rows, 1, i));
                    c.W(Line(c, rows, 2, i), c.W(at));
                    Kick(c, c.WI(c.At.RowMapAt + i), kicked ? push - c.W(at) : push, c.At.RateAt);
                    c.W(at, push);
                }
                return true;
            }
            soft &= !settled;
        }
        return false;
    }

    /// <summary>まとめて解く行 i の力積を持つ場所。</summary>
    private static int Impulse(in BatchCell<T, TMemory> c, int i, int own, int all)
    {
        var row = c.WI(c.At.RowMapAt + i);
        return i < own * 3 ? Contact(c, row / 3) + 15 + row % 3 : Driven(c, row - all * 3) + 5;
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
            c.W(Equation(c, rows, row, j), j == row ? T.One : T.Zero);
        c.W(Line(c, rows, 3, row), value);
    }

    /// <summary>速さが goal になる式。mass を掛けて、ほかの式と大きさをそろえる。</summary>
    private static void Aimed(in BatchCell<T, TMemory> c, int rows, int row, T goal, T mass, T give, bool soft)
    {
        for (var j = 0; j < rows; j++)
            c.W(Equation(c, rows, row, j), c.W(Pair(c, rows, row, j)) * mass);
        c.W(Equation(c, rows, row, row), c.W(Equation(c, rows, row, row)) + give);
        c.W(Line(c, rows, 3, row), (goal - c.W(Line(c, rows, 0, row))) * mass + (soft ? T.Zero : give * c.W(Line(c, rows, 1, row))));
    }

    /// <summary>
    /// 触れた点の柔らかさは、面の硬さ E* に反比例させる（同じ材質なら、どの点も同じ）。点ごとの動きやすさに比例させると、軽く動く点ほど硬いことになり、
    /// 4本脚の台の荷重が、同じばねで支えた時と違う割れ方になる。ここで返す値に点の有効質量と <see cref="Softer"/> を掛けたものが、その点の柔らかさの割合。
    /// </summary>
    private static T Stiffness(in BatchCell<T, TMemory> c, int own)
    {
        var sum = T.Zero;
        for (var i = 0; i < own; i++)
            sum += c.W(Contact(c, c.WI(c.At.RowMapAt + i * 3) / 3) + 13);
        return sum > T.Zero ? N(own) / sum : T.Zero;
    }

    /// <summary>最も硬い触れた点の、何倍柔らかいか。解けなくならないように 100 倍で打ち切る（それより柔らかい脚が受ける荷重は、硬い脚の 1% 以下）。</summary>
    private static T Softer(in BatchCell<T, TMemory> c, int own, T hardness)
    {
        var most = T.Zero;
        for (var i = 0; i < own; i++)
            most = T.Max(most, c.W(Contact(c, c.WI(c.At.RowMapAt + i * 3) / 3) + 19));
        return hardness * N(100) > most ? most / hardness : N(100);
    }

    /// <summary>触れた点の力積を1回直したもの。Sweep と同じ条件を、全体を一度に解く時の判定に使う。</summary>
    private static (T Push, T U, T V, bool Slips) Judged(in BatchCell<T, TMemory> c, int rows, int i, bool soft)
    {
        var (at, row) = (Contact(c, c.WI(c.At.RowMapAt + i * 3) / 3), i * 3);
        T keep = soft ? T.One - Give * c.W(at + 20) * c.W(at + 13) : T.One, old = c.W(Line(c, rows, 1, row));
        var push = T.Max(T.Zero, old * keep - (c.W(Line(c, rows, 2, row)) + c.W(at + 10)) * c.W(at + 13));
        if (!(c.W(at + 12) > T.Zero) || c.W(at + 14) == T.Zero)
            return (push, T.Zero, T.Zero, false);
        keep = soft ? T.One - Give * c.W(at + 20) * c.W(at + 14) : T.One;
        T u = c.W(Line(c, rows, 1, row + 1)) * keep - c.W(Line(c, rows, 2, row + 1)) * c.W(at + 14), v = c.W(Line(c, rows, 1, row + 2)) * keep - c.W(Line(c, rows, 2, row + 2)) * c.W(at + 14);
        return (push, u, v, u * u + v * v > c.W(at + 12) * push * c.W(at + 12) * push);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void SetContact(in BatchCell<T, TMemory> c, int rows, int i, bool soft)
    {
        var (at, row) = (Contact(c, c.WI(c.At.RowMapAt + i * 3) / 3), i * 3);
        var (push, u, v, slips) = Judged(c, rows, i, soft);
        if (push == T.Zero)
        {
            for (var k = 0; k < 3; k++)
                Known(c, rows, row + k, T.Zero);
            return;
        }
        Aimed(c, rows, row, -c.W(at + 10), c.W(at + 13), Give * c.W(at + 20) * c.W(at + 13), soft);
        T friction = c.W(at + 12), mass = c.W(at + 14);
        if (!(friction > T.Zero) || mass == T.Zero)
        {
            Known(c, rows, row + 1, T.Zero);
            Known(c, rows, row + 2, T.Zero);
            return;
        }
        if (!slips)
        {
            Aimed(c, rows, row + 1, T.Zero, mass, Give * c.W(at + 20) * mass, soft);
            Aimed(c, rows, row + 2, T.Zero, mass, Give * c.W(at + 20) * mass, soft);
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
            c.W(Equation(c, rows, row + 1, j), uu * a + uv * b);
            c.W(Equation(c, rows, row + 2, j), uv * a + vv * b);
        }
        c.W(Equation(c, rows, row + 1, row), c.W(Equation(c, rows, row + 1, row)) - friction * u);
        c.W(Equation(c, rows, row + 2, row), c.W(Equation(c, rows, row + 2, row)) - friction * v);
        c.W(Equation(c, rows, row + 1, row + 1), c.W(Equation(c, rows, row + 1, row + 1)) + T.One - uu);
        c.W(Equation(c, rows, row + 1, row + 2), c.W(Equation(c, rows, row + 1, row + 2)) - uv);
        c.W(Equation(c, rows, row + 2, row + 1), c.W(Equation(c, rows, row + 2, row + 1)) - uv);
        c.W(Equation(c, rows, row + 2, row + 2), c.W(Equation(c, rows, row + 2, row + 2)) + T.One - vv);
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
    private static bool Settled(in BatchCell<T, TMemory> c, int count, int drives, int all, bool soft)
    {
        var rows = count * 3 + drives;
        var tolerance = soft ? N(1e-3) : T.Max(N(1e-7), N(64) * TReal.Epsilon);
        var (change, size) = (T.Zero, T.Zero);
        for (var i = 0; i < count; i++)
        {
            var row = i * 3;
            var (push, u, v, slips) = Judged(c, rows, i, soft);
            if (slips)
            {
                var share = c.W(Contact(c, c.WI(c.At.RowMapAt + row) / 3) + 12) * push / TReal.Sqrt(u * u + v * v);
                (u, v) = (u * share, v * share);
            }
            size = T.Max(size, push);
            change = T.Max(change, T.Max(T.Abs(push - c.W(Line(c, rows, 1, row))), T.Max(T.Abs(u - c.W(Line(c, rows, 1, row + 1))), T.Abs(v - c.W(Line(c, rows, 1, row + 2))))));
        }
        var settled = change <= tolerance * size;
        for (var d = 0; d < drives; d++)
        {
            var row = count * 3 + d;
            var drive = c.WI(c.At.RowMapAt + row) - all * 3;
            var next = JudgedDrive(c, rows, row, drive, out _);
            settled &= T.Abs(next - c.W(Line(c, rows, 1, row))) <= tolerance * T.Max(T.Abs(next), T.Max(size, c.W(Driven(c, drive) + 4)));
        }
        return settled;
    }

    /// <summary>連立1次方程式を、軸を選びながら消去して解き、力積の行に置く。解けなければ偽。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool Eliminate(in BatchCell<T, TMemory> c, int rows)
    {
        for (var k = 0; k < rows; k++)
        {
            var (best, large) = (k, T.Abs(c.W(Equation(c, rows, k, k))));
            for (var i = k + 1; i < rows; i++)
                if (T.Abs(c.W(Equation(c, rows, i, k))) > large)
                    (best, large) = (i, T.Abs(c.W(Equation(c, rows, i, k))));
            if (!(large > N(1e-20)))
                return false;
            if (best != k)
            {
                for (var j = k; j < rows; j++)
                {
                    var kept = c.W(Equation(c, rows, k, j));
                    c.W(Equation(c, rows, k, j), c.W(Equation(c, rows, best, j)));
                    c.W(Equation(c, rows, best, j), kept);
                }
                var last = c.W(Line(c, rows, 3, k));
                c.W(Line(c, rows, 3, k), c.W(Line(c, rows, 3, best)));
                c.W(Line(c, rows, 3, best), last);
            }
            var one = T.One / c.W(Equation(c, rows, k, k));
            for (var i = k + 1; i < rows; i++)
            {
                var share = c.W(Equation(c, rows, i, k)) * one;
                if (share == T.Zero)
                    continue;
                for (var j = k + 1; j < rows; j++)
                    c.W(Equation(c, rows, i, j), c.W(Equation(c, rows, i, j)) - share * c.W(Equation(c, rows, k, j)));
                c.W(Line(c, rows, 3, i), c.W(Line(c, rows, 3, i)) - share * c.W(Line(c, rows, 3, k)));
            }
        }
        for (var i = rows - 1; i >= 0; i--)
        {
            var sum = c.W(Line(c, rows, 3, i));
            for (var j = i + 1; j < rows; j++)
                sum -= c.W(Equation(c, rows, i, j)) * c.W(Line(c, rows, 1, j));
            c.W(Line(c, rows, 1, i), sum / c.W(Equation(c, rows, i, i)));
        }
        return true;
    }
}
