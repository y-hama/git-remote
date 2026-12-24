using System.Numerics;
using System.Runtime.CompilerServices;
using UniPhys.Physics;

namespace UniPhys.Physics.Continuum;

/// <summary>2つの物の、互いに向かい合う動きの1成分。速度と角速度に掛ける。</summary>
internal struct BatchLever<T>(Vec3<T> force, Vec3<T> turn) where T : unmanaged, INumber<T>
{
    public Vec3<T> Force = force, Turn = turn;
}

/// <summary>関節でつながった物の、連立方程式の直接解法。</summary>
/// <remarks>
/// 関節は輪を作らないとし、先の物から順に消して、根へ向かう。手間は関節の数に比例し、行の並べ替えが要らない。
/// 消した物は、親の質量と慣性を、関節が許さない向きにだけ増やす。式は Linkage と同じ J M⁻¹ Jᵀ λ = 決めた値 − J v で、解き方だけが違う。
/// </remarks>
internal static class BatchTree<T, TReal, TMemory> where T : unmanaged, INumber<T> where TReal : struct, IReal<T> where TMemory : struct, IBatchMemory
{
    // 1つの物の場所の中の並び。
    private const int most = BatchSize.MostRows;
    private const int child = 21, parent = child + most * 6, inner = parent + most * 6, target = inner + most * (most + 1) / 2;
    private const int bond = target + most, half = bond + most, give = half + most, begun = give + most, loose = begun + most;
    // 整数の並び: 行の数、関節が許さない行の数、モーターの行の番号（無ければ −1）。
    public const int WholeSize = 3;

    public static int At(in BatchCell<T, TMemory> c, int body) => c.At.TreeAt + body * BatchSize.Tree;
    public static int Child(in BatchCell<T, TMemory> c, int body, int row) => At(c, body) + child + row * 6;
    public static int Parent(in BatchCell<T, TMemory> c, int body, int row) => At(c, body) + parent + row * 6;
    /// <summary>行の動きが取るべき値。</summary>
    public static int Target(in BatchCell<T, TMemory> c, int body, int row) => At(c, body) + target + row;
    /// <summary>求めた力積。</summary>
    public static int Bond(in BatchCell<T, TMemory> c, int body, int row) => At(c, body) + bond + row;
    /// <summary>行の力積1つで残る速さ。</summary>
    public static int Give(in BatchCell<T, TMemory> c, int body, int row) => At(c, body) + give + row;
    /// <summary>ステップの始めの、行の動き。</summary>
    public static int Begun(in BatchCell<T, TMemory> c, int body, int row) => At(c, body) + begun + row;
    public static int Whole(in BatchCell<T, TMemory> c, int body) => c.At.TreeWhole + body * WholeSize;

    private static int Low(int i, int j) => i * (i + 1) / 2 + j;

    public static T Along(in BatchCell<T, TMemory> c, int lever, int motion)
    {
        var sum = T.Zero;
        for (var i = 0; i < 6; i++)
            sum += c.W(lever + i) * c.W(motion + i);
        return sum;
    }

    /// <summary>並んだ行から、1つの組 [start, end) の連立方程式を分解する。TurnAt に、今の向きでの慣性の逆が要る。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static void Factor(in BatchCell<T, TMemory> c, int start, int end)
    {
        for (var b = start; b < end; b++)
        {
            var at = At(c, b);
            var body = c.At.BodyAt + b * BatchSize.Body;
            for (var i = 0; i < 21; i++)
                c.W(at + i, T.Zero);
            var mass = c.F(body + 1);
            c.W(at + Low(0, 0), mass);
            c.W(at + Low(1, 1), mass);
            c.W(at + Low(2, 2), mass);
            var inertia = c.At.TurnAt + b * 12 + 6;
            c.W(at + Low(3, 3), c.W(inertia));
            c.W(at + Low(4, 4), c.W(inertia + 1));
            c.W(at + Low(5, 5), c.W(inertia + 2));
            c.W(at + Low(4, 3), c.W(inertia + 3));
            c.W(at + Low(5, 4), c.W(inertia + 4));
            c.W(at + Low(5, 3), c.W(inertia + 5));
        }
        for (var b = end - 1; b >= start; b--)
        {
            var at = At(c, b);
            Split(c, at, 6);
            var rows = c.WI(Whole(c, b));
            if (rows == 0)
                continue;
            // D = J M⁻¹ Jᵀ + 残る速さ。
            var square = at + inner;
            for (var i = 0; i < rows; i++)
                for (var j = 0; j <= i; j++)
                    c.W(square + Low(i, j), Inside(c, at, at + child + i * 6, at + child + j * 6) + (i == j ? c.W(at + give + i) : T.Zero));
            Split(c, square, rows);
            var root = c.FI(c.At.BodyWhole + b * BatchSize.BodyWhole);
            if (root >= c.At.Bodies)
                continue;
            // 親に加わる分は、親の側の行 K について Kᵀ D⁻¹ K。
            var up = At(c, root);
            for (var k = 0; k < 6; k++)
            {
                Column(c, square, rows, at + parent + k, at + half);
                for (var m = 0; m <= k; m++)
                {
                    var sum = T.Zero;
                    for (var i = 0; i < rows; i++)
                        sum += c.W(at + half + i) * c.W(at + parent + i * 6 + m);
                    c.W(up + Low(k, m), c.W(up + Low(k, m)) + sum);
                }
            }
        }
    }

    /// <summary>対称な行列を L Lᵀ に分ける。対角には逆数を置く。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Split(in BatchCell<T, TMemory> c, int at, int n)
    {
        for (var i = 0; i < n; i++)
            for (var j = 0; j <= i; j++)
            {
                var sum = c.W(at + Low(i, j));
                var whole = sum;
                for (var k = 0; k < j; k++)
                    sum -= c.W(at + Low(i, k)) * c.W(at + Low(j, k));
                // 他の行と重なって動けない向きは、力積を 0 にする。
                c.W(at + Low(i, j), i != j ? sum * c.W(at + Low(j, j)) : sum > whole * TReal.Epsilon * TReal.From(16) ? T.One / TReal.Sqrt(sum) : T.Zero);
            }
    }

    /// <summary>x = (L Lᵀ)⁻¹ a と b の内積。a と b は6成分。</summary>
    private static T Inside(in BatchCell<T, TMemory> c, int l, int a, int b)
    {
        var (x, y) = (Forward(c, l, a), Forward(c, l, b));
        return x.Force.X * y.Force.X + x.Force.Y * y.Force.Y + x.Force.Z * y.Force.Z + x.Turn.X * y.Turn.X + x.Turn.Y * y.Turn.Y + x.Turn.Z * y.Turn.Z;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static BatchLever<T> Forward(in BatchCell<T, TMemory> c, int l, int a)
    {
        var x0 = c.W(a) * c.W(l);
        var x1 = (c.W(a + 1) - c.W(l + 1) * x0) * c.W(l + 2);
        var x2 = (c.W(a + 2) - c.W(l + 3) * x0 - c.W(l + 4) * x1) * c.W(l + 5);
        var x3 = (c.W(a + 3) - c.W(l + 6) * x0 - c.W(l + 7) * x1 - c.W(l + 8) * x2) * c.W(l + 9);
        var x4 = (c.W(a + 4) - c.W(l + 10) * x0 - c.W(l + 11) * x1 - c.W(l + 12) * x2 - c.W(l + 13) * x3) * c.W(l + 14);
        var x5 = (c.W(a + 5) - c.W(l + 15) * x0 - c.W(l + 16) * x1 - c.W(l + 17) * x2 - c.W(l + 18) * x3 - c.W(l + 19) * x4) * c.W(l + 20);
        return new(new(x0, x1, x2), new(x3, x4, x5));
    }

    /// <summary>motion = M⁻¹ motion。M は、先の物の分を含む、物 b の質量と慣性。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Move(in BatchCell<T, TMemory> c, int l, int motion)
    {
        var x = Forward(c, l, motion);
        var y5 = x.Turn.Z * c.W(l + 20);
        var y4 = (x.Turn.Y - c.W(l + 19) * y5) * c.W(l + 14);
        var y3 = (x.Turn.X - c.W(l + 13) * y4 - c.W(l + 18) * y5) * c.W(l + 9);
        var y2 = (x.Force.Z - c.W(l + 8) * y3 - c.W(l + 12) * y4 - c.W(l + 17) * y5) * c.W(l + 5);
        var y1 = (x.Force.Y - c.W(l + 4) * y2 - c.W(l + 7) * y3 - c.W(l + 11) * y4 - c.W(l + 16) * y5) * c.W(l + 2);
        var y0 = (x.Force.X - c.W(l + 1) * y1 - c.W(l + 3) * y2 - c.W(l + 6) * y3 - c.W(l + 10) * y4 - c.W(l + 15) * y5) * c.W(l);
        c.WV(motion, new(y0, y1, y2));
        c.WV(motion + 3, new(y3, y4, y5));
    }

    /// <summary>to = (L Lᵀ)⁻¹ × 6つおきに並んだ列。</summary>
    private static void Column(in BatchCell<T, TMemory> c, int l, int n, int from, int to)
    {
        for (var i = 0; i < n; i++)
            c.W(to + i, c.W(from + i * 6));
        Inner(c, l, n, to);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Inner(in BatchCell<T, TMemory> c, int l, int n, int x)
    {
        for (var i = 0; i < n; i++)
        {
            var sum = c.W(x + i);
            for (var k = 0; k < i; k++)
                sum -= c.W(l + Low(i, k)) * c.W(x + k);
            c.W(x + i, sum * c.W(l + Low(i, i)));
        }
        for (var i = n - 1; i >= 0; i--)
        {
            var sum = c.W(x + i);
            for (var k = i + 1; k < n; k++)
                sum -= c.W(l + Low(k, i)) * c.W(x + k);
            c.W(x + i, sum * c.W(l + Low(i, i)));
        }
    }

    /// <summary>力積の並び load（物ごとに6成分。先頭は組の最初の物）を加えた時の、組の全体の動きを、同じ場所に求める。</summary>
    /// <param name="aimed">行の値を target にするか。しなければ 0 にし、力積を残さない。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static void Solve(in BatchCell<T, TMemory> c, int start, int end, int load, bool aimed)
    {
        for (var b = end - 1; b >= start; b--)
            Up(c, b, start, load, aimed);
        for (var b = start; b < end; b++)
            Down(c, b, start, load, aimed ? bond : loose);
    }

    /// <summary>物 a と b だけに力積を加えた時の動きを、wanted に印のある物について求める。</summary>
    /// <param name="b">1つだけなら a と同じにする。</param>
    /// <param name="wanted">物ごとの印の場所。印のある物の、根の側の物にも、すべて印を付けておく。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static void Reply(in BatchCell<T, TMemory> c, int start, int end, int load, int a, int b, int wanted)
    {
        for (var i = start; i < end; i++)
            if (c.WI(wanted + i) != 0)
                for (var k = 0; k < c.WI(Whole(c, i)); k++)
                    c.W(At(c, i) + half + k, T.Zero);
        // 力積が伝わるのは、根へ向かう道の上だけ。番号は、根に近いほど小さい。
        while (a >= start || b >= start)
        {
            var next = a > b ? a : b;
            Up(c, next, start, load, false);
            var root = c.WI(Whole(c, next)) == 0 ? -1 : c.FI(c.At.BodyWhole + next * BatchSize.BodyWhole);
            root = root < c.At.Bodies ? root : -1;
            a = a == next ? root : a;
            b = b == next ? root : b;
        }
        for (var i = start; i < end; i++)
            if (c.WI(wanted + i) != 0)
                Down(c, i, start, load, loose);
    }

    /// <summary>先の物から根へ向かう計算。物 b の分を、親に加える。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Up(in BatchCell<T, TMemory> c, int b, int start, int load, bool aimed)
    {
        var at = At(c, b);
        var own = load + (b - start) * 6;
        Move(c, at, own);
        var rows = c.WI(Whole(c, b));
        for (var i = 0; i < rows; i++)
            c.W(at + half + i, (aimed ? c.W(at + target + i) : T.Zero) - Along(c, at + child + i * 6, own));
        Inner(c, at + inner, rows, at + half);
        var root = c.FI(c.At.BodyWhole + b * BatchSize.BodyWhole);
        if (root < c.At.Bodies && rows > 0)
            AddRows(c, at + parent, rows, at + half, load + (root - start) * 6);
    }

    /// <summary>根から先へ向かう計算。親の動きから、物 b の関節の力積と動きを決める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Down(in BatchCell<T, TMemory> c, int b, int start, int load, int bonds)
    {
        var rows = c.WI(Whole(c, b));
        if (rows == 0)
            return;
        var at = At(c, b);
        var own = load + (b - start) * 6;
        var push = at + bonds;
        var root = c.FI(c.At.BodyWhole + b * BatchSize.BodyWhole);
        for (var i = 0; i < rows; i++)
            c.W(push + i, root < c.At.Bodies ? Along(c, at + parent + i * 6, load + (root - start) * 6) : T.Zero);
        if (root < c.At.Bodies)
            Inner(c, at + inner, rows, push);
        for (var i = 0; i < rows; i++)
            c.W(push + i, c.W(at + half + i) - c.W(push + i));
        // 自分の動きに、関節の力積の分を加える。
        var kick = c.At.LoadAt + c.At.Bodies * 6;
        for (var i = 0; i < 6; i++)
            c.W(kick + i, T.Zero);
        AddRows(c, at + child, rows, push, kick);
        Move(c, at, kick);
        for (var i = 0; i < 6; i++)
            c.W(own + i, c.W(own + i) + c.W(kick + i));
    }

    /// <summary>to += Σ 行 × 力積。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static void AddRows(in BatchCell<T, TMemory> c, int levers, int rows, int push, int to)
    {
        for (var i = 0; i < 6; i++)
        {
            var sum = c.W(to + i);
            for (var k = 0; k < rows; k++)
                sum += c.W(levers + k * 6 + i) * c.W(push + k);
            c.W(to + i, sum);
        }
    }
}
