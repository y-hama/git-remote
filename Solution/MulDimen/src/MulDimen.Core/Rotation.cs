namespace MulDimen.Core;

/// <summary>n 次元の回転。行列 m を点 p に掛けた m·p が、回した後の点になる。</summary>
public static class Rotation
{
    public static double[,] Identity(int n)
    {
        var m = new double[n, n];
        for (var i = 0; i < n; i++)
            m[i, i] = 1;
        return m;
    }

    /// <summary>軸 a から軸 b へ向かう回転。a と b が作る平面だけが回り、ほかの軸は動かない。</summary>
    public static double[,] InPlane(int n, int a, int b, double radians)
    {
        CheckPlane(n, a, b);
        var m = Identity(n);
        var (sin, cos) = Math.SinCos(radians);
        m[a, a] = cos;
        m[b, b] = cos;
        m[b, a] = sin;
        m[a, b] = -sin;
        return m;
    }

    public static double[,] Multiply(double[,] x, double[,] y)
    {
        var n = x.GetLength(0);
        var m = new double[n, n];
        for (var i = 0; i < n; i++)
            for (var j = 0; j < n; j++)
                for (var k = 0; k < n; k++)
                    m[i, j] += x[i, k] * y[k, j];
        return m;
    }

    /// <summary>回転では、転置が逆回転になる。</summary>
    public static double[,] Transpose(double[,] x)
    {
        var n = x.GetLength(0);
        var m = new double[n, n];
        for (var i = 0; i < n; i++)
            for (var j = 0; j < n; j++)
                m[i, j] = x[j, i];
        return m;
    }

    public static double[] Apply(double[,] m, double[] p)
    {
        var n = p.Length;
        var q = new double[n];
        for (var i = 0; i < n; i++)
            for (var j = 0; j < n; j++)
                q[i] += m[i, j] * p[j];
        return q;
    }

    /// <summary>
    /// 反対称行列 w の指数関数。w の [b, a] 成分は、軸 a から軸 b へ向かう回転の角度。
    /// いくつもの平面で同時に回る時の姿勢が、掛ける順番によらずに1つに決まる。
    /// </summary>
    public static double[,] Exp(double[,] w)
    {
        var n = w.GetLength(0);
        var size = 0.0;
        foreach (var v in w)
            size += v * v;
        // 角度を 1/2 以下まで半分にし続け、級数で求めてから、同じ回数だけ2乗して戻す。
        var halvings = Math.Max(0, (int)Math.Ceiling(Math.Log2(Math.Max(Math.Sqrt(size), 1e-300))) + 1);
        var small = new double[n, n];
        for (var i = 0; i < n; i++)
            for (var j = 0; j < n; j++)
                small[i, j] = Math.ScaleB(w[i, j], -halvings);
        var result = Identity(n);
        var term = Identity(n);
        // (1/2)^14 / 14! は 1e-15 より小さい。
        for (var k = 1; k <= 14; k++)
        {
            term = Multiply(term, small);
            for (var i = 0; i < n; i++)
                for (var j = 0; j < n; j++)
                {
                    term[i, j] /= k;
                    result[i, j] += term[i, j];
                }
        }
        for (var i = 0; i < halvings; i++)
            result = Multiply(result, result);
        return Orthonormalize(result);
    }

    /// <summary>丸め誤差で直角や長さが少しずつ崩れるのを直す（修正グラム・シュミット法）。</summary>
    public static double[,] Orthonormalize(double[,] x)
    {
        var n = x.GetLength(0);
        var m = (double[,])x.Clone();
        for (var j = 0; j < n; j++)
        {
            for (var k = 0; k < j; k++)
            {
                var dot = 0.0;
                for (var i = 0; i < n; i++)
                    dot += m[i, j] * m[i, k];
                for (var i = 0; i < n; i++)
                    m[i, j] -= dot * m[i, k];
            }
            var length = 0.0;
            for (var i = 0; i < n; i++)
                length += m[i, j] * m[i, j];
            length = Math.Sqrt(length);
            for (var i = 0; i < n; i++)
                m[i, j] /= length;
        }
        return m;
    }

    /// <summary>直交行列が、裏返しを含むか。</summary>
    public static bool IsMirrored(double[,] x) => Decompose(x).Mirrored;

    /// <summary>回転を、平面での回転の積に分ける。先頭から順に左へ掛けると、元の回転になる。</summary>
    public static IReadOnlyList<(int A, int B, double Radians)> Split(double[,] x)
    {
        var (turns, mirrored) = Decompose(x);
        return mirrored ? throw new ArgumentException("裏返しは、回転に分けられない") : turns;
    }

    /// <summary>1列ずつ、下の成分を平面での回転で消していく。残りは対角線だけで、裏返しなら最後の成分が -1 になる。</summary>
    private static (List<(int A, int B, double Radians)> Turns, bool Mirrored) Decompose(double[,] x)
    {
        var n = x.GetLength(0);
        var rest = (double[,])x.Clone();
        var turns = new List<(int, int, double)>();
        for (var a = 0; a < n - 1; a++)
            for (var b = a + 1; b < n; b++)
            {
                var angle = Math.Atan2(rest[b, a], rest[a, a]);
                if (Math.Abs(angle) < 1e-15)
                    continue;
                rest = Multiply(InPlane(n, a, b, -angle), rest);
                turns.Add((a, b, angle));
            }
        turns.Reverse();
        return (turns, rest[n - 1, n - 1] < 0);
    }

    internal static void CheckPlane(int n, int a, int b)
    {
        if (a < 0 || b < 0 || a >= n || b >= n || a == b)
            throw new ArgumentException($"{n} 次元に、軸 {a} と {b} の平面は無い");
    }
}
