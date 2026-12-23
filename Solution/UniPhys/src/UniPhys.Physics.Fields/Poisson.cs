using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>中央が細かい3次元の格子の上で、∇²u = 右辺 を解く。遠くで u は 0 になる。</summary>
/// <remarks>ラプラシアンは向きごとの行列の和なので、行列の固有ベクトルを使って1回で逆にできる。</remarks>
internal sealed class Poisson
{
    private readonly int n;
    private readonly double[] nodes, values, forth, back;

    /// <param name="cells">1つの向きの格子の数。</param>
    /// <param name="size">ほぼ等間隔にする範囲の、中心からの距離。</param>
    /// <param name="span">端までの距離 ÷ size。</param>
    public Poisson(int cells, double size, double span)
    {
        n = cells;
        nodes = new double[n];
        // 位置 = 広さ × sinh(番号 × g)。
        var g = Math.Asinh(span) / (n / 2.0);
        double Edge(double i) => size * Math.Sinh((i - n / 2.0) * g);
        var (weights, joints) = (new double[n], new double[n + 1]);
        for (var i = 0; i < n; i++)
            (nodes[i], weights[i]) = (Edge(i + 0.5), Edge(i + 1) - Edge(i));
        for (var i = 0; i <= n; i++)
            joints[i] = 1 / (Edge(i + 0.5) - Edge(i - 0.5));

        // 1つの向きの2回の微分を、重みの平方根で挟んで対称にする。
        var matrix = new double[n, n];
        for (var i = 0; i < n; i++)
        {
            matrix[i, i] = -(joints[i] + joints[i + 1]) / weights[i];
            if (i > 0)
                matrix[i, i - 1] = matrix[i - 1, i] = joints[i] / Math.Sqrt(weights[i] * weights[i - 1]);
        }
        (values, var vectors) = Diagonalize(matrix);
        (forth, back) = (new double[n * n], new double[n * n]);
        for (var a = 0; a < n; a++)
            for (var i = 0; i < n; i++)
            {
                forth[a * n + i] = vectors[i, a] * Math.Sqrt(weights[i]);
                back[i * n + a] = vectors[i, a] / Math.Sqrt(weights[i]);
            }
    }

    public int Count => n * n * n;

    /// <summary>点の位置。番号は x が最も速く変わる。</summary>
    public Vector3D Place(int c) => new(nodes[c % n], nodes[c / n % n], nodes[c / (n * n)]);

    public double[] Solve(double[] source)
    {
        var next = Turn(Turn(Turn(source, forth), forth), forth);
        // 3回まわすと、番号の並びが元に戻る。
        Parallel.For(0, n, k =>
        {
            for (var j = 0; j < n; j++)
                for (var i = 0; i < n; i++)
                    next[(k * n + j) * n + i] /= values[i] + values[j] + values[k];
        });
        return Turn(Turn(Turn(next, back), back), back);
    }

    /// <summary>右辺が u によって変わる時に、収まるまでくり返して解く。</summary>
    public double[] Repeat(Func<int, double, double> source)
    {
        var u = new double[Count];
        for (var step = 0; step < 50; step++)
        {
            var next = new double[u.Length];
            Parallel.For(0, u.Length, c => next[c] = source(c, u[c]));
            next = Solve(next);
            var change = 0.0;
            for (var c = 0; c < u.Length; c++)
                change = Math.Max(change, Math.Abs(next[c] - u[c]));
            u = next;
            if (change < 1e-10)
                break;
        }
        return u;
    }

    /// <summary>格子の間の値を、向きごとに4点の3次の式でつなぐ。</summary>
    public double Read(double[] u, Vector3D p)
    {
        var (x, y, z) = (Weights(p.X), Weights(p.Y), Weights(p.Z));
        var sum = 0.0;
        for (var c = 0; c < 4; c++)
            for (var b = 0; b < 4; b++)
                for (var a = 0; a < 4; a++)
                    sum += x.Share[a] * y.Share[b] * z.Share[c] * u[((z.First + c) * n + y.First + b) * n + x.First + a];
        return sum;
    }

    private (int First, double[] Share) Weights(double x)
    {
        var at = Array.BinarySearch(nodes, x);
        var first = Math.Clamp((at < 0 ? ~at : at) - 2, 0, n - 4);
        var share = new double[4];
        for (var a = 0; a < 4; a++)
        {
            share[a] = 1;
            for (var b = 0; b < 4; b++)
                if (b != a)
                    share[a] *= (x - nodes[first + b]) / (nodes[first + a] - nodes[first + b]);
        }
        return (first, share);
    }

    /// <summary>最も速く変わる番号に行列を掛け、その番号を最も遅い所へ移す。</summary>
    private double[] Turn(double[] values, double[] matrix)
    {
        var result = new double[values.Length];
        Parallel.For(0, n * n, line =>
        {
            for (var a = 0; a < n; a++)
            {
                var sum = 0.0;
                for (var i = 0; i < n; i++)
                    sum += matrix[a * n + i] * values[line * n + i];
                result[a * n * n + line] = sum;
            }
        });
        return result;
    }

    /// <summary>対称な行列の固有値と固有ベクトル（Jacobi 法）。</summary>
    private static (double[] Values, double[,] Vectors) Diagonalize(double[,] m)
    {
        var n = m.GetLength(0);
        var v = new double[n, n];
        for (var i = 0; i < n; i++)
            v[i, i] = 1;
        for (var sweep = 0; sweep < 30; sweep++)
        {
            var off = 0.0;
            for (var p = 0; p < n; p++)
                for (var q = p + 1; q < n; q++)
                {
                    // 値の大きさが場所で何桁も違うので、対角の値と比べて小さいかを見る。
                    if (Math.Abs(m[p, q]) <= 1e-17 * Math.Sqrt(Math.Abs(m[p, p] * m[q, q])))
                        continue;
                    off++;
                    var theta = (m[q, q] - m[p, p]) / (2 * m[p, q]);
                    var t = Math.CopySign(1, theta) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                    var c = 1 / Math.Sqrt(t * t + 1);
                    var s = t * c;
                    for (var k = 0; k < n; k++)
                        (m[k, p], m[k, q]) = (c * m[k, p] - s * m[k, q], s * m[k, p] + c * m[k, q]);
                    for (var k = 0; k < n; k++)
                        (m[p, k], m[q, k]) = (c * m[p, k] - s * m[q, k], s * m[p, k] + c * m[q, k]);
                    for (var k = 0; k < n; k++)
                        (v[k, p], v[k, q]) = (c * v[k, p] - s * v[k, q], s * v[k, p] + c * v[k, q]);
                }
            if (off == 0)
                break;
        }
        return ([.. Enumerable.Range(0, n).Select(i => m[i, i])], v);
    }
}
