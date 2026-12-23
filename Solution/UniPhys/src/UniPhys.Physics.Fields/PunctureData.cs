using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>ブラックホール1つの、始めの値。単位は G = c = 1。</summary>
/// <param name="Bare">単独で止まっている時の質量にあたる係数。動きや自転、まわりの引力の分は含まない。</param>
public sealed record Puncture(double Bare, Vector3D Position, Vector3D Momentum = default, Vector3D Spin = default);

/// <summary>
/// 動いて自転するいくつかのブラックホールがある、始めの瞬間の時空。Bowen–York の外部曲率は運動量の拘束を厳密に満たし、
/// 残るハミルトニアン拘束 ∇²u = −(1/8) Ã² ψ⁻⁷（Brandt–Brügmann 1997）を数値的に解く。
/// </summary>
/// <remarks>
/// 中央が細かい、対称な3次元の格子を使う。ラプラシアンは向きごとの行列の和なので、行列の固有ベクトルを使って1回で逆にできる。
/// 右辺が u に弱くしかよらないので、逆にすることを数回くり返せば収まる。
/// </remarks>
public sealed class PunctureData
{
    private readonly Puncture[] holes;
    private readonly double[] nodes, u;
    private readonly int n;

    /// <param name="cells">1つの向きの格子の数。</param>
    public PunctureData(IReadOnlyList<Puncture> holes, int cells = 48)
    {
        (this.holes, n) = ([.. holes], cells);
        nodes = new double[n];
        u = new double[n * n * n];
        if (holes.All(h => h.Momentum == Vector3D.Zero && h.Spin == Vector3D.Zero))
            return;

        // 位置 = 広さ × sinh(番号 × g)。端は全体の広さの約 1000 倍で、u = 0 とみなせる。
        var size = Math.Max(holes.Max(h => h.Position.Length), holes.Max(h => h.Bare));
        var g = Math.Asinh(1000) / (n / 2.0);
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
        var (values, vectors) = Diagonalize(matrix);
        double[] forth = new double[n * n], back = new double[n * n];
        for (var a = 0; a < n; a++)
            for (var i = 0; i < n; i++)
            {
                forth[a * n + i] = vectors[i, a] * Math.Sqrt(weights[i]);
                back[i * n + a] = vectors[i, a] / Math.Sqrt(weights[i]);
            }

        var (source, rest) = (new double[u.Length], new double[u.Length]);
        Parallel.For(0, n, k =>
        {
            for (var j = 0; j < n; j++)
                for (var i = 0; i < n; i++)
                {
                    var p = new Vector3D(nodes[i], nodes[j], nodes[k]);
                    var a = Curvature(p);
                    (source[(k * n + j) * n + i], rest[(k * n + j) * n + i]) = (a[0] * a[0] + a[3] * a[3] + a[5] * a[5] + 2 * (a[1] * a[1] + a[2] * a[2] + a[4] * a[4]), Conformal(p));
                }
        });
        for (var step = 0; step < 50; step++)
        {
            var next = new double[u.Length];
            Parallel.For(0, u.Length, c => next[c] = -0.125 * source[c] * Math.Pow(rest[c] + u[c], -7));
            next = Turn(Turn(Turn(next, forth), forth), forth);
            // 3回まわすと、番号の並びが元に戻る。
            Parallel.For(0, n, k =>
            {
                for (var j = 0; j < n; j++)
                    for (var i = 0; i < n; i++)
                        next[(k * n + j) * n + i] /= values[i] + values[j] + values[k];
            });
            next = Turn(Turn(Turn(next, back), back), back);
            var change = 0.0;
            for (var c = 0; c < u.Length; c++)
                (change, u[c]) = (Math.Max(change, Math.Abs(next[c] - u[c])), next[c]);
            if (change < 1e-10)
                break;
        }
    }

    /// <summary>全質量（ADM 質量）。遠くで ψ ≈ 1 + M/2r となる M。</summary>
    public double Mass
    {
        get
        {
            // u も遠くで 1/r で弱まる。格子の広さの中ほどで読む。
            var far = 100 * Math.Max(holes.Max(h => h.Position.Length), holes.Max(h => h.Bare));
            return holes.Sum(h => h.Bare) + 2 * far * Correction(new(far, 0, 0));
        }
    }

    /// <summary>それぞれのブラックホールの質量。ほかの引力と u の分を含む（ADM 質量を、その場所の無限遠で測ったもの）。</summary>
    public double MassOf(int hole) =>
        holes[hole].Bare * (1 + Correction(holes[hole].Position) + holes.Index().Where(o => o.Index != hole).Sum(o => o.Item.Bare / (2 * (o.Item.Position - holes[hole].Position).Length)));

    /// <summary>ある場所の、始めの時空。</summary>
    public SpacetimePoint At(Vector3D p)
    {
        var psi = Conformal(p) + Correction(p);
        var a = Curvature(p);
        // 体積を除いた曲率 Ã = ψ⁻⁶ × 平らな空間での値。
        var scale = Math.Pow(psi, -6);
        return new(Math.Pow(psi, -4), [1, 0, 0, 1, 0, 1], 1 / (psi * psi), Vector3D.Zero, 0, [.. a.Select(v => v * scale)], 0);
    }

    private double Conformal(Vector3D p) => 1 + holes.Sum(h => h.Bare / (2 * Math.Max((p - h.Position).Length, 1e-9)));

    /// <summary>Bowen–York の外部曲率。並びは xx, xy, xz, yy, yz, zz。</summary>
    private double[] Curvature(Vector3D p)
    {
        var a = new double[6];
        foreach (var h in holes)
        {
            var d = p - h.Position;
            var r = Math.Max(d.Length, 1e-9);
            var e = d * (1 / r);
            double[] n = [e.X, e.Y, e.Z], m = [h.Momentum.X, h.Momentum.Y, h.Momentum.Z];
            var spun = Vector3D.Cross(h.Spin, e);
            double[] s = [spun.X, spun.Y, spun.Z];
            var along = Vector3D.Dot(h.Momentum, e);
            var c = 0;
            for (var i = 0; i < 3; i++)
                for (var j = i; j < 3; j++)
                    a[c++] += 3 / (2 * r * r) * (m[i] * n[j] + m[j] * n[i] + along * (n[i] * n[j] - (i == j ? 1 : 0))) + 3 / (r * r * r) * (s[i] * n[j] + s[j] * n[i]);
        }
        return a;
    }

    /// <summary>格子の間は、向きごとに4点の3次の式でつなぐ。</summary>
    private double Correction(Vector3D p)
    {
        if (nodes[0] == nodes[^1])
            return 0;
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
