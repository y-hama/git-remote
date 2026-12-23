using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>ブラックホール1つの、始めの値。単位は G = c = 1。</summary>
/// <param name="Bare">単独で止まっている時の質量にあたる係数。動きや自転、まわりの引力の分は含まない。</param>
public sealed record Puncture(double Bare, Vector3D Position, Vector3D Momentum = default, Vector3D Spin = default);

/// <summary>
/// 動いて自転するいくつかのブラックホールがある、始めの瞬間の時空。Bowen–York の外部曲率は運動量の拘束を厳密に満たし、
/// 残るハミルトニアン拘束 ∇²u = −(1/8) Ã² ψ⁻⁷（Brandt–Brügmann 1997）を数値的に解く。
/// </summary>
/// <remarks>右辺が u に弱くしかよらないので、逆にすることを数回くり返せば収まる。</remarks>
public sealed class PunctureData
{
    private readonly Puncture[] holes;
    private readonly Poisson? grid;
    private readonly double[] u = [];

    /// <param name="cells">1つの向きの格子の数。</param>
    public PunctureData(IReadOnlyList<Puncture> holes, int cells = 48)
    {
        this.holes = [.. holes];
        if (holes.All(h => h.Momentum == Vector3D.Zero && h.Spin == Vector3D.Zero))
            return;

        // 端は全体の広さの約 1000 倍で、u = 0 とみなせる。
        grid = new(cells, Math.Max(holes.Max(h => h.Position.Length), holes.Max(h => h.Bare)), 1000);
        var (source, rest) = (new double[grid.Count], new double[grid.Count]);
        Parallel.For(0, grid.Count, c =>
        {
            var p = grid.Place(c);
            var a = Curvature(p);
            (source[c], rest[c]) = (a[0] * a[0] + a[3] * a[3] + a[5] * a[5] + 2 * (a[1] * a[1] + a[2] * a[2] + a[4] * a[4]), Conformal(p));
        });
        u = grid.Repeat((c, u) => -0.125 * source[c] * Math.Pow(rest[c] + u, -7));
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

    private double Correction(Vector3D p) => grid is { } g ? g.Read(u, p) : 0;
}
