using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>動く星1つの、始めの値。単位は G = c = 太陽の質量 = 1。</summary>
public sealed record MovingStar(RelativisticStar Star, Vector3D Position, Vector3D Momentum = default);

/// <summary>
/// 動く星がいくつかある、始めの瞬間の時空と気体。運動量の拘束は、球の中に運動量が分布した時の Bowen–York の解で厳密に満たし、
/// 残るハミルトニアン拘束 ∇²ψ = −2π ψ⁵ E − (1/8) Ã² ψ⁻⁷ を数値的に解く。
/// </summary>
/// <remarks>
/// 星は、1つだけで釣り合っている時の形のまま、相手の重力でまわりの空間が伸びている分だけ、座標の上で縮めて置く。
/// 粒子の質量の並びを決めておき、密度は、解いた ψ から求める。相手の引力による細長いゆがみは入れないので、動き始めると少し揺れる。
/// </remarks>
public sealed class StarPairData
{
    private const int layers = 4000;
    private readonly Placed[] stars;
    private readonly Poisson grid;
    private readonly double[] u;
    private readonly double wide;

    /// <summary>球の中に分布した運動量が作る外部曲率の、半径ごとの係数。</summary>
    /// <remarks>
    /// 分布 σ（合計 1）に対して ∇²Φ = −4πσ、∇²Ψ = Φ とすると、Xⁱ = −2 PⁱΦ + ½ Pʲ∂ᵢ∂ⱼΨ の歪みが、求める曲率になる。
    /// ∂Ψ = a x、∂a = b x、∂b = c x と書ける。Fall は ∂Φ = Fall x。
    /// </remarks>
    private sealed class Spread
    {
        private readonly double step;
        private readonly (double Share, double Fall, double B, double C)[] table = new (double, double, double, double)[layers + 1];

        public Spread(RelativisticStar star)
        {
            step = star.Even / layers;
            double Weight(double r)
            {
                var (stretch, _, density, pressure) = star.At(r);
                // 星がひとかたまりのまま動くように、同じ速さで動く時の運動量に合わせる。
                return (density + pressure * star.Index / (star.Index - 1)) * Math.Pow(stretch, 10);
            }
            var weight = Enumerable.Range(0, layers + 1).Select(i => Weight(Math.Min(i * step, star.Even * (1 - 1e-12)))).ToArray();
            // 中心からの積分。台形の式で足す。
            var (inside, b, c) = (0.0, 0.0, 0.0);
            var whole = Enumerable.Range(0, layers + 1).Sum(i => 4 * Math.PI * weight[i] * Math.Pow(i * step, 2) * step * (i == layers ? 0.5 : 1));
            var core = 4 * Math.PI * weight[0] / whole;
            table[0] = (weight[0] / whole, -core / 3, -core / 15, 0);
            var (lastM, lastB, lastC) = (0.0, 0.0, 0.0);
            for (var i = 1; i <= layers; i++)
            {
                var r = i * step;
                var share = weight[i] / whole;
                var m = 4 * Math.PI * share * r * r;
                inside += (lastM + m) / 2 * step;
                var (nextB, nextC) = (-inside * r, 3 * inside * r - 4 * Math.PI * share * Math.Pow(r, 4));
                (b, c) = (b + (lastB + nextB) / 2 * step, c + (lastC + nextC) / 2 * step);
                (lastM, lastB, lastC) = (m, nextB, nextC);
                table[i] = (share, -inside / Math.Pow(r, 3), b / Math.Pow(r, 5), c / Math.Pow(r, 7));
            }
            // 中心のすぐそばでは、割り算の誤差が大きい。
            for (var i = 1; i < 20; i++)
                table[i] = (table[i].Share, table[i].Fall, table[20].B, table[20].C);
            table[0] = table[0] with { B = table[20].B, C = table[20].C };
        }

        public (double Share, double Fall, double B, double C) At(double r)
        {
            var at = r / step;
            if (at >= layers)
            {
                // 外では、中心から外へ積分した値が、r の2乗か4乗で増える分だけ加わる。
                var (edge, end) = (layers * step, table[layers]);
                var b = end.B * Math.Pow(edge / r, 5) - (r * r - edge * edge) / (2 * Math.Pow(r, 5));
                var c = end.C * Math.Pow(edge / r, 7) + 3 * (r * r - edge * edge) / (2 * Math.Pow(r, 7));
                return (0, -1 / (r * r * r), b, c);
            }
            var i = (int)at;
            var (x, y, t) = (table[i], table[i + 1], at - i);
            return (x.Share + (y.Share - x.Share) * t, x.Fall + (y.Fall - x.Fall) * t, x.B + (y.B - x.B) * t, x.C + (y.C - x.C) * t);
        }
    }

    /// <summary>置いた星。</summary>
    /// <param name="Around">星の場所での、相手だけが作る ψ。星の座標の上の大きさは、この2乗で割ったものになる。</param>
    private sealed record Placed(MovingStar Own, Spread Push, double Around)
    {
        /// <summary>1つだけの時の座標での、星の中心からの距離。</summary>
        public double Inner(Vector3D p) => (p - Own.Position).Length * Around * Around;

        /// <summary>この星が作る ψ の、1 からの増え方。</summary>
        public double Rise(Vector3D p) => Around * (Own.Star.At(Inner(p)).Stretch - 1);
    }

    /// <param name="cells">1つの向きの格子の数。</param>
    public StarPairData(IReadOnlyList<MovingStar> stars, int cells = 96)
    {
        var around = stars.Select(_ => 1.0).ToArray();
        for (var i = 0; i < 50; i++)
            around = [.. stars.Index().Select(s => 1 + stars.Index().Where(o => o.Index != s.Index).Sum(o => o.Item.Star.Mass / (2 * around[o.Index] * (o.Item.Position - s.Item.Position).Length)))];
        this.stars = [.. stars.Index().Select(s => new Placed(s.Item, new(s.Item.Star), around[s.Index]))];
        wide = stars.Max(s => s.Position.Length + s.Star.Even);
        grid = new(cells, wide / 2, 60);
        var bend = new double[grid.Count];
        Parallel.For(0, bend.Length, c => bend[c] = Square(Curvature(grid.Place(c))));
        u = grid.Repeat((c, u) =>
        {
            var p = grid.Place(c);
            var psi = Alone(p) + u;
            // 1つだけの星の式は、もう満たしている。
            var known = 0.0;
            foreach (var s in this.stars)
                if (s.Own.Star.At(s.Inner(p)) is var (stretch, _, density, pressure) && density > 0)
                    known += Math.Pow(s.Around * stretch, 5) * (density + pressure / (s.Own.Star.Index - 1));
            return -2 * Math.PI * (Math.Pow(psi, 5) * Matter(p, psi).Energy - known) - bend[c] / 8 * Math.Pow(psi, -7);
        });
    }

    /// <summary>全質量（ADM 質量）。遠くで ψ ≈ 1 + M/2r となる M。</summary>
    public double Mass
    {
        get
        {
            // 格子の端では u = 0 なので、2つの距離で読んで、1/r の項だけを取り出す。
            double Term(double near) => 4 * near * (grid.Read(u, new(near, 0, 0)) - grid.Read(u, new(2 * near, 0, 0)));
            // 曲がりのエネルギーは星の外にも広がり、近くで読むと 1/r に比例して足りない。もう1つの距離と合わせて、その分を除く。
            return stars.Sum(s => s.Own.Star.Mass / s.Around) + 2 * Term(6 * wide) - Term(3 * wide);
        }
    }

    /// <summary>それぞれの星だけがある時の ψ を重ねたもの。</summary>
    private double Alone(Vector3D p) => 1 + stars.Sum(s => s.Rise(p));

    private static double Square(double[] a) => a[0] * a[0] + a[3] * a[3] + a[5] * a[5] + 2 * (a[1] * a[1] + a[2] * a[2] + a[4] * a[4]);

    /// <summary>平らな空間での外部曲率。並びは xx, xy, xz, yy, yz, zz。</summary>
    private double[] Curvature(Vector3D p)
    {
        var a = new double[6];
        foreach (var placed in stars)
        {
            var star = placed.Own;
            if (star.Momentum == Vector3D.Zero)
                continue;
            var d = p - star.Position;
            var (_, fall, b, c) = placed.Push.At(placed.Inner(p));
            // 座標の上で縮めた分。
            var narrow = Math.Pow(placed.Around, 6);
            (fall, b, c) = (fall * narrow, b * narrow, c * narrow * Math.Pow(placed.Around, 4));
            double[] x = [d.X, d.Y, d.Z], m = [star.Momentum.X, star.Momentum.Y, star.Momentum.Z];
            var along = Vector3D.Dot(star.Momentum, d);
            // ∂ᵢXⱼ + ∂ⱼXᵢ から、跡を除く。
            var spread = -2 * fall * along + 0.5 * along * (5 * b + c * d.Length * d.Length);
            var q = 0;
            for (var i = 0; i < 3; i++)
                for (var j = i; j < 3; j++)
                    a[q++] += (-2 * fall + b) * (x[i] * m[j] + x[j] * m[i]) + along * c * x[i] * x[j] + (i == j ? along * b - 2.0 / 3 * spread : 0);
        }
        return a;
    }

    /// <summary>そこにある気体と、止まった人が測るエネルギーの密度。</summary>
    private (GasPoint Gas, double Energy) Matter(Vector3D p, double psi)
    {
        foreach (var placed in stars)
        {
            var (star, r) = (placed.Own, placed.Inner(p));
            var (stretch, _, thick, _) = star.Star.At(r);
            if (thick <= 0)
                continue;
            // 座標の体積あたりの、粒子の質量。
            var rest = thick * Math.Pow(placed.Around * stretch / psi, 6);
            var size = star.Momentum.Length;
            var flow = size * placed.Push.At(r).Share * Math.Pow(placed.Around, 6) * Math.Pow(psi, -8);
            var (square, density, pressure, heavy, speed) = (1.0, 0.0, 0.0, 0.0, 0.0);
            for (var i = 0; i < 8; i++)
            {
                density = rest / Math.Sqrt(square);
                pressure = star.Star.Stiffness * Math.Pow(density, star.Star.Index);
                heavy = density + pressure * star.Star.Index / (star.Star.Index - 1);
                // 運動量 = heavy × W² v を、v について解く。
                speed = 2 * flow / (heavy + Math.Sqrt(heavy * heavy + 4 * flow * flow));
                square = 1 / (1 - speed * speed);
            }
            return (new(density, pressure, size > 0 ? star.Momentum * (Math.Sqrt(square) * speed / (size * psi * psi)) : Vector3D.Zero), heavy * square - pressure);
        }
        return (new(0, 0, Vector3D.Zero), 0);
    }

    /// <summary>ある場所の、始めの時空と気体。</summary>
    public SpacetimePoint At(Vector3D p)
    {
        var psi = Alone(p) + grid.Read(u, p);
        var scale = Math.Pow(psi, -6);
        var lapse = 1 + stars.Sum(s => s.Own.Star.At(s.Inner(p)).Lapse - 1);
        return new(Math.Pow(psi, -4), [1, 0, 0, 1, 0, 1], lapse, Vector3D.Zero, 0, [.. Curvature(p).Select(v => v * scale)], 0) { Gas = Matter(p, psi).Gas };
    }

    /// <summary>粒子の質量の合計。動いている間、変わらない。</summary>
    public double Rest()
    {
        const int shells = 2000;
        return stars.Sum(s =>
        {
            var h = s.Own.Star.Even / shells;
            return Enumerable.Range(0, shells).Sum(i => s.Own.Star.At((i + 0.5) * h) is var (stretch, _, density, _) ? density * Math.Pow(stretch, 6) * 4 * Math.PI * Math.Pow((i + 0.5) * h, 2) * h : 0);
        });
    }
}
