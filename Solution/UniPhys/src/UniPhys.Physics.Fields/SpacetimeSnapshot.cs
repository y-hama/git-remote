using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>ある場所の、空間の計量 γ、その逆、微分、外部曲率 K。添字は x、y、z の順。</summary>
/// <param name="Slopes">∂k γij。並びは [k, i, j]。</param>
public sealed record SpacetimeSample(double[,] Metric, double[,] Inverse, double[,,] Slopes, double[,] Bend, double Trace);

/// <summary>ある時刻の時空の写し。格子の間の値も読める。</summary>
public sealed class SpacetimeSnapshot
{
    private const int width = 6;
    private readonly SpacetimeGrid grid;
    private readonly SpacetimeShape shape;
    private readonly float[] u;

    internal SpacetimeSnapshot(SpacetimeGrid grid, SpacetimeShape shape, float[] u, double time) => (this.grid, this.shape, this.u, Time) = (grid, shape, u, time);

    public double Time { get; }

    /// <summary>時計の進み α。</summary>
    public double Lapse(Vector3D p) => 1 + At(p).Value(SpacetimeSolver.Lapse);

    /// <summary>座標の流れ β。ブラックホールの中心は −β の速さで動く。</summary>
    public Vector3D Shift(Vector3D p)
    {
        var at = At(p);
        return new(at.Value(SpacetimeSolver.Shift), at.Value(SpacetimeSolver.Shift + 1), at.Value(SpacetimeSolver.Shift + 2));
    }

    public SpacetimeSample Sample(Vector3D p)
    {
        var at = At(p);
        var chi = 1 + at.Value(SpacetimeSolver.Chi);
        var (g, a) = (Matrix(q => at.Value(SpacetimeSolver.Metric + q)), Matrix(q => at.Value(SpacetimeSolver.Strain + q)));
        for (var i = 0; i < 3; i++)
            g[i, i] += 1;
        var trace = at.Value(SpacetimeSolver.Bend) + 2 * at.Value(SpacetimeSolver.Theta);
        double[,] metric = new double[3, 3], inverse = new double[3, 3], bend = new double[3, 3];
        var slopes = new double[3, 3, 3];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
            {
                int i1 = (i + 1) % 3, i2 = (i + 2) % 3, j1 = (j + 1) % 3, j2 = (j + 2) % 3;
                metric[i, j] = g[i, j] / chi;
                inverse[i, j] = chi * (g[i1, j1] * g[i2, j2] - g[i1, j2] * g[i2, j1]);
                bend[i, j] = (a[i, j] + g[i, j] * trace / 3) / chi;
            }
        for (var k = 0; k < 3; k++)
        {
            var dg = Matrix(q => at.Slope(SpacetimeSolver.Metric + q, k));
            var dChi = at.Slope(SpacetimeSolver.Chi, k) / chi;
            for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++)
                    slopes[k, i, j] = dg[i, j] / chi - metric[i, j] * dChi;
        }
        return new(metric, inverse, slopes, bend, trace);
    }

    /// <summary>ある場所の時空と気体。格子の細かさを変えて、計算を続ける時に使う。</summary>
    public SpacetimePoint Point(Vector3D p)
    {
        var at = At(p);
        double[] Six(int part, double one) => [one + at.Value(part), at.Value(part + 1), at.Value(part + 2), one + at.Value(part + 3), at.Value(part + 4), one + at.Value(part + 5)];
        Vector3D Three(int part, Func<int, double> of) => new(of(part), of(part + 1), of(part + 2));
        return new(1 + at.Value(SpacetimeSolver.Chi), Six(SpacetimeSolver.Metric, 1), 1 + at.Value(SpacetimeSolver.Lapse), Three(SpacetimeSolver.Shift, at.Value), at.Value(SpacetimeSolver.Bend), Six(SpacetimeSolver.Strain, 0), at.Value(SpacetimeSolver.Theta))
        {
            // 気体は衝撃波や表面で急に変わるので、まわりの8点の範囲を超えないようにする。
            Gas = shape.Slots > SpacetimeSolver.Parts ? new GasPoint(at.Limited(SpacetimeSolver.Gas), at.Limited(SpacetimeSolver.Gas + 4), Three(SpacetimeSolver.Gas + 1, at.Limited)) : null,
        };
    }

    private static double[,] Matrix(Func<int, double> of)
    {
        double xx = of(0), xy = of(1), xz = of(2), yy = of(3), yz = of(4), zz = of(5);
        return new[,] { { xx, xy, xz }, { xy, yy, yz }, { xz, yz, zz } };
    }

    private Reader At(Vector3D p) => new(this, p);

    /// <summary>1つの場所のまわりの 6×6×6 点から、値と微分を5次の式で求める。</summary>
    private readonly struct Reader
    {
        private readonly SpacetimeSnapshot owner;
        private readonly int corner;
        private readonly double[][] share, slope;
        /// <summary>裏返しに対称な面の向こう側を読む向き。</summary>
        private readonly bool[] flipped;

        public Reader(SpacetimeSnapshot owner, Vector3D p)
        {
            this.owner = owner;
            (share, slope) = (new double[3][], new double[3][]);
            var (grid, shape) = (owner.grid, owner.shape);
            double[] place = [p.X, p.Y, p.Z];
            bool[] mirrored = [grid.MirrorX, grid.MirrorY, grid.MirrorZ];
            var first = new int[3];
            flipped = new bool[3];
            for (var d = 0; d < 3; d++)
            {
                flipped[d] = mirrored[d] && place[d] < 0;
                var index = grid.IndexOf(flipped[d] ? -place[d] : place[d], d);
                var at = index - grid.Offset(0, mirrored[d]) + SpacetimeSolver.Ghost;
                first[d] = Math.Clamp((int)Math.Floor(at) - width / 2 + 1, 0, (d == 0 ? shape.N : d == 1 ? shape.NY : shape.NZ) - width);
                (share[d], slope[d]) = Weights(at - first[d], 1 / grid.Map(index, d).First);
            }
            corner = shape.At(first[0], first[1], first[2]);
        }

        private static (double[] Share, double[] Slope) Weights(double x, double rate)
        {
            var (share, slope) = (new double[width], new double[width]);
            for (var a = 0; a < width; a++)
            {
                double value = 1, change = 0;
                for (var b = 0; b < width; b++)
                    if (b != a)
                        (value, change) = (value * (x - b) / (a - b), (change * (x - b) + value) / (a - b));
                (share[a], slope[a]) = (value, change * rate);
            }
            return (share, slope);
        }

        public double Value(int part) => Sign(part) * Sum(part, share[0], share[1], share[2]);

        /// <summary>まわりの8点の最小と最大の間におさめた値。</summary>
        public double Limited(int part)
        {
            var (low, high) = (double.PositiveInfinity, double.NegativeInfinity);
            for (var c = 0; c < 8; c++)
            {
                var v = Sign(part) * owner.u[part * owner.shape.Part + corner + owner.shape.At(width / 2 - 1 + (c & 1), width / 2 - 1 + (c >> 1 & 1), width / 2 - 1 + (c >> 2))];
                (low, high) = (Math.Min(low, v), Math.Max(high, v));
            }
            return Math.Clamp(Value(part), low, high);
        }

        public double Slope(int part, int direction) =>
            Sign(part) * (flipped[direction] ? -1 : 1) * Sum(part, direction == 0 ? slope[0] : share[0], direction == 1 ? slope[1] : share[1], direction == 2 ? slope[2] : share[2]);

        private double Sign(int part)
        {
            var sign = 1.0;
            for (var d = 0; d < 3; d++)
                if (flipped[d])
                    sign *= SpacetimeKernels.Sign(part, d);
            return sign;
        }

        private double Sum(int part, double[] x, double[] y, double[] z)
        {
            var (sum, shape) = (0.0, owner.shape);
            for (var c = 0; c < width; c++)
                for (var b = 0; b < width; b++)
                {
                    var line = part * shape.Part + corner + shape.At(0, b, c);
                    var row = 0.0;
                    for (var a = 0; a < width; a++)
                        row += x[a] * owner.u[line + a];
                    sum += row * y[b] * z[c];
                }
            return sum;
        }
    }
}
