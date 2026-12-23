using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>ブラックホールの表面（見かけの地平面）。外へ向けた光も広がれなくなる、最も外側の面。</summary>
/// <param name="Shape">中心から見た半径を、球面調和関数で表した係数。</param>
/// <param name="Area">表面積。</param>
/// <param name="Spin">z 軸のまわりの角運動量。</param>
public sealed record Horizon(Vector3D Center, double[] Shape, double Area, double Spin)
{
    private const int degree = 8, rows = 14, columns = 24;
    private static readonly Lazy<Direction[]> directions = new(Directions);

    /// <summary>面を調べる向きと、その重み。Values は球面調和関数、Slopes と Curves は、単位球の上での1回と2回の微分。</summary>
    private sealed record Direction(double[] N, double Weight, double[] Values, double[][] Slopes, double[][] Curves);

    private static int Count => (degree + 1) * (degree + 1);

    /// <summary>自転の分を含む、ブラックホールの質量（Christodoulou の式）。</summary>
    public double Mass
    {
        get
        {
            var still = Area / (16 * Math.PI);
            return Math.Sqrt(still + Spin * Spin / (4 * still));
        }
    }

    /// <summary>自転の速さ。1 が限界。</summary>
    public double Turn => Spin / (Mass * Mass);

    /// <summary>中心から見た、ある向きの半径。</summary>
    public double Radius(Vector3D direction)
    {
        var y = Harmonics([direction.X, direction.Y, direction.Z]);
        return Shape.Zip(y, (a, b) => a * b).Sum();
    }

    /// <summary>center のまわりの地平面を探す。無ければ null。</summary>
    /// <param name="start">始めに調べる形。前の時刻の形を渡すと速い。</param>
    public static Horizon? Find(SpacetimeSnapshot space, Vector3D center, double[] start, double tolerance = 1e-4, int most = 100)
    {
        var shape = (double[])start.Clone();
        var points = directions.Value;
        var size = shape[0] * Math.Sqrt(1 / (4 * Math.PI));
        for (var step = 0; step < most; step++)
        {
            // 半径を、外向きの光の広がりに応じて縮める（Gundlach 1998 の速い流れ）。
            var found = points.AsParallel().Select(p => (Point: p, Light: Expansion(space, center, shape, p))).ToArray();
            var push = new double[Count];
            var worst = 0.0;
            foreach (var (point, light) in found)
            {
                if (!(light.Radius > 0.05 * size && light.Radius < 5 * size))
                    return null;
                worst = Math.Max(worst, Math.Abs(light.Push) / light.Radius);
                for (var q = 0; q < Count; q++)
                    push[q] += point.Weight * light.Push * point.Values[q];
            }
            // 形の細かさと格子の間の読み方で決まるずれは残るので、形を変える向きの成分だけで、収まったかを見る。
            if (worst < 0.05 && push.Max(Math.Abs) < tolerance * size)
                return new(center, shape, found.Sum(f => f.Point.Weight * f.Light.Area), found.Sum(f => f.Point.Weight * f.Light.Area * f.Light.Spin) / (8 * Math.PI));
            for (var l = 0; l <= degree; l++)
                for (var m = -l; m <= l; m++)
                    shape[l * l + l + m] -= (1.0 / (degree * (degree + 1)) + 0.5) / (1 + 0.5 * l * (l + 1)) * push[l * l + l + m];
        }
        return null;
    }

    /// <summary>半径 r の球を表す係数。</summary>
    public static double[] Sphere(double radius)
    {
        var shape = new double[Count];
        shape[0] = radius * Math.Sqrt(4 * Math.PI);
        return shape;
    }

    /// <summary>ある向きの面の上での、外向きの光の広がり（長さの単位に直したもの）、面積の割合、角運動量の割合。</summary>
    private static (double Radius, double Push, double Area, double Spin) Expansion(SpacetimeSnapshot space, Vector3D center, double[] shape, Direction p)
    {
        var (r, first, second) = (0.0, new double[3], new double[6]);
        for (var q = 0; q < Count; q++)
        {
            r += shape[q] * p.Values[q];
            for (var i = 0; i < 3; i++)
                first[i] += shape[q] * p.Slopes[q][i];
            for (var i = 0; i < 6; i++)
                second[i] += shape[q] * p.Curves[q][i];
        }
        if (!(r > 0))
            return (r, 0, 0, 0);
        var n = p.N;
        var s = space.Sample(center + new Vector3D(n[0], n[1], n[2]) * r);
        // 面は F = |x| − h(向き) = 0。その1回と2回の微分。
        var slope = new double[3];
        var curve = new double[3, 3];
        for (var i = 0; i < 3; i++)
        {
            slope[i] = n[i] - first[i] / r;
            for (var j = 0; j < 3; j++)
                curve[i, j] = ((i == j ? 1 : 0) - n[i] * n[j]) / r - second[i <= j ? i * (5 - i) / 2 + j : j * (5 - j) / 2 + i] / (r * r);
        }
        var up = new double[3];
        var length = 0.0;
        for (var i = 0; i < 3; i++)
        {
            for (var j = 0; j < 3; j++)
                up[i] += s.Inverse[i, j] * slope[j];
            length += up[i] * slope[i];
        }
        length = Math.Sqrt(length);
        // 外向きの単位ベクトルの発散 + K の面に垂直な成分 − K。
        var light = -s.Trace;
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
            {
                var bent = curve[i, j];
                for (var k = 0; k < 3; k++)
                    bent -= 0.5 * up[k] * (s.Slopes[i, k, j] + s.Slopes[j, k, i] - s.Slopes[k, i, j]);
                light += (s.Inverse[i, j] - up[i] * up[j] / (length * length)) * bent / length + s.Bend[i, j] * up[i] * up[j] / (length * length);
            }
        // 面積の割合。√γ × (F の傾きの長さ) ÷ (n の向きの傾き) × r²。
        var m = s.Metric;
        var volume = Math.Sqrt(m[0, 0] * (m[1, 1] * m[2, 2] - m[1, 2] * m[1, 2]) - m[0, 1] * (m[0, 1] * m[2, 2] - m[1, 2] * m[0, 2]) + m[0, 2] * (m[0, 1] * m[1, 2] - m[1, 1] * m[0, 2]));
        // z 軸のまわりを回る向き (−y, x, 0) と K の積。
        double[] around = [-n[1] * r, n[0] * r, 0];
        var spin = 0.0;
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                spin += s.Bend[i, j] * around[i] * up[j] / length;
        return (r, r * r * light / length, volume * length * r * r, spin);
    }

    private static Direction[] Directions()
    {
        // 緯度は Gauss–Legendre、経度は等間隔。
        var result = new List<Direction>();
        for (var a = 0; a < rows; a++)
        {
            var x = Math.Cos(Math.PI * (a + 0.75) / (rows + 0.5));
            var slope = 0.0;
            for (var turn = 0; turn < 50; turn++)
            {
                double now = x, before = 1;
                for (var l = 2; l <= rows; l++)
                    (before, now) = (now, ((2 * l - 1) * x * now - (l - 1) * before) / l);
                slope = rows * (x * now - before) / (x * x - 1);
                x -= now / slope;
            }
            var weight = 2 / ((1 - x * x) * slope * slope) * 2 * Math.PI / columns;
            for (var b = 0; b < columns; b++)
            {
                var (sin, cos) = Math.SinCos(2 * Math.PI * (b + 0.5) / columns);
                var flat = Math.Sqrt(1 - x * x);
                double[] n = [flat * cos, flat * sin, x];
                // 球面調和関数を「長さによらない関数」とみなし、差分で微分する。
                const double h = 0.01;
                double[] Near(params (int Axis, double Step)[] moves)
                {
                    var q = (double[])n.Clone();
                    foreach (var (axis, step) in moves)
                        q[axis] += step * h;
                    return Harmonics(q);
                }
                var values = Harmonics(n);
                var (slopes, curves) = (new double[Count][], new double[Count][]);
                for (var q = 0; q < Count; q++)
                    (slopes[q], curves[q]) = (new double[3], new double[6]);
                (double Step, double Share)[] first = [(-2, 1.0 / 12), (-1, -2.0 / 3), (1, 2.0 / 3), (2, -1.0 / 12)], second = [(-2, -1.0 / 12), (-1, 4.0 / 3), (0, -2.5), (1, 4.0 / 3), (2, -1.0 / 12)];
                void Add(double[] y, double share, double[][] to, int slot)
                {
                    for (var q = 0; q < Count; q++)
                        to[q][slot] += share * y[q];
                }
                var pair = 0;
                for (var i = 0; i < 3; i++)
                {
                    foreach (var (step, share) in first)
                        Add(Near((i, step)), share / h, slopes, i);
                    for (var j = i; j < 3; j++, pair++)
                        if (i == j)
                            foreach (var (step, share) in second)
                                Add(Near((i, step)), share / (h * h), curves, pair);
                        else
                            foreach (var (step, share) in first)
                                foreach (var (other, portion) in first)
                                    Add(Near((i, step), (j, other)), share * portion / (h * h), curves, pair);
                }
                result.Add(new(n, weight, values, slopes, curves));
            }
        }
        return [.. result];
    }

    /// <summary>実数の球面調和関数。番号は l² + l + m。</summary>
    private static double[] Harmonics(double[] p)
    {
        var length = Math.Sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
        double x = p[0] / length, y = p[1] / length, z = p[2] / length;
        var values = new double[Count];
        // (x + iy)^m と、z の多項式の積。
        double re = 1, im = 0, head = Math.Sqrt(1 / (4 * Math.PI));
        for (var m = 0; m <= degree; m++)
        {
            double before = 0, now = head;
            for (var l = m; l <= degree; l++)
            {
                var both = m == 0 ? 1 : Math.Sqrt(2);
                values[l * l + l + m] = both * now * re;
                if (m > 0)
                    values[l * l + l - m] = both * now * im;
                var a = Math.Sqrt((4.0 * (l + 1) * (l + 1) - 1) / ((double)(l + 1) * (l + 1) - m * m));
                var b = l == m ? 0 : Math.Sqrt(((double)l * l - m * m) / (4.0 * l * l - 1));
                (before, now) = (now, a * (z * now - b * before));
            }
            (re, im) = (re * x - im * y, re * y + im * x);
            head *= Math.Sqrt((2 * m + 3.0) / (2 * m + 2));
        }
        return values;
    }
}
