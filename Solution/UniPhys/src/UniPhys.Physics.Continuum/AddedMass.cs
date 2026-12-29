using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 水の中で加速する体が、周りの水も動かす分の質量と慣性（付加質量）。向きによって違う。
/// 理想流体の中の楕円体の式（Lamb, Hydrodynamics §114・§115）を使う。楕円体でない形は、同じ外寸の楕円体の値を体積の比で直す。
/// 球と楕円体では理論の値、長い円柱の横向きも理論の値（押しのける水の質量）になる。薄い板の面に垂直な向きは、測定より3〜4割大きい。
/// </summary>
public static class AddedMass
{
    /// <summary>形の向きの軸ごとの、付加質量 [kg] と付加慣性 [kg·m²]。</summary>
    /// <param name="size">形の寸法。直方体は半分の辺、球は半径、円柱と円錐は半径と半分の高さ、トーラスは大きい半径と小さい半径。</param>
    /// <param name="volume">形の体積 [m³]。</param>
    /// <param name="density">水の密度 [kg/m³]。</param>
    public static (Vector3D Mass, Vector3D Inertia) Of(SolidKind kind, Vector3D size, double volume, double density)
    {
        var (a, b, c) = kind switch
        {
            SolidKind.Box => (size.X, size.Y, size.Z),
            SolidKind.Sphere => (size.X, size.X, size.X),
            SolidKind.Cylinder or SolidKind.Cone => (size.X, size.X, size.Y),
            _ => (size.X + size.Y, size.X + size.Y, size.Y),
        };
        // それぞれの軸の、楕円体の係数 α。球では 2/3。
        double Alpha(double along, double one, double other) => 2.0 / 3 * along * one * other * Carlson(one * one, other * other, along * along);
        var (x, y, z) = (Alpha(a, b, c), Alpha(b, c, a), Alpha(c, a, b));
        var water = density * volume;
        double Turn(double one, double other, double first, double second)
        {
            var d = one * one - other * other;
            var sum = one * one + other * other;
            return Math.Abs(d) < 1e-6 * sum ? 0 : water / 5 * d * d * (second - first) / (2 * d + sum * (first - second));
        }
        return (new Vector3D(x / (2 - x), y / (2 - y), z / (2 - z)) * water,
            new(Turn(b, c, y, z), Turn(c, a, z, x), Turn(a, b, x, y)));
    }

    /// <summary>Carlson の楕円積分 R_D(x, y, z) = 3/2 ∫₀^∞ dt / ((t+z)√((t+x)(t+y)(t+z)))。</summary>
    private static double Carlson(double x, double y, double z)
    {
        var (sum, weight) = (0.0, 1.0);
        while (true)
        {
            var mean = (x + y + 3 * z) / 5;
            if (Math.Max(Math.Abs(mean - x), Math.Max(Math.Abs(mean - y), Math.Abs(mean - z))) < 1e-3 * mean)
            {
                double X = (mean - x) / mean, Y = (mean - y) / mean, Z = -(X + Y) / 3;
                double e2 = X * Y - 6 * Z * Z, e3 = (3 * X * Y - 8 * Z * Z) * Z, e4 = 3 * (X * Y - Z * Z) * Z * Z, e5 = X * Y * Z * Z * Z;
                var series = 1 - 3.0 / 14 * e2 + e3 / 6 + 9.0 / 88 * e2 * e2 - 3.0 / 22 * e4 - 9.0 / 52 * e2 * e3 + 3.0 / 26 * e5;
                return 3 * sum + weight * series / (mean * Math.Sqrt(mean));
            }
            var (rx, ry, rz) = (Math.Sqrt(x), Math.Sqrt(y), Math.Sqrt(z));
            var lambda = rx * ry + ry * rz + rz * rx;
            sum += weight / (rz * (z + lambda));
            (x, y, z, weight) = ((x + lambda) / 4, (y + lambda) / 4, (z + lambda) / 4, weight / 4);
        }
    }
}
