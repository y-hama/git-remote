using Env3D.Core.Mathematics;

namespace Env3D.Physics.Classical.Orbits;

/// <summary>
/// 万有引力の直接総和 (設計 06 §3、O(N²))。Softening は Plummer 型の軟化長 ε (0 なら厳密、ε > 0 は近似として登録)。
/// 各質点の和は j の順に足すので、並列でも結果は決定的。
/// </summary>
public sealed class DirectGravity(double g = DirectGravity.Newton, double softening = 0) : IAccelerationField
{
    /// <summary>万有引力定数 (CODATA 2018、m³/(kg·s²))。</summary>
    public const double Newton = 6.67430e-11;

    public double G { get; } = g;
    public double Softening { get; } = softening;

    public void Accelerations(Particles p, Vec3d[] a)
    {
        int n = p.Count;
        var x = p.X; var m = p.M;
        double e2 = Softening * Softening, G0 = G;
        void Row(int i)
        {
            double ax = 0, ay = 0, az = 0;
            var xi = x[i];
            for (int j = 0; j < n; j++)
            {
                if (j == i) continue;
                double dx = x[j].X - xi.X, dy = x[j].Y - xi.Y, dz = x[j].Z - xi.Z;
                double r2 = dx * dx + dy * dy + dz * dz + e2;
                double s = m[j] / (r2 * Math.Sqrt(r2));
                ax += s * dx; ay += s * dy; az += s * dz;
            }
            a[i] = new Vec3d(G0 * ax, G0 * ay, G0 * az);
        }
        if (n >= 256) Parallel.For(0, n, Row);
        else for (int i = 0; i < n; i++) Row(i);
    }

    public double Potential(Particles p)
    {
        int n = p.Count;
        double e2 = Softening * Softening, u = 0;
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++)
                u -= p.M[i] * p.M[j] / Math.Sqrt((p.X[i] - p.X[j]).LengthSquared + e2);
        return G * u;
    }
}
