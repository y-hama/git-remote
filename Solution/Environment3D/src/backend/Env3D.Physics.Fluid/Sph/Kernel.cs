using Env3D.Core.Mathematics;

namespace Env3D.Physics.Fluid.Sph;

/// <summary>
/// Wendland C2 核関数 (3 次元、設計 09 §1)。H は台の半径 (r ≥ H で 0)。q = r / H として
/// W = 21 / (2π H³) (1 − q)⁴ (1 + 4q)、∫W dV = 1。
/// </summary>
public readonly struct WendlandC2(double h)
{
    public double H { get; } = h;
    private readonly double _c = 21.0 / (2 * Math.PI * h * h * h);

    public double W(double r)
    {
        double q = r / H;
        if (q >= 1) return 0;
        double a = 1 - q, a2 = a * a;
        return _c * a2 * a2 * (1 + 4 * q);
    }

    /// <summary>dW/dr (= −20 c q (1 − q)³ / H)。</summary>
    public double DwDr(double r)
    {
        double q = r / H;
        if (q >= 1) return 0;
        double a = 1 - q;
        return -20 * _c * q * a * a * a / H;
    }

    /// <summary>∇W (r_ij = x_i − x_j に対する勾配)。</summary>
    public Vec3d Gradient(Vec3d rij)
    {
        double r = rij.Length;
        if (r <= 0 || r >= H) return Vec3d.Zero;
        return (DwDr(r) / r) * rij;
    }
}
