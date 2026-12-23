using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>ブラックホールのまわりを回る、圧力で支えられた気体の輪の、つり合いの厳密解（Fishbone–Moncrief 1976）。</summary>
/// <param name="Spin">ブラックホールの自転。</param>
/// <param name="Inner">輪の内側の縁の半径。</param>
/// <param name="Densest">密度が最も高い所の半径。</param>
public sealed record GasTorus(double Spin = 0.9375, double Inner = 6, double Densest = 12, double HeatRatio = 4.0 / 3)
{
    /// <summary>どの自転でも、円軌道が不安定になる半径より外に縁があり、縁の半径との比がほぼ同じ厚みになる輪。</summary>
    public static GasTorus Around(double spin)
    {
        var inner = Math.Max(6, 5.0 / 3 * new KerrSpace(spin).InnermostStable);
        // 最も濃い所の熱のエネルギーは、縁の半径での重力のエネルギーの 1/10 とする。遠い所ほど厚くなる。
        var (low, high) = (inner, 4 * inner);
        for (var i = 0; i < 50; i++)
        {
            var middle = (low + high) / 2;
            (low, high) = new GasTorus(spin, inner, middle).Heat(middle, Math.PI / 2) * inner < 0.1 ? (middle, high) : (low, middle);
        }
        return new(spin, inner, high);
    }

    /// <summary>角運動量 u_φ u^t。輪の中で一定。</summary>
    private double Turning { get; } = Orbit(Spin, Densest);
    private static double Orbit(double a, double r) =>
        (a * a - 2 * a * Math.Sqrt(r) + r * r) * (-2 * a * r * (a * a - 2 * a * Math.Sqrt(r) + r * r) / Math.Sqrt(2 * a * Math.Sqrt(r) + (r - 3) * r)
            + (a + (r - 2) * Math.Sqrt(r)) * (r * r * r + a * a * (r + 2)) / Math.Sqrt(1 + 2 * a / Math.Pow(r, 1.5) - 3 / r))
        / (r * r * r * Math.Sqrt(2 * a * Math.Sqrt(r) + (r - 3) * r) * (a * a + (r - 2) * r));

    /// <summary>熱を含めた、質量あたりのエネルギーの対数。輪の外では 0 以下。</summary>
    private double Heat(double r, double polar)
    {
        double Part(double q, double sin2, double cos2)
        {
            var (a2, l) = (Spin * Spin, Turning);
            var (delta, sigma) = (q * q - 2 * q + a2, q * q + a2 * cos2);
            var all = (q * q + a2) * (q * q + a2) - delta * a2 * sin2;
            var root = Math.Sqrt(1 + 4 * l * l * sigma * sigma * delta / (all * all * sin2));
            return 0.5 * Math.Log((1 + root) / (sigma * delta / all)) - 0.5 * root - 2 * Spin * q * l / all;
        }
        var (sin, cos) = Math.SinCos(polar);
        return Part(r, sin * sin, cos * cos) - Part(Inner, 1, 0);
    }

    /// <summary>密度（最も高い所で 1）、熱のエネルギーの密度、角度の向きの4元速度（Boyer–Lindquist 座標）。輪の外では密度 0。</summary>
    public (double Density, double Energy, double Turn, double Time) At(double r, double polar)
    {
        var heat = r < Inner ? 0 : Heat(r, polar);
        if (heat <= 0)
            return (0, 0, 0, 1);
        var most = Math.Exp(Heat(Densest, Math.PI / 2)) - 1;
        var density = Math.Pow((Math.Exp(heat) - 1) / most, 1 / (HeatRatio - 1));
        var energy = (Math.Exp(heat) - 1) * density / HeatRatio;
        var (a2, s2) = (Spin * Spin, Math.Pow(Math.Sin(polar), 2));
        var (delta, sigma) = (r * r - 2 * r + a2, r * r + a2 * (1 - s2));
        var all = (r * r + a2) * (r * r + a2) - delta * a2 * s2;
        var shape = sigma * sigma * delta / (all * all * s2);
        var speed2 = (-1 + Math.Sqrt(1 + 4 * Turning * Turning * shape)) / 2;
        var gamma = Math.Sqrt(1 + speed2);
        var time = gamma * Math.Sqrt(all / (sigma * delta));
        return (density, energy, Math.Sqrt(speed2) * Math.Sqrt(sigma / (all * s2)) + 2 * Spin * r * time / all, time);
    }

    /// <summary>真空を避けるための、密度の下限。引数は ln r。</summary>
    public static double Floor(double x) => 1e-5 * Math.Exp(-1.5 * x);

    /// <summary>磁力線がブラックホールを貫く時の、密度の下限の倍率。磁場が強くて気体が薄い所では、保存量から速さを正しく求められなくなるため、下限を上げる。</summary>
    public const double Denser = 10;

    /// <summary>輪を解くソルバ。</summary>
    /// <param name="open">磁力線を、輪の中で閉じさせず、ブラックホールを貫いて上下に広げる。磁束は r^0.75 (1 − |cosθ|) に比例する。</param>
    /// <param name="strength">磁場のエネルギー ÷ 熱のエネルギーのおよその値。0 なら磁場は無い。</param>
    public CurvedPlasmaSolver Solver(Accelerator accelerator, int radial, int polar, int around = 1, double strength = 0, double far = 50, double unevenness = 0, bool open = false)
    {
        var space = CurvedSpace.Kerr(Spin);
        var horizon = 1 + Math.Sqrt(1 - Spin * Spin);
        // 地平面の内側に、少なくとも3つの格子を置く。内側から外へは何も伝わらないので、端の扱いは結果に影響しない。
        var step = Math.Log(far / horizon) / (radial - 3.5);
        var grid = new CurvedGrid(radial, polar, around, new(Math.Log(far) - radial * step, 0, 0), new(Math.Log(far), Math.PI, 2 * Math.PI), (CurvedEdge.Outflow, CurvedEdge.Outflow), (CurvedEdge.Axis, CurvedEdge.Axis));
        var dice = new Random(1);
        double Least(double x) => Floor(x) * (open ? Denser : 1);
        CurvedPlasmaState Start(Vector3D at)
        {
            var r = Math.Exp(at.X);
            var s = At(r, Math.Clamp(at.Y, 1e-6, Math.PI - 1e-6));
            if (s.Density <= Least(at.X))
                return new(Least(at.X), Least(at.X) / 100, Vector3D.Zero, Vector3D.Zero);
            // 半径の速さが 0 なので、角度の向きの4元速度は、どちらの座標でも同じ。
            return new(s.Density, s.Energy * (1 + unevenness * (dice.NextDouble() - 0.5)), CurvedSpace.Relative(space, at.X, at.Y, new(0, 0, s.Turn)), Vector3D.Zero);
        }
        // 磁力線を、密度の等しい面に沿わせる。
        var most = At(Densest, Math.PI / 2).Energy * (HeatRatio - 1);
        double Potential(double x, double y) => Math.Sqrt(2 * most * strength) * Densest * 2 * Math.Max(0, At(Math.Exp(x), Math.Clamp(y, 1e-6, Math.PI - 1e-6)).Density - 0.2);
        // 強さは、地平面の近くの磁場で、輪の最も濃い所の質量のエネルギーを1とする。
        double Open(double x, double y) => 0.05 * Math.Sqrt(strength / 0.1) * Math.Exp(0.75 * x) * (1 - Math.Abs(Math.Cos(y)));
        return new(accelerator, space, grid, Start, HeatRatio, strength > 0 ? open ? Open : Potential : null, Least);
    }
}
