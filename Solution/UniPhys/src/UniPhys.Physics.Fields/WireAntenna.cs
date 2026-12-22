using System.Numerics;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>
/// 真ん中から電気を送る細い導線のアンテナ。電流は I(s) = Peak sin(k(Half − |s|)) sin(2π × 周波数 × t − Phase)。
/// ほかに何も無い空間での場は、Maxwell 方程式の厳密解が式で書けるので、格子がいらない。
/// </summary>
/// <param name="Along">導線の向きの単位ベクトル。</param>
/// <param name="Half">導線の長さの半分 [m]。</param>
/// <param name="Peak">定在波の振幅 [A]。</param>
/// <param name="Phase">位相の遅れ [rad]。</param>
/// <param name="Wavelength">波長 [m]。</param>
public sealed record WireAntenna(Vector3D Center, Vector3D Along, double Half, double Peak, double Phase, double Wavelength)
{
    private const double impedance = Electromagnetism.Permeability * Electromagnetism.LightSpeed;

    /// <summary>波数 [rad/m]。</summary>
    public double Number => 2 * Math.PI / Wavelength;

    /// <summary>真ん中に流れる電流の振幅から作る。長さが波長の半分を超える時は、最も大きい所の電流とする。</summary>
    public static WireAntenna Of(Vector3D from, Vector3D to, double current, double phase, double wavelength)
    {
        var length = (to - from).Length;
        return new((from + to) * 0.5, (to - from) * (1 / length), length / 2, current / (length < wavelength / 2 ? Math.Sin(Math.PI * length / wavelength) : 1), phase, wavelength);
    }

    /// <summary>位置 s [m] の電流の振幅 [A]。</summary>
    public double Current(double s) => Peak * Math.Sin(Number * (Half - Math.Abs(s)));

    /// <summary>電場 [V/m] か磁束密度 [T] の、複素数の振幅。時刻 t の値は、これに exp(i 2π 周波数 t) を掛けた虚部。</summary>
    public (Vector3D Real, Vector3D Imaginary) Field(Vector3D point, bool electric)
    {
        var from = point - Center;
        var z = Vector3D.Dot(from, Along);
        var across = from - Along * z;
        var rho = across.Length;
        var outward = rho > 0 ? across * (1 / rho) : Vector3D.Zero;
        var (top, bottom, middle) = (Wave(rho, z - Half), Wave(rho, z + Half), Wave(rho, z) * (2 * Math.Cos(Number * Half)));
        var turn = Complex.FromPolarCoordinates(Peak / (4 * Math.PI), -Phase) * Complex.ImaginaryOne;
        // 導線の延長の上では、横向きの成分は 0。
        var on = rho < 1e-9 * Wavelength;
        if (!electric)
        {
            var size = on ? 0 : turn * Electromagnetism.Permeability / rho * (top * Distance(rho, z - Half) + bottom * Distance(rho, z + Half) - middle * Distance(rho, z));
            var around = Vector3D.Cross(Along, outward);
            return (around * size.Real, around * size.Imaginary);
        }
        var up = -turn * impedance * (top + bottom - middle);
        var side = on ? 0 : turn * impedance / rho * ((z - Half) * top + (z + Half) * bottom - z * middle);
        return (Along * up.Real + outward * side.Real, Along * up.Imaginary + outward * side.Imaginary);
    }

    private static double Distance(double rho, double z) => Math.Sqrt(rho * rho + z * z);

    private Complex Wave(double rho, double z) => Distance(rho, z) is var r ? Complex.FromPolarCoordinates(1 / r, -Number * r) : default;

    /// <summary>このアンテナが送り出す電力 [W] の、1周期の平均。まわりのアンテナの場に逆らってする仕事も含める。</summary>
    public double Power(IReadOnlyList<WireAntenna> all)
    {
        const int count = 400;
        var total = 0.0;
        for (var i = 0; i < count; i++)
        {
            var s = ((i + 0.5) / count * 2 - 1) * Half;
            var own = Complex.FromPolarCoordinates(Current(s), Phase);
            foreach (var a in all)
            {
                var (re, im) = a.Field(Center + Along * s, true);
                // 電流と同じ位相で、電流に逆らう向きの電場だけが仕事をする。
                total -= (new Complex(Vector3D.Dot(re, Along), Vector3D.Dot(im, Along)) * own).Real / 2 * (2 * Half / count);
            }
        }
        return total;
    }
}
