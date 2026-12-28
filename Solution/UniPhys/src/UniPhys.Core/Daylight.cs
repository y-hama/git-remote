namespace UniPhys.Core;

/// <summary>晴れた昼の太陽と空の明るさ。太陽の高さと、空気の濁り（光の量で測った濁りの係数 Tv）から決める。</summary>
/// <remarks>
/// 太陽の直射は、CIE の式 E = 133800 lx × exp(−a m Tv)。m は Kasten と Young (1989) の大気の厚さ、a = 1/(9.9 + 0.043 m) は Clear (1982)。
/// 空の明るさの分布は CIE 標準一般天空（ISO 15469:2004）の快晴の型。水平面の空の照度は、型ごとの代表的な割合 Dv/Ev（Darula と Kittler）から決める。
/// どちらも多くの日の代表で、ある日の空とは合わないことがある。
/// </remarks>
public static class Daylight
{
    /// <summary>大気の外での太陽の照度 [lx]。地球と太陽の距離の季節の違い（±3.4%）は含めない。</summary>
    public const double SolarLux = 133_800;
    /// <summary>太陽の見かけの半径 [rad]。</summary>
    public const double SunRadius = 0.00465;
    public const double Clearest = 2, Haziest = 8;

    public static Vector3D Toward(double elevation, double azimuth) =>
        new(Math.Cos(elevation) * Math.Cos(azimuth), Math.Cos(elevation) * Math.Sin(azimuth), Math.Sin(elevation));

    /// <summary>太陽の光が通る大気の厚さ。真上を 1 とする（Kasten と Young 1989）。</summary>
    public static double AirMass(double elevation)
    {
        var degrees = Math.Max(0, elevation) * 180 / Math.PI;
        return 1 / (Math.Sin(degrees * Math.PI / 180) + 0.50572 * Math.Pow(degrees + 6.07995, -1.6364));
    }

    /// <summary>太陽の方を向いた面の、直射の照度 [lx]。太陽が地平線より下なら 0。</summary>
    public static double SunLux(double elevation, double turbidity)
    {
        if (elevation <= 0)
            return 0;
        var mass = AirMass(elevation);
        return SolarLux * Math.Exp(-mass * turbidity / (9.9 + 0.043 * mass));
    }

    /// <summary>快晴の型の混ぜ方。0 は CIE の V.4（澄んだ空、Tv 2.5）、1 は V.5（濁った空、Tv 4.5）。</summary>
    public static double Haze(double turbidity) => Math.Clamp((turbidity - 2.5) / 2, 0, 1);

    /// <summary>空だけから水平な面に届く照度 [lx]。</summary>
    public static double SkyLux(double elevation, double turbidity) =>
        elevation <= 0 ? 0 : SolarLux * Math.Sin(elevation) * (0.15 + 0.13 * Haze(turbidity));

    /// <summary>空の d の向きの明るさの、相対の値（CIE 標準一般天空）。d は長さ 1 で、地平線より上。</summary>
    public static double SkyShape(Vector3D d, Vector3D sun, double turbidity)
    {
        var haze = Haze(turbidity);
        var (c, e) = (10 + 6 * haze, 0.45 - 0.15 * haze);
        var apart = Math.Acos(Math.Clamp(Vector3D.Dot(d, sun), -1, 1));
        var gradation = 1 - Math.Exp(-0.32 / Math.Max(d.Z, 0.01));
        var indicatrix = 1 + c * (Math.Exp(-3 * apart) - Math.Exp(-1.5 * Math.PI)) + e * Math.Pow(Math.Cos(apart), 2);
        return gradation * indicatrix;
    }
}
