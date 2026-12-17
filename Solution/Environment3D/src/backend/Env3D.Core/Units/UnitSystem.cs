namespace Env3D.Core.Units;

public enum UnitSystemKind { SI, Geometric, Gaussian }

/// <summary>
/// シーンの単位系。物理モジュールは内部値のみを扱い、表示や入力の SI 換算はここで行う (設計 00 §6.2, 01 §2.2)。
/// 内部値 1 が表す SI の量 = LengthScale^L * TimeScale^T * MassScale^M * ChargeScale^I * TemperatureScale^Θ。
/// </summary>
public sealed record UnitSystem(UnitSystemKind Kind, double LengthScale, double TimeScale, double MassScale,
                                double ChargeScale = 1, double TemperatureScale = 1)
{
    public static UnitSystem SI { get; } = new(UnitSystemKind.SI, 1, 1, 1);

    /// <summary>幾何学単位系 (G = c = 1)。基準質量 massKg を内部の質量 1 とし、長さ GM/c^2、時間 GM/c^3 を単位とする。</summary>
    public static UnitSystem Geometric(double massKg)
    {
        double l = Constants.G * massKg / (Constants.C * Constants.C);
        return new UnitSystem(UnitSystemKind.Geometric, l, l / Constants.C, massKg);
    }

    /// <summary>内部値 1 に相当する SI の値。</summary>
    public double Scale(Dimension d) =>
        Math.Pow(LengthScale, d.L) * Math.Pow(TimeScale, d.T) * Math.Pow(MassScale, d.M) *
        Math.Pow(ChargeScale, d.I) * Math.Pow(TemperatureScale, d.Theta);

    public double ToSI(double value, Dimension d) => value * Scale(d);
    public double FromSI(double valueSI, Dimension d) => valueSI / Scale(d);

    /// <summary>この単位系での重力定数 G の内部値。</summary>
    public double GravitationalConstant => FromSI(Constants.G, new Dimension(3, -2, -1));

    /// <summary>この単位系での光速 c の内部値。</summary>
    public double SpeedOfLight => FromSI(Constants.C, Dimension.Velocity);
}
