namespace UniPhys.Core;

/// <summary>物の周りを満たすもの。Vacuum は何も無い。Air は高さで密度が変わる大気（国際標準大気の式）。Uniform は、どこでも同じ密度と粘性率の流体。</summary>
public enum MediumKind { Vacuum, Air, Uniform }

/// <summary>
/// シーンの「周りの媒質」。格子で計算しない空気や水で、物体には式で求めた力（浮力、抗力、揚力、回転への抵抗）として働く。
/// 媒質の側は物体に押しのけられず、物体どうしの風よけも無い。
/// </summary>
public sealed record Medium(MediumKind Kind)
{
    /// <summary>地面（高さ 0）の温度 [K] と気圧 [Pa]。Air で使う。</summary>
    public double Temperature { get; init; } = StandardTemperature;
    public double Pressure { get; init; } = StandardPressure;
    /// <summary>密度 [kg/m³] と粘性率 [Pa·s]。Uniform で使う。</summary>
    public double Density { get; init; } = WaterDensity;
    public double Viscosity { get; init; } = WaterViscosity;
    /// <summary>媒質の流れる速度（風、水流）[m/s]。高さで変える時は、基準の高さでの値。</summary>
    public Vector3D Flow { get; init; }
    /// <summary>地面の粗さの長さ z0 [m]。正なら、風は対数則で地面に近いほど弱くなる。0 なら、どの高さでも同じ。</summary>
    public double Roughness { get; init; }

    /// <summary>風の基準の高さ [m]。気象の観測で使う高さ。</summary>
    public const double ReferenceHeight = 10;
    public const double StandardTemperature = 288.15, StandardPressure = 101325;
    /// <summary>20 ℃、1気圧の水。</summary>
    public const double WaterDensity = 998.2, WaterViscosity = 1.002e-3;

    public static Medium Vacuum { get; } = new(MediumKind.Vacuum);
    public static Medium Air { get; } = new(MediumKind.Air);
    public static Medium Water { get; } = new(MediumKind.Uniform);

    public bool IsValid => Temperature is >= 100 and <= 2000 && Pressure is >= 0 and <= 1e8 && Density is >= 0 and <= 25000
        && Viscosity is > 0 and <= 1e4 && Flow.IsFinite && Flow.Length <= 1000 && Roughness is >= 0 and <= 5;
}
