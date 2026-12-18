using Env3D.Core.Mathematics;

namespace Env3D.Core.Scene;

/// <summary>S01 で定義する共通コンポーネント (設計 01 §3.1)。中身は後の工程で拡張する。</summary>
public static class CommonComponents
{
    public const string Shape = "Shape";
    public const string Material = "Material";
    public const string PhysicalMaterial = "PhysicalMaterial";
    public const string Light = "Light";
    public const string Emission = "Emission";
}

public sealed class ShapeComponent
{
    /// <summary>sphere / box / cylinder / capsule / plane / mesh (設計 03 §1)。</summary>
    public string Kind { get; set; } = "sphere";
    public double Radius { get; set; } = 0.5;
    public Vec3d HalfExtents { get; set; } = new(0.5, 0.5, 0.5);
    public double HalfHeight { get; set; } = 0.5;
    public string? MeshPath { get; set; }
    /// <summary>中身 (設計 04 §4.2): solid (詰まっている) / shell (殻) / surface (厚さ 0 の面)。plane は常に surface。</summary>
    public string Interior { get; set; } = "solid";
    /// <summary>殻の厚さ (m)。Interior = shell のとき。</summary>
    public double ShellThickness { get; set; } = 0.01;
    /// <summary>無限遠にあるものとして扱う (球のみ。天球用)。何にも当たらなかった光線が当たり、光を遮らない。</summary>
    public bool AtInfinity { get; set; }

    /// <summary>実際の中身 (plane は surface)。</summary>
    public string EffectiveInterior => Kind == "plane" ? "surface" : Interior is "shell" or "surface" ? Interior : "solid";
}

public sealed class MaterialComponent
{
    public Vec3d BaseColor { get; set; } = new(0.8, 0.8, 0.8);
    public double Metallic { get; set; }
    public double Roughness { get; set; } = 0.5;
    public double Transmission { get; set; }
    public double Ior { get; set; } = 1.5;
    /// <summary>面の表示: auto (詰まった物は表のみ、殻・面は両面) / front / both (設計 04 §4.2)。</summary>
    public string Sides { get; set; } = "auto";
}

/// <summary>
/// 光のスペクトルの指定 (設計 04 §10.1)。光源と発光で共通。
/// rgb: Color × 強さ が画面のリニア sRGB になる滑らかなスペクトル。blackbody / line / table: 強さは全波長で積分した放射量で、形は
/// 温度 TemperatureK の黒体 / 中心 LineNm・半値幅 LineWidthNm のガウス形 / SpectrumTable ("波長nm:値" をカンマ区切り、線形補間、範囲外 0)。
/// </summary>
public interface ISpectrumSource
{
    string Spectrum { get; }
    Vec3d Color { get; }
    double TemperatureK { get; }
    double LineNm { get; }
    double LineWidthNm { get; }
    string? SpectrumTable { get; }
}

/// <summary>
/// 発光 (設計 04 §4.2, §4.3)。どの物体も光れる。強さは放射輝度 W/(m²·sr)、色はスペクトル (§10.1) で指定する。
/// </summary>
public sealed class EmissionComponent : ISpectrumSource
{
    public string Spectrum { get; set; } = "rgb";
    public Vec3d Color { get; set; } = new(1, 1, 1);
    public double TemperatureK { get; set; } = 5772;
    public double LineNm { get; set; } = 589;
    public double LineWidthNm { get; set; } = 1;
    public string? SpectrumTable { get; set; }
    public double Radiance { get; set; } = 100;
    /// <summary>uniform (一様) / stars (星空) / image (正距円筒の .hdr)。模様は物体の中心から見た方向で決まる。</summary>
    public string Pattern { get; set; } = "uniform";
    public string? ImagePath { get; set; }
    /// <summary>光る側: front (表) / back (裏、天球の内側など) / both。</summary>
    public string Side { get; set; } = "front";
}

/// <summary>
/// 光源 (設計 04 §2)。物理単位で持つ。向きは Transform の局所 -Y (回転なしで真下を照らす)。
/// 平行光源: 放射照度 Irradiance (W/m²)、見かけの角半径。点光源・スポット: 放射束 Power (W)。球状の面光源: 放射輝度 Radiance (W/(m²·sr)) と半径。
/// </summary>
public sealed class LightComponent : ISpectrumSource
{
    /// <summary>directional / point / spot / sphere</summary>
    public string Kind { get; set; } = "directional";
    public string Spectrum { get; set; } = "rgb";
    public Vec3d Color { get; set; } = new(1, 1, 1);
    public double TemperatureK { get; set; } = 5772;
    public double LineNm { get; set; } = 589;
    public double LineWidthNm { get; set; } = 1;
    public string? SpectrumTable { get; set; }
    public double Irradiance { get; set; } = 1000;
    public double Power { get; set; } = 1000;
    public double Radiance { get; set; } = 1000;
    public double Radius { get; set; }
    public double AngularRadiusDeg { get; set; } = 0.27;
    public double InnerAngleDeg { get; set; } = 20;
    public double OuterAngleDeg { get; set; } = 30;
}

public sealed class PhysicalMaterialComponent
{
    public double Density { get; set; } = 1000;
    public double? Mass { get; set; }
    public double YoungModulus { get; set; } = 1e6;
    public double PoissonRatio { get; set; } = 0.45;
    public double Restitution { get; set; } = 0.5;
    public double StaticFriction { get; set; } = 0.6;
    public double DynamicFriction { get; set; } = 0.5;
    public double SpecificHeat { get; set; } = 1000;
    public double ThermalConductivity { get; set; } = 1;
    /// <summary>接触熱伝達係数 (W/(m²·K))。接している 2 物体の間の熱の流れ q = h_c A (T1 − T2) の h_c。2 物体の値は直列に合成する。</summary>
    public double ContactConductance { get; set; } = 1000;
    public double Emissivity { get; set; } = 0.9;
    /// <summary>線膨張係数 α (1/K、S08-T05)。変形体の静止形状を (1 + α (T − 初期温度)) 倍にする。0 なら膨張しない。</summary>
    public double ThermalExpansion { get; set; }
    public double InitialTemperature { get; set; } = 293.15;
    public bool Fixed { get; set; }
}
