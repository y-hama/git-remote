using Env3D.Core.Mathematics;

namespace Env3D.Core.Scene;

/// <summary>S01 で定義する共通コンポーネント (設計 01 §3.1)。中身は後の工程で拡張する。</summary>
public static class CommonComponents
{
    public const string Shape = "Shape";
    public const string Material = "Material";
    public const string PhysicalMaterial = "PhysicalMaterial";
    public const string Light = "Light";
}

public sealed class ShapeComponent
{
    /// <summary>sphere / box / cylinder / capsule / plane / mesh (設計 03 §1)。</summary>
    public string Kind { get; set; } = "sphere";
    public double Radius { get; set; } = 0.5;
    public Vec3d HalfExtents { get; set; } = new(0.5, 0.5, 0.5);
    public double HalfHeight { get; set; } = 0.5;
    public string? MeshPath { get; set; }
}

public sealed class MaterialComponent
{
    public Vec3d BaseColor { get; set; } = new(0.8, 0.8, 0.8);
    public double Metallic { get; set; }
    public double Roughness { get; set; } = 0.5;
    public double Transmission { get; set; }
    public double Ior { get; set; } = 1.5;
    public Vec3d Emission { get; set; } = Vec3d.Zero;
}

/// <summary>
/// 光源 (設計 04 §2)。物理単位で持つ。向きは Transform の局所 -Y (回転なしで真下を照らす)。
/// 平行光源: 放射照度 Irradiance (W/m²)、見かけの角半径。点光源・スポット: 放射束 Power (W)。球状の面光源: 放射輝度 Radiance (W/(m²·sr)) と半径。
/// </summary>
public sealed class LightComponent
{
    /// <summary>directional / point / spot / sphere</summary>
    public string Kind { get; set; } = "directional";
    public Vec3d Color { get; set; } = new(1, 1, 1);
    /// <summary>色温度 (K)。0 より大きければ黒体の色を Color に掛ける (輝度は変えない)。</summary>
    public double ColorTemperatureK { get; set; }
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
    public double Emissivity { get; set; } = 0.9;
    public double InitialTemperature { get; set; } = 293.15;
    public bool Fixed { get; set; }
}
