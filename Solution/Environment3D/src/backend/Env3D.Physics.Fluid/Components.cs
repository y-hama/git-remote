using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Fluid;

/// <summary>
/// 液体の体積 (設計 09 §3)。エンティティの形状 (box・sphere、Transform の位置・向き・拡大) の内側を間隔 spacing の格子で粒子にする。
/// 液体の種類のプリセット (water・oil) か custom (density・viscosity を使う)。シーンの液体はすべて同じ種類・同じ間隔にする (S09-T02)。
/// </summary>
public sealed class FluidVolumeComponent
{
    public const string Name = "FluidVolume";
    public string Fluid { get; set; } = "water";
    public double Spacing { get; set; } = 0.02;
    public double Density { get; set; } = 1000;
    /// <summary>動粘性係数 ν (m²/s)。</summary>
    public double Viscosity { get; set; } = 1e-6;
    public Vec3d Velocity { get; set; }

    /// <summary>種類から密度と動粘性係数 (20 ℃ 付近)。</summary>
    public (double Density, double Viscosity) Properties() => Fluid switch
    {
        "water" => (998, 1.0e-6),
        "oil" => (910, 8.0e-5),   // オリーブ油
        "glycerin" => (1260, 1.18e-3),
        _ => (Density, Viscosity),
    };

    public static readonly ComponentSchema Schema = new(Name, "液体",
    [
        new("fluid", "種類", FieldKind.Enum, Default: "water", EnumValues: ["water", "oil", "glycerin", "custom"], Description: "水 / 油 / グリセリン / 密度と粘性を指定"),
        new("spacing", "粒子の間隔", FieldKind.Number, "m", Min: 1e-4, Default: 0.02, Description: "分解能。小さいほど細かいが粒子が増える (体積 / 間隔³ 個)"),
        new("density", "密度", FieldKind.Number, "kg/m³", Min: 1, Default: 1000.0, Description: "種類が custom のとき"),
        new("viscosity", "動粘性係数", FieldKind.Number, "m²/s", Min: 0, Default: 1e-6, Description: "種類が custom のとき (水 1e-6)"),
        new("velocity", "初速度", FieldKind.Vector3, "m/s", Default: new[] { 0.0, 0.0, 0.0 }),
    ]);
}
