using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 物体 (設計 05 §2)。Shape と一緒に付けると物理で動く。Kind: rigid (剛体) / deformable (変形体)。
/// 動かない物体は PhysicalMaterial の fixed で表す (この部品は不要)。
/// </summary>
public sealed class BodyComponent
{
    public const string Name = "Body";
    public string Kind { get; set; } = "rigid";
    /// <summary>初速度 (m/s、世界座標)。</summary>
    public Vec3d Velocity { get; set; }
    /// <summary>初角速度 (rad/s、世界座標)。</summary>
    public Vec3d AngularVelocity { get; set; }
    /// <summary>変形体の分割数 (最も長い辺あたり)。</summary>
    public int Resolution { get; set; } = 6;
    /// <summary>変形体の減衰 (1/s、質量比例のレイリー減衰)。</summary>
    public double Damping { get; set; }

    public static readonly ComponentSchema Schema = new(Name, "物体",
    [
        new("kind", "種類", FieldKind.Enum, Default: "rigid", EnumValues: ["rigid", "deformable"], Description: "剛体 (変形しない) / 変形体 (四面体に分けて弾性で変形する)"),
        new("velocity", "初速度", FieldKind.Vector3, "m/s", Default: new[] { 0.0, 0.0, 0.0 }),
        new("angularVelocity", "初角速度", FieldKind.Vector3, "rad/s", Default: new[] { 0.0, 0.0, 0.0 }),
        new("resolution", "分割数", FieldKind.Integer, Min: 1, Max: 64, Default: 6, Description: "変形体のとき。最も長い辺あたりの格子の数"),
        new("damping", "減衰", FieldKind.Number, "1/s", Min: 0, Default: 0.0, Description: "変形体のとき。速度に比例する減衰 (質量比例のレイリー減衰)"),
    ]);
}
