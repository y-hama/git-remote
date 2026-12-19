using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Relativity.Scene;

/// <summary>
/// ブラックホール (設計 10 §2.1)。エンティティの位置に、質量 Mass (kg)、無次元のスピン χ = a/M (0 ≤ χ &lt; 1)、
/// スピンの向き SpinAxis (世界座標) のカー・ブラックホールを置く。時空は固定 (テスト粒子近似)。
/// </summary>
public sealed class BlackHoleComponent
{
    public const string Name = "BlackHole";
    /// <summary>質量 (kg)。</summary>
    public double Mass { get; set; } = 1.989e31;
    /// <summary>無次元のスピン χ = a/M (0 ≤ χ &lt; 1)。</summary>
    public double Spin { get; set; }
    /// <summary>スピンの向き (世界座標、長さは問わない)。</summary>
    public Vec3d SpinAxis { get; set; } = new(0, 0, 1);

    public static readonly ComponentSchema Schema = new(Name, "ブラックホール",
    [
        new("mass", "質量", FieldKind.Number, "kg", Min: 0, Default: 1.989e31, Description: "既定は太陽の 10 倍"),
        new("spin", "スピン χ = a/M", FieldKind.Number, Min: 0, Max: 0.999999, Default: 0.0, Description: "0: シュワルツシルト、1 に近いほど速く回る (1 は不可)"),
        new("spinAxis", "スピンの向き", FieldKind.Vector3, Default: new[] { 0.0, 0.0, 1.0 }, Description: "回転軸の向き (世界座標)"),
    ]);
}
