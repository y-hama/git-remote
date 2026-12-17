using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Electromagnetism.Particles;

/// <summary>
/// 電荷 (設計 07 §2)。剛体・粒子に付ける。剛体では重心にある点電荷として扱う (近似として登録)。
/// unit が e なら value は電気素量 (シーン設定の物理定数) の倍数。
/// </summary>
public sealed class ChargeComponent
{
    public const string Name = "Charge";
    public double Value { get; set; }
    /// <summary>C (クーロン) / e (電気素量の倍数)。</summary>
    public string Unit { get; set; } = "C";

    public double Coulombs(double e) => Unit == "e" ? Value * e : Value;

    public static readonly ComponentSchema Schema = new(Name, "電荷",
    [
        new("value", "電荷", FieldKind.Number, Default: 0.0, Description: "単位は下の「単位」で選ぶ"),
        new("unit", "単位", FieldKind.Enum, Default: "C", EnumValues: ["C", "e"], Description: "C (クーロン) / e (電気素量の倍数)"),
    ]);
}

/// <summary>
/// 荷電粒子群 (設計 07 §2)。多数の同じ種類の粒子 (電子・イオン) を 1 つのエンティティで持つ。
/// 位置・向きはエンティティの Transform、色は Material。粒子どうし・物体とは衝突しない (物体の表面での反射・吸収は S07-T03 以降)。
/// </summary>
public sealed class ParticleSetComponent
{
    public const string Name = "ParticleSet";
    /// <summary>粒子の種類: electron / proton / positron / custom (質量と電荷を指定)。</summary>
    public string Species { get; set; } = "electron";
    /// <summary>custom の質量 (kg)。</summary>
    public double Mass { get; set; } = 1.67262192369e-27;
    /// <summary>custom の電荷 (電気素量の倍数)。</summary>
    public double ChargeNumber { get; set; } = 1;
    public int Count { get; set; } = 1000;
    /// <summary>分布: point (1 点) / sphere (一様な球) / box (一様な立方体) / gaussian (正規分布)。</summary>
    public string Distribution { get; set; } = "sphere";
    /// <summary>大きさ (m)。球は半径、立方体は辺の半分、正規分布は標準偏差。</summary>
    public double Scale { get; set; } = 1;
    /// <summary>初速度の与え方: rest (全体の初速度だけ) / thermal (温度の熱運動を足す)。</summary>
    public string Velocities { get; set; } = "rest";
    /// <summary>thermal の温度 (K)。</summary>
    public double Temperature { get; set; } = 300;
    /// <summary>全体の初速度 (m/s、世界座標)。光速以上は不可。</summary>
    public Vec3d Velocity { get; set; }
    /// <summary>表示する球の半径 (m)。0 なら自動 (大きさ × 0.005)。物理には使わない。</summary>
    public double DisplayRadius { get; set; }
    public int Seed { get; set; } = 1;

    public double ResolvedDisplayRadius => DisplayRadius > 0 ? DisplayRadius : 0.005 * Scale;

    /// <summary>粒子 1 個の質量 (kg) と電荷 (C)。</summary>
    public (double M, double Q) Particle(PhysicalConstantsDocument k) => Species switch
    {
        "electron" => (k.ElectronMass, -k.ElementaryCharge),
        "positron" => (k.ElectronMass, k.ElementaryCharge),
        "proton" => (k.ProtonMass, k.ElementaryCharge),
        "custom" => (Mass, ChargeNumber * k.ElementaryCharge),
        _ => throw new ArgumentException($"未知の粒子の種類 {Species}"),
    };

    public static readonly ComponentSchema Schema = new(Name, "荷電粒子群",
    [
        new("species", "種類", FieldKind.Enum, Default: "electron", EnumValues: ["electron", "proton", "positron", "custom"],
            Description: "電子 / 陽子 / 陽電子 / 指定 (下の質量と電荷数)。質量と電気素量はシーン設定の物理定数"),
        new("mass", "質量 (指定)", FieldKind.Number, "kg", Min: 0, Default: 1.67262192369e-27, Description: "種類が「指定」のときの 1 個の質量"),
        new("chargeNumber", "電荷数 (指定)", FieldKind.Number, Default: 1.0, Description: "種類が「指定」のときの 1 個の電荷 (電気素量の倍数)"),
        new("count", "粒子の数", FieldKind.Integer, Min: 1, Max: 2_000_000, Default: 1000),
        new("distribution", "分布", FieldKind.Enum, Default: "sphere", EnumValues: ["point", "sphere", "box", "gaussian"],
            Description: "1 点 / 一様な球 / 一様な立方体 / 正規分布"),
        new("scale", "大きさ", FieldKind.Number, "m", Min: 0, Default: 1.0, Description: "球は半径、立方体は辺の半分、正規分布は標準偏差"),
        new("velocities", "初速度の与え方", FieldKind.Enum, Default: "rest", EnumValues: ["rest", "thermal"],
            Description: "全体の初速度だけ / 温度の熱運動 (マクスウェル分布) を足す"),
        new("temperature", "温度", FieldKind.Number, "K", Min: 0, Default: 300.0),
        new("velocity", "全体の初速度", FieldKind.Vector3, "m/s", Default: new[] { 0.0, 0.0, 0.0 }),
        new("displayRadius", "表示の半径", FieldKind.Number, "m", Min: 0, Default: 0.0, Description: "見た目の球の半径。0 で自動 (大きさの 0.5%)。物理には使わない"),
        new("seed", "乱数の種", FieldKind.Integer, Min: 0, Default: 1),
    ]);
}
