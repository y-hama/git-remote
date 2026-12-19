using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Fluid;

/// <summary>
/// 流体の体積 (設計 09 §3)。エンティティの形状 (box・sphere、Transform の位置・向き・拡大) の内側を間隔 spacing の格子で粒子にする。
/// 液体の種類のプリセット (water・oil・glycerin) か custom (density・viscosity を使う)。シーンの液体はすべて同じ種類・同じ間隔にする (S09-T02)。
/// 気体 (S09-T04) は air (20 ℃・1 気圧の空気) か gas (density・pressure・gamma を使う理想気体)。圧縮性 SPH で計算し、気体どうしは同じ間隔にする。
/// 気体と液体は同じシーンに置けるが、互いには力を及ぼさない (S09-T04 の範囲)。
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
    /// <summary>気体の初めの圧力 (Pa)。種類が gas のとき。</summary>
    public double Pressure { get; set; } = 101325;
    /// <summary>気体の比熱比 γ。種類が gas のとき。</summary>
    public double Gamma { get; set; } = 1.4;
    /// <summary>初めの温度 (K、S09-T05)。</summary>
    public double Temperature { get; set; } = 293.15;
    /// <summary>比熱 (J/(kg·K))。種類が custom のとき。</summary>
    public double SpecificHeat { get; set; } = 4182;
    /// <summary>熱伝導率 (W/(m·K))。種類が custom のとき。</summary>
    public double ThermalConductivity { get; set; } = 0.598;
    /// <summary>体膨張係数 β (1/K、自然対流のブシネスク近似)。種類が custom のとき。</summary>
    public double ThermalExpansion { get; set; } = 2.07e-4;
    /// <summary>
    /// 気体の初めの回転 (S09-T07): none / kepler (重力源のまわりの円軌道の速さ √(G M R² / r³) で、エンティティの上向き (局所 y) のまわりに回す)。
    /// 重力源はシーン設定の万有引力 (mutualGravity) が有効なときの、質量のある固定物と剛体。
    /// </summary>
    public string Orbit { get; set; } = "none";
    /// <summary>シャクラ・スニヤエフの α 粘性 (S09-T07、気体)。ν = α c_s² / Ω (Ω は重力源のまわりのケプラーの角速度)。0 なら使わない。</summary>
    public double Alpha { get; set; }
    /// <summary>
    /// 気体どうしの重力 (自己重力、円盤・ガス雲)。シーンの気体のどれかで有効なら、すべての気体の粒子が互いに引き合う (G はシーン設定の万有引力定数)。
    /// </summary>
    public bool SelfGravity { get; set; }
    /// <summary>
    /// 光学的に薄い放射冷却のプランク平均の不透明度 κ (m²/kg、0 なら放射しない)。単位質量あたり 4 κ σ (T⁴ − T_env⁴) を失う
    /// (T_env は統計力学の RadiativeEnvironment の温度、なければ 0 K)。
    /// </summary>
    public double Opacity { get; set; }
    /// <summary>気体のモル質量 (kg/mol、温度 T = (γ − 1) u M / R に使う)。種類が gas のとき。</summary>
    public double MolarMass { get; set; } = 0.02897;
    /// <summary>種類からモル質量。</summary>
    public double GasMolarMass() => Fluid == "air" ? 0.02897 : MolarMass;

    public bool IsGas => Fluid is "air" or "gas";
    /// <summary>表示: surface (液体の表面のメッシュ、S09-T06) / particles (粒子を球で)。気体は常に粒子。</summary>
    public string Display { get; set; } = "surface";
    public bool ShowsSurface => !IsGas && Display != "particles";

    /// <summary>気体の密度・圧力・比熱比。</summary>
    public (double Density, double Pressure, double Gamma) GasProperties() => Fluid switch
    {
        "air" => (1.204, 101325, 1.4),
        _ => (Density, Pressure, Gamma),
    };

    /// <summary>種類から密度と動粘性係数 (20 ℃ 付近)。</summary>
    public (double Density, double Viscosity) Properties() => Fluid switch
    {
        "water" => (998, 1.0e-6),
        "oil" => (910, 8.0e-5),   // オリーブ油
        "glycerin" => (1260, 1.18e-3),
        _ => (Density, Viscosity),
    };

    /// <summary>種類から体膨張係数 β (1/K、20 ℃ 付近)。</summary>
    public double Expansion() => Fluid switch
    {
        "water" => 2.07e-4,
        "oil" => 7.0e-4,   // オリーブ油
        "glycerin" => 5.0e-4,
        _ => ThermalExpansion,
    };

    /// <summary>種類から比熱と熱伝導率 (20 ℃ 付近、S09-T05)。</summary>
    public (double SpecificHeat, double Conductivity) ThermalProperties() => Fluid switch
    {
        "water" => (4182, 0.598),
        "oil" => (1970, 0.17),   // オリーブ油
        "glycerin" => (2430, 0.285),
        _ => (SpecificHeat, ThermalConductivity),
    };

    public static readonly ComponentSchema Schema = new(Name, "液体",
    [
        new("fluid", "種類", FieldKind.Enum, Default: "water", EnumValues: ["water", "oil", "glycerin", "custom", "air", "gas"], Description: "水 / 油 / グリセリン / 密度と粘性を指定 / 空気 / 理想気体 (密度・圧力・比熱比を指定)"),
        new("spacing", "粒子の間隔", FieldKind.Number, "m", Min: 1e-4, Default: 0.02, Description: "分解能。小さいほど細かいが粒子が増える (体積 / 間隔³ 個)"),
        new("density", "密度", FieldKind.Number, "kg/m³", Min: 1, Default: 1000.0, Description: "種類が custom のとき"),
        new("viscosity", "動粘性係数", FieldKind.Number, "m²/s", Min: 0, Default: 1e-6, Description: "種類が custom のとき (水 1e-6)"),
        new("pressure", "圧力", FieldKind.Number, "Pa", Min: 0, Default: 101325.0, Description: "種類が gas のときの初めの圧力"),
        new("gamma", "比熱比", FieldKind.Number, Min: 1.0001, Default: 1.4, Description: "種類が gas のとき (単原子 5/3、2 原子 7/5)"),
        new("temperature", "温度", FieldKind.Number, "K", Min: 0, Default: 293.15, Description: "液体の初めの温度"),
        new("specificHeat", "比熱", FieldKind.Number, "J/(kg·K)", Min: 1e-3, Default: 4182.0, Description: "種類が custom のとき (水 4182)"),
        new("thermalConductivity", "熱伝導率", FieldKind.Number, "W/(m·K)", Min: 0, Default: 0.598, Description: "種類が custom のとき (水 0.598)"),
        new("thermalExpansion", "体膨張係数", FieldKind.Number, "1/K", Min: 0, Default: 2.07e-4, Description: "種類が custom のとき (水 2.07e-4)。温度による密度の差で浮力が働く (自然対流)"),
        new("orbit", "初めの回転", FieldKind.Enum, Default: "none", EnumValues: ["none", "kepler"], Description: "気体のとき。kepler は重力源のまわりの円軌道の速さで、エンティティの上向きの軸のまわりに回す (降着円盤)"),
        new("alpha", "α 粘性", FieldKind.Number, Min: 0, Max: 1, Default: 0.0, Description: "気体のとき。シャクラ・スニヤエフの α (降着円盤の乱流による角運動量の輸送をまとめた近似)。0 で使わない"),
        new("velocity", "初速度", FieldKind.Vector3, "m/s", Default: new[] { 0.0, 0.0, 0.0 }),
        new("display", "表示", FieldKind.Enum, Default: "surface", EnumValues: ["surface", "particles"], Description: "液体の表面 (屈折・反射) / 粒子を球で (確認用)。気体は粒子"),
    ]);
}

/// <summary>
/// 流体の吸い込み (設計 09 §6、S09-T07)。エンティティの形状 (sphere・box・cylinder) の中に入った流体の粒子を取り除く
/// (降着円盤の内縁: 中心天体の近く)。取り除いた質量・運動量・エネルギーは数えておく (収支に使う)。
/// </summary>
public sealed class FluidSinkComponent
{
    public const string Name = "FluidSink";
    public bool Enabled { get; set; } = true;

    public static readonly ComponentSchema Schema = new(Name, "流体の吸い込み",
    [
        new("enabled", "有効", FieldKind.Boolean, Default: true, Description: "形状の中に入った流体の粒子を取り除く (降着円盤の内縁など)"),
    ]);
}
