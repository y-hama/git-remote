using Env3D.Core.Scene;

namespace Env3D.Physics.Statistical;

/// <summary>
/// 熱浴 (設計 08 §3, §4)。粒子 (荷電粒子群・粒子群) に摩擦とランダムな力 (ランジュバン方程式) を与えて温度に保つ。
/// 熱伝達係数を与えると、物体 (剛体・変形体) の表面とも熱をやり取りする (周りの空気などの環境の代わり)。
/// 乱数はシーンの種・ステップ・粒子の番号から決まる (決定的)。region = inside ならエンティティの箱 (Shape の box) の中の粒子だけ。
/// </summary>
public sealed class HeatBathComponent
{
    public const string Name = "HeatBath";
    public double Temperature { get; set; } = 300;
    /// <summary>摩擦の係数 γ (1/s)。速度が e^{−γt} で忘れられる。0 なら熱浴は働かない (保存系と同じ)。</summary>
    public double Friction { get; set; } = 1;
    /// <summary>all (すべての粒子) / inside (エンティティの箱の中の粒子)。</summary>
    public string Region { get; set; } = "all";
    /// <summary>物体の表面との熱伝達係数 h (W/(m²·K))。物体は q = h A (T_熱浴 − T) で熱を受け取る (ニュートンの冷却則、08 §4)。0 なら物体には働かない。</summary>
    public double HeatTransfer { get; set; }

    public static readonly ComponentSchema Schema = new(Name, "熱浴",
    [
        new("temperature", "温度", FieldKind.Number, "K", Min: 0, Default: 300.0),
        new("friction", "摩擦の係数", FieldKind.Number, "1/s", Min: 0, Default: 1.0, Description: "大きいほど早く熱浴の温度になる。0 なら働かない"),
        new("region", "範囲", FieldKind.Enum, Default: "all", EnumValues: ["all", "inside"], Description: "すべての粒子・物体 / このエンティティの箱 (形状 box) の中の粒子・物体"),
        new("heatTransfer", "物体との熱伝達係数", FieldKind.Number, "W/(m²·K)", Min: 0, Default: 0.0, Description: "物体の表面と熱浴の間の熱の通りやすさ (ニュートンの冷却則)。0 なら物体には働かない"),
    ]);
}

/// <summary>
/// 放射の環境 (設計 08 §5、S08-T04)。物体のない方向を温度 temperature の黒体とみなす (シーンに 1 つ。なければ 0 K)。
/// 宇宙の背景なら 2.7 K、室内なら部屋の温度。
/// </summary>
public sealed class RadiativeEnvironmentComponent
{
    public const string Name = "RadiativeEnvironment";
    public double Temperature { get; set; } = 2.725;

    public static readonly ComponentSchema Schema = new(Name, "放射の環境",
    [
        new("temperature", "環境の温度", FieldKind.Number, "K", Min: 0, Default: 2.725, Description: "物体のない方向から来る放射の温度 (宇宙の背景 2.7 K、室内なら部屋の温度)"),
    ]);
}

/// <summary>
/// 容器 (設計 08 §3)。エンティティの箱 (Shape の box、Transform の位置・向き・拡大) の壁で、中の粒子を跳ね返す。
/// specular (鏡面反射。エネルギーを保つ) / thermal (壁の温度の分布で速度を出し直す拡散反射)。壁が受けた力積から圧力を求める。
/// </summary>
public sealed class ContainerComponent
{
    public const string Name = "Container";
    public string Walls { get; set; } = "specular";
    public double WallTemperature { get; set; } = 300;

    public static readonly ComponentSchema Schema = new(Name, "容器",
    [
        new("walls", "壁", FieldKind.Enum, Default: "specular", EnumValues: ["specular", "thermal"], Description: "鏡面反射 / 壁の温度で出し直す (拡散反射)"),
        new("wallTemperature", "壁の温度", FieldKind.Number, "K", Min: 0, Default: 300.0),
    ]);
}
