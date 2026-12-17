using Env3D.Core.Scene;

namespace Env3D.Physics.Statistical;

/// <summary>
/// 熱浴 (設計 08 §3)。粒子 (荷電粒子群・粒子群) に摩擦とランダムな力 (ランジュバン方程式) を与えて温度に保つ。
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

    public static readonly ComponentSchema Schema = new(Name, "熱浴",
    [
        new("temperature", "温度", FieldKind.Number, "K", Min: 0, Default: 300.0),
        new("friction", "摩擦の係数", FieldKind.Number, "1/s", Min: 0, Default: 1.0, Description: "大きいほど早く熱浴の温度になる。0 なら働かない"),
        new("region", "範囲", FieldKind.Enum, Default: "all", EnumValues: ["all", "inside"], Description: "すべての粒子 / このエンティティの箱 (形状 box) の中の粒子"),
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
