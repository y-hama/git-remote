namespace Env3D.Core.Scene;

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
