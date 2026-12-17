using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Electromagnetism.Fields;

/// <summary>
/// 外部の電場・磁場 (設計 07 §3)。シーンに置いた場の和。S07-T02 では一様な場、S07-T03 で双極子・コイル・式を加える。
/// </summary>
public sealed class ElectromagneticFieldComponent
{
    public const string Name = "ElectromagneticField";
    /// <summary>uniform (空間全体で一様)。</summary>
    public string Kind { get; set; } = "uniform";
    /// <summary>電場 (V/m、世界座標)。</summary>
    public Vec3d E { get; set; }
    /// <summary>磁束密度 (T、世界座標)。</summary>
    public Vec3d B { get; set; }

    public static readonly ComponentSchema Schema = new(Name, "外部の電磁場",
    [
        new("kind", "種類", FieldKind.Enum, Default: "uniform", EnumValues: ["uniform"], Description: "一様 (空間全体)"),
        new("e", "電場", FieldKind.Vector3, "V/m", Default: new[] { 0.0, 0.0, 0.0 }),
        new("b", "磁束密度", FieldKind.Vector3, "T", Default: new[] { 0.0, 0.0, 0.0 }),
    ]);
}

/// <summary>シーンの外部場の和を、位置と時刻で評価する。</summary>
public sealed class ExternalFields
{
    public Vec3d UniformE, UniformB;
    public bool IsEmpty => UniformE == Vec3d.Zero && UniformB == Vec3d.Zero;

    public static ExternalFields Build(SceneDocument scene)
    {
        var f = new ExternalFields();
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<ElectromagneticFieldComponent>(ElectromagneticFieldComponent.Name) is not { } c) continue;
            switch (c.Kind)
            {
                case "uniform": f.UniformE += c.E; f.UniformB += c.B; break;
                default: throw new ArgumentException($"エンティティ {e.Id}: 未知の場の種類 {c.Kind}");
            }
        }
        return f;
    }

    public void Evaluate(Vec3d x, double t, out Vec3d e, out Vec3d b) { e = UniformE; b = UniformB; }

    /// <summary>磁束密度の大きさの上限 (刻みの安定条件に使う)。</summary>
    public double MaxB => UniformB.Length;
}
