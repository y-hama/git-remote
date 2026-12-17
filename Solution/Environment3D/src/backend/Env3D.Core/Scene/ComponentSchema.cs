namespace Env3D.Core.Scene;

/// <summary>コンポーネントの欄の型。Inspector の自動生成に使う (設計 03 §6)。</summary>
public enum FieldKind { Number, Integer, Boolean, Text, Vector3, Color, Enum, Reference }

/// <summary>コンポーネントの 1 つの欄の定義。</summary>
public sealed record FieldSchema(
    string Key, string DisplayName, FieldKind Kind,
    string? Unit = null, double? Min = null, double? Max = null,
    object? Default = null, IReadOnlyList<string>? EnumValues = null, string? Description = null);

/// <summary>コンポーネントの定義。各モジュールが登録する。</summary>
public interface IComponentSchema
{
    string Name { get; }              // JSON のキー (例 "RigidBody")
    string DisplayName { get; }       // 日本語名
    IReadOnlyList<FieldSchema> Fields { get; }
}

/// <summary>単純な実装。</summary>
public sealed record ComponentSchema(string Name, string DisplayName, IReadOnlyList<FieldSchema> Fields) : IComponentSchema;
