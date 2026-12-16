using System.Text.Json;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;

namespace Env3D.Core.Scene;

/// <summary>人が編集し JSON で保存するシーン (設計 01 §3.1, §9.2)。</summary>
public sealed class SceneDocument
{
    public const int CurrentFormatVersion = 1;

    public int FormatVersion { get; set; } = CurrentFormatVersion;
    public SceneSettings Settings { get; set; } = new();
    public CameraDocument Camera { get; set; } = new();
    public RenderSettingsDocument Render { get; set; } = new();
    public List<EntityDocument> Entities { get; set; } = [];

    public EntityDocument? Find(EntityId id) => Entities.Find(e => e.Id == id);

    /// <summary>深い複製 (JSON 往復)。</summary>
    public SceneDocument Clone() => SceneSerializer.Deserialize(SceneSerializer.Serialize(this));
}

public sealed class SceneSettings
{
    public UnitsDocument Units { get; set; } = new();
    public double BaseDt { get; set; } = 1e-3;
    public Vec3d Gravity { get; set; } = new(0, -9.80665, 0);
    public long Seed { get; set; } = 1;
    public int TargetFps { get; set; } = 60;
    /// <summary>監視量の注意・警告の閾値 (相対誤差)。要件 FR-09。</summary>
    public double NoticeThreshold { get; set; } = 1e-6;
    public double WarningThreshold { get; set; } = 1e-3;
}

public sealed class UnitsDocument
{
    public string Kind { get; set; } = "SI";
    public double LengthScale { get; set; } = 1;
    public double TimeScale { get; set; } = 1;
    public double MassScale { get; set; } = 1;
}

public sealed class CameraDocument
{
    public Vec3d Position { get; set; } = new(0, 2, 8);
    public Vec3d Target { get; set; } = Vec3d.Zero;
    public double FovYDeg { get; set; } = 50;
}

public sealed class RenderSettingsDocument
{
    public double RealtimeScale { get; set; } = 0.5;
    public double Exposure { get; set; } = 1.0;
    public string Sky { get; set; } = "procedural";
}

public sealed class EntityDocument
{
    public EntityId Id { get; set; }
    public string Name { get; set; } = "";
    public EntityId? Parent { get; set; }
    public bool Visible { get; set; } = true;
    public Transform Transform { get; set; } = Transform.Identity;
    /// <summary>キー = コンポーネント型名。中身は各モジュールのスキーマが解釈する。未知のものも保持する。</summary>
    public Dictionary<string, JsonElement> Components { get; set; } = [];

    public T? GetComponent<T>(string name) where T : class =>
        Components.TryGetValue(name, out var e) ? e.Deserialize<T>(SceneSerializer.Options) : null;

    public void SetComponent<T>(string name, T value) =>
        Components[name] = JsonSerializer.SerializeToElement(value, SceneSerializer.Options);
}
