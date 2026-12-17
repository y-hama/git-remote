using System.Text.Json;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;

namespace Env3D.Core.Scene;

/// <summary>人が編集し JSON で保存するシーン (設計 01 §3.1, §9.2)。</summary>
public sealed class SceneDocument
{
    public const int CurrentFormatVersion = 3;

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
    /// <summary>剛体の積分の経路 (設計 06 §2): auto (接触の候補がなければ保存系) / contact (すべて XPBD) / conservative (すべて保存系、接触なし)。</summary>
    public string IntegrationRoute { get; set; } = "auto";
    /// <summary>質量のある物体どうしが万有引力で引き合うか (設計 06 §1.1)。質量のある固定物は動かない重力源になる。</summary>
    public bool MutualGravity { get; set; }
    /// <summary>万有引力定数 (m³/(kg·s²))。</summary>
    public double GravitationalConstant { get; set; } = 6.67430e-11;
    /// <summary>一様重力 (Gravity) を生んでいる天体の半径 (m)。一様重力の近似の適用範囲の見積もりに使う。既定は地球。</summary>
    public double UniformGravityRadius { get; set; } = 6.371e6;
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

/// <summary>描画の設定 (設計 04 §9)。背景は持たない (何もない所は黒。空は天球という物体で作る、設計 04 §4.1)。</summary>
public sealed class RenderSettingsDocument
{
    public double RealtimeScale { get; set; } = 0.5;
    /// <summary>露出 (EV)。画面の値 = 放射輝度 / (1.2 × 2^EV)。</summary>
    public double ExposureEv { get; set; } = 9;
    /// <summary>自動露出 (画面の平均の明るさが中間の灰色になるように合わせる)。オンなら ExposureEv は使わない。</summary>
    public bool AutoExposure { get; set; }
    /// <summary>トーンマッピング: aces (ACES の近似) / none (切り詰めるだけ)。</summary>
    public string ToneMapping { get; set; } = "aces";
    /// <summary>格子と座標軸を表示する (表示の補助。光や影には関わらない)。</summary>
    public bool ShowGrid { get; set; } = true;
    /// <summary>光源が 1 つもないとき、確認用の平行光 (真上やや斜めから 1000 W/m²) で照らす。</summary>
    public bool DefaultLight { get; set; } = true;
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
