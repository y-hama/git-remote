using System.Text.Json;

namespace Env3D.UI.Services;

public enum ConnectionState { Connecting, Open, Closed }

/// <summary>状態の変化の種類。コンポーネントは必要なものだけ購読して再描画する。</summary>
[Flags]
public enum Change
{
    None = 0,
    Connection = 1,
    Status = 2,
    Scene = 4,
    Selection = 8,
    Diag = 16,
    Series = 32,
    Sim = 64,
    Render = 128,
    Camera = 256,
    All = ~0,
}

/// <summary>シーンのエンティティ (サーバの JSON のうち画面が使う部分)。</summary>
public sealed class EntityDoc
{
    public long Id { get; init; }
    public string Name { get; init; } = "";
    public long? Parent { get; init; }
    public bool Visible { get; init; } = true;
    public double[] Position { get; init; } = [0, 0, 0];
    public double[] Rotation { get; init; } = [0, 0, 0, 1];
    public double[] Scale { get; init; } = [1, 1, 1];
    public IReadOnlyDictionary<string, JsonElement> Components { get; init; } = new Dictionary<string, JsonElement>();

    public static EntityDoc FromJson(JsonElement e)
    {
        var t = e.TryGetProperty("transform", out var tr) ? tr : default;
        static double[] Arr(JsonElement t, string name, double[] def) =>
            t.ValueKind == JsonValueKind.Object && t.TryGetProperty(name, out var a) && a.ValueKind == JsonValueKind.Array
                ? a.EnumerateArray().Select(x => x.GetDouble()).ToArray() : def;
        var comps = new Dictionary<string, JsonElement>();
        if (e.TryGetProperty("components", out var c) && c.ValueKind == JsonValueKind.Object)
            foreach (var p in c.EnumerateObject()) comps[p.Name] = p.Value.Clone();
        return new EntityDoc
        {
            Id = e.GetProperty("id").GetInt64(),
            Name = e.TryGetProperty("name", out var n) ? n.GetString() ?? "" : "",
            Parent = e.TryGetProperty("parent", out var pa) && pa.ValueKind == JsonValueKind.Number ? pa.GetInt64() : null,
            Visible = !e.TryGetProperty("visible", out var v) || v.ValueKind != JsonValueKind.False,
            Position = Arr(t, "position", [0, 0, 0]),
            Rotation = Arr(t, "rotation", [0, 0, 0, 1]),
            Scale = Arr(t, "scale", [1, 1, 1]),
            Components = comps,
        };
    }
}

/// <summary>シーン全体 (scene.state の scene)。</summary>
public sealed class SceneDoc
{
    public IReadOnlyList<EntityDoc> Entities { get; init; } = [];
    public JsonElement Raw { get; init; }

    public static SceneDoc FromJson(JsonElement scene)
    {
        var list = new List<EntityDoc>();
        if (scene.TryGetProperty("entities", out var arr) && arr.ValueKind == JsonValueKind.Array)
            foreach (var e in arr.EnumerateArray()) list.Add(EntityDoc.FromJson(e));
        return new SceneDoc { Entities = list, Raw = scene.Clone() };
    }
}
