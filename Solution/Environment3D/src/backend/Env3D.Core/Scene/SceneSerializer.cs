using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.Json.Serialization;

namespace Env3D.Core.Scene;

/// <summary>シーンの JSON 読み書き。読込時は形式の版を移行する。</summary>
public static class SceneSerializer
{
    public static JsonSerializerOptions Options { get; } = CreateOptions();

    private static JsonSerializerOptions CreateOptions()
    {
        var o = new JsonSerializerOptions
        {
            PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
            WriteIndented = true,
            NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
            Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping,
        };
        o.Converters.Add(new Vec3dJsonConverter());
        o.Converters.Add(new QuatdJsonConverter());
        o.Converters.Add(new EntityIdJsonConverter());
        return o;
    }

    public static string Serialize(SceneDocument scene) => JsonSerializer.Serialize(scene, Options);

    public static SceneDocument Deserialize(string json)
    {
        var node = JsonNode.Parse(json) as JsonObject ?? throw new JsonException("シーンは JSON オブジェクトです");
        SceneMigrator.Migrate(node);
        return node.Deserialize<SceneDocument>(Options) ?? throw new JsonException("シーンを読み込めません");
    }

    public static void Save(SceneDocument scene, string path) => File.WriteAllText(path, Serialize(scene));
    public static SceneDocument Load(string path) => Deserialize(File.ReadAllText(path));
}

/// <summary>古い形式の版を現在の版へ順に変換する。版を上げるたびに Step を追加する。</summary>
public static class SceneMigrator
{
    private static readonly SortedDictionary<int, Action<JsonObject>> Steps = new()
    {
        // 0 → 1: 版番号の無い初期の試作形式。formatVersion を付けるだけ
        [0] = _ => { },
    };

    public static void Migrate(JsonObject root)
    {
        int v = root["formatVersion"]?.GetValue<int>() ?? 0;
        if (v > SceneDocument.CurrentFormatVersion)
            throw new JsonException($"このシーンは新しい版 ({v}) で保存されています。アプリを更新してください");
        while (v < SceneDocument.CurrentFormatVersion)
        {
            Steps[v](root);
            v++;
            root["formatVersion"] = v;
        }
    }
}
