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
        // 1 → 2 (設計 04 v1.5): 描画の設定の「空」を無限遠の天球 (内側が光る球) に、材質の発光 (RGB) を Emission に移す
        [1] = MigrateSkyAndEmission,
        // 2 → 3 (設計 04 §10.1): 光源の色 (RGB) と色温度をスペクトルの指定に
        [2] = MigrateLightSpectrum,
    };

    private static void MigrateLightSpectrum(JsonObject root)
    {
        foreach (var e in (root["entities"] as JsonArray ?? []).OfType<JsonObject>())
        {
            if (e["components"] is not JsonObject comps || comps["Light"] is not JsonObject l) continue;
            double t = l["colorTemperatureK"]?.GetValue<double>() ?? 0;
            l.Remove("colorTemperatureK");
            if (t > 0)
            {
                // 旧形式は「黒体の色を掛け、輝度は変えない」。新形式の黒体は強さ = 全波長の放射量なので、見た目の明るさは変わる
                l["spectrum"] = "blackbody";
                l["temperatureK"] = t;
            }
            else l["spectrum"] = "rgb";
        }
    }

    /// <summary>旧形式の空から作る天球の名前。</summary>
    public const string SkyEntityName = "天球";

    private static void MigrateSkyAndEmission(JsonObject root)
    {
        var entities = root["entities"] as JsonArray ?? [];
        foreach (var e in entities.OfType<JsonObject>())
        {
            if (e["components"] is not JsonObject comps || comps["Material"] is not JsonObject mat) continue;
            if (mat["emission"] is JsonArray em && em.Count == 3)
            {
                double r = em[0]!.GetValue<double>(), g = em[1]!.GetValue<double>(), b = em[2]!.GetValue<double>();
                if (r > 0 || g > 0 || b > 0)
                    comps["Emission"] = new JsonObject { ["spectrum"] = "rgb", ["color"] = new JsonArray(r, g, b), ["radiance"] = 1.0, ["side"] = "front" };
            }
            mat.Remove("emission");
        }
        // render が無い旧形式は既定の青空だった
        if (root["render"] is not JsonObject render) root["render"] = render = new JsonObject();
        string sky = render["sky"]?.GetValue<string>() ?? "procedural";
        double k = render["skyIntensity"]?.GetValue<double>() ?? 1;
        var color = render["skyColor"] as JsonArray;
        string? image = render["skyImage"]?.GetValue<string>();
        foreach (var key in new[] { "sky", "skyIntensity", "skyColor", "skyImage" }) render.Remove(key);

        JsonObject? emission = sky switch
        {
            // 青空は廃止 (設計 04 §4.1)。平均的な空の色の一様な光で置き換える
            "procedural" => new JsonObject { ["color"] = new JsonArray(0.45, 0.55, 0.70), ["radiance"] = 100 * k },
            "stars" => new JsonObject { ["pattern"] = "stars", ["radiance"] = k },
            "image" when !string.IsNullOrEmpty(image) => new JsonObject { ["pattern"] = "image", ["imagePath"] = image, ["radiance"] = k },
            "color" when color is { Count: 3 } && k > 0 && color.Any(c => c!.GetValue<double>() > 0) =>
                new JsonObject { ["color"] = color.DeepClone(), ["radiance"] = k },
            _ => null,
        };
        if (emission is null) return;
        emission["spectrum"] = "rgb";
        emission["side"] = "back";
        if (emission["color"] is null) emission["color"] = new JsonArray(1.0, 1.0, 1.0);
        long id = 1 + entities.OfType<JsonObject>().Select(x => x["id"]?.GetValue<long>() ?? 0).DefaultIfEmpty(0).Max();
        entities.Insert(0, new JsonObject
        {
            ["id"] = id,
            ["name"] = SkyEntityName,
            ["components"] = new JsonObject
            {
                ["Shape"] = new JsonObject { ["kind"] = "sphere", ["radius"] = 1000.0, ["interior"] = "surface", ["atInfinity"] = true },
                ["Material"] = new JsonObject { ["baseColor"] = new JsonArray(0.0, 0.0, 0.0), ["metallic"] = 1.0, ["sides"] = "both" },   // 反射しない
                ["Emission"] = emission,
            },
        });
        root["entities"] = entities;
    }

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
