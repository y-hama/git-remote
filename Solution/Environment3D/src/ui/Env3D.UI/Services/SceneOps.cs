using System.Text.Json;
using System.Text.Json.Nodes;
using Env3D.Protocol;

namespace Env3D.UI.Services;

/// <summary>シーン編集の補助 (旧 sceneOps.ts)。</summary>
public static class SceneOps
{
    public static readonly string[] ShapeKinds = ["sphere", "box", "cylinder", "capsule", "plane"];
    public static readonly string[] LightKinds = ["directional", "point", "spot", "sphere"];
    public static readonly string[] PresetKinds = ["sky", "ground"];
    public const string RenderSchema = "Render";

    public static JsonObject DefaultOf(IReadOnlyList<ComponentSchemaInfo> schemas, string name)
        => schemas.FirstOrDefault(s => s.Name == name)?.DefaultValue is { ValueKind: JsonValueKind.Object } d
            ? (JsonNode.Parse(d.GetRawText()) as JsonObject ?? []) : [];

    private static JsonElement ToElement(JsonNode n) => JsonSerializer.SerializeToElement(n);
    private static JsonArray Arr(params double[] v) => new(v.Select(x => (JsonNode?)JsonValue.Create(x)).ToArray());

    private static SceneEditOp Add(long? parent, string name, JsonObject components, JsonObject? transform)
    {
        var v = new JsonObject { ["name"] = name, ["components"] = components };
        if (transform is not null) v["transform"] = transform;
        return new SceneEditOp("add", Parent: parent, Value: ToElement(v));
    }

    public static Task CreateShape(Env3DClient c, string kind, string name, long? parent = null)
    {
        var shape = DefaultOf(c.Schemas, "Shape"); shape["kind"] = kind;
        var phys = DefaultOf(c.Schemas, "PhysicalMaterial"); phys["fixed"] = kind == "plane";
        var comps = new JsonObject { ["Shape"] = shape, ["Material"] = DefaultOf(c.Schemas, "Material"), ["PhysicalMaterial"] = phys };
        return c.EditAsync([Add(parent, name, comps, null)], $"作成: {name}");
    }

    public static Task CreateLight(Env3DClient c, string kind, string name, long? parent = null)
    {
        var light = DefaultOf(c.Schemas, "Light"); light["kind"] = kind;
        if (kind == "sphere") light["radius"] = 0.2;
        var tr = new JsonObject { ["position"] = Arr(0, 3, 0), ["rotation"] = Arr(0, 0, 0, 1), ["scale"] = Arr(1, 1, 1) };
        return c.EditAsync([Add(parent, name, new JsonObject { ["Light"] = light }, tr)], $"作成: {name}");
    }

    public static Task CreatePreset(Env3DClient c, string kind, string name, long? parent = null)
    {
        JsonObject comps;
        var tr = new JsonObject { ["position"] = Arr(0, 0, 0), ["rotation"] = Arr(0, 0, 0, 1), ["scale"] = Arr(1, 1, 1) };
        if (kind == "sky")
        {
            var shape = DefaultOf(c.Schemas, "Shape");
            shape["kind"] = "sphere"; shape["radius"] = 1000; shape["interior"] = "surface"; shape["atInfinity"] = true;
            var mat = DefaultOf(c.Schemas, "Material");
            mat["baseColor"] = Arr(0, 0, 0); mat["metallic"] = 1; mat["sides"] = "both";
            var em = DefaultOf(c.Schemas, "Emission");
            em["pattern"] = "stars"; em["radiance"] = 1; em["side"] = "back";
            comps = new JsonObject { ["Shape"] = shape, ["Material"] = mat, ["Emission"] = em };
        }
        else
        {
            var shape = DefaultOf(c.Schemas, "Shape"); shape["kind"] = "box"; shape["halfExtents"] = Arr(25, 0.5, 25);
            var phys = DefaultOf(c.Schemas, "PhysicalMaterial"); phys["fixed"] = true;
            comps = new JsonObject { ["Shape"] = shape, ["Material"] = DefaultOf(c.Schemas, "Material"), ["PhysicalMaterial"] = phys };
            tr["position"] = Arr(0, -0.5, 0);
        }
        return c.EditAsync([Add(parent, name, comps, tr)], $"作成: {name}");
    }

    /// <summary>選択中のものと、その祖先が選択されていないものだけ。</summary>
    public static List<long> TopLevelSelection(Env3DClient c)
    {
        if (c.Scene is null) return [];
        var sel = c.Selection.ToHashSet();
        var byId = c.Scene.Entities.ToDictionary(e => e.Id);
        return c.Selection.Where(id =>
        {
            if (!byId.ContainsKey(id)) return false;
            var p = byId[id].Parent; var seen = new HashSet<long>();
            while (p is not null && seen.Add(p.Value))
            {
                if (sel.Contains(p.Value)) return false;
                p = byId.TryGetValue(p.Value, out var pe) ? pe.Parent : null;
            }
            return true;
        }).ToList();
    }

    public static Task RemoveSelected(Env3DClient c)
    {
        var ids = TopLevelSelection(c);
        return ids.Count == 0 ? Task.CompletedTask : c.EditAsync(ids.Select(e => new SceneEditOp("remove", e)).ToList(), $"削除: {ids.Count} 件");
    }

    public static Task Duplicate(Env3DClient c, IEnumerable<long> ids)
    {
        var exist = ids.Where(id => c.Scene?.Entities.Any(e => e.Id == id) == true).ToList();
        return exist.Count == 0 ? Task.CompletedTask : c.EditAsync(exist.Select(e => new SceneEditOp("duplicate", e)).ToList(), $"複製: {exist.Count} 件");
    }

    // ---- ファイル操作 (旧 fileCommands.ts) ----
    public static async Task NewScene(Env3DClient c) { if (await c.ConfirmDiscardAsync()) c.NewScene(); }
    public static async Task OpenFile(Env3DClient c)
    {
        if (!await c.ConfirmDiscardAsync()) return;
        if (c.Welcome?.NativeFileDialogs == true) c.OpenDialog(); else c.SetDialog("open");
    }
    public static async Task OpenPath(Env3DClient c, string path) { if (await c.ConfirmDiscardAsync()) c.OpenScene(path); }
    public static void Save(Env3DClient c) { if (c.Path is not null) c.SaveScene(); else SaveAs(c); }
    public static void SaveAs(Env3DClient c) { if (c.Welcome?.NativeFileDialogs == true) c.SaveAsDialog(); else c.SetDialog("saveAs"); }
}
