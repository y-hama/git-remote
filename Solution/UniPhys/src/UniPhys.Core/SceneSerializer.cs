using System.Collections.Immutable;
using System.Text.Encodings.Web;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.Unicode;

namespace UniPhys.Core;

public sealed class SceneFormatException(LocalizedText text, Exception? inner = null) : Exception(text.En, inner)
{
    public LocalizedText Text { get; } = text;
}

/// <summary>シーン（.uniphys.json）とグループ（.uniphys-group.json）の、JSON との相互変換。</summary>
public static class SceneSerializer
{
    public const int CurrentVersion = 1;
    private const string sceneFormat = "uniphys-scene", groupFormat = "uniphys-group";

    private static readonly JsonSerializerOptions Options = new()
    {
        WriteIndented = true,
        NewLine = "\n",
        Encoder = JavaScriptEncoder.Create(UnicodeRanges.All),
    };

    /// <summary>
    /// 周りの媒質の項目が無いシーン（項目を加える前に保存した物）か。学習設定と学習結果では、ユニットの項目を見る。
    /// こういうシーンは、重力があれば空気を入れて読むので、開いた人に知らせる。
    /// </summary>
    public static bool LacksMedium(string json)
    {
        try
        {
            var root = JsonNode.Parse(json);
            var unit = root?["setup"] is JsonObject setup ? setup["learning"]?["unit"] ?? setup : root?["learning"]?["unit"] ?? root;
            return unit is JsonObject && unit["medium"] is null;
        }
        catch (System.Text.Json.JsonException)
        {
            return false;
        }
    }

    public static string Serialize(Scene scene) => Write(scene).ToJsonString(Options) + "\n";

    private static JsonObject WriteMedium(Medium m) => new()
    {
        ["kind"] = m.Kind.ToString(),
        ["temperature"] = m.Temperature,
        ["pressure"] = m.Pressure,
        ["density"] = m.Density,
        ["viscosity"] = m.Viscosity,
        ["flow"] = Write(m.Flow),
        ["roughness"] = m.Roughness,
    };

    private static Medium ReadMedium(JsonObject from)
    {
        var kind = Get<string>(from, "kind");
        if (!Enum.GetNames<MediumKind>().Contains(kind))
            throw Fail($"不明な媒質「{kind}」です", $"Unknown medium \"{kind}\"");
        var medium = new Medium(Enum.Parse<MediumKind>(kind))
        {
            Temperature = Get<double>(from, "temperature"), Pressure = Get<double>(from, "pressure"), Density = Get<double>(from, "density"),
            Viscosity = Get<double>(from, "viscosity"), Flow = ReadVector(from["flow"]), Roughness = Get<double>(from, "roughness"),
        };
        return medium.IsValid ? medium : throw Fail("媒質の値が正しくありません", "The medium values are invalid");
    }

    private static JsonObject Write(Scene scene)
    {
        var free = scene.View.FreeCamera;
        var root = new JsonObject
        {
            ["format"] = sceneFormat,
            ["version"] = CurrentVersion,
            ["method"] = scene.Method.ToString(),
            ["detail"] = scene.Detail,
            ["gravity"] = Write(scene.Gravity),
            ["timeScale"] = scene.TimeScale,
            ["medium"] = WriteMedium(scene.Medium),
            ["materials"] = WriteMaterials(scene),
            ["frictions"] = WriteFrictions(scene),
            ["checks"] = new JsonArray([.. scene.Checks.Select(c => (JsonNode)new JsonObject
            {
                ["name"] = c.Name, ["target"] = c.Target.ToString(), ["quantity"] = c.Quantity, ["formula"] = c.Formula, ["value"] = c.Value,
                ["basis"] = c.Basis.ToString(), ["source"] = c.Source, ["window"] = c.Window, ["from"] = c.From, ["until"] = c.Until,
            })]),
            ["view"] = new JsonObject
            {
                ["activeCamera"] = scene.View.ActiveCamera?.ToString(),
                ["follow"] = scene.View.Follow,
                ["followTarget"] = scene.View.FollowTarget?.ToString(),
                ["showGrid"] = scene.View.ShowGrid,
                ["showAxes"] = scene.View.ShowAxes,
                ["ambientLight"] = scene.View.AmbientLight,
                ["indirectLight"] = scene.View.IndirectLight,
                ["autoExposure"] = scene.View.AutoExposure,
                ["exposureStops"] = scene.View.ExposureStops,
                ["surroundings"] = scene.View.Surroundings.ToString(),
                ["surroundingsLux"] = scene.View.SurroundingsLux,
                ["clearLux"] = scene.View.ClearLux,
                ["sunElevation"] = scene.View.SunElevation,
                ["sunAzimuth"] = scene.View.SunAzimuth,
                ["turbidity"] = scene.View.Turbidity,
                ["surroundingsImage"] = scene.View.SurroundingsImage,
                ["surroundingsTurn"] = scene.View.SurroundingsTurn,
                ["showHeat"] = scene.View.ShowHeat,
                ["heatRange"] = scene.View.HeatRange is { } range ? new JsonArray(range.Low, range.High) : null,
                ["glow"] = scene.View.Glow,
                ["showTrail"] = scene.View.ShowTrail,
                ["denoise"] = scene.View.Denoise,
                ["lightSpeed"] = scene.View.LightSpeed,
                ["freeCamera"] = new JsonObject
                {
                    ["target"] = Write(free.Target), ["distance"] = free.Distance,
                    ["azimuth"] = free.Azimuth, ["elevation"] = free.Elevation, ["fov"] = free.Fov,
                },
            },
            ["nodes"] = WriteNodes(scene, scene.Roots),
        };
        if (SceneMeshes.Referenced(scene) is { Count: > 0 } meshes)
            root["geometry"] = Write(meshes);
        if (!scene.Library.IsEmpty)
            root["library"] = new JsonArray([.. scene.Library.Select(p => (JsonNode)WriteNodes(p, p.Roots))]);
        if (scene.Learning is { } learning)
            root["learning"] = new JsonObject
            {
                ["unit"] = Write(learning.Unit with { Learning = null }),
                // 差分を読みやすいよう、行ごとに書く。
                ["code"] = new JsonArray([.. learning.Code.ReplaceLineEndings("\n").Split('\n').Select(l => (JsonNode)l!)]),
                ["units"] = learning.Properties.Units,
                ["speed"] = learning.Properties.Speed,
                ["trialTime"] = learning.Properties.TrialTime,
                ["every"] = learning.Properties.Every,
                ["imageSize"] = learning.Properties.ImageSize,
                ["seed"] = learning.Properties.Seed,
                ["method"] = learning.Properties.Method,
            };
        if (scene.Learning is { Variations.IsEmpty: false } varied && root["learning"] is JsonObject holder)
            holder["variations"] = new JsonArray([.. varied.Variations.Select(v => (JsonNode)new JsonObject
            {
                ["quantity"] = v.Quantity, ["target"] = v.Target, ["spread"] = v.Spread.ToString(), ["low"] = v.Low, ["high"] = v.High,
            })]);
        if (scene.Learning is { Properties.Fluid: true } && root["learning"] is JsonObject saved)
            saved["fluid"] = true;
        return root;
    }

    /// <param name="part">SceneEditor.Extract で取り出したグループ。</param>
    public static string SerializeGroup(Scene part)
    {
        var root = new JsonObject
        {
            ["format"] = groupFormat,
            ["version"] = CurrentVersion,
            ["nodes"] = WriteNodes(part, part.Roots),
        };
        if (SceneMeshes.Referenced(part) is { Count: > 0 } meshes)
            root["geometry"] = Write(meshes);
        if (part.Materials.Length > 0 || part.Frictions.Length > 0)
            (root["materials"], root["frictions"]) = (WriteMaterials(part), WriteFrictions(part));
        return root.ToJsonString(Options) + "\n";
    }

    // 形は頂点が多いので、数値を1行ずつ書かず、バイト列を1つの文字列にする（小さい方の桁から）。
    private static JsonObject Write(ImmutableSortedDictionary<string, Mesh> meshes) => new(meshes.Select(m => KeyValuePair.Create(m.Key, (JsonNode?)new JsonObject
    {
        ["vertices"] = Pack(m.Value.Vertices.SelectMany(v => new[] { v.X, v.Y, v.Z }).SelectMany(BitConverter.GetBytes)),
        ["triangles"] = Pack(m.Value.Triangles.SelectMany(f => new[] { f.A, f.B, f.C }).SelectMany(BitConverter.GetBytes)),
    })));

    private static string Pack(IEnumerable<byte> bytes) => Convert.ToBase64String(bytes.ToArray());

    private static JsonArray WriteMaterials(Scene scene) => new([.. scene.Materials.Select(m => (JsonNode)new JsonObject
    {
        ["key"] = m.Key, ["name"] = m.Name.Ja, ["density"] = m.Density, ["young"] = m.Young, ["poisson"] = m.Poisson, ["friction"] = m.Friction, ["staticFriction"] = m.Static,
    })]);

    private static JsonArray WriteFrictions(Scene scene) => new([.. scene.Frictions.Select(p => (JsonNode)new JsonObject { ["a"] = p.A, ["b"] = p.B, ["value"] = p.Value, ["static"] = p.Static })]);

    private static Scene ReadMaterials(Scene scene, JsonObject root)
    {
        if (root["materials"] is JsonNode materials)
            foreach (var m in Array(materials).OfType<JsonNode>())
            {
                var o = m as JsonObject ?? throw new FormatException();
                var name = Get<string>(o, "name");
                scene = scene with
                {
                    Materials = scene.Materials.Add(new(Get<string>(o, "key"), new(name, name), Get<double>(o, "density"), Get<double>(o, "young"), Get<double>(o, "poisson"),
                        o["friction"] is null ? null : Get<double>(o, "friction")) { Custom = true, Static = o["staticFriction"] is null ? null : Get<double>(o, "staticFriction") }),
                };
            }
        if (root["frictions"] is JsonNode frictions)
            foreach (var p in Array(frictions).OfType<JsonNode>())
            {
                var o = p as JsonObject ?? throw new FormatException();
                var (a, b) = Materials.Pair(Get<string>(o, "a"), Get<string>(o, "b"));
                var value = Get<double>(o, "value") is >= 0 and var v ? v : throw Fail("摩擦係数の値が正しくありません", "The friction coefficient is invalid");
                scene = scene with { Frictions = scene.Frictions.Add(new(a, b, value) { Static = o["static"] is null ? null : Get<double>(o, "static") }) };
            }
        return scene;
    }

    private static Scene ReadMeshes(Scene scene, JsonNode? json)
    {
        if (json is null)
            return scene;
        foreach (var (key, value) in json as JsonObject ?? throw new FormatException())
        {
            var entry = value as JsonObject ?? throw new FormatException();
            var v = Convert.FromBase64String(Get<string>(entry, "vertices"));
            var t = Convert.FromBase64String(Get<string>(entry, "triangles"));
            if (v.Length % 24 != 0 || t.Length % 12 != 0 || t.Length == 0)
                throw new FormatException();
            var vertices = Enumerable.Range(0, v.Length / 24)
                .Select(i => new Vector3D(BitConverter.ToDouble(v, 24 * i), BitConverter.ToDouble(v, 24 * i + 8), BitConverter.ToDouble(v, 24 * i + 16))).ToArray();
            var triangles = Enumerable.Range(0, t.Length / 12)
                .Select(i => (A: BitConverter.ToInt32(t, 12 * i), B: BitConverter.ToInt32(t, 12 * i + 4), C: BitConverter.ToInt32(t, 12 * i + 8))).ToArray();
            if (!vertices.All(x => x.IsFinite) || triangles.Any(f => new[] { f.A, f.B, f.C }.Any(i => i < 0 || i >= vertices.Length)))
                throw new FormatException();
            scene = scene with { Meshes = scene.Meshes.SetItem(key, new Mesh(vertices, triangles)) };
        }
        return scene;
    }

    /// <summary>1つのグループか、1つの物体だけを持つシーンとして読む。</summary>
    /// <exception cref="SceneFormatException">読み込めない。理由は Text に入る。</exception>
    public static Scene DeserializeGroup(string json) => Guarded(() =>
    {
        var root = ReadHeader(json, groupFormat);
        var part = ReadNodes(ReadMeshes(ReadMaterials(Scene.Create(), root), root["geometry"]), root["nodes"], null);
        if (part.Roots.Length != 1)
            throw new FormatException();
        return Checked(Follow(part, CodeNames.Assign(part, part)));
    });

    /// <exception cref="SceneFormatException">読み込めない。理由は Text に入る。</exception>
    public static Scene Deserialize(string json) => Guarded(() =>
    {
        var root = ReadHeader(json, sceneFormat);
        var view = Child(root, "view");
        var free = Child(view, "freeCamera");
        var camera = new FreeCamera(ReadVector(free["target"]), Get<double>(free, "distance"), Get<double>(free, "azimuth"), Get<double>(free, "elevation"), Get<double>(free, "fov"));
        if (camera.Distance <= 0 || camera.Fov is <= 0 or >= Math.PI)
            throw Fail("自由カメラの値が正しくありません", "The free camera settings are invalid");
        var scene = new Scene(new ViewSettings(camera)
        {
            ActiveCamera = ReadId(view["activeCamera"]),
            ShowGrid = Get<bool>(view, "showGrid"),
            Follow = view["follow"] is not null && Get<bool>(view, "follow"),
            FollowTarget = ReadId(view["followTarget"]),
            ShowAxes = Get<bool>(view, "showAxes"),
            // 後から加えた項目なので、無いファイルも読む。
            AmbientLight = view["ambientLight"] is not null && Get<bool>(view, "ambientLight"),
            IndirectLight = view["indirectLight"] is not null && Get<bool>(view, "indirectLight"),
            AutoExposure = view["autoExposure"] is null || Get<bool>(view, "autoExposure"),
            ExposureStops = view["exposureStops"] is null ? 0 : Get<double>(view, "exposureStops") is var stops && ViewSettings.CanExpose(stops) ? stops
                : throw Fail("露出の補正が正しくありません", "The exposure compensation is invalid"),
            Surroundings = view["surroundings"] is null ? Surroundings.None : Get<string>(view, "surroundings") is var around && Enum.GetNames<Surroundings>().Contains(around) ? Enum.Parse<Surroundings>(around)
                : throw Fail($"不明な周りの光「{around}」です", $"Unknown surroundings \"{around}\""),
            ClearLux = view["clearLux"] is null ? null : Get<double>(view, "clearLux") is var clear && ViewSettings.CanSurround(clear) ? clear
                : throw Fail("周りの光の明るさが正しくありません", "The brightness of the surroundings is invalid"),
            SurroundingsLux = view["surroundingsLux"] is null ? ViewSettings.RoomLux : Get<double>(view, "surroundingsLux") is var lux && ViewSettings.CanSurround(lux) ? lux
                : throw Fail("周りの光の明るさが正しくありません", "The brightness of the surroundings is invalid"),
            SunElevation = view["sunElevation"] is null ? Math.PI / 4 : Get<double>(view, "sunElevation") is var raised && ViewSettings.CanRaise(raised) ? raised
                : throw Fail("太陽の高さが正しくありません", "The height of the sun is invalid"),
            SunAzimuth = view["sunAzimuth"] is null ? 0 : Get<double>(view, "sunAzimuth") is var bearing && ViewSettings.CanTurn(bearing) ? bearing
                : throw Fail("太陽の向きが正しくありません", "The direction of the sun is invalid"),
            Turbidity = view["turbidity"] is null ? 2.5 : Get<double>(view, "turbidity") is var haze && ViewSettings.CanCloud(haze) ? haze
                : throw Fail("空気の濁りの値が正しくありません", "The turbidity is invalid"),
            SurroundingsImage = view["surroundingsImage"] is null ? ViewSettings.DefaultImage : Get<string>(view, "surroundingsImage") is var image && ViewSettings.CanName(image) ? image
                : throw Fail("周りの画像の名前が正しくありません", "The name of the surrounding image is invalid"),
            SurroundingsTurn = view["surroundingsTurn"] is null ? 0 : Get<double>(view, "surroundingsTurn") is var turned && ViewSettings.CanTurn(turned) ? turned
                : throw Fail("周りの画像の向きが正しくありません", "The turn of the surrounding image is invalid"),
            Denoise = view["denoise"] is null || Get<bool>(view, "denoise"),
            ShowTrail = view["showTrail"] is not null && Get<bool>(view, "showTrail"),
            LightSpeed = view["lightSpeed"] is null ? null : Get<double>(view, "lightSpeed") is >= 1 and < Spacetime.LightSpeed and var slowed ? slowed
                : throw Fail("光の速さの値が正しくありません", "The speed of light is invalid"),
            ShowHeat = view["showHeat"] is not null && Get<bool>(view, "showHeat"),
            HeatRange = view["heatRange"] is null ? null : view["heatRange"] is JsonArray { Count: 2 } ends && (double?)ends[0] is >= 0 and var low && (double?)ends[1] is < double.PositiveInfinity and var high && low < high ? (low, high)
                : throw Fail("温度の色の範囲が正しくありません", "The temperature color range is invalid"),
            Glow = view["glow"] is null ? null : view["glow"] is JsonValue glow && glow.TryGetValue<double>(out var kelvin) && ViewSettings.CanGlow(kelvin) ? kelvin
                : throw Fail("最も明るく写す温度が正しくありません", "The temperature shown brightest is invalid"),
        });

        // 後から加えた項目なので、無いファイルも読む。
        if (root["method"] is not null)
            scene = scene with
            {
                Method = Get<string>(root, "method") is var method && Enum.GetNames<ElasticMethod>().Contains(method) ? Enum.Parse<ElasticMethod>(method)
                    : throw Fail($"不明な解き方「{method}」です", $"Unknown method \"{method}\""),
            };
        if (root["detail"] is not null)
            scene = scene with { Detail = Get<int>(root, "detail") is >= Detail.Coarsest and <= Detail.Finest and var level ? level : throw Fail("細かさの値が正しくありません", "The level of detail is invalid") };
        if (root["gravity"] is not null)
            scene = scene with { Gravity = ReadVector(root["gravity"]) };
        // 媒質の項目の無い、前に作ったシーンは、重力があれば地上とみなして空気を、無ければ宇宙とみなして真空を入れる。
        scene = scene with { Medium = root["medium"] is JsonObject medium ? ReadMedium(medium) : scene.Gravity == Vector3D.Zero ? Medium.Vacuum : Medium.Air };
        if (root["timeScale"] is not null)
            scene = scene with { TimeScale = Get<double>(root, "timeScale") is > 0 and < double.PositiveInfinity and var rate ? rate : throw Fail("時間倍率の値が正しくありません", "The time scale is invalid") };
        scene = ReadMaterials(scene, root);
        scene = ReadNodes(ReadMeshes(scene, root["geometry"]), root["nodes"], null);
        scene = CodeNames.Assign(scene, scene);
        if (root["checks"] is JsonNode checks)
            foreach (var node in Array(checks))
            {
                if (node is not JsonObject o || !Guid.TryParse(Get<string>(o, "target"), out var target) || !Enum.GetNames<CheckBasis>().Contains(Get<string>(o, "basis")))
                    throw Fail("確かめの指定が正しくありません", "A check is invalid");
                var check = new Check(Get<string>(o, "name"), target, Get<string>(o, "quantity"), Get<string>(o, "formula"), Get<double>(o, "value"),
                    Enum.Parse<CheckBasis>(Get<string>(o, "basis")), Get<string>(o, "source"), Get<double>(o, "window"), Get<double>(o, "from"), o["until"] is null ? 0 : Get<double>(o, "until"));
                if (UniPhys.Core.Checks.Validate(scene, check) is { } wrong)
                    throw Fail(wrong.Message.Ja, wrong.Message.En);
                scene = scene with { Checks = scene.Checks.Add(check) };
            }
        // 連動している項目は、材質の今の値を読む。材質の値を直せば、保存したシーンにも反映する。
        scene = Follow(scene, scene);
        if (root["library"] is JsonNode library)
            scene = scene with
            {
                Library = [.. Array(library).Select(nodes => ReadNodes(Scene.Create(), nodes, null) is { Roots.Length: 1 } p ? Follow(scene, CodeNames.Assign(p, p)) : throw new FormatException())],
            };
        if (root["learning"] is JsonObject learning)
            scene = scene with
            {
                Learning = new(Deserialize(Child(learning, "unit").ToJsonString()),
                    string.Join('\n', (learning["code"] as JsonArray ?? []).Select(l => (string?)l ?? "")),
                    new(Get<int>(learning, "units"), Get<double>(learning, "speed"), Get<double>(learning, "trialTime"), Get<int>(learning, "every"), Get<int>(learning, "imageSize"), Get<int>(learning, "seed"), learning["fluid"] is JsonValue f && f.GetValue<bool>(), Method(learning))) { Variations = Variations(learning) },
            };
        if (scene.View.ActiveCamera is { } active && (scene.Nodes.GetValueOrDefault(active) as SceneObject)?.Trait(TraitKeys.Camera) is null)
            throw Fail("使用中のカメラが見つかりません", "The active camera does not exist");
        return Checked(scene);
    });

    private static Scene Follow(Scene materials, Scene scene) =>
        scene.Nodes.Values.OfType<SceneObject>().Where(n => n.Traits.Any(t => !t.Linked.IsEmpty))
            .Aggregate(scene, (s, n) => s.Set(Materials.Apply(materials, n, false)));

    private static ImmutableArray<Variation> Variations(JsonObject learning) =>
        learning["variations"] is not JsonArray list ? [] : [.. list.Select(node =>
        {
            var o = node as JsonObject ?? throw new FormatException();
            var v = new Variation(Get<string>(o, "quantity"), Get<string>(o, "target"),
                Enum.TryParse<Spread>(Get<string>(o, "spread"), out var spread) && Enum.IsDefined(spread) ? spread : throw new FormatException(),
                Get<double>(o, "low"), Get<double>(o, "high"));
            return v.Problem() is { } wrong ? throw Fail(wrong.Ja, wrong.En) : v;
        })];

    // 後から加えた項目なので、無いファイルは PPO として読む。
    private static string Method(JsonObject learning) =>
        learning["method"] is null ? LearningMethods.Ppo
        : Get<string>(learning, "method") is var method && LearningMethods.Known(method) ? method
        : throw Fail($"不明な学習手法「{method}」です", $"Unknown learning method \"{method}\"");

    private static JsonObject ReadHeader(string json, string format)
    {
        var root = JsonNode.Parse(json) as JsonObject;
        if ((string?)root?["format"] != format)
            throw format == groupFormat ? Fail("UniPhys のグループのファイルではありません", "This is not a UniPhys group file")
                : Fail("UniPhys のシーンファイルではありません", "This is not a UniPhys scene file");
        var version = Get<int>(root, "version");
        if (version > CurrentVersion)
            throw Fail($"新しい版（{version}）で保存されたファイルです。UniPhys を更新してください", $"The file was saved by a newer version ({version}); update UniPhys");
        if (version < 1)
            throw Fail($"未対応の版（{version}）です", $"Unsupported version ({version})");
        return root;
    }

    private static Scene Checked(Scene scene) =>
        Validator.CheckScene(scene).FirstOrDefault() is { } error ? throw new SceneFormatException(error.Message) : scene;

    private static Scene Guarded(Func<Scene> read)
    {
        try
        {
            return read();
        }
        catch (Exception e) when (e is JsonException or InvalidOperationException or FormatException or KeyNotFoundException or OverflowException)
        {
            throw new SceneFormatException(new("ファイルの内容が壊れています", "The file is corrupted"), e);
        }
    }

    /// <summary>一時ファイルに書いてから置き換え、失敗しても元のファイルを残す。メッシュは相対パスとハッシュで書く。</summary>
    public static void Save(Scene scene, string path) => Write(scene, path, Serialize);

    /// <summary>グループを、シーンとは別のファイルに書く。</summary>
    /// <param name="part">SceneEditor.Extract で取り出したグループ。</param>
    public static void SaveGroup(Scene part, string path) => Write(part, path, SerializeGroup);

    private static void Write(Scene scene, string path, Func<Scene, string> serialize)
    {
        var folder = Path.GetDirectoryName(Path.GetFullPath(path))!;
        var hashes = new JsonObject();
        scene = MapMeshFiles(scene, file =>
        {
            // 別の OS でも読めるよう、区切りは「/」にする。
            var relative = Path.GetRelativePath(folder, file).Replace('\\', '/');
            hashes[relative] = Hash(file);
            return relative;
        });
        var temporary = $"{path}.{Guid.NewGuid():N}.tmp";
        try
        {
            var json = (JsonObject)JsonNode.Parse(serialize(scene))!;
            json["meshes"] = hashes;
            File.WriteAllText(temporary, json.ToJsonString(Options) + "\n");
            File.Move(temporary, path, overwrite: true);
        }
        finally
        {
            File.Delete(temporary);
        }
    }

    /// <summary>読み込んだシーンのメッシュは絶対パスになる。</summary>
    /// <param name="changedMeshes">保存した時と内容が変わっているメッシュ。</param>
    public static Scene Load(string path, out IReadOnlyList<string> changedMeshes) => Read(path, Deserialize, out changedMeshes);

    /// <summary>1つのグループか、1つの物体だけを持つシーンとして読む。</summary>
    /// <param name="changedMeshes">保存した時と内容が変わっているメッシュ。</param>
    public static Scene LoadGroup(string path, out IReadOnlyList<string> changedMeshes) => Read(path, DeserializeGroup, out changedMeshes);

    private static Scene Read(string path, Func<string, Scene> deserialize, out IReadOnlyList<string> changedMeshes)
    {
        var json = File.ReadAllText(path);
        var scene = deserialize(json);
        var folder = Path.GetDirectoryName(Path.GetFullPath(path))!;
        var hashes = JsonNode.Parse(json)!["meshes"] as JsonObject;
        var changed = new List<string>();
        scene = MapMeshFiles(scene, relative =>
        {
            var file = Path.GetFullPath(Path.Combine(folder, relative));
            if (!File.Exists(file))
                throw Fail($"メッシュファイル「{relative}」が見つかりません", $"Mesh file \"{relative}\" was not found");
            if (hashes?[relative] is JsonValue hash && hash.ToString() != Hash(file) && !changed.Contains(relative))
                changed.Add(relative);
            return file;
        });
        changedMeshes = changed;
        return scene;
    }

    private static Scene MapMeshFiles(Scene scene, Func<string, string> map)
    {
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>())
            if (node.Trait(TraitKeys.Shape) is { } shape && shape.Text("file") is { Length: > 0 } file && !SceneMeshes.IsKey(file))
                scene = scene.Set(node with { Traits = node.Traits.Replace(shape, shape.With("file", new PropertyValue.Text(map(file)))) });
        return scene;
    }

    private static string Hash(string file)
    {
        using var stream = File.OpenRead(file);
        return Convert.ToHexStringLower(System.Security.Cryptography.SHA256.HashData(stream));
    }

    private static JsonArray WriteNodes(Scene scene, ImmutableArray<Guid> ids) => new([.. ids.Select(id =>
    {
        var node = scene.Nodes[id];
        var json = new JsonObject
        {
            ["type"] = node is SceneGroup ? "group" : "object",
            ["id"] = node.Id.ToString(),
            ["name"] = node.Name,
            ["code"] = node.Code,
            ["position"] = Write(node.Pose.Position),
            ["rotation"] = new JsonArray(node.Pose.Rotation.X, node.Pose.Rotation.Y, node.Pose.Rotation.Z, node.Pose.Rotation.W),
        };
        if (node.Skill is { } skill)
            json["skill"] = new JsonObject
            {
                ["title"] = skill.Title,
                ["parts"] = new JsonArray([.. skill.Parts.Select(p => (JsonNode)p!)]),
                ["policy"] = JsonNode.Parse(skill.Policy),
            };
        if (node is SceneGroup group)
        {
            json["unified"] = group.Unified;
            if (group.Structure is { } info)
                json["structure"] = new JsonArray([.. info.Properties.Select(p => new JsonObject
                {
                    ["id"] = p.Id.ToString(), ["name"] = p.Name, ["trait"] = p.Trait, ["property"] = p.Property, ["all"] = p.All,
                    ["targets"] = new JsonArray([.. p.Targets.Select(t => (JsonNode)t.ToString())]), ["scaled"] = p.Scaled, ["factor"] = p.Factor,
                })]);
            json["children"] = WriteNodes(scene, group.Children);
        }
        else if (node is SceneObject o)
        {
            json["scale"] = Write(o.Scale);
            json["traits"] = new JsonArray([.. o.Traits.Select(t =>
            {
                var trait = new JsonObject { ["key"] = t.Key, ["values"] = new JsonObject(t.Values.Select(v => KeyValuePair.Create(v.Key, Write(v.Value)))) };
                // 材質に連動している項目。書いていないファイルは、すべて物が持つ値として読む。
                if (!t.Linked.IsEmpty)
                    trait["linked"] = new JsonArray([.. t.Linked.Order(StringComparer.Ordinal).Select(k => (JsonNode)k!)]);
                return trait;
            })]);
        }
        return json;
    })]);

    private static Scene ReadNodes(Scene scene, JsonNode? json, Guid? parent)
    {
        foreach (var item in Array(json))
        {
            var entry = item as JsonObject ?? throw new FormatException();
            var id = ReadId(entry["id"]) ?? throw new FormatException();
            var name = Get<string>(entry, "name");
            var r = Array(entry["rotation"]);
            if (r.Count != 4)
                throw new FormatException();
            var pose = new Pose(ReadVector(entry["position"]), new((double)r[0]!, (double)r[1]!, (double)r[2]!, (double)r[3]!));
            if (!pose.IsValid || string.IsNullOrWhiteSpace(name))
                throw new FormatException();
            if (scene.Nodes.ContainsKey(id))
                throw Fail($"ID {id} が重複しています", $"Duplicate ID {id}");

            var isGroup = Get<string>(entry, "type") switch { "group" => true, "object" => false, _ => throw new FormatException() };
            SceneNode node = isGroup
                ? new SceneGroup(id, name) { Unified = Get<bool>(entry, "unified"), Structure = entry["structure"] is { } s ? ReadStructure(s) : null }
                : new SceneObject(id, name) { Scale = ReadScale(entry["scale"]), Traits = [.. Array(entry["traits"]).Select(t => ReadTrait(name, t as JsonObject ?? throw new FormatException()))] };
            if (node is SceneObject o && o.Traits.DistinctBy(t => t.Key).Count() != o.Traits.Length)
                throw new FormatException();
            scene = scene.Set(node with { Parent = parent, Pose = pose, Code = entry["code"] is null ? "" : Get<string>(entry, "code"), Skill = entry["skill"] is null ? null : ReadSkill(Child(entry, "skill")) });
            scene = scene.SetChildren(parent, scene.ChildrenOf(parent).Add(id));
            if (isGroup)
                scene = ReadNodes(scene, entry["children"], id);
        }
        return scene;
    }

    private static Skill ReadSkill(JsonObject json) =>
        new(Get<string>(json, "title"), [.. Array(json["parts"]).Select(p => (string?)p ?? throw new FormatException())], Child(json, "policy").ToJsonString());

    private static StructureInfo ReadStructure(JsonNode json) => new([.. Array(json).Select(item =>
    {
        var p = item as JsonObject ?? throw new FormatException();
        var property = new StructureProperty(ReadId(p["id"]) ?? throw new FormatException(), Get<string>(p, "name"), Get<string>(p, "trait"), Get<string>(p, "property"),
            Get<bool>(p, "all"), [.. Array(p["targets"]).Select(t => ReadId(t) ?? throw new FormatException())], Get<bool>(p, "scaled"), Get<double>(p, "factor"));
        return SchemaCatalog.Find(property.Trait)?.Find(property.Property) is { } definition && Structures.CanExpose(definition) && property.Factor is > 0 and < double.PositiveInfinity
            ? property : throw new FormatException();
    })]);

    private static Trait ReadTrait(string owner, JsonObject json)
    {
        var key = Get<string>(json, "key");
        var definition = SchemaCatalog.Find(key);
        if (definition is null)
            throw Fail($"「{owner}」の特性「{key}」は使えません", $"Trait \"{key}\" of \"{owner}\" is not available");
        var trait = definition.CreateDefault();
        foreach (var property in definition.Properties)
            if (property.WhenMissing is { } old)
                trait = trait.With(property.Key, old);
        foreach (var (name, value) in Child(json, "values"))
        {
            var property = definition.Find(name)
                ?? throw Fail($"「{owner}」の項目「{key}.{name}」は使えません", $"Property \"{key}.{name}\" of \"{owner}\" is not available");
            PropertyValue parsed = property.Type switch
            {
                PropertyType.Real => new PropertyValue.Real((double)value!),
                PropertyType.Vector or PropertyType.Color => new PropertyValue.Vector(ReadVector(value)),
                PropertyType.Reference => new PropertyValue.Reference(ReadId(value)),
                _ => new PropertyValue.Text((string?)value ?? throw new FormatException()),
            };
            if (Validator.CheckValue(property, parsed) is { } error)
                throw Fail($"「{owner}」の{property.Name.Ja}: {error.Message.Ja}", $"{property.Name.En} of \"{owner}\": {error.Message.En}");
            trait = trait.With(name, parsed);
        }
        if (json["linked"] is { } linked)
            trait = trait with
            {
                Linked = [.. Array(linked).Select(k => (string?)k is { } name && MaterialProperties.Bound(key, name) is not null ? name : throw new FormatException()).Distinct()],
            };
        return trait;
    }

    private static JsonNode? Write(PropertyValue value) => value switch
    {
        PropertyValue.Real r => r.Value,
        PropertyValue.Text t => t.Value,
        PropertyValue.Vector v => Write(v.Value),
        PropertyValue.Reference r => r.Value?.ToString(),
        _ => throw new ArgumentOutOfRangeException(nameof(value)),
    };

    private static JsonArray Write(Vector3D v) => new(v.X, v.Y, v.Z);

    private static Vector3D ReadVector(JsonNode? json)
    {
        var a = Array(json);
        return a.Count == 3 ? new((double)a[0]!, (double)a[1]!, (double)a[2]!) : throw new FormatException();
    }

    private static Vector3D ReadScale(JsonNode? json)
    {
        var v = ReadVector(json);
        return v is { X: > 0, Y: > 0, Z: > 0 } ? v : throw new FormatException();
    }

    private static Guid? ReadId(JsonNode? json) => json is null ? null : Guid.Parse((string)json!);
    private static JsonArray Array(JsonNode? json) => json as JsonArray ?? throw new FormatException();
    private static JsonObject Child(JsonObject json, string key) => json[key] as JsonObject ?? throw new FormatException();
    private static T Get<T>(JsonObject json, string key) => (json[key] ?? throw new FormatException()).GetValue<T>();
    private static SceneFormatException Fail(string ja, string en) => new(new(ja, en));
}
