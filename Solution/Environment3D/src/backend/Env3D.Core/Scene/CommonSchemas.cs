using System.Text.Json;
using System.Text.Json.Nodes;

namespace Env3D.Core.Scene;

/// <summary>共通コンポーネントの欄の定義 (設計 03 §2, §6)。Inspector はこれから欄を作る。キーは JSON (camelCase) と同じ。</summary>
public static class CommonSchemas
{
    /// <summary>光のスペクトルの欄 (設計 04 §10.1)。光源と発光で共通。</summary>
    private static FieldSchema[] SpectrumFields(double defaultT) =>
    [
        new("spectrum", "スペクトル", FieldKind.Enum, Default: "rgb", EnumValues: ["rgb", "blackbody", "line", "table"],
            Description: "RGB (画面の色で指定) / 黒体 (温度) / 輝線 (ガウス形) / 表 (測定値)。黒体・輝線・表では強さは全波長の放射量"),
        new("color", "色", FieldKind.Color, Default: new[] { 1.0, 1.0, 1.0 }, Description: "スペクトルが RGB のとき"),
        new("temperatureK", "温度", FieldKind.Number, "K", Min: 1, Default: defaultT, Description: "黒体のとき (太陽 5772、電球 約 2700)"),
        new("lineNm", "中心波長", FieldKind.Number, "nm", Min: 1, Default: 589.0, Description: "輝線のとき (ナトリウム 589)"),
        new("lineWidthNm", "半値幅", FieldKind.Number, "nm", Min: 0.01, Default: 1.0, Description: "輝線のとき"),
        new("spectrumTable", "スペクトルの表", FieldKind.Text, Description: "表のとき。「波長nm:相対値」をカンマ区切り (例 450:0.2, 550:1, 650:0.4)。間は線形、範囲外は 0"),
    ];

    public static readonly ComponentSchema Shape = new(CommonComponents.Shape, "形状",
    [
        new("kind", "種類", FieldKind.Enum, Default: "sphere", EnumValues: ["sphere", "box", "cylinder", "capsule", "plane", "mesh"]),
        new("radius", "半径", FieldKind.Number, "m", Min: 0, Default: 0.5, Description: "球・円柱・カプセル"),
        new("halfExtents", "半辺長", FieldKind.Vector3, "m", Min: 0, Default: new[] { 0.5, 0.5, 0.5 }, Description: "箱"),
        new("halfHeight", "半高さ", FieldKind.Number, "m", Min: 0, Default: 0.5, Description: "円柱・カプセル (円柱部)。軸は局所 Y"),
        new("meshPath", "メッシュ", FieldKind.Text, Description: "シーンのフォルダからの相対パス (OBJ)"),
        new("interior", "中身", FieldKind.Enum, Default: "solid", EnumValues: ["solid", "shell", "surface"],
            Description: "詰まっている / 殻 (中空) / 面 (厚さ 0)。質量の計算と、光線が物体の中にいるかの判定に使う (平面は常に面)"),
        new("shellThickness", "殻の厚さ", FieldKind.Number, "m", Min: 0, Default: 0.01, Description: "中身が殻のとき"),
        new("atInfinity", "無限遠", FieldKind.Boolean, Default: false, Description: "球のみ。無限に遠い物として扱う (天球用。光を遮らず、どこから見ても同じ方向に見える)"),
    ]);

    public static readonly ComponentSchema Material = new(CommonComponents.Material, "見た目",
    [
        new("baseColor", "色", FieldKind.Color, Default: new[] { 0.8, 0.8, 0.8 }),
        new("metallic", "金属感", FieldKind.Number, Min: 0, Max: 1, Default: 0.0),
        new("roughness", "粗さ", FieldKind.Number, Min: 0, Max: 1, Default: 0.5),
        new("transmission", "透過", FieldKind.Number, Min: 0, Max: 1, Default: 0.0),
        new("ior", "屈折率", FieldKind.Number, Min: 1, Default: 1.5),
        new("sides", "面の表示", FieldKind.Enum, Default: "auto", EnumValues: ["auto", "front", "both"],
            Description: "自動 (詰まった物は表のみ、殻・面は両面) / 表のみ (裏から見ると透明) / 両面"),
    ]);

    public static readonly ComponentSchema Emission = new(CommonComponents.Emission, "発光",
    [
        .. SpectrumFields(5772),
        new("radiance", "放射輝度", FieldKind.Number, "W/(m²·sr)", Min: 0, Default: 100.0),
        new("pattern", "模様", FieldKind.Enum, Default: "uniform", EnumValues: ["uniform", "stars", "image"], Description: "物体の中心から見た方向で決まる"),
        new("imagePath", "画像", FieldKind.Text, Description: "模様が画像のとき。正距円筒図法の Radiance .hdr (シーンのフォルダからの相対パス)"),
        new("side", "光る側", FieldKind.Enum, Default: "front", EnumValues: ["front", "back", "both"], Description: "表 / 裏 (天球の内側など) / 両方"),
    ]);

    public static readonly ComponentSchema PhysicalMaterial = new(CommonComponents.PhysicalMaterial, "物性値",
    [
        new("density", "密度", FieldKind.Number, "kg/m³", Min: 0, Default: 1000.0, Description: "質量・慣性の計算に使う (S06)"),
        new("mass", "質量", FieldKind.Number, "kg", Min: 0, Description: "指定すると密度より優先する (空欄で密度から計算)"),
        new("youngModulus", "ヤング率", FieldKind.Number, "Pa", Min: 0, Default: 1e6),
        new("poissonRatio", "ポアソン比", FieldKind.Number, Min: -1, Max: 0.5, Default: 0.45),
        new("restitution", "反発係数", FieldKind.Number, Min: 0, Max: 1, Default: 0.5),
        new("staticFriction", "静止摩擦係数", FieldKind.Number, Min: 0, Default: 0.6),
        new("dynamicFriction", "動摩擦係数", FieldKind.Number, Min: 0, Default: 0.5),
        new("specificHeat", "比熱", FieldKind.Number, "J/(kg·K)", Min: 0, Default: 1000.0),
        new("thermalConductivity", "熱伝導率", FieldKind.Number, "W/(m·K)", Min: 0, Default: 1.0),
        new("contactConductance", "接触熱伝達係数", FieldKind.Number, "W/(m²·K)", Min: 0, Default: 1000.0, Description: "接している物体との間の熱の通りやすさ。2 物体の値は直列に合成する"),
        new("emissivity", "放射率", FieldKind.Number, Min: 0, Max: 1, Default: 0.9),
        new("thermalExpansion", "線膨張係数", FieldKind.Number, "1/K", Min: 0, Default: 0.0, Description: "温度が 1 K 上がったときの長さの伸びの割合 (変形体だけ。初期温度で元の形)"),
        new("initialTemperature", "初期温度", FieldKind.Number, "K", Min: 0, Default: 293.15),
        new("fixed", "固定", FieldKind.Boolean, Default: false, Description: "動かない物体 (地面・壁など)"),
    ]);

    public static readonly ComponentSchema Light = new(CommonComponents.Light, "光源",
    [
        new("kind", "種類", FieldKind.Enum, Default: "directional", EnumValues: ["directional", "point", "spot", "sphere"],
            Description: "平行光源 / 点光源 / スポットライト / 球状の面光源。向きは局所の -Y (回転なしで真下)"),
        .. SpectrumFields(5772),
        new("irradiance", "放射照度", FieldKind.Number, "W/m²", Min: 0, Default: 1000.0, Description: "平行光源 (太陽光は約 1000)"),
        new("power", "放射束", FieldKind.Number, "W", Min: 0, Default: 1000.0, Description: "点光源・スポットライト"),
        new("radiance", "放射輝度", FieldKind.Number, "W/(m²·sr)", Min: 0, Default: 1000.0, Description: "球状の面光源"),
        new("radius", "半径", FieldKind.Number, "m", Min: 0, Default: 0.0, Description: "点光源・球状の面光源 (柔らかい影はパストレースで)"),
        new("angularRadiusDeg", "見かけの角半径", FieldKind.Number, "°", Min: 0, Max: 45, Default: 0.27, Description: "平行光源 (太陽は 0.27°)"),
        new("innerAngleDeg", "内角", FieldKind.Number, "°", Min: 0, Max: 90, Default: 20.0, Description: "スポットライト: この角度まで一様"),
        new("outerAngleDeg", "外角", FieldKind.Number, "°", Min: 0, Max: 90, Default: 30.0, Description: "スポットライト: この角度で 0"),
    ]);

    /// <summary>シーン全体の描画設定 (Inspector で物体を選んでいないときに表示)。コンポーネントではない。</summary>
    public static readonly ComponentSchema Render = new("Render", "描画の設定",
    [
        new("exposureEv", "露出", FieldKind.Number, "EV", Default: 9.0, Description: "大きいほど暗く写る。画面の値 = 放射輝度 / (1.2 × 2^EV)"),
        new("autoExposure", "自動露出", FieldKind.Boolean, Default: false, Description: "画面の平均が中間の灰色になるよう合わせる (オンのとき露出の値は使わない)"),
        new("toneMapping", "トーンマッピング", FieldKind.Enum, Default: "aces", EnumValues: ["aces", "none"], Description: "明るい所を滑らかに収める (ACES の近似) / 切り詰めるだけ"),

        new("showGrid", "格子と座標軸", FieldKind.Boolean, Default: true, Description: "表示の補助 (光や影には関わらない)"),
        new("defaultLight", "確認用の光", FieldKind.Boolean, Default: true, Description: "光源も発光する物体もないとき、仮の平行光で照らす"),
    ]);

    public static IReadOnlyList<ComponentSchema> All { get; } = [Shape, Material, Emission, PhysicalMaterial, Light];

    /// <summary>スキーマの既定値でコンポーネントの JSON を作る (Inspector の「追加」)。</summary>
    public static JsonElement DefaultValue(IComponentSchema schema)
    {
        var o = new JsonObject();
        foreach (var f in schema.Fields)
            if (f.Default is not null) o[f.Key] = JsonSerializer.SerializeToNode(f.Default);
        return JsonSerializer.SerializeToElement(o);
    }
}

/// <summary>物性値のプリセット (assets/materials.json、設計 03 §2)。</summary>
public sealed record MaterialPresetDocument(string Key, string DisplayName, double[] BaseColor, JsonElement Physical, string Note);

public sealed record MaterialPresetFile(string Source, List<MaterialPresetDocument> Presets)
{
    /// <summary>組み込みの assets/materials.json を読む。</summary>
    public static MaterialPresetFile LoadBuiltIn()
    {
        using var s = typeof(MaterialPresetFile).Assembly.GetManifestResourceStream("materials.json")
            ?? throw new InvalidOperationException("materials.json が組み込まれていません");
        return JsonSerializer.Deserialize<MaterialPresetFile>(s, new JsonSerializerOptions(JsonSerializerDefaults.Web))!;
    }
}
