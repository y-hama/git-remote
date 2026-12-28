using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>材質。選ぶと、物体の密度、ヤング率、ポアソン比、摩擦係数がこの値になり、触れる相手との摩擦は組の値で決まる。</summary>
/// <param name="Key">保存と参照に使う名前。組み込みは英名、作った材質は "m1" のような番号。</param>
/// <param name="Density">密度 [kg/m³]。</param>
/// <param name="Young">ヤング率 [Pa]。</param>
/// <param name="Friction">同じ材質どうしの摩擦係数。実測値が無ければ null で、物体の値を変えない。</param>
public sealed record MaterialDefinition(string Key, LocalizedText Name, double Density, double Young, double Poisson, double? Friction)
{
    /// <summary>同じ材質どうしの、静止している時の摩擦係数。無ければ滑る時と同じ。</summary>
    public double? Static { get; init; }
    public bool Custom { get; init; }
}

/// <summary>材質の組の摩擦係数。A と B は順序を区別せず、<see cref="Materials.Pair"/> の順で持つ。</summary>
public sealed record FrictionPair(string A, string B, double Value)
{
    /// <summary>静止している時の値。無ければ滑る時と同じ。</summary>
    public double? Static { get; init; }
}

public enum FrictionOrigin
{
    /// <summary>組の値が無い。2つの物体の値の相乗平均を使う。</summary>
    Bodies,
    /// <summary>組み込みの実測値。</summary>
    Measured,
    /// <summary>このシーンで指定した値。</summary>
    Scene,
}

public static class Materials
{
    /// <summary>組み込みの摩擦係数の出典。乾いて清浄な面の、動いている時の値。</summary>
    public const string FrictionSource = "https://www.engineeringtoolbox.com/friction-coefficients-d_778.html";

    /// <summary>組み込みの材質の名前。値は MaterialLibrary（Materials/*.json）が持つ。値の無い密度、ヤング率、ポアソン比は NaN。</summary>
    public static readonly ImmutableArray<MaterialDefinition> BuiltIn =
    [
        M("steel", "鋼", "Steel"), M("castIron", "鋳鉄", "Cast iron"), M("iron", "鉄", "Iron"), M("aluminum", "アルミニウム", "Aluminum"),
        M("copper", "銅", "Copper"), M("brass", "真ちゅう", "Brass"), M("gold", "金", "Gold"), M("silver", "銀", "Silver"),
        M("glass", "ガラス", "Glass"), M("oak", "木（オーク）", "Wood (oak)"), M("concrete", "コンクリート", "Concrete"), M("rubber", "ゴム", "Rubber"),
        M("asphalt", "アスファルト", "Asphalt"), M("ice", "氷", "Ice"), M("ptfe", "フッ素樹脂（PTFE）", "PTFE"),
        M("water", "水", "Water"), M("air", "空気", "Air"),
    ];

    private static MaterialDefinition M(string key, string ja, string en)
    {
        double? Value(string property) => MaterialLibrary.Entry(key, property) is { } e ? MaterialLibrary.Read(e, ReferenceTemperature).Real : null;
        return new(key, new(ja, en), Value("density") ?? double.NaN, Value("young") ?? double.NaN, Value("poisson") ?? double.NaN, Value("friction")) { Static = Value("staticFriction") };
    }

    /// <summary>温度を持たない物の値を読む温度 [K]（20 ℃）。</summary>
    public const double ReferenceTemperature = 293.15;

    /// <summary>材質の性質を、指定の温度で読む。値が無ければ null（推測で埋めない）。</summary>
    public static MaterialReading? Read(Scene scene, string material, string property, double temperature = ReferenceTemperature)
    {
        if (scene.Materials.FirstOrDefault(m => m.Key == material) is { } own)
        {
            double? value = property switch
            {
                "density" => own.Density,
                "young" => own.Young,
                "poisson" => own.Poisson,
                "friction" => own.Friction,
                "staticFriction" => own.Friction is null ? null : own.Static ?? 0,
                _ => null,
            };
            return value is { } v ? new(new PropertyValue.Real(v), new MaterialEntry(MaterialLibrary.SceneSource), false) : null;
        }
        // 静止摩擦の実測値が無い材質は、滑る時と同じ（項目の 0）。
        if (property == "staticFriction" && MaterialLibrary.Entry(material, property) is null && MaterialLibrary.Entry(material, "friction") is { } sliding)
            return new(new PropertyValue.Real(0), sliding, false);
        // 導電率は、抵抗率の逆数。
        if (property == "electricConductivity" && MaterialLibrary.Entry(material, "resistivity") is { } resistivity)
            return MaterialLibrary.Read(resistivity, temperature) is var r ? r with { Value = new PropertyValue.Real(1 / r.Real) } : null;
        return MaterialLibrary.Entry(material, property) is { } entry ? MaterialLibrary.Read(entry, temperature) : null;
    }

    /// <summary>物の温度。熱の特性があれば初めの温度、無ければ 20 ℃。</summary>
    public static double TemperatureOf(SceneObject node) => node.Trait(TraitKeys.Heat)?.Real("temperature") ?? ReferenceTemperature;

    /// <summary>
    /// 物が使う材質の値に、連動する項目をそろえる。材質に値があり、項目が受け付ける値なら連動させ、
    /// 値が無いのに前の材質に連動していた項目は、初めの値に戻す（前の材質の値を残すと、推測で埋めたことになる）。
    /// </summary>
    /// <param name="all">true なら、手で変えた項目も材質の値にする。false なら、連動している項目だけを読み直す。</param>
    /// <param name="only">この特性だけを扱う。null なら全部。</param>
    public static SceneObject Apply(Scene scene, SceneObject node, bool all, string? only = null)
    {
        var material = Of(node);
        // 見つからない材質の物は、変えない（読み込みの検査で知らせる）。
        if (material.Length > 0 && Find(scene, material) is null)
            return node;
        var temperature = TemperatureOf(node);
        foreach (var trait in node.Traits.Where(t => only is null || t.Key == only).ToArray())
        {
            var changed = node.Trait(trait.Key)!;
            var definition = SchemaCatalog.Find(trait.Key)!;
            foreach (var bound in MaterialProperties.All.Where(p => p.Trait == trait.Key))
            {
                var follows = changed.Follows(bound.Property!);
                if (material.Length == 0)
                    changed = changed.Release(bound.Property!);
                else if (all || follows)
                {
                    var property = definition.Find(bound.Property!)!;
                    if (Read(scene, material, bound.Key, temperature) is { } reading && Validator.CheckValue(property, reading.Value) is null)
                        changed = changed.Follow(bound.Property!, reading.Value);
                    else if (follows)
                        changed = changed.With(bound.Property!, property.Default);
                }
            }
            node = node with { Traits = node.Traits.Replace(node.Trait(trait.Key)!, changed) };
        }
        return node;
    }

    /// <summary>異なる材質の組の実測値。幅のある値は、中央を使う。</summary>
    private static readonly ImmutableArray<FrictionPair> Mixed =
    [
        Make("aluminum", "steel", 0.47, 0.61), Make("brass", "steel", 0.44, 0.51), Make("copper", "steel", 0.36, 0.53),
        Make("copper", "castIron", 0.29, 1.05), Make("copper", "glass", 0.53, 0.68), Make("brass", "ice", 0.02),
        Make("rubber", "asphalt", 0.65, 0.9), Make("rubber", "concrete", 0.725),
    ];

    public static (string A, string B) Pair(string a, string b) => string.CompareOrdinal(a, b) <= 0 ? (a, b) : (b, a);

    private static FrictionPair Make(string a, string b, double value, double? still = null) => new(Pair(a, b).A, Pair(a, b).B, value) { Static = still };

    public static IEnumerable<MaterialDefinition> All(Scene scene) => BuiltIn.Concat(scene.Materials);

    public static MaterialDefinition? Find(Scene scene, string key) => All(scene).FirstOrDefault(m => m.Key == key);

    /// <summary>組み込みの実測値（滑る時と、静止している時）。無ければ null。</summary>
    public static (double? Sliding, double? Static) Measured(string a, string b)
    {
        var (x, y) = Pair(a, b);
        if (x == y)
            return BuiltIn.FirstOrDefault(m => m.Key == x) is { } same ? (same.Friction, same.Static) : default;
        return Mixed.FirstOrDefault(p => p.A == x && p.B == y) is { } pair ? (pair.Value, pair.Static) : (null, null);
    }

    /// <summary>材質の組に使う摩擦係数。シーンの指定、作った材質の同士の値、実測値の順に調べる。</summary>
    public static (double? Value, double? Static, FrictionOrigin Origin) Friction(Scene scene, string a, string b)
    {
        if (a.Length == 0 || b.Length == 0)
            return (null, null, FrictionOrigin.Bodies);
        var (x, y) = Pair(a, b);
        if (scene.Frictions.FirstOrDefault(p => p.A == x && p.B == y) is { } own)
            return (own.Value, own.Static, FrictionOrigin.Scene);
        if (x == y && scene.Materials.FirstOrDefault(m => m.Key == x) is { Friction: { } value } mine)
            return (value, mine.Static, FrictionOrigin.Scene);
        var (sliding, still) = Measured(x, y);
        return sliding is null ? (null, null, FrictionOrigin.Bodies) : (sliding, still, FrictionOrigin.Measured);
    }

    /// <summary>そのオブジェクトの材質。指定が無ければ空。</summary>
    public static string Of(SceneNode node) =>
        node is SceneObject o && o.Trait(TraitKeys.Dynamics) is { } t && t.Values.TryGetValue("material", out var v) && v is PropertyValue.Text text ? text.Value : "";

    /// <summary>シーンの物が使っている材質の組（同じ材質どうしを含む）と、値を指定した組。画面の表に並べる。</summary>
    public static IEnumerable<(string A, string B)> Pairs(Scene scene)
    {
        var used = scene.Nodes.Values.Select(Of).Where(k => k.Length > 0).Distinct().Order(StringComparer.Ordinal).ToArray();
        return used.SelectMany((a, i) => used.Skip(i).Select(b => (a, b))).Concat(scene.Frictions.Select(p => (p.A, p.B))).Distinct();
    }
}
