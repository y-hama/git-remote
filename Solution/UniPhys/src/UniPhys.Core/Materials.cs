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

    private static MaterialDefinition M(string key, string ja, string en, double density, double young, double poisson, double? friction, double? still = null) =>
        new(key, new(ja, en), density, young, poisson, friction) { Static = still };

    /// <summary>組み込みの材質。密度と弾性の値は、室温の代表的な値。</summary>
    public static readonly ImmutableArray<MaterialDefinition> BuiltIn =
    [
        M("steel", "鋼", "Steel", 7850, 2.0e11, 0.30, 0.42, 0.65),
        M("castIron", "鋳鉄", "Cast iron", 7200, 1.0e11, 0.26, 0.15, 1.1),
        M("aluminum", "アルミニウム", "Aluminum", 2700, 6.9e10, 0.33, 0.4, 1.2),
        M("copper", "銅", "Copper", 8960, 1.17e11, 0.34, null),
        M("brass", "真ちゅう", "Brass", 8500, 1.0e11, 0.34, null),
        M("glass", "ガラス", "Glass", 2500, 7.0e10, 0.22, 0.4, 0.95),
        M("oak", "木（オーク）", "Wood (oak)", 750, 1.1e10, 0.30, 0.48, 0.62),
        M("concrete", "コンクリート", "Concrete", 2400, 3.0e10, 0.20, null),
        M("rubber", "ゴム", "Rubber", 1100, 1.0e7, 0.49, null),
        M("asphalt", "アスファルト", "Asphalt", 2350, 3.0e9, 0.35, null),
        M("ice", "氷（0 ℃）", "Ice (0 °C)", 917, 9.0e9, 0.33, 0.02, 0.1),
        M("ptfe", "フッ素樹脂（PTFE）", "PTFE", 2200, 5.0e8, 0.46, 0.04, 0.04),
    ];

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
