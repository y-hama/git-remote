using System.Collections.Immutable;
using System.Text.Json.Nodes;

namespace UniPhys.Core;

/// <summary>材質の性質の分野。値は分野ごとのファイル（Materials/*.json）に置く。</summary>
public enum MaterialDomain { Mechanics, Thermal, Electromagnetic, Optics }

/// <summary>
/// 材質が持てる性質の1つ。Trait と Property があれば、材質を選択オブジェクトの、その特性の項目がこの値に連動する。
/// 新しい性質は、この一覧に1行足し、値と出典を分野の JSON に書けば、引き込み、上書き、画面の一覧まで扱える。
/// </summary>
/// <param name="Dimension">単位を決める次元。</param>
public sealed record MaterialProperty(string Key, MaterialDomain Domain, LocalizedText Name, Dimension Dimension, string? Trait = null, string? Property = null);

public static class MaterialProperties
{
    public static readonly ImmutableArray<MaterialProperty> All =
    [
        new("density", MaterialDomain.Mechanics, new("密度", "Density"), Dimension.Density, TraitKeys.Dynamics, "density"),
        new("young", MaterialDomain.Mechanics, new("ヤング率", "Young's modulus"), Dimension.Stress, TraitKeys.Dynamics, "young"),
        new("poisson", MaterialDomain.Mechanics, new("ポアソン比", "Poisson's ratio"), Dimension.None, TraitKeys.Dynamics, "poisson"),
        new("friction", MaterialDomain.Mechanics, new("摩擦係数（同じ材質どうし）", "Friction (same material)"), Dimension.None, TraitKeys.Dynamics, "friction"),
        new("staticFriction", MaterialDomain.Mechanics, new("静止摩擦係数", "Static friction"), Dimension.None, TraitKeys.Dynamics, "staticFriction"),
        new("yield", MaterialDomain.Mechanics, new("降伏応力", "Yield strength"), Dimension.Stress, TraitKeys.Dynamics, "yield"),
        new("hardening", MaterialDomain.Mechanics, new("硬化係数", "Hardening modulus"), Dimension.Stress, TraitKeys.Dynamics, "hardening"),
        new("tensileStrength", MaterialDomain.Mechanics, new("引張強さ", "Tensile strength"), Dimension.Stress, TraitKeys.Dynamics, "tensileStrength"),
        new("fractureEnergy", MaterialDomain.Mechanics, new("破壊エネルギー", "Fracture energy"), Dimension.SurfaceEnergy, TraitKeys.Dynamics, "fractureEnergy"),
        new("viscosity", MaterialDomain.Mechanics, new("粘性率", "Viscosity"), Dimension.Viscosity, TraitKeys.Dynamics, "viscosity"),
        new("surfaceTension", MaterialDomain.Mechanics, new("表面張力（液体）", "Surface tension (liquid)"), Dimension.SurfaceTension, TraitKeys.Dynamics, "surfaceTension"),
        new("expansion", MaterialDomain.Mechanics, new("体積膨張率（液体）", "Volume expansion (liquid)"), Dimension.Expansion, TraitKeys.Dynamics, "expansion"),
        new("conductivity", MaterialDomain.Thermal, new("熱伝導率", "Thermal conductivity"), Dimension.Conductivity, TraitKeys.Heat, "conductivity"),
        new("capacity", MaterialDomain.Thermal, new("比熱", "Specific heat"), Dimension.HeatCapacity, TraitKeys.Heat, "capacity"),
        new("emissivity", MaterialDomain.Thermal, new("放射率", "Emissivity"), Dimension.None, TraitKeys.Heat, "emissivity"),
        new("linearExpansion", MaterialDomain.Thermal, new("線膨張率", "Linear expansion"), Dimension.Expansion, TraitKeys.Heat, "linearExpansion"),
        new("melting", MaterialDomain.Thermal, new("融点", "Melting point"), Dimension.Temperature, TraitKeys.Heat, "melting"),
        new("latent", MaterialDomain.Thermal, new("融解熱", "Heat of melting"), Dimension.LatentHeat, TraitKeys.Heat, "latent"),
        new("resistivity", MaterialDomain.Electromagnetic, new("抵抗率", "Resistivity"), Dimension.Resistivity, TraitKeys.Electromagnetism, "resistivity"),
        new("electricConductivity", MaterialDomain.Electromagnetic, new("導電率", "Conductivity"), Dimension.ElectricConductivity, TraitKeys.Electromagnetism, "conductivity"),
        new("permittivity", MaterialDomain.Electromagnetic, new("比誘電率", "Relative permittivity"), Dimension.None, TraitKeys.Electromagnetism, "permittivity"),
        new("permeability", MaterialDomain.Electromagnetic, new("比透磁率", "Relative permeability"), Dimension.None),
        new("color", MaterialDomain.Optics, new("色（反射率）", "Color (reflectance)"), Dimension.None, TraitKeys.Appearance, "color"),
        new("finish", MaterialDomain.Optics, new("表面の仕上げ", "Surface finish"), Dimension.None, TraitKeys.Appearance, "finish"),
        new("roughness", MaterialDomain.Optics, new("粗さ", "Roughness"), Dimension.None, TraitKeys.Appearance, "roughness"),
        new("coatIndex", MaterialDomain.Optics, new("つやの屈折率", "Index of the glossy coat"), Dimension.None, TraitKeys.Appearance, "coatIndex"),
        new("pattern", MaterialDomain.Optics, new("模様", "Pattern"), Dimension.None, TraitKeys.Appearance, "pattern"),
        new("patternSize", MaterialDomain.Optics, new("模様の大きさ", "Pattern size"), Dimension.Length, TraitKeys.Appearance, "patternSize"),
        new("patternContrast", MaterialDomain.Optics, new("模様の濃さ", "Pattern contrast"), Dimension.None, TraitKeys.Appearance, "patternContrast"),
        new("passage", MaterialDomain.Optics, new("光の通し方", "Light passage"), Dimension.None, TraitKeys.Appearance, "material"),
        new("index", MaterialDomain.Optics, new("屈折率", "Refractive index"), Dimension.None, TraitKeys.Appearance, "index"),
        new("transmission", MaterialDomain.Optics, new("1 m 進んだ後に残る光", "Light left after 1 m"), Dimension.None, TraitKeys.Appearance, "transmission"),
    ];

    public static MaterialProperty? Find(string key) => All.FirstOrDefault(p => p.Key == key);

    /// <summary>特性の項目に対応する性質。</summary>
    public static MaterialProperty? Bound(string trait, string property) => All.FirstOrDefault(p => p.Trait == trait && p.Property == property);
}

/// <summary>値の出典。</summary>
public sealed record MaterialSource(string Title, string Url);

/// <summary>1つの材質の、1つの性質の値。温度で変わる性質は、温度ごとの表を持つ。</summary>
public sealed record MaterialEntry(MaterialSource Source)
{
    /// <summary>温度によらない値（数値、3成分、または選択肢の名前）。表がある時は null。</summary>
    public PropertyValue? Value { get; init; }
    /// <summary>温度 [K] の小さい順の、温度と値。</summary>
    public ImmutableArray<(double Temperature, double Value)> Table { get; init; } = [];
    /// <summary>出典に示された幅。無ければ null。</summary>
    public double? Low { get; init; }
    public double? High { get; init; }
    /// <summary>値を測った温度 [K]。出典に無ければ null。</summary>
    public double? At { get; init; }
    public LocalizedText? Note { get; init; }
}

/// <summary>ある温度で読んだ値。</summary>
/// <param name="OutOfRange">表の温度の範囲の外。端の値を返している。</param>
public sealed record MaterialReading(PropertyValue Value, MaterialEntry Entry, bool OutOfRange)
{
    public double Real => ((PropertyValue.Real)Value).Value;
}

/// <summary>組み込みの材質の値。</summary>
public static class MaterialLibrary
{
    public static readonly MaterialSource SceneSource = new("このシーンで作った値 / Set in this scene", "");

    private static readonly Lazy<ImmutableDictionary<(string Material, string Property), MaterialEntry>> entries = new(Load);

    public static MaterialEntry? Entry(string material, string property) => entries.Value.GetValueOrDefault((material, property));

    public static IEnumerable<(string Material, string Property, MaterialEntry Entry)> All => entries.Value.Select(e => (e.Key.Material, e.Key.Property, e.Value));

    public static MaterialReading Read(MaterialEntry entry, double temperature)
    {
        if (entry.Table.IsEmpty)
            return new(entry.Value!, entry, false);
        var table = entry.Table;
        var outside = temperature < table[0].Temperature - 1e-6 || temperature > table[^1].Temperature + 1e-6;
        var i = 0;
        while (i < table.Length - 2 && temperature > table[i + 1].Temperature)
            i++;
        var (a, b) = (table[i], table[Math.Min(i + 1, table.Length - 1)]);
        var part = b.Temperature > a.Temperature ? Math.Clamp((temperature - a.Temperature) / (b.Temperature - a.Temperature), 0, 1) : 0;
        return new(new PropertyValue.Real(a.Value + (b.Value - a.Value) * part), entry, outside);
    }

    private static ImmutableDictionary<(string, string), MaterialEntry> Load()
    {
        var result = ImmutableDictionary.CreateBuilder<(string, string), MaterialEntry>();
        var assembly = typeof(MaterialLibrary).Assembly;
        foreach (var name in assembly.GetManifestResourceNames().Where(n => n.StartsWith("materials/", StringComparison.Ordinal)).Order(StringComparer.Ordinal))
        {
            using var stream = assembly.GetManifestResourceStream(name)!;
            var root = JsonNode.Parse(stream)!.AsObject();
            var sources = root["sources"]!.AsObject().ToDictionary(s => s.Key, s => new MaterialSource((string)s.Value!["title"]!, (string)s.Value!["url"]!));
            foreach (var (material, properties) in root["materials"]!.AsObject())
                foreach (var (property, node) in properties!.AsObject())
                {
                    var o = node!.AsObject();
                    result.Add((material, property), new(sources[(string)o["source"]!])
                    {
                        Value = o["value"] switch
                        {
                            null => null,
                            JsonArray v => new PropertyValue.Vector(new((double)v[0]!, (double)v[1]!, (double)v[2]!)),
                            JsonValue v when v.TryGetValue<string>(out var text) => new PropertyValue.Text(text),
                            var v => new PropertyValue.Real((double)v),
                        },
                        Table = o["table"] is JsonArray rows ? [.. rows.Select(r => ((double)r![0]!, (double)r[1]!))] : [],
                        Low = (double?)o["low"],
                        High = (double?)o["high"],
                        At = (double?)o["at"],
                        Note = o["note"] is JsonObject note ? new LocalizedText((string)note["ja"]!, (string)note["en"]!) : null,
                    });
                }
        }
        return result.ToImmutable();
    }
}
