using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>Structure の外から調整できる項目。値はそれぞれの部品が持ち、ここには持たない。</summary>
/// <param name="All">true なら、その項目を持つすべての部品（後から加えた部品も）が対象。false なら Targets の部品だけ。</param>
/// <param name="Scaled">true なら、部品ごとの値の比を保って、倍率で調整する。</param>
/// <param name="Factor">今の倍率。Scaled でなければ使わない。</param>
public sealed record StructureProperty(Guid Id, string Name, string Trait, string Property, bool All, ImmutableArray<Guid> Targets, bool Scaled = false, double Factor = 1);

/// <summary>グループを、1つの塊（Structure）として扱う時の情報。</summary>
public sealed record StructureInfo(ImmutableArray<StructureProperty> Properties)
{
    public static readonly StructureInfo Empty = new(ImmutableArray<StructureProperty>.Empty);
}

public static class Structures
{
    /// <summary>調整できる項目にできる型か。ほかの物を指す項目やファイルは、部品ごとに決めるものなので除く。</summary>
    public static bool CanExpose(PropertyDefinition p) => p.Type is PropertyType.Real or PropertyType.Color or PropertyType.Choice;

    /// <summary>部品にその項目があり、今の設定で意味を持つか。</summary>
    public static bool Applies(SceneObject part, string trait, string property)
    {
        if (part.Trait(trait) is not { } values || SchemaCatalog.Find(trait) is not { } schema || schema.Find(property) is not { } definition || !CanExpose(definition))
            return false;
        return Visible(definition);

        bool Visible(PropertyDefinition p) => p.VisibleWhen is not { } when
            || values.Values[when.Key] is PropertyValue.Text text && when.Values.Contains(text.Value) && Visible(schema.Find(when.Key)!);
    }

    public static IEnumerable<SceneObject> Parts(Scene scene, Guid structure) => scene.Subtree(structure).OfType<SceneObject>();

    public static IEnumerable<SceneObject> Targets(Scene scene, Guid structure, StructureProperty p) =>
        Parts(scene, structure).Where(part => (p.All || p.Targets.Contains(part.Id)) && Applies(part, p.Trait, p.Property));

    /// <summary>すべての部品を対象に選べる項目と、その項目を持つ部品の数。スキーマの順。</summary>
    public static IEnumerable<(string Trait, string Property, int Count)> Candidates(Scene scene, Guid structure)
    {
        var parts = Parts(scene, structure).ToList();
        return from trait in SchemaCatalog.Traits
               from property in trait.Properties
               let count = parts.Count(part => Applies(part, trait.Key, property.Key))
               where count > 0
               select (trait.Key, property.Key, count);
    }

    /// <summary>クリックした物の代わりに選ぶもの。editing（編集中の Structure。null なら編集していない）より内側の、最も外側の Structure。無ければその物。</summary>
    public static Guid SelectionFor(Scene scene, Guid id, Guid? editing)
    {
        var result = id;
        for (Guid? current = id; current is { } c && c != editing; current = scene.Nodes[c].Parent)
            if (scene.Nodes[c] is SceneGroup { Structure: not null })
                result = c;
        return result;
    }

    /// <summary>編集画面に出すシーン。編集する Structure と、照明とカメラだけを残す。</summary>
    public static Scene Isolate(Scene scene, Guid structure)
    {
        if (!scene.Nodes.ContainsKey(structure))
            return scene;
        var keep = scene.Subtree(structure).Select(n => n.Id).ToHashSet();
        keep.UnionWith(scene.Nodes.Values.OfType<SceneObject>().Where(o => o.Trait(TraitKeys.Shape) is null
            && (o.Trait(TraitKeys.Light) is not null || o.Trait(TraitKeys.Camera) is not null)).Select(o => o.Id));
        foreach (var id in keep.ToList())
            for (var p = scene.Nodes[id].Parent; p is { } current; p = scene.Nodes[current].Parent)
                keep.Add(current);
        var nodes = scene.Nodes.RemoveRange(scene.Nodes.Keys.Where(k => !keep.Contains(k)));
        foreach (var group in nodes.Values.OfType<SceneGroup>().ToList())
            nodes = nodes.SetItem(group.Id, group with { Children = [.. group.Children.Where(keep.Contains)] });
        return scene with { Nodes = nodes, Roots = [.. scene.Roots.Where(keep.Contains)] };
    }

    /// <summary>部品を消したり外へ出したりした後に、指せなくなった対象と、対象の無くなった項目を除く。</summary>
    internal static Scene Prune(Scene scene)
    {
        foreach (var group in scene.Nodes.Values.OfType<SceneGroup>().ToList())
        {
            if (group.Structure is not { Properties.IsEmpty: false } info)
                continue;
            var parts = Parts(scene, group.Id).Select(p => p.Id).ToHashSet();
            var next = info.Properties.Select(p => p.Targets.All(parts.Contains) ? p : p with { Targets = [.. p.Targets.Where(parts.Contains)] })
                .Where(p => p.All ? Targets(scene, group.Id, p).Any() : !p.Targets.IsEmpty).ToImmutableArray();
            if (!next.SequenceEqual(info.Properties))
                scene = scene.Set((SceneGroup)scene.Nodes[group.Id] with { Structure = new(next) });
        }
        return scene;
    }
}
