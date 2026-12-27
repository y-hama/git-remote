using System.Collections.Immutable;
using System.Text.RegularExpressions;

namespace UniPhys.Core;

/// <summary>コーディング用の英名（Project.md §7.10）。重複できない範囲は、すぐ外側の Structure の中（無ければシーン全体）。</summary>
public static partial class CodeNames
{
    [GeneratedRegex("^[A-Za-z][A-Za-z0-9]*$")]
    private static partial Regex Pattern();

    public static bool IsValid(string code) => Pattern().IsMatch(code);

    /// <summary>その名前が重複できない範囲。すぐ外側の Structure。無ければ null。</summary>
    public static Guid? Scope(Scene scene, Guid id)
    {
        for (var p = scene.Nodes[id].Parent; p is { } current; p = scene.Nodes[current].Parent)
            if (scene.Nodes[current] is SceneGroup { Structure: not null })
                return current;
        return null;
    }

    /// <summary>コードで指す名前。Structure の中の物は、Structure の英名を先に付ける（例: Robot2.LeftElbow）。英名が無ければ表示名。</summary>
    public static string Full(Scene scene, Guid id)
    {
        var node = scene.Nodes[id];
        var own = node.Code.Length > 0 ? node.Code : node.Name;
        return Scope(scene, id) is { } structure ? $"{Full(scene, structure)}.{own}" : own;
    }

    /// <summary>name が指すものの番号。完全な名前が一致するものを選び、無ければ、後ろの部分が一致するものを選ぶ。</summary>
    public static IReadOnlyList<int> Find(IReadOnlyList<string> names, string name)
    {
        var all = Enumerable.Range(0, names.Count);
        var exact = all.Where(i => names[i] == name).ToList();
        return exact.Count > 0 ? exact : all.Where(i => names[i].EndsWith("." + name, StringComparison.Ordinal)).ToList();
    }

    /// <summary>英名の無い要素に付け、重なったものは番号を変える。kept にある要素の英名を優先する。</summary>
    public static Scene Assign(Scene scene, Scene? kept = null)
    {
        var used = new HashSet<(Guid?, string)>();
        var rest = new List<Guid>();
        var order = scene.InTreeOrder().Select(n => n.Id).ToList();
        foreach (var id in order)
        {
            var code = scene.Nodes[id].Code;
            if (kept?.Nodes.GetValueOrDefault(id)?.Code == code && IsValid(code) && used.Add((Scope(scene, id), code)))
                continue;
            rest.Add(id);
        }
        // 番号の付いていない名前を持つものを先に決め、自動の名前がそれを奪わないようにする。
        var missing = new List<Guid>();
        foreach (var id in rest)
            if (!IsValid(scene.Nodes[id].Code))
                missing.Add(id);
            else if (!used.Add((Scope(scene, id), scene.Nodes[id].Code)))
                missing.Add(id);
        foreach (var id in missing)
        {
            var node = scene.Nodes[id];
            var scope = Scope(scene, id);
            var given = IsValid(node.Code);
            var stem = given ? node.Code.TrimEnd("0123456789".ToCharArray()) : Stem(node);
            var number = given ? 2 : 1;
            while (!used.Add((scope, stem + number)))
                number++;
            scene = scene.Set(node with { Code = stem + number });
        }
        return scene;
    }

    private static string Stem(SceneNode node)
    {
        if (node is SceneGroup group)
            return group.Structure is null ? "Group" : "Structure";
        var o = (SceneObject)node;
        if (o.Trait(TraitKeys.Joint) is { } joint)
            return Capital(joint.Text("kind"));
        if (o.Trait(TraitKeys.Shape) is { } shape)
            return Capital(shape.Text("kind"));
        return o.Trait(TraitKeys.Camera) is not null ? "Camera" : o.Trait(TraitKeys.Light) is not null ? "Light" : "Object";
    }

    private static string Capital(string key) => IsValid(key) ? char.ToUpperInvariant(key[0]) + key[1..] : "Object";
}
