namespace UniPhys.Core;

/// <summary>検査で見つかった問題。Property は「特性.項目」、または変換などの共通項目名。</summary>
public sealed record ValidationError(Guid? Node, string? Property, LocalizedText Message);

public static class Validator
{
    public static ValidationError? CheckValue(PropertyDefinition definition, PropertyValue value)
    {
        LocalizedText? message = (definition.Type, value) switch
        {
            (PropertyType.Real, PropertyValue.Real r) => CheckRange(definition, r.Value),
            (PropertyType.Vector or PropertyType.Color, PropertyValue.Vector v) =>
                CheckRange(definition, v.Value.X) ?? CheckRange(definition, v.Value.Y) ?? CheckRange(definition, v.Value.Z),
            (PropertyType.Choice, PropertyValue.Text t) => definition.Options.Any(o => o.Key == t.Value)
                ? null
                : new LocalizedText($"「{t.Value}」は選択肢にありません", $"\"{t.Value}\" is not a valid option"),
            (PropertyType.File or PropertyType.Material, PropertyValue.Text) or (PropertyType.Reference, PropertyValue.Reference) => null,
            _ => new LocalizedText("値の型が正しくありません", "The value has the wrong type"),
        };
        return message is { } m ? new(null, definition.Key, m) : null;
    }

    /// <summary>単体の項目では分からない、シーン全体の整合を調べる。</summary>
    public static IEnumerable<ValidationError> CheckScene(Scene scene)
    {
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            if (node.Trait(TraitKeys.Shape) is { } shape && shape.Text("kind") == "torus" && shape.Real("minorRadius") >= shape.Real("majorRadius"))
                yield return new(node.Id, "shape.minorRadius", new("小半径は大半径より小さくしてください", "The minor radius must be smaller than the major radius"));

            if (node.Trait(TraitKeys.Lifetime) is { } time && time.Text("end") == "at" && time.Real("disappear") <= time.Real("appear"))
                yield return new(node.Id, "lifetime.disappear", new("消える時刻は、現れる時刻より後にしてください", "The time it disappears must be after the time it appears"));

            if (Materials.Of(node) is { Length: > 0 } material && Materials.Find(scene, material) is null)
                yield return new(node.Id, "dynamics.material", new($"「{node.Name}」の材質が見つかりません", $"The material of \"{node.Name}\" does not exist"));

            foreach (var trait in node.Traits)
                foreach (var property in SchemaCatalog.Find(trait.Key)!.Properties.Where(p => p.Type == PropertyType.Choice))
                    if (property.Options.FirstOrDefault(o => o.Key == trait.Text(property.Key)) is { } option && !option.IsOpenTo(node))
                        yield return new(node.Id, $"{trait.Key}.{property.Key}", new($"「{node.Name}」の{property.Name.Ja}「{option.Name.Ja}」は、この特性の組み合わせでは使えません。先に{property.Name.Ja}を変えてください",
                            $"\"{option.Name.En}\" is not available for \"{node.Name}\" with this combination of traits. Change \"{property.Name.En}\" first"));

            if (node.Trait(TraitKeys.Camera)?.Reference("target") is { } target)
            {
                if (!scene.Nodes.ContainsKey(target))
                    yield return new(node.Id, "camera.target", new("注視対象が見つかりません", "The target does not exist"));
                else if (target == node.Id)
                    yield return new(node.Id, "camera.target", new("自分自身は注視対象にできません", "A camera cannot target itself"));
            }

            if (node.Trait(TraitKeys.Joint) is { } joint)
                foreach (var side in new[] { "first", "second" })
                    if (joint.Reference(side) is { } part)
                    {
                        if (!scene.Nodes.ContainsKey(part))
                            yield return new(node.Id, $"joint.{side}", new("つなぐ物が見つかりません", "The joined object does not exist"));
                        else if (part == node.Id)
                            yield return new(node.Id, $"joint.{side}", new("関節自身はつなげません", "A joint cannot join itself"));
                    }
        }
    }

    private static LocalizedText? CheckRange(PropertyDefinition d, double value)
    {
        if (!double.IsFinite(value))
            return new("数値を入力してください", "Enter a finite number");
        var unit = d.Shown;
        string Show(double v) => $"{v / unit.SiPerUnit:G6} {unit.Symbol}".TrimEnd();
        if (d.ExclusiveMin && value <= d.Min)
            return new($"{Show(d.Min)} より大きくしてください", $"Must be greater than {Show(d.Min)}");
        if (value < d.Min)
            return new($"{Show(d.Min)} 以上にしてください", $"Must be at least {Show(d.Min)}");
        if (value > d.Max)
            return new($"{Show(d.Max)} 以下にしてください", $"Must be at most {Show(d.Max)}");
        return null;
    }
}
