using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>シーンへの編集。</summary>
public abstract record SceneEdit
{
    /// <summary>特性は既定値で付ける。Id は呼び出し側が決め、追加後すぐに参照できるようにする。</summary>
    public sealed record AddObject(Guid Id, string Name, Guid? Parent, ImmutableArray<string> Traits) : SceneEdit;
    public sealed record AddGroup(Guid Id, string Name, Guid? Parent) : SceneEdit;
    public sealed record Delete(ImmutableArray<Guid> Ids) : SceneEdit;
    /// <summary>Copies は Ids と同じ順の、写しの ID。無ければ、新しく決める。</summary>
    public sealed record Duplicate(ImmutableArray<Guid> Ids, ImmutableArray<Guid> Copies = default) : SceneEdit;
    public sealed record Rename(Guid Id, string Name) : SceneEdit;
    public sealed record SetCode(Guid Id, string Code) : SceneEdit;
    /// <summary>学んだ動きを持たせる。null なら外す。</summary>
    public sealed record SetSkill(Guid Id, Skill? Skill) : SceneEdit;
    /// <summary>作ったメッシュを「追加」に並べる。Part の形は、Part.Meshes に持つ。</summary>
    public sealed record AddMesh(Scene Part) : SceneEdit;
    /// <summary>「追加」から外す。置いた物は残る。</summary>
    public sealed record RemoveMesh(Guid Id) : SceneEdit;
    /// <summary>ワールド座標での位置と向きを保って親と順序を変える。Index は移動する要素を除いた並びでの位置。</summary>
    public sealed record Move(ImmutableArray<Guid> Ids, Guid? Parent, int Index) : SceneEdit;
    public sealed record Group(Guid Id, string Name, ImmutableArray<Guid> Ids) : SceneEdit;
    /// <summary>Extract で取り出したグループを、ツリーの最上位に加える。何度加えても別の物になるよう、ID は付け直す。</summary>
    /// <param name="Id">加えたグループの ID。</param>
    /// <param name="Offset">保存した時の位置からのずれ（ワールド座標、m）。</param>
    public sealed record InsertGroup(Guid Id, Scene Part, Vector3D Offset) : SceneEdit;
    public sealed record SetUnified(Guid Id, bool Unified) : SceneEdit;
    /// <summary>グループを Structure にする。false なら普通のグループに戻し、調整できる項目は捨てる。</summary>
    public sealed record SetStructure(Guid Id, bool On) : SceneEdit;
    /// <summary>調整できる項目を加える。Targets が空なら、すべての部品が対象。</summary>
    public sealed record AddStructureProperty(Guid Structure, Guid Id, string Name, string Trait, string Property, ImmutableArray<Guid> Targets) : SceneEdit;
    public sealed record RemoveStructureProperty(Guid Structure, Guid Id) : SceneEdit;
    public sealed record RenameStructureProperty(Guid Structure, Guid Id, string Name) : SceneEdit;
    /// <summary>調整できる項目の値を、対象の部品に書き込む。倍率で調整する項目では、値は新しい倍率（実数）。</summary>
    public sealed record SetStructureValue(Guid Structure, Guid Id, PropertyValue Value) : SceneEdit;
    public sealed record SetPose(Guid Id, Pose Pose) : SceneEdit;
    public sealed record SetScale(Guid Id, Vector3D Scale) : SceneEdit;
    public sealed record AddTrait(Guid Id, string Trait) : SceneEdit;
    public sealed record RemoveTrait(Guid Id, string Trait) : SceneEdit;
    public sealed record SetProperty(Guid Id, string Trait, string Property, PropertyValue Value) : SceneEdit;
    public sealed record SetMethod(ElasticMethod Method) : SceneEdit;
    public sealed record SetGravity(Vector3D Gravity) : SceneEdit;
    public sealed record SetMedium(Medium Medium) : SceneEdit;
    public sealed record SetDetail(int Level) : SceneEdit;
    /// <summary>確かめを加える。</summary>
    public sealed record AddCheck(Check Check) : SceneEdit;
    public sealed record RemoveCheck(int Index) : SceneEdit;
    /// <summary>このシーンの材質を加えるか、同じ名前の物を書き換える。</summary>
    public sealed record SetMaterial(MaterialDefinition Material) : SceneEdit;
    /// <summary>作った材質を無くす。使っていた物体は、値を保ったまま指定なしになる。</summary>
    public sealed record RemoveMaterial(string Key) : SceneEdit;
    /// <summary>上書きした項目を、材質の値に戻して連動させる。</summary>
    public sealed record FollowMaterial(Guid Id, string Trait, string Property) : SceneEdit;
    /// <summary>材質の組の摩擦係数を指定する。null で指定を無くす。</summary>
    public sealed record SetFriction(string A, string B, double? Value, double? Static = null) : SceneEdit;
    /// <summary>すべて成功した時だけ適用する、ひとまとまりの編集。</summary>
    public sealed record Batch(ImmutableArray<SceneEdit> Edits) : SceneEdit;
}

public sealed class SceneEditException(ValidationError error) : Exception(error.Message.En)
{
    public ValidationError Error { get; } = error;
}

public readonly record struct EditResult(Scene Scene, bool RequiresReset);

public static class SceneEditor
{
    /// <exception cref="SceneEditException">編集を適用できない。元のシーンは変わらない。</exception>
    public static EditResult Apply(Scene scene, SceneEdit edit)
    {
        var result = ApplyCore(scene, edit);
        result = result with { Scene = CodeNames.Assign(Structures.Prune(result.Scene), scene) };
        if (Validator.CheckScene(result.Scene).FirstOrDefault() is { } error)
            throw new SceneEditException(error);
        return result;
    }

    /// <summary>ひとまとまりの編集の途中の状態を求める。シーン全体の整合は調べない。</summary>
    /// <exception cref="SceneEditException">編集を適用できない。</exception>
    public static Scene ApplyPart(Scene scene, SceneEdit edit) => ApplyCore(scene, edit).Scene;

    private static EditResult ApplyCore(Scene scene, SceneEdit edit)
    {
        switch (edit)
        {
            case SceneEdit.AddObject e:
            {
                var node = new SceneObject(e.Id, CheckName(e.Name)) { Traits = [.. e.Traits.Distinct().Select(k => FindTrait(scene, e.Id, k).CreateDefault())] };
                // 照明は、床や物体に埋もれないように、高い所へ置く。形のある物に付けた時は、ほかの物体と同じ原点。
                if (e.Traits.Contains(TraitKeys.Light) && !e.Traits.Contains(TraitKeys.Shape))
                    node = node with { Pose = new(new(0, 0, 10), QuaternionD.Identity) };
                return new(Insert(scene, node, e.Parent), node.IsPhysical);
            }
            case SceneEdit.AddGroup e:
                return new(Insert(scene, new SceneGroup(e.Id, CheckName(e.Name)), e.Parent), false);
            case SceneEdit.Delete e:
                return Delete(scene, e.Ids);
            case SceneEdit.Duplicate e:
                return Duplicate(scene, e.Ids, e.Copies);
            case SceneEdit.Rename e:
                return new(scene.Set(Find(scene, e.Id) with { Name = CheckName(e.Name) }), false);
            case SceneEdit.SetSkill e:
                return new(scene.Set(Find(scene, e.Id) with { Skill = e.Skill }), false);
            case SceneEdit.SetCode e:
            {
                var node = Find(scene, e.Id);
                var code = e.Code.Trim();
                if (!CodeNames.IsValid(code))
                    throw Fail(e.Id, "code", "英名は、半角の英字で始まる英数字にしてください", "The code name must be letters and digits, starting with a letter");
                var scope = CodeNames.Scope(scene, e.Id);
                if (scene.Nodes.Values.Any(n => n.Id != e.Id && n.Code == code && CodeNames.Scope(scene, n.Id) == scope))
                    throw Fail(e.Id, "code", $"「{code}」は、ほかの物が使っています", $"\"{code}\" is already used");
                return new(scene.Set(node with { Code = code }), false);
            }
            case SceneEdit.AddMesh e:
                return new(AddMesh(scene, e.Part), false);
            case SceneEdit.RemoveMesh e:
                return new(scene with { Library = [.. scene.Library.Where(p => p.Roots[0] != e.Id)] }, false);
            case SceneEdit.Move e:
                return Move(scene, e.Ids, e.Parent, e.Index);
            case SceneEdit.Group e:
                return Group(scene, e);
            case SceneEdit.InsertGroup e:
                return InsertGroup(scene, e);
            case SceneEdit.SetUnified e:
            {
                if (Find(scene, e.Id) is not SceneGroup group)
                    throw Fail(e.Id, null, "グループにだけ設定できます", "Only groups can be unified");
                return new(scene.Set(group with { Unified = e.Unified }), group.Unified != e.Unified && IsPhysical(scene, e.Id));
            }
            case SceneEdit.SetStructure e:
            {
                var group = FindGroup(scene, e.Id);
                return new(scene.Set(group with { Structure = e.On ? group.Structure ?? StructureInfo.Empty : null }), false);
            }
            case SceneEdit.AddStructureProperty e:
                return new(AddProperty(scene, e), false);
            case SceneEdit.RemoveStructureProperty e:
            {
                var (group, property) = FindProperty(scene, e.Structure, e.Id);
                return new(scene.Set(group with { Structure = new(group.Structure!.Properties.Remove(property)) }), false);
            }
            case SceneEdit.RenameStructureProperty e:
            {
                var (group, property) = FindProperty(scene, e.Structure, e.Id);
                return new(scene.Set(group with { Structure = new(group.Structure!.Properties.Replace(property, property with { Name = CheckName(e.Name) })) }), false);
            }
            case SceneEdit.SetStructureValue e:
                return SetStructureValue(scene, e);
            case SceneEdit.SetMethod e:
                return new(scene with { Method = e.Method }, scene.Method != e.Method);
            case SceneEdit.SetDetail e:
                if (e.Level is < Core.Detail.Coarsest or > Core.Detail.Finest)
                    throw new SceneEditException(new(null, "detail", new("細かさの値が正しくありません", "The level of detail is invalid")));
                return new(scene with { Detail = e.Level }, scene.Detail != e.Level);
            case SceneEdit.AddCheck e:
                if (Checks.Validate(scene, e.Check) is { } wrong)
                    throw new SceneEditException(wrong);
                if (scene.Checks.Length >= Checks.Most)
                    throw new SceneEditException(new(null, "check", new($"確かめは {Checks.Most} 件までです", $"At most {Checks.Most} checks")));
                // 計算の結果は変えないが、値を初めから数え直すので、時刻0に戻す。
                return new(scene with { Checks = scene.Checks.Add(e.Check) }, true);
            case SceneEdit.RemoveCheck e:
                if (e.Index < 0 || e.Index >= scene.Checks.Length)
                    throw new SceneEditException(new(null, "check", new("確かめがありません", "No such check")));
                return new(scene with { Checks = scene.Checks.RemoveAt(e.Index) }, true);
            case SceneEdit.SetMedium e:
                if (!e.Medium.IsValid)
                    throw new SceneEditException(new(null, "medium", new("媒質の値が正しくありません", "The medium values are invalid")));
                return new(scene with { Medium = e.Medium }, scene.Medium != e.Medium);
            case SceneEdit.SetGravity e:
                if (!e.Gravity.IsFinite)
                    throw new SceneEditException(new(null, "gravity", new("重力の値が正しくありません", "The gravity is invalid")));
                return new(scene with { Gravity = e.Gravity }, scene.Gravity != e.Gravity);
            case SceneEdit.SetMaterial e:
                return SetMaterial(scene, e.Material);
            case SceneEdit.RemoveMaterial e:
                return RemoveMaterial(scene, e.Key);
            case SceneEdit.SetFriction e:
                return SetFriction(scene, e);
            case SceneEdit.SetPose e:
                if (!e.Pose.IsValid)
                    throw Fail(e.Id, "pose", "位置または回転の値が正しくありません", "The position or rotation is invalid");
                return new(scene.Set(Find(scene, e.Id) with { Pose = e.Pose with { Rotation = e.Pose.Rotation.Normalized() } }), IsPhysical(scene, e.Id));
            case SceneEdit.SetScale e:
                if (!e.Scale.IsFinite || Math.Min(e.Scale.X, Math.Min(e.Scale.Y, e.Scale.Z)) <= 0)
                    throw Fail(e.Id, "scale", "拡縮は 0 より大きくしてください", "The scale must be greater than 0");
                return new(scene.Set(FindObject(scene, e.Id) with { Scale = e.Scale }), IsPhysical(scene, e.Id));
            case SceneEdit.AddTrait e:
            {
                var node = FindObject(scene, e.Id);
                var definition = FindTrait(scene, e.Id, e.Trait);
                if (node.Trait(e.Trait) is not null)
                    throw Fail(e.Id, e.Trait, "この特性は既に付いています", "The object already has this trait");
                return new(scene.Set(Materials.Apply(scene, node with { Traits = node.Traits.Add(definition.CreateDefault()) }, true, e.Trait)), definition.IsPhysical);
            }
            case SceneEdit.RemoveTrait e:
            {
                var node = FindObject(scene, e.Id);
                var trait = RequireTrait(node, e.Trait);
                var next = scene.Set(node with { Traits = node.Traits.Remove(trait) });
                if (e.Trait == TraitKeys.Camera && next.View.ActiveCamera == e.Id)
                    next = next with { View = next.View with { ActiveCamera = null } };
                return new(next, SchemaCatalog.Find(e.Trait)!.IsPhysical);
            }
            case SceneEdit.SetProperty e:
            {
                var node = FindObject(scene, e.Id);
                var trait = RequireTrait(node, e.Trait);
                var definition = SchemaCatalog.Find(e.Trait)!.Find(e.Property)
                    ?? throw Fail(e.Id, $"{e.Trait}.{e.Property}", "項目が見つかりません", "Unknown property");
                if (Validator.CheckValue(definition, e.Value) is { } error)
                    throw new SceneEditException(error with { Node = e.Id, Property = $"{e.Trait}.{e.Property}" });
                var changed = trait.With(e.Property, e.Value);
                // 既定値のままのヤング率は、「変形」に合わせて替える。
                if (e.Trait == TraitKeys.Dynamics && e.Property == "model" && !trait.Follows("young") && trait.Real("young") == SchemaCatalog.DefaultYoung(trait.Text("model")))
                    changed = changed.With("young", new PropertyValue.Real(SchemaCatalog.DefaultYoung(((PropertyValue.Text)e.Value).Value)));
                var next = node with { Traits = node.Traits.Replace(trait, changed) };
                if (definition.Type == PropertyType.Material && e.Value is PropertyValue.Text chosen)
                {
                    if (chosen.Value.Length > 0 && Materials.Find(scene, chosen.Value) is null)
                        throw Fail(e.Id, $"{e.Trait}.{e.Property}", "材質が見つかりません", "The material does not exist");
                    next = Materials.Apply(scene, next, true);
                }
                else if (e.Trait == TraitKeys.Heat && e.Property == "temperature")
                    // 温度で変わる性質は、初めの温度の値にする。
                    next = Materials.Apply(scene, next, false);
                return new(scene.Set(next), definition.RequiresReset);
            }
            case SceneEdit.FollowMaterial e:
            {
                var node = FindObject(scene, e.Id);
                var trait = RequireTrait(node, e.Trait);
                var bound = MaterialProperties.Bound(e.Trait, e.Property);
                if (bound is null || Materials.Read(scene, Materials.Of(node), bound.Key, Materials.TemperatureOf(node)) is not { } reading)
                    throw Fail(e.Id, $"{e.Trait}.{e.Property}", "この材質には、この値がありません", "The material has no value for this");
                var linked = trait.Follow(e.Property, reading.Value);
                return new(scene.Set(node with { Traits = node.Traits.Replace(trait, linked) }), SchemaCatalog.Find(e.Trait)!.Find(e.Property)!.RequiresReset);
            }
            case SceneEdit.Batch e:
                return e.Edits.Aggregate(new EditResult(scene, false), (r, x) =>
                {
                    var next = ApplyCore(r.Scene, x);
                    return new(next.Scene, r.RequiresReset || next.RequiresReset);
                });
            default:
                throw new ArgumentOutOfRangeException(nameof(edit));
        }
    }

    private static SceneEditException Wrong(string ja, string en) => new(new(null, "material", new(ja, en)));

    private static EditResult SetMaterial(Scene scene, MaterialDefinition material)
    {
        if (Materials.BuiltIn.Any(m => m.Key == material.Key))
            throw Wrong("組み込みの材質は変えられません", "Built-in materials cannot be changed");
        if (material.Key.Length == 0 || string.IsNullOrWhiteSpace(material.Name.Ja))
            throw Wrong("材質の名前を入れてください", "Enter a name for the material");
        if (!(material.Density > 0 && double.IsFinite(material.Density) && material.Young > 0 && double.IsFinite(material.Young)
              && material.Poisson is >= 0 and <= 0.49 && material.Friction is null or (>= 0 and < double.PositiveInfinity) && material.Static is null or (>= 0 and < double.PositiveInfinity)))
            throw Wrong("密度とヤング率は 0 より大きく、ポアソン比は 0〜0.49、摩擦係数は 0 以上にしてください", "Density and Young's modulus must be greater than 0, Poisson's ratio 0 to 0.49 and friction 0 or more");
        var old = scene.Materials.FirstOrDefault(m => m.Key == material.Key);
        material = material with { Custom = true };
        var next = scene with { Materials = old is null ? scene.Materials.Add(material) : scene.Materials.Replace(old, material) };
        var reset = false;
        // その材質の値のままの物体は、新しい値に合わせる。手で変えた値は残す。
        if (old is not null)
            foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(n => Materials.Of(n) == material.Key))
            {
                var linked = Materials.Apply(next, node, false);
                var trait = linked.Trait(TraitKeys.Dynamics)!;
                var changed = trait;
                if (trait.Real("density") == old.Density) changed = changed.With("density", new PropertyValue.Real(material.Density));
                if (trait.Real("young") == old.Young) changed = changed.With("young", new PropertyValue.Real(material.Young));
                if (trait.Real("poisson") == old.Poisson) changed = changed.With("poisson", new PropertyValue.Real(material.Poisson));
                if (material.Friction is { } friction && (old.Friction is null || trait.Real("friction") == old.Friction)) changed = changed.With("friction", new PropertyValue.Real(friction));
                if (trait.Real("staticFriction") == (old.Static ?? 0)) changed = changed.With("staticFriction", new PropertyValue.Real(material.Static ?? 0));
                next = next.Set(linked with { Traits = linked.Traits.Replace(trait, changed) });
                reset = true;
            }
        return new(next, reset);
    }

    private static EditResult RemoveMaterial(Scene scene, string key)
    {
        var material = scene.Materials.FirstOrDefault(m => m.Key == key) ?? throw Wrong("材質が見つかりません", "The material does not exist");
        var next = scene with { Materials = scene.Materials.Remove(material), Frictions = [.. scene.Frictions.Where(p => p.A != key && p.B != key)] };
        var cleared = Unset(next, key);
        // 「追加」に並ぶ、作ったメッシュが持つ指定も外す。
        return new(cleared with { Library = [.. cleared.Library.Select(p => Unset(p, key))] }, !ReferenceEquals(cleared, next));
    }

    private static Scene Unset(Scene scene, string key)
    {
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(n => Materials.Of(n) == key).ToArray())
        {
            var trait = node.Trait(TraitKeys.Dynamics)!;
            // 値は残し、連動だけを外す。
            scene = scene.Set(Materials.Apply(scene, node with { Traits = node.Traits.Replace(trait, trait.With("material", new PropertyValue.Text(""))) }, false));
        }
        return scene;
    }

    private static EditResult SetFriction(Scene scene, SceneEdit.SetFriction e)
    {
        if (Materials.Find(scene, e.A) is null || Materials.Find(scene, e.B) is null)
            throw Wrong("材質が見つかりません", "The material does not exist");
        if (e.Value is { } v && !(v >= 0 && double.IsFinite(v)) || e.Static is { } w && !(w >= 0 && double.IsFinite(w)))
            throw Wrong("摩擦係数は 0 以上にしてください", "The friction coefficient must be 0 or more");
        var (a, b) = Materials.Pair(e.A, e.B);
        var frictions = scene.Frictions.RemoveAll(p => p.A == a && p.B == b);
        if (e.Value is { } value)
            frictions = frictions.Add(new(a, b, value) { Static = e.Static });
        var changed = !frictions.SequenceEqual(scene.Frictions);
        return new(scene with { Frictions = frictions }, changed);
    }

    private static Scene AddProperty(Scene scene, SceneEdit.AddStructureProperty e)
    {
        var group = FindGroup(scene, e.Structure);
        var info = group.Structure ?? throw Fail(e.Structure, null, "Structure ではありません", "This is not a structure");
        var definition = SchemaCatalog.Find(e.Trait)?.Find(e.Property);
        if (definition is null || !Structures.CanExpose(definition))
            throw Fail(e.Structure, $"{e.Trait}.{e.Property}", "この項目は、調整できる項目にできません", "This property cannot be exposed");
        if (info.Properties.Any(p => p.Id == e.Id))
            throw Fail(e.Structure, null, "同じ ID の項目が既にあります", "A property with the same ID already exists");
        var property = new StructureProperty(e.Id, CheckName(e.Name), e.Trait, e.Property, e.Targets.IsEmpty, e.Targets);
        var targets = Structures.Targets(scene, e.Structure, property).ToList();
        if (targets.Count == 0)
            throw Fail(e.Structure, $"{e.Trait}.{e.Property}", "この項目を持つ部品がありません", "No part has this property");
        // 部品ごとに値が違う数値は、同じ値にそろえると作りが壊れるので、倍率で調整する。
        var scaled = targets.Select(t => t.Trait(e.Trait)!.Values[e.Property]).OfType<PropertyValue.Real>().Distinct().Count() > 1;
        return scene.Set(group with { Structure = new(info.Properties.Add(property with { Scaled = scaled })) });
    }

    private static EditResult SetStructureValue(Scene scene, SceneEdit.SetStructureValue e)
    {
        var (group, property) = FindProperty(scene, e.Structure, e.Id);
        var ratio = 1.0;
        if (property.Scaled)
        {
            if (e.Value is not PropertyValue.Real { Value: > 0 and < double.PositiveInfinity } factor)
                throw Fail(e.Structure, null, "倍率は 0 より大きくしてください", "The factor must be greater than 0");
            ratio = factor.Value / property.Factor;
            scene = scene.Set(group with { Structure = new(group.Structure!.Properties.Replace(property, property with { Factor = factor.Value })) });
        }
        var result = new EditResult(scene, false);
        foreach (var part in Structures.Targets(scene, e.Structure, property).ToList())
        {
            var value = property.Scaled ? new PropertyValue.Real(part.Trait(property.Trait)!.Real(property.Property) * ratio) : e.Value;
            var next = ApplyCore(result.Scene, new SceneEdit.SetProperty(part.Id, property.Trait, property.Property, value));
            result = new(next.Scene, result.RequiresReset || next.RequiresReset);
        }
        return result;
    }

    private static SceneGroup FindGroup(Scene scene, Guid id) => Find(scene, id) as SceneGroup
        ?? throw Fail(id, null, "グループを選んでください", "Select a group");

    private static (SceneGroup, StructureProperty) FindProperty(Scene scene, Guid structure, Guid id)
    {
        var group = FindGroup(scene, structure);
        return (group, group.Structure?.Properties.FirstOrDefault(p => p.Id == id) ?? throw Fail(structure, null, "項目が見つかりません", "Unknown property"));
    }

    private static Scene Insert(Scene scene, SceneNode node, Guid? parent)
    {
        if (scene.Nodes.ContainsKey(node.Id))
            throw Fail(node.Id, null, "同じ ID の要素が既にあります", "An element with the same ID already exists");
        CheckParent(scene, parent);
        return scene.Set(node with { Parent = parent }).SetChildren(parent, scene.ChildrenOf(parent).Add(node.Id));
    }

    private static EditResult Delete(Scene scene, ImmutableArray<Guid> ids)
    {
        var tops = Topmost(scene, ids);
        // つなぐ物を失った関節も消す。残すと、もう片方の物が空間に留まってしまう。
        var lost = tops.SelectMany(scene.Subtree).Select(n => n.Id).ToHashSet();
        tops = Topmost(scene, [.. tops, .. scene.Nodes.Values.Where(n => Joined(n).Any(lost.Contains)).Select(n => n.Id)]);
        var reset = tops.Any(id => IsPhysical(scene, id));
        var removed = tops.SelectMany(scene.Subtree).Select(n => n.Id).ToHashSet();
        foreach (var id in tops)
        {
            var parent = scene.Nodes[id].Parent;
            scene = scene.SetChildren(parent, scene.ChildrenOf(parent).Remove(id));
        }
        scene = scene with { Nodes = scene.Nodes.RemoveRange(removed) };
        if (scene.View.ActiveCamera is { } active && removed.Contains(active))
            scene = scene with { View = scene.View with { ActiveCamera = null } };
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>())
            scene = scene.Set(Redirect(node, id => removed.Contains(id) ? null : id));
        return new(scene, reset);
    }

    /// <summary>関節がつないでいる物。関節でなければ空。</summary>
    private static IEnumerable<Guid> Joined(SceneNode node) =>
        (node as SceneObject)?.Trait(TraitKeys.Joint) is { } joint ? new[] { joint.Reference("first"), joint.Reference("second") }.OfType<Guid>() : [];

    /// <summary>ほかの物を指す項目（カメラの注視対象、関節がつなぐ物）を、to のとおりに変える。</summary>
    private static SceneObject Redirect(SceneObject node, Func<Guid, Guid?> to)
    {
        foreach (var trait in node.Traits)
        {
            var next = trait;
            foreach (var (key, value) in trait.Values)
                if (value is PropertyValue.Reference { Value: { } id } && to(id) != id)
                    next = next.With(key, new PropertyValue.Reference(to(id)));
            if (next != trait)
                node = node with { Traits = node.Traits.Replace(trait, next) };
        }
        return node;
    }

    private static EditResult Duplicate(Scene scene, ImmutableArray<Guid> ids, ImmutableArray<Guid> copies)
    {
        var tops = Topmost(scene, ids);
        var reset = tops.Any(id => IsPhysical(scene, id));
        var map = tops.SelectMany(scene.Subtree).ToDictionary(n => n.Id, _ => Guid.NewGuid());
        if (!copies.IsDefaultOrEmpty)
        {
            if (copies.Length != ids.Length || copies.Distinct().Count() != copies.Length || copies.Any(scene.Nodes.ContainsKey))
                throw new SceneEditException(new(null, "ids", new("複製の ID が正しくありません", "The IDs for the copies are not valid")));
            foreach (var (id, copy) in ids.Zip(copies))
                if (tops.Contains(id))
                    map[id] = copy;
        }
        foreach (var id in tops)
        {
            foreach (var copy in Copy(scene, id, map).ToList())
                scene = scene.Set(copy);
            var top = scene.Nodes[id];
            var siblings = scene.ChildrenOf(top.Parent);
            var name = NextName(top.Name, siblings.Select(s => scene.Nodes[s].Name));
            scene = scene.Set(scene.Nodes[map[id]] with { Name = name })
                .SetChildren(top.Parent, siblings.Insert(siblings.IndexOf(id) + 1, map[id]));
        }
        return new(scene, reset);
    }

    /// <summary>子孫を含めて、ID だけを map のとおりに変えた写し。一番上の親は変えない。</summary>
    private static IEnumerable<SceneNode> Copy(Scene scene, Guid root, Dictionary<Guid, Guid> map) => scene.Subtree(root).Select(source =>
    {
        SceneNode copy = source switch
        {
            SceneGroup g => g with
            {
                Id = map[g.Id], Children = [.. g.Children.Select(c => map[c])],
                Structure = g.Structure is { } info ? new([.. info.Properties.Select(p => p with { Targets = [.. p.Targets.Select(t => map.GetValueOrDefault(t, t))] })]) : null,
            },
            // 一緒に写した物を指すカメラと関節は、写した側を指す。
            SceneObject o => Redirect(o, id => map.GetValueOrDefault(id, id)) with { Id = map[o.Id] },
            _ => throw new ArgumentOutOfRangeException(nameof(root)),
        };
        return source.Id == root ? copy : copy with { Parent = map[source.Parent!.Value] };
    });

    /// <summary>学んだ動きを持たないシーン。学習結果の中に、前の学習結果を重ねて持たないために使う。</summary>
    public static Scene WithoutSkills(Scene scene)
    {
        foreach (var node in scene.Nodes.Values.Where(n => n.Skill is not null).ToList())
            scene = scene.Set(node with { Skill = null });
        return scene;
    }

    /// <summary>グループを、それだけを持つシーンとして取り出す。位置と向きはワールド座標のまま。</summary>
    /// <exception cref="SceneEditException">グループではない。</exception>
    public static Scene Extract(Scene scene, Guid id, bool single = false)
    {
        // single では、グループに入っていない物1つも取り出せる。
        if (Find(scene, id) is not SceneGroup && !single)
            throw Fail(id, null, "グループを選んでください", "Select a group");
        var part = Scene.Create() with { Roots = [id] };
        foreach (var node in scene.Subtree(id))
            part = part.Set(node);
        part = part.Set(part.Nodes[id] with { Parent = null, Pose = scene.WorldPose(id) });
        // グループの外にある注視対象は、持ち出せない。外の物とつなぐ関節は、グループに含めない。
        if (part.Nodes.Values.Where(n => Joined(n).Any(j => !scene.Subtree(id).Any(m => m.Id == j))).Select(n => n.Id).ToImmutableArray() is { IsEmpty: false } outside)
            part = Delete(part, outside).Scene;
        foreach (var node in part.Nodes.Values.OfType<SceneObject>())
            part = part.Set(Redirect(node, target => part.Nodes.ContainsKey(target) ? target : null));
        var keys = part.Nodes.Values.Select(Materials.Of).ToHashSet();
        part = part with
        {
            Materials = [.. scene.Materials.Where(m => keys.Contains(m.Key))],
            Frictions = [.. scene.Frictions.Where(p => keys.Contains(p.A) && keys.Contains(p.B))],
        };
        return part with { Meshes = SceneMeshes.Used(part).Where(scene.Meshes.ContainsKey).ToImmutableDictionary(k => k, k => scene.Meshes[k]) };
    }

    /// <summary>表示名と英名が、ほかの作ったメッシュと重ならないようにして加える。</summary>
    private static Scene AddMesh(Scene scene, Scene part)
    {
        var root = part.Nodes[part.Roots[0]];
        var names = scene.Library.Select(p => p.Nodes[p.Roots[0]].Name).ToHashSet();
        var codes = scene.Library.Select(p => p.Nodes[p.Roots[0]].Code).ToHashSet();
        var name = names.Contains(root.Name) ? NextName(root.Name, names) : root.Name;
        var code = codes.Contains(root.Code) ? NextName(root.Code, codes).Replace(" ", "") : root.Code;
        return scene with
        {
            Meshes = scene.Meshes.SetItems(part.Meshes),
            Library = scene.Library.Add((part with { Meshes = ImmutableDictionary<string, Mesh>.Empty }).Set(root with { Name = name, Code = code })),
        };
    }

    /// <summary>取り込む物が持つ材質を加える。同じ名前で中身の違う材質がある時は、別の名前にする。</summary>
    private static Scene Adopt(ref Scene scene, Scene part)
    {
        var renamed = new Dictionary<string, string>();
        foreach (var material in part.Materials)
        {
            if (scene.Materials.FirstOrDefault(m => m.Key == material.Key) is { } same && same == material)
                continue;
            var key = material.Key;
            for (var n = 1; scene.Materials.Any(m => m.Key == key); n++)
                key = $"m{n}";
            renamed[material.Key] = key;
            scene = scene with { Materials = scene.Materials.Add(material with { Key = key }) };
        }
        string Now(string key) => renamed.GetValueOrDefault(key, key);
        foreach (var pair in part.Frictions)
        {
            var (a, b) = Materials.Pair(Now(pair.A), Now(pair.B));
            if (!scene.Frictions.Any(p => p.A == a && p.B == b))
                scene = scene with { Frictions = scene.Frictions.Add(pair with { A = a, B = b }) };
        }
        if (renamed.Count == 0)
            return part;
        foreach (var node in part.Nodes.Values.OfType<SceneObject>().Where(n => renamed.ContainsKey(Materials.Of(n))).ToArray())
        {
            var trait = node.Trait(TraitKeys.Dynamics)!;
            part = part.Set(node with { Traits = node.Traits.Replace(trait, trait.With("material", new PropertyValue.Text(Now(Materials.Of(node))))) });
        }
        return part;
    }

    private static EditResult InsertGroup(Scene scene, SceneEdit.InsertGroup e)
    {
        var part = Adopt(ref scene, e.Part);
        var root = part.Roots[0];
        var map = part.Subtree(root).ToDictionary(n => n.Id, _ => Guid.NewGuid());
        map[root] = e.Id;
        if (scene.Nodes.ContainsKey(e.Id))
            throw Fail(e.Id, null, "同じ ID の要素が既にあります", "An element with the same ID already exists");
        foreach (var copy in Copy(part, root, map))
            scene = scene.Set(copy);
        scene = scene with { Meshes = scene.Meshes.SetItems(part.Meshes) };
        var top = scene.Nodes[e.Id];
        var used = scene.Roots.Select(id => scene.Nodes[id].Name).ToHashSet();
        scene = scene.Set(top with { Name = used.Contains(top.Name) ? NextName(top.Name, used) : top.Name, Pose = top.Pose with { Position = top.Pose.Position + e.Offset } })
            .SetChildren(null, scene.Roots.Add(e.Id));
        return new(scene, IsPhysical(scene, e.Id));
    }

    private static EditResult Move(Scene scene, ImmutableArray<Guid> ids, Guid? parent, int index)
    {
        CheckParent(scene, parent);
        var tops = Topmost(scene, ids);
        for (var p = parent; p is { } current; p = scene.Nodes[current].Parent)
            if (tops.Contains(current))
                throw Fail(current, null, "グループを自分の中へは移動できません", "A group cannot be moved into itself");

        var reset = false;
        var parentPose = parent is { } target ? scene.WorldPose(target) : Pose.Identity;
        var before = tops.ToDictionary(id => id, id => (Pose: scene.WorldPose(id), Unified: OuterUnified(scene, scene.Nodes[id].Parent)));
        foreach (var id in tops)
        {
            var old = scene.Nodes[id].Parent;
            scene = scene.SetChildren(old, scene.ChildrenOf(old).Remove(id));
        }
        var siblings = scene.ChildrenOf(parent);
        scene = scene.SetChildren(parent, siblings.InsertRange(Math.Clamp(index, 0, siblings.Length), tops));
        foreach (var id in tops)
        {
            var node = scene.Nodes[id];
            // 親が同じなら姿勢を計算し直さない。丸め誤差を溜めないため。
            if (node.Parent != parent)
                scene = scene.Set(node with { Parent = parent, Pose = parentPose.Inverse() * before[id].Pose });
            reset |= before[id].Unified != OuterUnified(scene, parent) && IsPhysical(scene, id);
        }
        return new(scene, reset);
    }

    private static EditResult Group(Scene scene, SceneEdit.Group e)
    {
        var tops = Topmost(scene, e.Ids);
        if (tops.IsEmpty)
            throw Fail(null, null, "グループにする要素を選んでください", "Select elements to group");
        var parent = scene.Nodes[tops[0]].Parent;
        var index = scene.ChildrenOf(parent).Take(scene.ChildrenOf(parent).IndexOf(tops[0])).Count(id => !tops.Contains(id));
        var center = tops.Aggregate(Vector3D.Zero, (sum, id) => sum + scene.WorldPose(id).Position) * (1.0 / tops.Length);
        var parentPose = parent is { } p ? scene.WorldPose(p) : Pose.Identity;
        var group = new SceneGroup(e.Id, CheckName(e.Name)) { Pose = new(parentPose.Inverse().Transform(center), QuaternionD.Identity) };
        scene = Insert(scene, group, parent);
        var moved = Move(scene, tops, e.Id, 0);
        return new(Move(moved.Scene, [e.Id], parent, index).Scene, moved.RequiresReset);
    }

    /// <summary>他の選択要素の子孫を除き、ツリー順に並べる。</summary>
    private static ImmutableArray<Guid> Topmost(Scene scene, ImmutableArray<Guid> ids)
    {
        var set = ids.ToHashSet();
        foreach (var id in set)
            Find(scene, id);
        return [.. scene.InTreeOrder().Select(n => n.Id).Where(set.Contains).Where(id =>
        {
            for (var p = scene.Nodes[id].Parent; p is { } current; p = scene.Nodes[current].Parent)
                if (set.Contains(current))
                    return false;
            return true;
        })];
    }

    private static Guid? OuterUnified(Scene scene, Guid? parent) => parent is { } id ? scene.UnifiedRoot(id) : null;

    private static bool IsPhysical(Scene scene, Guid id) => scene.Subtree(id).Any(n => n is SceneObject { IsPhysical: true });

    private static string NextName(string name, IEnumerable<string> used)
    {
        var taken = used.ToHashSet();
        var stem = name.TrimEnd("0123456789".ToCharArray());
        var digits = name.Length - stem.Length;
        var number = digits is > 0 and < 9 ? int.Parse(name[stem.Length..]) : 1;
        if (digits is 0 or >= 9)
            (stem, digits) = (name + " ", 1);
        string candidate;
        do candidate = stem + (++number).ToString().PadLeft(digits, '0');
        while (taken.Contains(candidate));
        return candidate;
    }

    private static void CheckParent(Scene scene, Guid? parent)
    {
        if (parent is { } id && Find(scene, id) is not SceneGroup)
            throw Fail(id, null, "親にできるのはグループだけです", "Only groups can contain other elements");
    }

    private static string CheckName(string name) => string.IsNullOrWhiteSpace(name)
        ? throw Fail(null, "name", "名前を入力してください", "Enter a name")
        : name.Trim();

    private static SceneNode Find(Scene scene, Guid id) => scene.Nodes.GetValueOrDefault(id)
        ?? throw Fail(id, null, "要素が見つかりません", "The element does not exist");

    private static SceneObject FindObject(Scene scene, Guid id) => Find(scene, id) as SceneObject
        ?? throw Fail(id, null, "オブジェクトにだけ設定できます", "This applies only to objects");

    private static TraitDefinition FindTrait(Scene scene, Guid id, string key)
    {
        var definition = SchemaCatalog.Find(key) ?? throw Fail(id, key, "特性が見つかりません", "Unknown trait");
        return definition;
    }

    private static Trait RequireTrait(SceneObject node, string key) => node.Trait(key)
        ?? throw Fail(node.Id, key, "この特性は付いていません", "The object does not have this trait");

    private static SceneEditException Fail(Guid? id, string? property, string ja, string en) => new(new(id, property, new(ja, en)));
}
