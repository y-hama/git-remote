using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Learning;

/// <summary>行動が動かすもの。関節と、力を出させる物の名前。</summary>
internal sealed record ActionTargets(IReadOnlyList<string> Joints, IReadOnlyList<string> Pushed)
{
    public static ActionTargets Of(Setup setup) => new([.. setup.Joints.Distinct()], [.. setup.Pushed.Distinct()]);

    /// <summary>scene の中の、当たる関節と物。</summary>
    public IReadOnlyList<Guid> Find(Scene scene)
    {
        var objects = scene.InTreeOrder().OfType<SceneObject>().ToList();
        List<Guid> found = [.. Matches([.. objects.Where(o => o.Trait(TraitKeys.Joint) is not null).Select(o => o.Id)], Joints)];
        if (Pushed.Count > 0)
            found.AddRange(Matches([.. scene.InTreeOrder().Where(n => n is SceneGroup { Unified: true } || n is SceneObject o && o.Trait(TraitKeys.Dynamics) is not null).Select(n => n.Id)], Pushed));
        return [.. found.Distinct()];

        IEnumerable<Guid> Matches(Guid[] ids, IReadOnlyList<string> names)
        {
            string[] full = [.. ids.Select(id => CodeNames.Full(scene, id))];
            return names.SelectMany(n => CodeNames.Find(full, n)).Select(i => ids[i]);
        }
    }
}

/// <summary>1つの方策と、それが「自分の体」として指すもの。Own が null なら、シーンの名前のまま指す。</summary>
public sealed record Mind(LearnedPolicy Policy, IReadOnlyDictionary<Guid, string>? Own);

/// <summary>前の学習を引き継ぐための、体が持つ学んだ動き。</summary>
/// <param name="Trained">今のシーンでの名前を、学んだ時の名前にする。</param>
public sealed record Inherited(LearnedPolicy Policy, Func<string, string> Trained, string Title);

/// <summary>
/// 学んだ動きは、体（物かグループ）の持ち物。学習結果を体に持たせると、体を保存して別のユニットやシーンに置いた時に一緒に付いていき、
/// そのまま動き、そこでの学習もその動きから始まる。どんな体とコードにも同じように働く。
/// </summary>
public static class Skills
{
    /// <summary>
    /// 学習結果の動きを持たせる、シーンの中の体と、持たせるもの。学んだ物が1つの体（Structure かグループ）にまとまっていないか、
    /// シーンに無ければ空。
    /// </summary>
    /// <exception cref="UserCodeException">学習結果のコードを使えない。</exception>
    public static IReadOnlyList<(Guid Body, Skill Skill)> Attach(Accelerator accelerator, LearnedPolicy policy, Scene scene, Func<string, Mesh?> mesh)
    {
        var (unit, code) = (policy.Setup.Unit, policy.Setup.Code);
        var moved = Moved(accelerator, unit, code, mesh);
        var trained = moved.Find(unit).Select(j => BodyOf(unit, j)).Distinct().ToList();
        if (trained is not [{ } body])
            return [];
        var title = RecordedResult.TitleOf(code) is { Length: > 0 } t ? t : "学んだ動き";
        var skill = new Skill(title, [.. unit.Subtree(body).Select(n => CodeNames.Full(unit, n.Id))], policy.ToJson());
        return [.. moved.Find(scene).Select(j => BodyOf(scene, j)).Distinct().OfType<Guid>().Select(id => (id, skill))];
    }

    /// <summary>
    /// 学んだ動きが、周りに空気や水が無いと成り立たない理由。無くても動くなら null。
    /// 媒質から力を受ける行動を増やす時は、ここに足すと、画面の知らせも出る。
    /// </summary>
    /// <exception cref="UserCodeException">学習結果のコードを使えない。</exception>
    public static LocalizedText? NeedsMedium(Accelerator accelerator, string policy, Func<string, Mesh?> mesh)
    {
        var learned = LearnedPolicy.Parse(policy).Setup;
        var setup = new Setup();
        UserCode.Compile(learned.Code, UserWorld.NamesOf(accelerator, learned.Unit, mesh), acting: true).Setup(setup);
        return setup.Moves.Any(m => m.Thrust?.Blades is not null) ? new("回る羽根は、周りに空気か水が無いと力が出ません", "Rotors produce no force without air or water around them") : null;
    }

    /// <summary>シーンの体が持つ動き。</summary>
    /// <exception cref="SceneFormatException">持っている中身が壊れている。</exception>
    public static IReadOnlyList<Mind> Minds(Scene scene) =>
        [.. scene.InTreeOrder().Where(n => n.Skill is not null).Select(n => new Mind(LearnedPolicy.Parse(n.Skill!.Policy), Own(scene, n)))];

    /// <summary>
    /// 学んだ動きを持つ体の、置いた場所。学んだ時の水平の位置（Trained）と、そこから今の場所までのずれ（Offset）。
    /// 体に持たせた動きでなければ null。
    /// </summary>
    public static ((float X, float Y) Offset, (float X, float Y) Trained)? Placement(Scene scene, Mind mind)
    {
        if (mind.Own is null || scene.InTreeOrder().FirstOrDefault(n => n.Skill is not null && mind.Own.ContainsKey(n.Id)) is not { Skill: { Parts: [var name, ..] } } body)
            return null;
        var unit = mind.Policy.Setup.Unit;
        if (unit.InTreeOrder().FirstOrDefault(n => CodeNames.Full(unit, n.Id) == name) is not { } trained)
            return null;
        var (from, to) = (unit.WorldPose(trained.Id).Position, scene.WorldPose(body.Id).Position);
        return (((float)(to.X - from.X), (float)(to.Y - from.Y)), ((float)from.X, (float)from.Y));
    }

    /// <summary>code が動かす関節を持つ体が、学んだ動きを持っていれば、それ。複数あれば、動かす関節の多い体のもの。</summary>
    /// <exception cref="UserCodeException">コードを使えない。</exception>
    public static Inherited? Inherit(Accelerator accelerator, Scene unit, string code, Func<string, Mesh?> mesh)
    {
        if (unit.Nodes.Values.All(n => n.Skill is null))
            return null;
        var holder = Moved(accelerator, unit, code, mesh).Find(unit).Select(j => Holder(unit, j)).OfType<Guid>().GroupBy(id => id).OrderByDescending(g => g.Count()).FirstOrDefault()?.Key;
        if (holder is not { } id || unit.Nodes[id] is not { Skill: { } skill } node || Own(unit, node) is not { } own)
            return null;
        var trained = own.ToDictionary(e => CodeNames.Full(unit, e.Key), e => e.Value);
        return new(LearnedPolicy.Parse(skill.Policy), name => trained.GetValueOrDefault(name, name), skill.Title);
    }

    // 体の中の形が、学んだ時と同じ数の要素なら、順に対応づける。
    private static IReadOnlyDictionary<Guid, string>? Own(Scene scene, SceneNode body)
    {
        var parts = scene.Subtree(body.Id).Select(n => n.Id).ToList();
        return parts.Count == body.Skill!.Parts.Length ? parts.Zip(body.Skill.Parts).ToDictionary(e => e.First, e => e.Second) : null;
    }

    private static ActionTargets Moved(Accelerator accelerator, Scene unit, string code, Func<string, Mesh?> mesh)
    {
        var setup = new Setup();
        UserCode.Compile(code, UserWorld.NamesOf(accelerator, unit, mesh), acting: true).Setup(setup);
        return ActionTargets.Of(setup);
    }

    /// <summary>
    /// 体。関節や力を出す物を含む、すぐ外側の Structure。無ければ、最も外側のグループ。力を出す物がどれにも入っていなければ、その物自身。
    /// </summary>
    private static Guid? BodyOf(Scene scene, Guid id) =>
        CodeNames.Scope(scene, id) ?? scene.TopGroup(id) ?? (scene.Nodes[id] is SceneObject o && o.Trait(TraitKeys.Joint) is not null ? null : id);

    private static Guid? Holder(Scene scene, Guid id)
    {
        for (Guid? at = id; at is { } current; at = scene.Nodes[current].Parent)
            if (scene.Nodes[current].Skill is not null)
                return current;
        return null;
    }
}
