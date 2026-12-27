using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Learning;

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
        var trained = Joints(unit, moved).Select(j => BodyOf(unit, j.Id)).Distinct().ToList();
        if (trained is not [{ } body])
            return [];
        var title = RecordedResult.TitleOf(code) is { Length: > 0 } t ? t : "学んだ動き";
        var skill = new Skill(title, [.. unit.Subtree(body).Select(n => CodeNames.Full(unit, n.Id))], policy.ToJson());
        return [.. Joints(scene, moved).Select(j => BodyOf(scene, j.Id)).Distinct().OfType<Guid>().Select(id => (id, skill))];
    }

    /// <summary>シーンの体が持つ動き。</summary>
    /// <exception cref="SceneFormatException">持っている中身が壊れている。</exception>
    public static IReadOnlyList<Mind> Minds(Scene scene) =>
        [.. scene.InTreeOrder().Where(n => n.Skill is not null).Select(n => new Mind(LearnedPolicy.Parse(n.Skill!.Policy), Own(scene, n)))];

    /// <summary>code が動かす関節を持つ体が、学んだ動きを持っていれば、それ。複数あれば、動かす関節の多い体のもの。</summary>
    /// <exception cref="UserCodeException">コードを使えない。</exception>
    public static Inherited? Inherit(Accelerator accelerator, Scene unit, string code, Func<string, Mesh?> mesh)
    {
        if (unit.Nodes.Values.All(n => n.Skill is null))
            return null;
        var joints = Joints(unit, Moved(accelerator, unit, code, mesh));
        var holder = joints.Select(j => Holder(unit, j.Id)).OfType<Guid>().GroupBy(id => id).OrderByDescending(g => g.Count()).FirstOrDefault()?.Key;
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

    private static HashSet<string> Moved(Accelerator accelerator, Scene unit, string code, Func<string, Mesh?> mesh)
    {
        var setup = new Setup();
        UserCode.Compile(code, UserWorld.NamesOf(accelerator, unit, mesh), acting: true).Setup(setup);
        return setup.Moves.Select(m => m.Joint).ToHashSet();
    }

    private static List<SceneObject> Joints(Scene scene, IEnumerable<string> names)
    {
        var all = scene.InTreeOrder().OfType<SceneObject>().Where(o => o.Trait(TraitKeys.Joint) is not null).ToList();
        var full = all.Select(o => CodeNames.Full(scene, o.Id)).ToList();
        return [.. names.SelectMany(n => CodeNames.Find(full, n)).Distinct().Select(i => all[i])];
    }

    /// <summary>関節が属する体。すぐ外側の Structure。無ければ、最も外側のグループ。</summary>
    private static Guid? BodyOf(Scene scene, Guid id) => CodeNames.Scope(scene, id) ?? scene.TopGroup(id);

    private static Guid? Holder(Scene scene, Guid id)
    {
        for (Guid? at = id; at is { } current; at = scene.Nodes[current].Parent)
            if (scene.Nodes[current].Skill is not null)
                return current;
        return null;
    }
}
