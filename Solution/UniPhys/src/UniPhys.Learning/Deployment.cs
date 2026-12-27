using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Learning;

/// <summary>学習結果を、学んだ物を持たないシーンへ呼び出す。</summary>
public static class Deployment
{
    /// <summary>
    /// シーンに足りない、学んだ物（動かす関節を含むグループ。ロボットなど）。どの関節もシーンに無い時に、ユニットから取り出す。
    /// 関節がシーンにそろっていれば空。一部だけある時も空で、足りない名前は、動かす時の間違いとして知らせる。
    /// </summary>
    /// <exception cref="UserCodeException">コードを使えないか、学んだ物がグループにまとまっていない。</exception>
    public static IReadOnlyList<Scene> Missing(Accelerator accelerator, LearnedPolicy policy, Scene scene, Func<string, Mesh?> mesh)
    {
        var (unit, code) = (policy.Setup.Unit, policy.Setup.Code);
        var setup = new Setup();
        UserCode.Compile(code, UserWorld.NamesOf(accelerator, unit, mesh), acting: true).Setup(setup);
        var moved = setup.Moves.Select(m => m.Joint).ToHashSet();
        static List<SceneObject> Moved(Scene of, IEnumerable<string> names)
        {
            var all = of.InTreeOrder().OfType<SceneObject>().Where(o => o.Trait(TraitKeys.Joint) is not null).ToList();
            var full = all.Select(o => CodeNames.Full(of, o.Id)).ToList();
            return [.. names.SelectMany(n => CodeNames.Find(full, n)).Distinct().Select(i => all[i])];
        }
        if (Moved(scene, moved).Count > 0)
            return [];
        var joints = Moved(unit, moved);
        if (joints.Any(j => unit.TopGroup(j.Id) is null))
            throw new UserCodeException("学んだ物を呼び出すには、ユニットで、体と関節を1つのグループにまとめてから学習してください");
        return [.. joints.Select(j => unit.TopGroup(j.Id)!.Value).Distinct().Select(g => SceneEditor.Extract(unit, g))];
    }
}
