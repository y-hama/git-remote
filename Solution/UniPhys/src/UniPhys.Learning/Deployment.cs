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
        var moved = ActionTargets.Of(setup);
        if (moved.Find(scene).Count > 0)
            return [];
        var targets = moved.Find(unit);
        // 関節はグループにまとまっている必要がある。力を出す物は、1つだけならそのまま呼び出せる。
        if (targets.Any(t => unit.TopGroup(t) is null && unit.Nodes[t] is SceneObject o && o.Trait(TraitKeys.Joint) is not null))
            throw new UserCodeException("学んだ物を呼び出すには、ユニットで、体と関節を1つのグループにまとめてから学習してください");
        return [.. targets.Select(t => unit.TopGroup(t) ?? t).Distinct().Select(id => SceneEditor.Extract(unit, id, single: true))];
    }
}
