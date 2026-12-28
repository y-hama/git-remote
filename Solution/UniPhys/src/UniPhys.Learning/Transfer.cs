using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Learning;

/// <summary>
/// 学習結果の応用。ある学習で得た方策を、別の学習（別のユニット、報酬、見せる値、動かす関節）の出発点にする（D-267）。
/// 見せる値は呼び名で、行動は関節の名前で対応づける。対応する物はそのまま引き継ぎ、新しい値の重みは 0、新しい行動は初めの値から学ぶ。
/// </summary>
public static class Transfer
{
    /// <summary>trainer が、from の方策から学習を続けるようにする。経験を集める前に呼ぶ。</summary>
    /// <param name="accelerator">前の学習の形を調べる CPU のデバイス。</param>
    /// <exception cref="UserCodeException">手法が違うか、対応する値か行動が1つも無い。</exception>
    public static void Continue(ITrainer trainer, UserWorld world, Accelerator accelerator, LearnedPolicy from, Func<string, MeshBvh?> meshes, string method = LearningMethods.Ppo, Func<string, string>? trained = null)
    {
        var p = from.Setup.Properties;
        if (p.Method != method)
            throw new UserCodeException($"学習結果を引き継げません。学習手法が違います（前は {LearningMethods.Title(p.Method)}、今は {LearningMethods.Title(method)}）");
        using var before = new UserWorld(accelerator, from.Setup.Unit, from.Setup.Code, p, meshes, f => meshes(f)?.Mesh, 1);
        // 体に持たせた動きは、名前を変えた写しでも、学んだ時の名前で対応づける。
        trained ??= name => name;
        string Then(string key) => key.StartsWith('@') && key.LastIndexOf('#') is var at and > 0 ? $"@{UserWorld.Renamed(key[1..at], trained)}{key[at..]}" : key;
        var inputs = Matches(before.ObservationNames(), [.. world.ObservationNames().Select(Then)]);
        var actions = Matches(before.ActionJoints, [.. world.ActionJoints.Select(a => UserWorld.Renamed(a, trained))]);
        if (inputs.All(i => i < 0) || actions.All(a => a < 0))
            throw new UserCodeException("学習結果を引き継げません。方策に見せる値か、動かす関節に、前の学習と対応する物が1つもありません");
        var (weights, statistics) = trainer.Export();
        trainer.Continue(Remap((from.Weights, from.Statistics), (weights, statistics), trainer.Shape, inputs, before.Observations, actions, before.Actions));
    }

    /// <summary>今の呼び名ごとの、前の番号。無ければ -1。</summary>
    public static int[] Matches(IReadOnlyList<string> before, IReadOnlyList<string> now)
    {
        var at = before.Index().ToDictionary(e => e.Item, e => e.Index);
        return [.. now.Select(n => at.GetValueOrDefault(n, -1))];
    }

    /// <summary>前の方策の重みを、今の形に組み替える。fresh は今の形の初めの値。</summary>
    internal static (float[] Weights, float[] Statistics) Remap((float[] Weights, float[] Statistics) old, (float[] Weights, float[] Statistics) fresh,
        PolicyShape shape, int[] inputs, int oldInputs, int[] actions, int oldActions)
    {
        int newInputs = inputs.Length, newActions = actions.Length;
        var weights = fresh.Weights.ToArray();
        int[] before = [oldInputs, .. shape.Hidden, shape.Heads * oldActions], now = [newInputs, .. shape.Hidden, shape.Heads * newActions];
        int from = 0, to = 0;
        for (var layer = 0; layer + 1 < now.Length; layer++)
        {
            var (first, last) = (layer == 0, layer + 2 == now.Length);
            for (var o = 0; o < now[layer + 1]; o++)
            {
                var row = !last ? o : actions[o % newActions] is >= 0 and var a ? o / newActions * oldActions + a : -1;
                if (row < 0)
                    continue;
                int source = from + row * (before[layer] + 1), target = to + o * (now[layer] + 1);
                for (var i = 0; i < now[layer]; i++)
                {
                    var column = first ? inputs[i] : i;
                    weights[target + i] = column < 0 ? 0 : old.Weights[source + column];
                }
                weights[target + now[layer]] = old.Weights[source + before[layer]];
            }
            from += before[layer + 1] * (before[layer] + 1);
            to += now[layer + 1] * (now[layer] + 1);
        }
        if (from + shape.Extra * oldActions != old.Weights.Length || to + shape.Extra * newActions != weights.Length)
            throw new UserCodeException("学習結果を引き継げません。方策の網の大きさが違います");
        for (var e = 0; e < shape.Extra * newActions; e++)
            if (actions[e % newActions] is >= 0 and var a)
                weights[to + e] = old.Weights[from + e / newActions * oldActions + a];
        // 新しい値は、平均 0、分散 1 から覚え始める。
        float[] statistics = [.. inputs.Select(i => i < 0 ? 0 : old.Statistics[i]), .. inputs.Select(i => i < 0 ? 1 : old.Statistics[oldInputs + i])];
        return (weights, statistics);
    }
}
