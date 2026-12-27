using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Learning;

/// <summary>段階的な学習。前の段階の学習結果を引き継いで、次の段階を学び始める（D-267）。</summary>
public static class Staging
{
    /// <summary>
    /// trainer が、from の方策から学習を続けるようにする。行動で動かす関節の並びと、方策に見せる値の数が同じ時だけ引き継げる。
    /// 報酬、打ち切り、ばらつき、ユニットの置き方は違ってよい。
    /// </summary>
    /// <param name="accelerator">前の段階の形を調べる CPU のデバイス。</param>
    /// <exception cref="UserCodeException">形が合わない。</exception>
    public static void Continue(ITrainer trainer, UserWorld world, Accelerator accelerator, LearnedPolicy from, Func<string, MeshBvh?> meshes, string method = LearningMethods.Ppo)
    {
        var p = from.Setup.Properties;
        if (p.Method != method)
            throw new UserCodeException($"学習結果を引き継げません。学習手法が違います（前は {LearningMethods.Title(p.Method)}、今は {LearningMethods.Title(method)}）");
        using var before = new UserWorld(accelerator, from.Setup.Unit, from.Setup.Code, p, meshes, f => meshes(f)?.Mesh, 1);
        if (!before.ActionJoints.SequenceEqual(world.ActionJoints))
            throw new UserCodeException($"学習結果を引き継げません。行動で動かす関節が違います。前: {string.Join(", ", before.ActionJoints)}／今: {string.Join(", ", world.ActionJoints)}");
        if (before.Observations != world.Observations)
            throw new UserCodeException($"学習結果を引き継げません。方策に見せる値の数が違います（前は {before.Observations} 個、今は {world.Observations} 個）。Observe と See は、段階の間で同じにしてください");
        var (weights, statistics) = trainer.Export();
        if (weights.Length != from.Weights.Length || statistics.Length != from.Statistics.Length)
            throw new UserCodeException("学習結果を引き継げません。方策の網の大きさが違います");
        trainer.Continue((from.Weights, from.Statistics));
    }
}
