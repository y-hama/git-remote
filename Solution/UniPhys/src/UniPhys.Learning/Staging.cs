using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Learning;

/// <summary>段階的な学習。前の段階の学習結果を引き継いで、次の段階を学び始める（D-267）。</summary>
public static class Staging
{
    /// <summary>
    /// trainer が、from の方策から学習を続けるようにする。行動で動かす関節の並びが同じで、方策に見せる値が前と同じか、後ろに足しただけの時に引き継げる。
    /// 足した値の重みは 0 から始めるので、引き継いだ直後の動きは前の段階と同じになる。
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
        if (before.Observations > world.Observations)
            throw new UserCodeException($"学習結果を引き継げません。方策に見せる値が減っています（前は {before.Observations} 個、今は {world.Observations} 個）。前の段階の Observe の値はそのままにして、新しい値は後ろに足してください");
        var (weights, statistics) = trainer.Export();
        var widened = Widen(from.Weights, from.Statistics, before.Observations, world.Observations, trainer.FirstWidth);
        if (weights.Length != widened.Weights.Length || statistics.Length != widened.Statistics.Length)
            throw new UserCodeException("学習結果を引き継げません。方策の網の大きさが違います");
        trainer.Continue(widened);
    }

    /// <summary>方策に見せる値を before 個から after 個に増やす。初めの層は、出力ごとに「値の数の重み、いつも 1 の入力の重み」が並ぶ。</summary>
    internal static (float[] Weights, float[] Statistics) Widen(float[] weights, float[] statistics, int before, int after, int firstWidth)
    {
        var added = after - before;
        if (added == 0 || weights.Length < (before + 1) * firstWidth || statistics.Length != before * 2)
            return (weights, statistics);
        var wide = new float[weights.Length + added * firstWidth];
        for (var o = 0; o < firstWidth; o++)
        {
            weights.AsSpan(o * (before + 1), before).CopyTo(wide.AsSpan(o * (after + 1)));
            wide[o * (after + 1) + after] = weights[o * (before + 1) + before];
        }
        weights.AsSpan((before + 1) * firstWidth).CopyTo(wide.AsSpan((after + 1) * firstWidth));
        // 足した値は、平均 0、分散 1 から覚え始める。
        float[] levels = [.. statistics[..before], .. new float[added], .. statistics[before..], .. Enumerable.Repeat(1f, added)];
        return (wide, levels);
    }
}
