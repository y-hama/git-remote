using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Learning;

/// <summary>方策の網の形。重みは、層ごとに「出力ごとの、入力の重みと定数」が並び、最後に行動ごとの値が続く。</summary>
/// <param name="Heads">行動1つあたりの出力の数。</param>
/// <param name="Extra">行動1つあたりの、網の外で学ぶ値の数。</param>
public sealed record PolicyShape(IReadOnlyList<int> Hidden, int Heads, int Extra);

/// <summary>学習手法。どれも、同じ世界（<see cref="ILearningWorld"/>）を相手にする。</summary>
public interface ITrainer : IDisposable
{
    /// <summary>今までに学習した回数。</summary>
    int Round { get; }
    /// <summary>1回の学習で、世界ごとに何回判断して経験を集めるか。</summary>
    int Steps { get; }
    /// <summary>経験を集めて、1回学習する。</summary>
    void Learn();
    /// <summary>方策の重みと、観測をそろえる値の写し。</summary>
    (float[] Weights, float[] Statistics) Export();
    /// <summary>同じ形の方策の写しを受け取る。</summary>
    void Import((float[] Weights, float[] Statistics) from);
    /// <summary>方策の網の形。引き継ぐ時に、重みの並びを組み替えるのに使う。</summary>
    PolicyShape Shape { get; }
    /// <summary>前に学んだ方策から学習を続ける。経験を集める前に呼ぶ。</summary>
    void Continue((float[] Weights, float[] Statistics) from);
    /// <summary>試す動きを付けずに、今の方策の行動を求める。</summary>
    void Decide(ArrayView<float> observation, ArrayView<float> to, int rows);
    /// <summary>最後の学習の記録を CPU へ写す。</summary>
    Progress Read();
}

public static class Trainers
{
    /// <summary>学習設定の手法で、学習する側を作る。</summary>
    public static ITrainer Create(Accelerator accelerator, ILearningWorld world, string method, int seed) =>
        method == UniPhys.Core.LearningMethods.Sac ? new SacTrainer(accelerator, world, new(Seed: seed)) : new PpoTrainer(accelerator, world, new(Seed: seed));

    /// <summary>方策を動かすだけの時（学習しない）。経験を置く場所を小さくする。</summary>
    public static ITrainer Follower(Accelerator accelerator, ILearningWorld world, string method, int seed)
    {
        if (method == UniPhys.Core.LearningMethods.Sac)
            return new SacTrainer(accelerator, world, new(Seed: seed, Memory: 2 * world.Worlds, Batch: 1));
        var settings = new PpoSettings(Seed: seed);
        return new PpoTrainer(accelerator, world, settings with { Steps = settings.Batches });
    }
}
