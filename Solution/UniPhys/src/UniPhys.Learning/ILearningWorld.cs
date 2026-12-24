using ILGPU;

namespace UniPhys.Learning;

/// <summary>1回の判断の後の、世界の様子。</summary>
public enum WorldEnd
{
    /// <summary>続いている。</summary>
    None,
    /// <summary>失敗か成功で終わった。この先に得られる報酬は無い。</summary>
    Ended,
    /// <summary>時間の区切りで終わった。続けていれば、まだ報酬を得られた。</summary>
    TimedOut,
}

/// <summary>学ぶ相手の世界を、たくさん並べたもの。受け渡しは、すべてデバイスのメモリの中で行う。</summary>
public interface ILearningWorld : IDisposable
{
    int Worlds { get; }
    /// <summary>方策に渡す観測の数。</summary>
    int Observations { get; }
    /// <summary>学習の時だけ、評価する側に渡す観測の数。</summary>
    int States { get; }
    int Actions { get; }

    /// <summary>今の観測を、[世界][項目] の順に書く。</summary>
    void Observe(ArrayView<float> observations, ArrayView<float> states);

    /// <summary>行動して、次の判断まで進める。終わった世界は、初めに戻してから返す。</summary>
    /// <param name="actions">[世界][行動]。おおよそ −1〜1。</param>
    /// <param name="ends">WorldEnd。</param>
    void Act(ArrayView<float> actions, ArrayView<float> rewards, ArrayView<int> ends);
}
