namespace UniPhys.Physics.Continuum;

/// <summary>水や気体と作用をやり取りできる弾性体の解き方。</summary>
public interface IElasticMatter : IElasticField, IMatter
{
    /// <summary>水や気体の中に置く。</summary>
    void Wet();

    /// <summary>表面が動くたびに呼ぶ。引数は進んだ時間。まわりの力を求め直すのに使う。</summary>
    Action<double>? Stepped { get; set; }
}
