using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>物が時空にある時刻の範囲。特性「時間」が無ければ、いつもある。</summary>
public readonly record struct Lifetime(double Appears, double Vanishes)
{
    public static readonly Lifetime Always = new(0, double.PositiveInfinity);

    public static Lifetime Of(SceneObject node) => node.Trait(TraitKeys.Lifetime) is not { } t ? Always
        : new(t.Real("appear"), t.Text("end") == "at" ? t.Real("disappear") : double.PositiveInfinity);

    public bool Contains(double time) => time >= Appears && time < Vanishes;
    public bool Overlaps(Lifetime other) => Appears < other.Vanishes && other.Appears < Vanishes;
}

/// <summary>再生した状態の履歴。過去の時刻を見る、通り道を描く、光の遅れを描くのに使う。</summary>
/// <remarks>覚える量が上限を超えたら、1つおきに間引く。時刻0からの全体が残り、時刻の細かさが粗くなる。</remarks>
public sealed class History
{
    private const int mostSamples = 1200;
    /// <summary>覚える表面の頂点（温度の格子は6つで1つと数える）の数の上限。約 200 MB。</summary>
    private const long mostVertices = 8_000_000;

    private readonly List<(double Time, WorldView View)> samples = [];
    private long vertices;
    /// <summary>次に覚えるまでの、最も短い間隔 [s]。</summary>
    private double spacing;

    public int Count => samples.Count;
    public double First => samples.Count > 0 ? samples[0].Time : 0;
    public double Last => samples.Count > 0 ? samples[^1].Time : 0;
    /// <summary>覚えている状態の、時刻の間隔の目安 [s]。</summary>
    public double Spacing => samples.Count > 1 ? (Last - First) / (samples.Count - 1) : 0;
    public IReadOnlyList<(double Time, WorldView View)> Samples => samples;

    public void Clear()
    {
        samples.Clear();
        (vertices, spacing) = (0, 0);
    }

    public void Add(double time, WorldView view)
    {
        if (samples.Count > 0 && time < Last)
            Clear();
        // 最後の1つは、いつも最新の状態にする。間隔が詰まっていれば、置き換える。
        if (samples.Count > 1 && Last - samples[^2].Time < spacing || samples.Count > 0 && time == Last)
        {
            vertices -= Size(samples[^1].View);
            samples.RemoveAt(samples.Count - 1);
        }
        samples.Add((time, view));
        vertices += Size(view);
        if (samples.Count <= mostSamples && vertices <= mostVertices || samples.Count <= 2)
            return;
        var kept = samples.Where((_, i) => i % 2 == 0 || i == samples.Count - 1).ToList();
        samples.Clear();
        samples.AddRange(kept);
        vertices = samples.Sum(s => Size(s.View));
        spacing = Spacing;
    }

    private static long Size(WorldView view) => view.Surfaces.Values.Sum(s => (long)s.Vertices.Length) + (view.Heat?.Bodies.Values.Sum(g => (long)g.Kelvin.Length / 6) ?? 0);

    /// <summary>time の時の状態。覚えた状態の間は、位置、向き、形を補う。何も覚えていなければ null。</summary>
    public WorldView? At(double time)
    {
        if (samples.Count == 0)
            return null;
        var after = After(time);
        if (after == 0)
            return samples[0].View;
        if (after == samples.Count)
            return samples[^1].View;
        var (a, b) = (samples[after - 1], samples[after]);
        return WorldView.Between(a.View, b.View, (time - a.Time) / (b.Time - a.Time));
    }

    /// <summary>time より後の、最初の状態の番号。</summary>
    internal int After(double time)
    {
        var (low, high) = (0, samples.Count);
        while (low < high)
        {
            var middle = (low + high) / 2;
            if (samples[middle].Time <= time)
                low = middle + 1;
            else
                high = middle;
        }
        return low;
    }
}
