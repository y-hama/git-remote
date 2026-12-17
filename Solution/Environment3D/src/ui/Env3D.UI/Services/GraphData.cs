using Env3D.Protocol;

namespace Env3D.UI.Services;

/// <summary>uPlot に渡すグラフのデータ (旧 graphData.ts)。x はステップ、y は監視量ごとの相対誤差。値がなければ null。</summary>
public static class GraphData
{
    /// <summary>対数軸に載せるため、0 以下の値はこの値に置き換える。</summary>
    public const double LogFloor = 1e-17;

    public static double?[][] Build(IReadOnlyList<InvariantSeries> series, double notice, double warning)
    {
        var steps = series.SelectMany(s => s.Points.Select(p => p.Step)).Distinct().OrderBy(x => x).ToArray();
        var index = steps.Select((s, i) => (s, i)).ToDictionary(x => x.s, x => x.i);
        var result = new List<double?[]> { steps.Select(s => (double?)s).ToArray() };
        foreach (var s in series)
        {
            var y = new double?[steps.Length];
            foreach (var p in s.Points)
                y[index[p.Step]] = double.IsFinite(p.Error) ? Math.Max(p.Error, LogFloor) : null;
            result.Add(y);
        }
        result.Add(steps.Select(_ => (double?)notice).ToArray());
        result.Add(steps.Select(_ => (double?)warning).ToArray());
        return result.ToArray();
    }
}
