using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>決めた時刻に決めた視点を通る、滑らかなカメラの動き。</summary>
public sealed class CameraPath
{
    private readonly ImmutableArray<(double Time, double[] Values)> keys;

    /// <param name="keys">時刻と視点。1つ以上。同じ時刻のものは、後のものを使う。</param>
    public CameraPath(IEnumerable<(double Time, FreeCamera Camera)> keys)
    {
        var sorted = keys.GroupBy(k => k.Time).OrderBy(g => g.Key).Select(g => (g.Key, g.Last().Camera)).ToList();
        if (sorted.Count == 0)
            throw new ArgumentException("視点が1つも無い", nameof(keys));
        var turn = sorted[0].Camera.Azimuth;
        this.keys = [.. sorted.Select(k =>
        {
            var c = k.Camera;
            // 方位角は近い方へ回る。距離は比で変え、近づく速さが急に変わって見えないようにする。
            turn += Math.IEEERemainder(c.Azimuth - turn, 2 * Math.PI);
            return (k.Key, new[] { c.Target.X, c.Target.Y, c.Target.Z, Math.Log(c.Distance), turn, c.Elevation, c.Fov });
        })];
    }

    /// <summary>範囲の外では、端の視点のままにする。</summary>
    public FreeCamera At(double time)
    {
        var next = 0;
        while (next < keys.Length && keys[next].Time <= time)
            next++;
        var v = next == 0 ? keys[0].Values : next == keys.Length ? keys[^1].Values : Between(next - 1, time);
        return new(new(v[0], v[1], v[2]), Math.Exp(v[3]), v[4], v[5], v[6]);
    }

    /// <summary>前後の視点への傾きから決める3次式。値は両端の間に収め、行き過ぎないようにする。</summary>
    private double[] Between(int i, double time)
    {
        var (a, b) = (keys[i], keys[i + 1]);
        var length = b.Time - a.Time;
        var t = (time - a.Time) / length;
        return [.. a.Values.Select((from, n) =>
        {
            var to = b.Values[n];
            var (start, end) = (Slope(i, n) * length, Slope(i + 1, n) * length);
            return (1 + 2 * t) * (1 - t) * (1 - t) * from + t * (1 - t) * (1 - t) * start + t * t * (3 - 2 * t) * to - t * t * (1 - t) * end;
        })];
    }

    /// <summary>前後の区間の傾きの調和平均。端と、向きが変わる所では 0 とし、止まってから動く。</summary>
    private double Slope(int i, int n)
    {
        if (i == 0 || i == keys.Length - 1)
            return 0;
        double Rate(int j) => (keys[j + 1].Values[n] - keys[j].Values[n]) / (keys[j + 1].Time - keys[j].Time);
        var (before, after) = (Rate(i - 1), Rate(i));
        return before * after <= 0 ? 0 : 2 * before * after / (before + after);
    }
}
