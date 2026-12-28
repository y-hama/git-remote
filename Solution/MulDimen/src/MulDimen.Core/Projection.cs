namespace MulDimen.Core;

/// <summary>
/// n 次元の点を3次元へ移す。最後の軸から1つずつ、次元が3になるまで取り除く。
/// 透視投影では、取り除く軸の上の、原点から Distance だけ離れた所から見る。
/// </summary>
/// <param name="Perspective">false は平行投影で、取り除く軸の値を捨てるだけ。</param>
/// <param name="Distance">視点の距離。図形を囲む球の半径（1）より大きくする。</param>
public sealed record Projection(bool Perspective, double Distance)
{
    public const double MinDistance = 1.1, MaxDistance = 20;

    public double[] Apply(double[] point)
    {
        var p = (double[])point.Clone();
        if (Perspective)
        {
            // 半径 1 の球は、投影すると半径 d/√(d²-1) に広がる。半径 1 に戻し、距離や次元で見える大きさが変わらないようにする。
            var keep = Math.Sqrt(Distance * Distance - 1);
            for (var last = p.Length - 1; last >= 3; last--)
            {
                var scale = keep / (Distance - p[last]);
                for (var i = 0; i < last; i++)
                    p[i] *= scale;
            }
        }
        return [Get(p, 0), Get(p, 1), Get(p, 2)];
    }

    private static double Get(double[] p, int i) => i < p.Length ? p[i] : 0;
}
