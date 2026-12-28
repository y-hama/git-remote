namespace MulDimen.Core;

/// <summary>図形を自分自身に重ねる変換から、模様の見やすい姿勢を求める。</summary>
public static class Symmetry
{
    /// <summary>
    /// turn は、互いに垂直な平面をそれぞれ 2πm/order だけ回す。m の小さい平面から順に、軸を2つずつ割り当てた姿勢を返す。
    /// 1、2番目の軸の平面では、turn がちょうど 1/order 回転になるので、order 回対称に見える。
    /// </summary>
    public static double[,] Align(double[,] turn, int order)
    {
        var n = turn.GetLength(0);
        var powers = new List<double[,]> { Rotation.Identity(n) };
        while (powers.Count < order)
            powers.Add(Rotation.Multiply(powers[^1], turn));
        var axes = new List<double[]>();
        for (var m = 1; m <= order / 2; m++)
        {
            // 角度 2πm/order で回る平面への射影。変換を繰り返したものに、その角度の余弦を掛けて足すと、ほかの平面は打ち消し合う。
            var onto = new double[n, n];
            for (var k = 0; k < order; k++)
            {
                var weight = Math.Cos(2 * Math.PI * m * k / order);
                for (var i = 0; i < n; i++)
                    for (var j = 0; j < n; j++)
                        onto[i, j] += weight * powers[k][i, j] / order;
            }
            for (var start = 0; start < n; start++)
            {
                var v = new double[n];
                for (var i = 0; i < n; i++)
                    v[i] = onto[i, start];
                if (Add(axes, v))
                    Add(axes, Rotation.Apply(turn, axes[^1]));
            }
        }
        if (axes.Count != n)
            throw new ArgumentException("変換が、指定の回数で元に戻らないか、動かない方向がある");
        var pose = new double[n, n];
        for (var i = 0; i < n; i++)
            for (var j = 0; j < n; j++)
                pose[i, j] = axes[i][j];
        // 裏返しになっている時は、最後の軸の向きを変え、回転だけで行ける姿勢にする。
        if (Rotation.IsMirrored(pose))
            for (var j = 0; j < n; j++)
                pose[n - 1, j] *= -1;
        return pose;
    }

    /// <summary>これまでの軸に垂直な成分が残っていれば、長さを 1 にして軸に加える。</summary>
    private static bool Add(List<double[]> axes, double[] v)
    {
        // 2回行うと、丸め誤差で残る傾きも消える。
        for (var pass = 0; pass < 2; pass++)
            foreach (var axis in axes)
            {
                var dot = v.Zip(axis, (a, b) => a * b).Sum();
                v = [.. v.Zip(axis, (a, b) => a - dot * b)];
            }
        var length = Math.Sqrt(v.Sum(x => x * x));
        if (length < 1e-6)
            return false;
        axes.Add([.. v.Select(x => x / length)]);
        return true;
    }
}
