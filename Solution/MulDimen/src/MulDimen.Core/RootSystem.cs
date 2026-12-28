namespace MulDimen.Core;

/// <summary>
/// 鏡で映し合って閉じる点の集まり（すべて同じ長さのルート系）。基本の点どうしのつながりだけから、整数の計算で作る。
/// </summary>
public static class RootSystem
{
    /// <summary>
    /// 基本の点を 0 から rank-2 まで1列につなぎ、最後の点を、列の端から branch だけ入った点につなぐ。
    /// つながった2点の内積は -1、ほかは 0、自分自身とは 2。
    /// </summary>
    public static Shape Create(string kind, string name, int rank, int branch)
    {
        var product = new int[rank, rank];
        void Join(int a, int b) => product[a, b] = product[b, a] = -1;
        for (var i = 0; i < rank; i++)
            product[i, i] = 2;
        for (var i = 0; i < rank - 2; i++)
            Join(i, i + 1);
        Join(branch, rank - 1);

        var roots = Close(product);
        int Dot(int[] a, int[] b)
        {
            var sum = 0;
            for (var i = 0; i < rank; i++)
                for (var j = 0; j < rank; j++)
                    sum += a[i] * product[i, j] * b[j];
            return sum;
        }
        // 長さ √2 の点どうしは、内積が 1 の時に一番近く、その距離も √2 になる。
        var edges = (from a in Enumerable.Range(0, roots.Count) from b in Enumerable.Range(0, a) where Dot(roots[a], roots[b]) == 1 select (b, a)).ToArray();

        var simple = Coordinates(product);
        var vertices = roots.Select(r =>
        {
            var p = new double[rank];
            for (var i = 0; i < rank; i++)
                for (var k = 0; k < rank; k++)
                    p[k] += r[i] * simple[i][k] / Math.Sqrt(2);
            return p;
        }).ToArray();
        // 基本の点の鏡で順に映す変換（コクセター変換）。回数は、点の数を次元で割った数になる。
        var turn = simple.Select(Mirror).Aggregate(Rotation.Multiply);
        return Shape.Build(kind, name, vertices, edges, turn, roots.Count / rank, "高さ（基本の点を足した数）", [.. roots.Select(r => (double)r.Sum())]);
    }

    /// <summary>基本の点から始め、基本の鏡で映した点を、増えなくなるまで足す。点は、基本の点を何個ずつ足すかで表す。</summary>
    private static List<int[]> Close(int[,] product)
    {
        var rank = product.GetLength(0);
        var found = Enumerable.Range(0, rank).Select(i => Enumerable.Range(0, rank).Select(j => i == j ? 1 : 0).ToArray()).ToList();
        var seen = found.Select(r => string.Join(',', r)).ToHashSet();
        for (var next = 0; next < found.Count; next++)
            for (var i = 0; i < rank; i++)
            {
                var image = (int[])found[next].Clone();
                for (var j = 0; j < rank; j++)
                    image[i] -= found[next][j] * product[j, i];
                if (seen.Add(string.Join(',', image)))
                    found.Add(image);
            }
        return found;
    }

    /// <summary>内積が product になる、基本の点の座標（コレスキー分解）。</summary>
    private static double[][] Coordinates(int[,] product)
    {
        var rank = product.GetLength(0);
        var x = Enumerable.Range(0, rank).Select(_ => new double[rank]).ToArray();
        for (var i = 0; i < rank; i++)
            for (var j = 0; j <= i; j++)
            {
                double rest = product[i, j];
                for (var k = 0; k < j; k++)
                    rest -= x[i][k] * x[j][k];
                x[i][j] = i == j ? Math.Sqrt(rest) : rest / x[j][j];
            }
        return x;
    }

    /// <summary>長さ √2 の点に垂直な鏡で映す行列。</summary>
    private static double[,] Mirror(double[] v)
    {
        var m = Rotation.Identity(v.Length);
        for (var i = 0; i < v.Length; i++)
            for (var j = 0; j < v.Length; j++)
                m[i, j] -= v[i] * v[j];
        return m;
    }
}
