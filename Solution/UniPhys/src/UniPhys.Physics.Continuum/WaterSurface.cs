using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>格子ごとの、水が占める割合から、水面を三角形で表す。割合が半分になる所を面とする。</summary>
/// <remarks>隣り合う8つの格子の中心を角とする立方体ごとに点を1つ置き、水の内外の境になる辺ごとに四角形を張る（surface nets）。</remarks>
public static class WaterSurface
{
    private const int SmallGrid = 40_000;

    /// <summary>これより浅い水は描かない [m]。運ぶ計算で床に薄く残る分で、水があるようには見えない厚さ。</summary>
    public const double Thinnest = 1e-4;

    /// <param name="fill">水が占める割合。固体に塞がれた格子では負。並びは x が最も速く変わる。</param>
    /// <param name="origin">格子の並びの角のワールド座標。</param>
    /// <param name="films">固体の上に薄く載った水を、厚さのとおりに描くための値。null なら、割合が半分の所だけを面とする。</param>
    /// <returns>水が見える大きさで残っていなければ null。</returns>
    public static Surface? Of(double[] fill, int nx, int ny, int nz, Vector3D origin, double cellSize, FilmSupport? films = null)
    {
        // 外側に1周り、水の無い格子を足す。
        var (sx, sy, sz) = (nx + 2, ny + 2, nz + 2);
        var values = new double[sx * sy * sz];
        // 小さな格子は、分ける手間の方が大きいので、1つのスレッドで作る。
        var threads = new ParallelOptions { MaxDegreeOfParallelism = values.Length < SmallGrid ? 1 : -1 };
        // 画面に出すたびに作るので、z の層に分けて並列に作り、層の順につなぐ。点と三角形の並びは、順に作った時と同じになる。
        Parallel.For(0, nz, threads, z =>
        {
            for (var y = 0; y < ny; y++)
                for (var x = 0; x < nx; x++)
                {
                    var f = fill[(z * ny + y) * nx + x];
                    values[((z + 1) * sy + y + 1) * sx + x + 1] = f >= 0 ? f : Behind(x, y, z);
                }
        });
        if (films is { } on)
            Lay(values, fill, on, nx, ny, nz, cellSize);
        var layers = new List<Vector3D>[sz - 1];
        var index = new int[values.Length];
        Array.Fill(index, -1);
        int At(int x, int y, int z) => (z * sy + y) * sx + x;
        // 点の番号は、初めは層の中の順番にし、前の層までの数を後から足す。
        Parallel.For(0, sz - 1, threads, z =>
        {
            var found = layers[z] = [];
            for (var y = 0; y < sy - 1; y++)
                for (var x = 0; x < sx - 1; x++)
                {
                    var (sum, count) = (Vector3D.Zero, 0);
                    for (var c = 0; c < 8; c++)
                        for (var axis = 0; axis < 3; axis++)
                        {
                            if ((c >> axis & 1) != 0)
                                continue;
                            var a = new Vector3D(c & 1, c >> 1 & 1, c >> 2);
                            double low = values[At(x + (c & 1), y + (c >> 1 & 1), z + (c >> 2))], high = values[At(x + ((c | 1 << axis) & 1), y + ((c | 1 << axis) >> 1 & 1), z + ((c | 1 << axis) >> 2))];
                            if (low >= 0.5 == high >= 0.5)
                                continue;
                            var t = (0.5 - low) / (high - low);
                            sum += a + new Vector3D(axis == 0 ? t : 0, axis == 1 ? t : 0, axis == 2 ? t : 0);
                            count++;
                        }
                    if (count == 0)
                        continue;
                    index[At(x, y, z)] = found.Count;
                    // 足した1周りの分だけずれる。値は格子の中心にある。
                    found.Add(origin + (new Vector3D(x - 0.5, y - 0.5, z - 0.5) + sum * (1.0 / count)) * cellSize);
                }
        });
        var first = new int[sz];
        for (var z = 0; z < sz - 1; z++)
            first[z + 1] = first[z] + layers[z].Count;
        if (first[sz - 1] == 0)
            return null;
        var points = new Vector3D[first[sz - 1]];
        Parallel.For(0, sz - 1, threads, z =>
        {
            layers[z].CopyTo(points, first[z]);
            for (var i = At(0, 0, z); i < At(0, 0, z + 1); i++)
                if (index[i] >= 0)
                    index[i] += first[z];
        });
        var faces = new List<(int, int, int)>[sz - 2];
        Parallel.For(1, sz - 1, threads, z =>
        {
            var found = faces[z - 1] = [];
            for (var y = 1; y < sy - 1; y++)
                for (var x = 1; x < sx - 1; x++)
                    for (var axis = 0; axis < 3; axis++)
                        for (var side = 0; side < 2; side++)
                        {
                            // 水のある格子から見て、下と上の隣に水が無い所に面を張る。
                            var (dx, dy, dz) = (axis == 0 ? 1 : 0, axis == 1 ? 1 : 0, axis == 2 ? 1 : 0);
                            var way = side * 2 - 1;
                            if (values[At(x, y, z)] < 0.5 || values[At(x + way * dx, y + way * dy, z + way * dz)] >= 0.5)
                                continue;
                            // 辺を囲む4つの立方体。u、v は axis に続く2つの軸。
                            var (bx, by, bz) = (x - (1 - side) * dx, y - (1 - side) * dy, z - (1 - side) * dz);
                            int Cube(int u, int v) => index[At(bx - (axis == 1 ? v : axis == 2 ? u : 0), by - (axis == 0 ? u : axis == 2 ? v : 0), bz - (axis == 0 ? v : axis == 1 ? u : 0))];
                            var (p, q, r, s) = (Cube(1, 1), Cube(0, 1), Cube(0, 0), Cube(1, 0));
                            if (side == 0)
                                (q, s) = (s, q);
                            found.Add((p, q, r));
                            found.Add((p, r, s));
                        }
        });
        (int, int, int)[] triangles = [.. faces.SelectMany(f => f)];
        return new(new(triangles, [.. triangles], points.Length), points);

        // 塞がれた格子の値。水面が固体の中まで続くように、隣の水の平均とする。
        double Behind(int x, int y, int z)
        {
            var (sum, count) = (0.0, 0);
            for (var k = 0; k < 6; k++)
            {
                var way = k % 2 * 2 - 1;
                var (i, j, l) = (x + (k / 2 == 0 ? way : 0), y + (k / 2 == 1 ? way : 0), z + (k / 2 == 2 ? way : 0));
                if (i < 0 || j < 0 || l < 0 || i >= nx || j >= ny || l >= nz || fill[(l * ny + j) * nx + i] is var f && f < 0)
                    continue;
                sum += fill[(l * ny + j) * nx + i];
                count++;
            }
            return count > 0 ? sum / count : 0;
        }
    }

    /// <summary>
    /// 固体の上の浅い水の列は、割合が半分の所では表せない（格子の半分より薄いと消え、まだらになる）。列の水の量から深さを求め、
    /// 面が固体の表面からその深さの所にできるように、値を置き直す。水平な床では、深さが水の量と一致する。斜めの面では近似。
    /// </summary>
    private static void Lay(double[] values, double[] fill, FilmSupport on, int nx, int ny, int nz, double cellSize)
    {
        var (sx, sy) = (nx + 2, ny + 2);
        int[] size = [nx, ny, nz], stride = [1, nx, nx * ny], padded = [1, sx, sx * sy];
        var (axis, way) = (on.UpAxis, on.UpWay);
        var (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        var length = size[axis];
        var thinnest = Thinnest / cellSize;
        for (var a = 0; a < size[u]; a++)
            for (var b = 0; b < size[v]; b++)
            {
                // 列を下から上へたどる。k は下からの番号。
                int Cell(int k) => a * stride[u] + b * stride[v] + (way > 0 ? k : length - 1 - k) * stride[axis];
                int Value(int k) => (a + 1) * padded[u] + (b + 1) * padded[v] + ((way > 0 ? k : length - 1 - k) + 1) * padded[axis];
                double Depth(int k) => fill[Cell(k)] > 0 ? fill[Cell(k)] * on.Room[Cell(k)] : 0;
                for (var k = 1; k < length; k++)
                {
                    if (fill[Cell(k - 1)] >= 0 || fill[Cell(k)] < 0)
                        continue;
                    // 固体のすぐ上から、水のある格子を数える。
                    var (top, depth) = (k, 0.0);
                    while (top < length && top - k <= Deepest && Depth(top) > thinnest)
                        depth += Depth(top++);
                    // 深い水と、上が固体に塞がれた水は、そのままにする。
                    if (top - k > Deepest || top < length && fill[Cell(top)] < 0)
                        continue;
                    if (top == k)
                    {
                        values[Value(k)] = 0;
                        continue;
                    }
                    // 面の高さ。いちばん下の格子の中心から測り、格子の幅を1とする。固体の表面は 0.5 - Room の高さにある。
                    var height = 0.5 - on.Room[Cell(k)] + depth;
                    var last = Math.Max(0, (int)Math.Floor(height));
                    for (var j = 0; j < top - k || j <= last && k + j < length; j++)
                        values[Value(k + j)] = j < last ? 1 : j > last ? 0 : height >= 0 ? 0.5 / (1 - (height - last)) : Below;
                    // 面が格子の中心より下なら、固体の中の値との間に面を置く。
                    values[Value(k - 1)] = height >= 0 ? 1 : (0.5 - Below * (1 + height)) / -height;
                }
            }
    }

    /// <summary>浅いとみなす、固体の上の水の列の格子の数。</summary>
    private const int Deepest = 2;
    /// <summary>面が格子の中心より下にある時の、その格子の値。</summary>
    private const double Below = 0.25;
}

/// <summary>固体の上の薄い水を描くための値。</summary>
/// <param name="Room">格子の、固体に塞がれていない体積の割合。並びは水の割合と同じ。</param>
/// <param name="UpAxis">重力と逆向きに最も近い軸（0: x、1: y、2: z）と、その向き（1 か -1）。</param>
public readonly record struct FilmSupport(double[] Room, int UpAxis, int UpWay);
