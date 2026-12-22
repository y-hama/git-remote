using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>格子ごとの、水が占める割合から、水面を三角形で表す。割合が半分になる所を面とする。</summary>
/// <remarks>隣り合う8つの格子の中心を角とする立方体ごとに点を1つ置き、水の内外の境になる辺ごとに四角形を張る（surface nets）。</remarks>
public static class WaterSurface
{
    /// <param name="fill">水が占める割合。固体に塞がれた格子では負。並びは x が最も速く変わる。</param>
    /// <param name="origin">格子の並びの角のワールド座標。</param>
    /// <returns>水が見える大きさで残っていなければ null。</returns>
    public static Surface? Of(double[] fill, int nx, int ny, int nz, Vector3D origin, double cellSize)
    {
        // 外側に1周り、水の無い格子を足す。
        var (sx, sy, sz) = (nx + 2, ny + 2, nz + 2);
        var values = new double[sx * sy * sz];
        for (var z = 0; z < nz; z++)
        for (var y = 0; y < ny; y++)
        for (var x = 0; x < nx; x++)
        {
            var f = fill[(z * ny + y) * nx + x];
            values[((z + 1) * sy + y + 1) * sx + x + 1] = f >= 0 ? f : Behind(x, y, z);
        }
        var points = new List<Vector3D>();
        var index = new int[values.Length];
        Array.Fill(index, -1);
        int At(int x, int y, int z) => (z * sy + y) * sx + x;
        for (var z = 0; z < sz - 1; z++)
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
            index[At(x, y, z)] = points.Count;
            // 足した1周りの分だけずれる。値は格子の中心にある。
            points.Add(origin + (new Vector3D(x - 0.5, y - 0.5, z - 0.5) + sum * (1.0 / count)) * cellSize);
        }
        if (points.Count == 0)
            return null;
        var triangles = new List<(int, int, int)>();
        for (var z = 1; z < sz - 1; z++)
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
            triangles.Add((p, q, r));
            triangles.Add((p, r, s));
        }
        return new(new([.. triangles], [.. triangles], points.Count), [.. points]);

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
}
