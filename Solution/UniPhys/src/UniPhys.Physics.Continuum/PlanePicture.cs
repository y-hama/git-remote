using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>時空の格子の、z = 0 の面の値から、等間隔の点の絵を作る。</summary>
internal static class PlanePicture
{
    /// <param name="values">格子の値。x が最も速く変わる。対称な向きは、半分だけ。</param>
    /// <param name="range">絵の中心から端までの長さ。</param>
    /// <param name="side">絵の1辺の点の数。</param>
    public static float[] Spread(SpacetimeGrid grid, float[] values, double range, int side)
    {
        var (n, rows) = (grid.Count(grid.MirrorX), grid.Count(grid.MirrorY));
        var places = Enumerable.Range(0, side).Select(i => ((i + 0.5) / side * 2 - 1) * range).ToArray();
        (int[] Cells, float[] Share)[] across = [.. places.Select(p => Weights(grid, p, 0, grid.MirrorX, n))], along = [.. places.Select(p => Weights(grid, p, 1, grid.MirrorY, rows))];
        var picture = new float[side * side];
        Parallel.For(0, side, j =>
        {
            for (var i = 0; i < side; i++)
                for (var b = 0; b < 4; b++)
                    for (var a = 0; a < 4; a++)
                        picture[j * side + i] += across[i].Share[a] * along[j].Share[b] * values[along[j].Cells[b] * n + across[i].Cells[a]];
        });
        return picture;
    }

    /// <summary>まわりの4つの格子の番号と、滑らかにつなぐ重み（Catmull–Rom）。</summary>
    private static (int[] Cells, float[] Share) Weights(SpacetimeGrid grid, double place, int direction, bool mirror, int count)
    {
        var at = grid.IndexOf(mirror ? Math.Abs(place) : place, direction) - grid.Offset(0, mirror);
        var first = Math.Min((int)Math.Floor(at) - 1, count - 4);
        if (!mirror)
            first = Math.Max(first, 0);
        var t = (float)Math.Clamp(at - first - 1, 0, 1);
        // 対称な面の向こう側は、こちら側の値を使う。
        return ([.. Enumerable.Range(first, 4).Select(c => c < 0 ? -1 - c : c)], [t * (t * (2 - t) - 1) / 2, (t * t * (3 * t - 5) + 2) / 2, t * (t * (4 - 3 * t) + 1) / 2, t * t * (t - 1) / 2]);
    }
}
