using Env3D.Core.Mathematics;

namespace Env3D.Physics.Fluid.Sph;

/// <summary>
/// 近傍探索 (設計 09 §1): 一辺 H の一様格子のセルを空間ハッシュで表にし、粒子をセルの番号で安定な計数ソートする
/// (同じセルの粒子は番号順。並列でも結果は決定的)。近傍は距離 &lt; H の粒子 (自分を含む) を番号の昇順で CSR に並べる。
/// </summary>
public sealed class NeighborGrid
{
    public double H { get; private set; }
    /// <summary>近傍の CSR: 粒子 i の近傍は Neighbors[Start[i] .. Start[i+1])。</summary>
    public int[] Start = [0];
    public int[] Neighbors = [];
    private int[] _cellStart = [], _sorted = [], _key = [];
    private int _tableSize;

    public int Count(int i) => Start[i + 1] - Start[i];
    public ReadOnlySpan<int> Of(int i) => Neighbors.AsSpan(Start[i], Start[i + 1] - Start[i]);

    private static (long, long, long) Cell(Vec3d x, double h) => ((long)Math.Floor(x.X / h), (long)Math.Floor(x.Y / h), (long)Math.Floor(x.Z / h));

    private int Hash(long ix, long iy, long iz)
    {
        ulong k = unchecked((ulong)ix * 73856093UL ^ (ulong)iy * 19349663UL ^ (ulong)iz * 83492791UL);
        return (int)(k % (ulong)_tableSize);
    }

    /// <summary>位置 x (先頭 n 個) の近傍を作る。</summary>
    public void Build(ReadOnlySpan<Vec3d> x, double h)
    {
        int n = x.Length;
        H = h;
        _tableSize = Math.Max(64, 2 * n + 1);
        if (_key.Length < n) { _key = new int[n]; _sorted = new int[n]; }
        if (_cellStart.Length < _tableSize + 1) _cellStart = new int[_tableSize + 1];
        Array.Clear(_cellStart, 0, _tableSize + 1);
        for (int i = 0; i < n; i++)
        {
            var (a, b, c) = Cell(x[i], h);
            int k = Hash(a, b, c);
            _key[i] = k;
            _cellStart[k + 1]++;
        }
        for (int k = 0; k < _tableSize; k++) _cellStart[k + 1] += _cellStart[k];
        var fill = new int[_tableSize];
        for (int i = 0; i < n; i++) { int k = _key[i]; _sorted[_cellStart[k] + fill[k]++] = i; }   // 安定: 番号の昇順

        var xs = x.ToArray();
        var lists = new int[n][];
        Parallel.For(0, n, () => (new List<int>(64), new int[27]), (i, _, tl) =>
        {
            var (list, seen) = tl;
            list.Clear();
            var (cx, cy, cz) = Cell(xs[i], h);
            int ns = 0;
            double h2 = h * h;
            for (long dz = -1; dz <= 1; dz++)
                for (long dy = -1; dy <= 1; dy++)
                    for (long dx = -1; dx <= 1; dx++)
                    {
                        int k = Hash(cx + dx, cy + dy, cz + dz);
                        bool dup = false;
                        for (int s = 0; s < ns; s++) if (seen[s] == k) { dup = true; break; }
                        if (dup) continue;
                        seen[ns++] = k;
                        for (int p = _cellStart[k]; p < _cellStart[k + 1]; p++)
                        {
                            int j = _sorted[p];
                            if ((xs[i] - xs[j]).LengthSquared < h2) list.Add(j);
                        }
                    }
            list.Sort();
            lists[i] = list.ToArray();
            return tl;
        }, _ => { });
        if (Start.Length < n + 1) Start = new int[n + 1];
        Start[0] = 0;
        for (int i = 0; i < n; i++) Start[i + 1] = Start[i] + lists[i].Length;
        if (Neighbors.Length < Start[n]) Neighbors = new int[Start[n]];
        for (int i = 0; i < n; i++) lists[i].CopyTo(Neighbors, Start[i]);
    }
}
