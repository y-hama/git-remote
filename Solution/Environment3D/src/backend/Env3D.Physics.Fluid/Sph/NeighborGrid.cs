using Env3D.Core.Mathematics;

namespace Env3D.Physics.Fluid.Sph;

/// <summary>
/// 近傍探索 (設計 09 §1): 一辺 H の一様格子のセルを空間ハッシュで表にし、粒子をセルの番号で安定な計数ソートする
/// (同じセルの粒子は番号順。並列でも結果は決定的)。近傍は距離 &lt; H の粒子 (自分を含む) を番号の昇順で CSR に並べる。
/// </summary>
public sealed class NeighborGrid
{
    public double H { get; private set; }
    /// <summary>周期境界 (S09-T02 の検証用)。null なら周期なし。</summary>
    public PeriodicBox? Periodic { get; private set; }
    private long _nx, _ny, _nz;
    private double _cx = 1, _cy = 1, _cz = 1;
    /// <summary>近傍の CSR: 粒子 i の近傍は Neighbors[Start[i] .. Start[i+1])。</summary>
    public int[] Start = [0];
    public int[] Neighbors = [];
    private int[] _cellStart = [], _sorted = [], _key = [];
    private int _tableSize;

    public int Count(int i) => Start[i + 1] - Start[i];
    public ReadOnlySpan<int> Of(int i) => Neighbors.AsSpan(Start[i], Start[i + 1] - Start[i]);

    private (long, long, long) Cell(Vec3d x, double h)
    {
        if (Periodic is not { } p) return ((long)Math.Floor(x.X / h), (long)Math.Floor(x.Y / h), (long)Math.Floor(x.Z / h));
        var r = x - p.Min;
        return (p.X ? Mod((long)Math.Floor(r.X / _cx), _nx) : (long)Math.Floor(r.X / _cx),
                p.Y ? Mod((long)Math.Floor(r.Y / _cy), _ny) : (long)Math.Floor(r.Y / _cy),
                p.Z ? Mod((long)Math.Floor(r.Z / _cz), _nz) : (long)Math.Floor(r.Z / _cz));
    }

    private static long Mod(long a, long n) => ((a % n) + n) % n;

    /// <summary>x_i − x_j (周期境界では最も近い像との差)。</summary>
    public Vec3d Delta(Vec3d xi, Vec3d xj) => Periodic is { } p ? p.Delta(xi - xj) : xi - xj;

    private int Hash(long ix, long iy, long iz)
    {
        if (Periodic is { } p)
        {
            if (p.X) ix = Mod(ix, _nx);
            if (p.Y) iy = Mod(iy, _ny);
            if (p.Z) iz = Mod(iz, _nz);
        }
        ulong k = unchecked((ulong)ix * 73856093UL ^ (ulong)iy * 19349663UL ^ (ulong)iz * 83492791UL);
        return (int)(k % (ulong)_tableSize);
    }

    /// <summary>位置 x (先頭 n 個) の近傍を作る。</summary>
    public void Build(ReadOnlySpan<Vec3d> x, double h, PeriodicBox? periodic = null)
    {
        int n = x.Length;
        H = h;
        Periodic = periodic;
        if (periodic is { } pb)
        {
            // セルの一辺は H 以上 (周期の長さを割り切る)。周期の向きは 3 セル以上が必要
            (_nx, _cx) = Cells(pb.Size.X, pb.X); (_ny, _cy) = Cells(pb.Size.Y, pb.Y); (_nz, _cz) = Cells(pb.Size.Z, pb.Z);
            (long, double) Cells(double len, bool on)
            {
                if (!on) return (1, h);
                long c = (long)Math.Floor(len / h);
                if (c < 3) throw new ArgumentException($"周期の長さ {len} が核関数の半径の 3 倍より短い");
                return (c, len / c);
            }
        }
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
                            if (Delta(xs[i], xs[j]).LengthSquared < h2) list.Add(j);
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

    /// <summary>
    /// 粒子ごとの探索の半径 radius[i] で近傍を作る (気体の粒子ごとの核関数の半径用)。i と j は |r_ij| &lt; max(radius[i], radius[j]) のとき互いの近傍
    /// (対称)。セルの一辺は正の半径の最小値で、粒子 i は半径に届くセルまで調べる。半径が場所で大きく違う (密度の比が大きい) とき、
    /// 一様な半径 (最大値) で作るより近傍の数が大幅に少ない。H は半径の最大値。
    /// </summary>
    public void Build(ReadOnlySpan<Vec3d> x, ReadOnlySpan<double> radius, PeriodicBox? periodic = null)
    {
        int n = x.Length;
        double h = double.PositiveInfinity, hmax = 0;
        for (int i = 0; i < n; i++) { double r = radius[i]; if (r > 0) { h = Math.Min(h, r); hmax = Math.Max(hmax, r); } }
        if (!(hmax > 0)) { Build(x, 1.0, periodic); return; }
        Periodic = periodic;
        if (periodic is { } pb)
        {
            (_nx, _cx) = Cells(pb.Size.X, pb.X); (_ny, _cy) = Cells(pb.Size.Y, pb.Y); (_nz, _cz) = Cells(pb.Size.Z, pb.Z);
            (long, double) Cells(double len, bool on)
            {
                if (!on) return (1, h);
                long c = Math.Max(1, (long)Math.Floor(len / h));
                if (len / hmax < 3) throw new ArgumentException($"周期の長さ {len} が核関数の半径の 3 倍より短い");
                return (c, len / c);
            }
        }
        else { _cx = _cy = _cz = h; }
        H = hmax;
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
        for (int i = 0; i < n; i++) { int k = _key[i]; _sorted[_cellStart[k] + fill[k]++] = i; }

        var xs = x.ToArray(); var rs = radius.ToArray();
        // 1. 集める: |r_ij| < radius[i]
        var gather = new int[n][];
        Parallel.For(0, n, () => (new List<int>(128), new HashSet<int>()), (i, _, tl) =>
        {
            var (list, seen) = tl;
            list.Clear(); seen.Clear();
            double ri = rs[i];
            if (!(ri > 0)) { gather[i] = []; return tl; }
            var (cx, cy, cz) = Cell(xs[i], h);
            long kx = (long)Math.Ceiling(ri / _cx), ky = (long)Math.Ceiling(ri / _cy), kz = (long)Math.Ceiling(ri / _cz);
            if (periodic is { } p) { if (p.X) kx = Math.Min(kx, _nx / 2 + 1); if (p.Y) ky = Math.Min(ky, _ny / 2 + 1); if (p.Z) kz = Math.Min(kz, _nz / 2 + 1); }
            double r2 = ri * ri;
            for (long dz = -kz; dz <= kz; dz++)
                for (long dy = -ky; dy <= ky; dy++)
                    for (long dx = -kx; dx <= kx; dx++)
                    {
                        int k = Hash(cx + dx, cy + dy, cz + dz);
                        if (!seen.Add(k)) continue;
                        for (int q = _cellStart[k]; q < _cellStart[k + 1]; q++)
                        {
                            int j = _sorted[q];
                            if (Delta(xs[i], xs[j]).LengthSquared < r2) list.Add(j);
                        }
                    }
            list.Sort();
            gather[i] = [.. list];
            return tl;
        }, _ => { });
        // 2. 対称にする: N_i = G_i ∪ { j : i ∈ G_j } (転置は j の昇順に詰めるので並びは決定的)
        var tcount = new int[n + 1];
        for (int j = 0; j < n; j++) foreach (int i in gather[j]) tcount[i + 1]++;
        for (int i = 0; i < n; i++) tcount[i + 1] += tcount[i];
        var tlist = new int[tcount[n]];
        var tfill = new int[n];
        for (int j = 0; j < n; j++) foreach (int i in gather[j]) tlist[tcount[i] + tfill[i]++] = j;
        var lists = new int[n][];
        Parallel.For(0, n, i =>
        {
            var a = gather[i]; int ta = tcount[i], tb = tcount[i + 1];
            var m = new int[a.Length + tb - ta];
            int p = 0, q = ta, c = 0;
            while (p < a.Length || q < tb)
            {
                int v = q >= tb || (p < a.Length && a[p] <= tlist[q]) ? a[p++] : tlist[q++];
                if (c == 0 || m[c - 1] != v) m[c++] = v;
            }
            lists[i] = c == m.Length ? m : m[..c];
        });
        if (Start.Length < n + 1) Start = new int[n + 1];
        Start[0] = 0;
        for (int i = 0; i < n; i++) Start[i + 1] = Start[i] + lists[i].Length;
        if (Neighbors.Length < Start[n]) Neighbors = new int[Start[n]];
        for (int i = 0; i < n; i++) lists[i].CopyTo(Neighbors, Start[i]);
    }
}
