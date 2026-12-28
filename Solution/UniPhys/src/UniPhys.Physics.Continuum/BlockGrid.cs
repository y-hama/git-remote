namespace UniPhys.Physics.Continuum;

/// <summary>
/// まとまりごとに細かさを持つ格子。1辺 <see cref="Side"/> の最も細かい格子からなるまとまりを並べ、まとまりごとに、格子の1辺を最も細かい格子の 1、2、4、8 倍にする。
/// 隣り合うまとまりの段の差は 1 まで。長さは最も細かい格子の幅を単位とする。
/// </summary>
/// <remarks>
/// まとまりの中は一様な並びなので、GPU で扱いやすい。細かさを決めるのは使う側で、場の量が何かには依らない。
/// </remarks>
public sealed class BlockGrid
{
    public const int Side = 8, Levels = 4;

    public int X { get; }
    public int Y { get; }
    public int Z { get; }
    private readonly byte[] levels;
    private readonly int[] first;
    public int Cells { get; }

    /// <param name="level">まとまりの段（0 が最も細かい）。隣との差が 1 を超える所は、細かい方に合わせて下げる。</param>
    public BlockGrid(int x, int y, int z, Func<int, int, int, int> level)
    {
        (X, Y, Z) = (x, y, z);
        levels = new byte[x * y * z];
        for (var b = 0; b < levels.Length; b++)
            levels[b] = (byte)Math.Clamp(level(b % x, b / x % y, b / (x * y)), 0, Levels - 1);
        for (var changed = true; changed;)
        {
            changed = false;
            for (var b = 0; b < levels.Length; b++)
                for (var side = 0; side < 6; side++)
                    if (Beside(b, side) is >= 0 and var n && levels[b] > levels[n] + 1)
                        (levels[b], changed) = ((byte)(levels[n] + 1), true);
        }
        first = new int[levels.Length + 1];
        for (var b = 0; b < levels.Length; b++)
            first[b + 1] = first[b] + Count(b) * Count(b) * Count(b);
        Cells = first[^1];
    }

    public int Level(int bx, int by, int bz) => levels[(bz * Y + by) * X + bx];
    private int Count(int block) => Side >> levels[block];

    private int Beside(int block, int side)
    {
        int[] at = [block % X, block / X % Y, block / (X * Y)], size = [X, Y, Z];
        at[side / 2] += side % 2 * 2 - 1;
        return at[side / 2] < 0 || at[side / 2] >= size[side / 2] ? -1 : (at[2] * Y + at[1]) * X + at[0];
    }

    /// <summary>最も細かい格子の位置 (x, y, z) を含む格子の番号。領域の外なら -1。</summary>
    public int Find(int x, int y, int z)
    {
        if (x < 0 || y < 0 || z < 0 || x >= X * Side || y >= Y * Side || z >= Z * Side)
            return -1;
        var b = (z / Side * Y + y / Side) * X + x / Side;
        var (l, n) = (levels[b], Count(b));
        return first[b] + ((z % Side >> l) * n + (y % Side >> l)) * n + (x % Side >> l);
    }

    /// <summary>格子の角の位置と1辺を、番号の順に返す。</summary>
    public IEnumerable<(int X, int Y, int Z, int Size)> Each()
    {
        for (var b = 0; b < levels.Length; b++)
        {
            var (n, s) = (Count(b), 1 << levels[b]);
            for (var k = 0; k < n * n * n; k++)
                yield return (b % X * Side + k % n * s, b / X % Y * Side + k / n % n * s, b / (X * Y) * Side + k / (n * n) * s, s);
        }
    }

    /// <summary>どのまとまりも段を least 以上にした格子。多重格子法の粗い方の格子に使う。</summary>
    public BlockGrid Coarser(int least) => new(X, Y, Z, (x, y, z) => Math.Max(least, Level(x, y, z)));
}
