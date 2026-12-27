namespace UniPhys.Rendering;

/// <summary>
/// 画素をカーネル呼び出しへ割り振る。CPU では、番号の続く呼び出しを別々のスレッドが受け持ち、そろうまで待ち合わせるので、
/// 隣り合う呼び出しの手間がそろっているほど速い。そこで、16画素の列を、呼び出しの順に1列ずつ配る。
/// 列を16画素より短くすると、隣のスレッドと同じメモリの行を書き合って遅くなる。GPU では1回に1画素で、順は変わらない。
/// </summary>
internal static class Blocks
{
    private const int Run = 16;

    /// <summary>
    /// 1回に size 画素ずつ、全部で length 画素を描く時の、呼び出し block の n 番目（0〜size−1）の画素。
    /// n が増えると大きくなり、length 以上になったら、その呼び出しの画素は終わり。
    /// </summary>
    public static int Pixel(int block, int n, int size, int length)
    {
        if (size == 1)
            return block;
        var count = (length + size - 1) / size;
        return (n / Run * count + block) * Run + n % Run;
    }
}
