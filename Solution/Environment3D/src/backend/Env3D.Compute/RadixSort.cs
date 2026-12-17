using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Compute;

/// <summary>
/// 決定的で安定な基数ソート (下位桁から 8 ビットずつ 4 回)。キーは uint、値は int。
/// 区画 (タイル) ごとの度数を数え、桁ごとに区画の順で累積して置き場所を決めるので、
/// 同じキーは元の順のまま並ぶ (安定)。結果は入力だけで決まり、スレッド数やデバイスに依らない。
/// 1 区画を 1 スレッドが順に処理する単純な形 (BVH 構築・粒子の並べ替え用、数十万要素まで)。
/// </summary>
public sealed class RadixSort
{
    public const int TileSize = 256;
    private const int Bins = 256;

    private readonly Accelerator _accel;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<uint>, ArrayView<int>, int, int, int> _hist;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<int>, ArrayView<int>, int> _prefix;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<int>, ArrayView<int>> _bases;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<uint>, ArrayView<int>, ArrayView<uint>, ArrayView<int>, ArrayView<int>, ArrayView<int>, int, int, int> _scatter;

    public RadixSort(Accelerator accel)
    {
        _accel = accel;
        _hist = accel.LoadAutoGroupedKernel<Index1D, ArrayView<uint>, ArrayView<int>, int, int, int>(HistKernel);
        _prefix = accel.LoadAutoGroupedKernel<Index1D, ArrayView<int>, ArrayView<int>, int>(PrefixKernel);
        _bases = accel.LoadAutoGroupedKernel<Index1D, ArrayView<int>, ArrayView<int>>(BasesKernel);
        _scatter = accel.LoadAutoGroupedKernel<Index1D, ArrayView<uint>, ArrayView<int>, ArrayView<uint>, ArrayView<int>, ArrayView<int>, ArrayView<int>, int, int, int>(ScatterKernel);
    }

    /// <summary>区画ごとの桁の度数。hist[bin * tiles + tile]。</summary>
    private static void HistKernel(Index1D tile, ArrayView<uint> keys, ArrayView<int> hist, int n, int shift, int tiles)
    {
        for (int b = 0; b < Bins; b++) hist[b * tiles + tile] = 0;
        int start = tile * TileSize, end = Math.Min(n, start + TileSize);
        for (int i = start; i < end; i++)
        {
            int b = (int)((keys[i] >> shift) & 0xFF);
            hist[b * tiles + tile] += 1;
        }
    }

    /// <summary>桁 bin について区画の順に排他的累積を取り、桁の合計を total に書く。</summary>
    private static void PrefixKernel(Index1D bin, ArrayView<int> hist, ArrayView<int> total, int tiles)
    {
        int sum = 0;
        for (int t = 0; t < tiles; t++)
        {
            int c = hist[bin * tiles + t];
            hist[bin * tiles + t] = sum;
            sum += c;
        }
        total[bin] = sum;
    }

    /// <summary>1 スレッドで桁ごとの先頭位置を求める。</summary>
    private static void BasesKernel(Index1D idx, ArrayView<int> total, ArrayView<int> bases)
    {
        int sum = 0;
        for (int b = 0; b < Bins; b++)
        {
            bases[b] = sum;
            sum += total[b];
        }
    }

    /// <summary>区画内を元の順に回して置く (安定)。区画は自分の列だけを書き換える。</summary>
    private static void ScatterKernel(Index1D tile, ArrayView<uint> keys, ArrayView<int> vals, ArrayView<uint> outKeys, ArrayView<int> outVals,
        ArrayView<int> hist, ArrayView<int> bases, int n, int shift, int tiles)
    {
        int start = tile * TileSize, end = Math.Min(n, start + TileSize);
        for (int i = start; i < end; i++)
        {
            uint k = keys[i];
            int b = (int)((k >> shift) & 0xFF);
            int slot = b * tiles + tile;
            int dst = bases[b] + hist[slot];
            hist[slot] = hist[slot] + 1;
            outKeys[dst] = k;
            outVals[dst] = vals[i];
        }
    }

    /// <summary>
    /// keys / values をその場で並べ替える。keyBits はキーの有効ビット数 (8 の倍数に切り上げて回数を決める)。
    /// </summary>
    public void Sort(ArrayView<uint> keys, ArrayView<int> values, int keyBits = 32, AcceleratorStream? stream = null)
    {
        int n = (int)keys.Length;
        if (n <= 1) return;
        var s = stream ?? _accel.DefaultStream;
        int tiles = (n + TileSize - 1) / TileSize;
        using var tmpK = _accel.Allocate1D<uint>(n);
        using var tmpV = _accel.Allocate1D<int>(n);
        using var hist = _accel.Allocate1D<int>((long)Bins * tiles);
        using var total = _accel.Allocate1D<int>(Bins);
        using var bases = _accel.Allocate1D<int>(Bins);
        int passes = Math.Clamp((keyBits + 7) / 8, 1, 4);
        if (passes % 2 == 1) passes++;   // 偶数回にして結果を元の配列に戻す (余分の回は上位の 0 の桁で、順は変わらない)
        if (passes > 4) passes = 4;
        var srcK = keys; var srcV = values;
        ArrayView<uint> dstK = tmpK.View; ArrayView<int> dstV = tmpV.View;
        for (int p = 0; p < passes; p++)
        {
            int shift = p * 8;
            _hist(s, tiles, srcK, hist.View, n, shift, tiles);
            _prefix(s, Bins, hist.View, total.View, tiles);
            _bases(s, 1, total.View, bases.View);
            _scatter(s, tiles, srcK, srcV, dstK, dstV, hist.View, bases.View, n, shift, tiles);
            (srcK, dstK) = (dstK, srcK);
            (srcV, dstV) = (dstV, srcV);
        }
        s.Synchronize();
    }
}
