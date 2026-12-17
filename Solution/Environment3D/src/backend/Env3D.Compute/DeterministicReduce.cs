using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Compute;

/// <summary>
/// 決定的な総和 (設計 01 §6.4)。固定サイズ (256) のブロックごとに固定の二分木で足し、
/// ブロックの部分和も同じ方法で足す。デバイス・スレッド数に関係なく同じ入力から同じビット列の結果になる。
/// </summary>
public sealed class DeterministicReduce : IDisposable
{
    public const int BlockSize = 256;
    private readonly Accelerator _accel;
    private readonly Action<Index1D, ArrayView<double>, ArrayView<double>, int> _kernel;

    public DeterministicReduce(Accelerator accel)
    {
        _accel = accel;
        _kernel = accel.LoadAutoGroupedStreamKernel<Index1D, ArrayView<double>, ArrayView<double>, int>(BlockSumKernel);
    }

    /// <summary>1 スレッドが 1 ブロック (最大 256 要素) を固定の二分木で足す。</summary>
    private static void BlockSumKernel(Index1D block, ArrayView<double> input, ArrayView<double> output, int length)
    {
        long start = (long)block.X * BlockSize;
        // 固定の二分木: 隣り合う 2 個 → 4 個 → ... の順。範囲外は 0 とみなす
        var buf = LocalMemory.Allocate1D<double>(BlockSize);
        for (int i = 0; i < BlockSize; i++)
        {
            long idx = start + i;
            buf[i] = idx < length ? input[idx] : 0.0;
        }
        for (int stride = 1; stride < BlockSize; stride *= 2)
        {
            for (int i = 0; i + stride < BlockSize; i += 2 * stride) buf[i] = buf[i] + buf[i + stride];
        }
        output[block] = buf[0];
    }

    public double Sum(ArrayView<double> data, AcceleratorStream? stream = null)
    {
        long n = data.Length;
        if (n == 0) return 0;
        var current = data;
        MemoryBuffer1D<double, Stride1D.Dense>? owned = null;
        try
        {
            while (true)
            {
                int blocks = (int)((n + BlockSize - 1) / BlockSize);
                var next = _accel.Allocate1D<double>(blocks);
                _kernel(blocks, current, next.View, (int)n);
                owned?.Dispose();
                owned = next;
                current = next.View;
                n = blocks;
                if (blocks == 1) break;
            }
            _accel.Synchronize();
            return owned.GetAsArray1D()[0];
        }
        finally
        {
            owned?.Dispose();
        }
    }

    /// <summary>CPU 上で同じ順序の総和 (テスト・検証用の基準)。</summary>
    public static double SumHost(ReadOnlySpan<double> data)
    {
        if (data.Length == 0) return 0;
        var cur = data.ToArray();
        while (true)
        {
            int blocks = (cur.Length + BlockSize - 1) / BlockSize;
            var next = new double[blocks];
            var buf = new double[BlockSize];
            for (int b = 0; b < blocks; b++)
            {
                for (int i = 0; i < BlockSize; i++) { int idx = b * BlockSize + i; buf[i] = idx < cur.Length ? cur[idx] : 0.0; }
                for (int stride = 1; stride < BlockSize; stride *= 2)
                    for (int i = 0; i + stride < BlockSize; i += 2 * stride) buf[i] += buf[i + stride];
                next[b] = buf[0];
            }
            if (blocks == 1) return next[0];
            cur = next;
        }
    }

    public void Dispose() { }
}
