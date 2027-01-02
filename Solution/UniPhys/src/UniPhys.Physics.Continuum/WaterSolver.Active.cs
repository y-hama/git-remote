using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;

namespace UniPhys.Physics.Continuum;

/// <summary>カーネルの呼び出し1回が受け持つ格子。計算する区画の並びから求める。</summary>
public struct WaterSpan : UniPhys.Compute.IPerThread
{
    readonly int UniPhys.Compute.IPerThread.Items => Size;

    /// <summary>1回の呼び出しが受け持つ格子の数と、1つの区画を分ける呼び出しの数。</summary>
    public int Size, Per;
    /// <summary>計算する区画の番号。区画は Size × Per 個の続いた格子。</summary>
    public ArrayView<int> List;

    public readonly int First(int block) => (List[block / Per] * Per + block % Per) * Size;
}

/// <summary>
/// 水の近くの格子だけを計算する。
/// </summary>
/// <remarks>
/// 水のある格子から <see cref="Reach"/> 格子以内にある区画を、毎ステップ選び直す。1ステップに水が進むのは半格子より短く、
/// 隣を調べる計算が届くのは <see cref="Reach"/> 格子までなので、外した格子の値は水の計算に使われない。
/// 反対側とつながる軸がある時と、水の中で変形する物がある時は、全部を計算する。
/// </remarks>
public sealed partial class WaterSolver<T, TReal>
{
    private const int Reach = 3;
    private const int Active = 16;
    private MemoryBuffer1D<int, Stride1D.Dense>? activeList, everywhere, flags;
    private Action<Index1D, WaterSpan, ArrayView<WaterState<T>>, ArrayView<int>>? wetness;
    private int[] tiles = [];

    private WaterSpan Fine => new() { Size = each, Per = blockSize / each, List = activeList!.View };
    private WaterSpan Whole => new() { Size = blockSize, Per = 1, List = activeList!.View };
    private WaterSpan Everywhere => new() { Size = each, Per = blockSize / each, List = everywhere!.View };

    /// <summary>blocks 区画を計算する時の、呼び出しの数。</summary>
    private int Each(int blocks) => blocks * (blockSize / each);

    /// <summary>初めは、全部の区画を計算する。</summary>
    private void Ready()
    {
        active = blocks;
        activeList = accelerator.AllocateZeroed<int>(blocks);
        everywhere = accelerator.AllocateZeroed<int>(blocks);
        flags = accelerator.AllocateZeroed<int>(blocks);
        int[] all = [.. Enumerable.Range(0, blocks)];
        everywhere.CopyFromCPU(all);
        activeList.CopyFromCPU(all);
        wetness = accelerator.LoadKernel<WaterSpan, ArrayView<WaterState<T>>, ArrayView<int>>(WetnessBlock);
    }

    private static void WetnessBlock(Index1D block, WaterSpan size, ArrayView<WaterState<T>> states, ArrayView<int> found)
    {
        var first = size.First(block);
        var end = IntrinsicMath.Min(first + size.Size, states.IntLength);
        var wet = 0;
        for (var i = first; i < end; i++)
            if (states[i].Mass > T.Zero)
                wet = 1;
        found[block] = wet;
    }

    /// <summary>水の今の位置に合わせて、計算する区画を選び直す。</summary>
    private void Activate()
    {
        var used = new bool[blocks];
        if (soft is not null || grid.EdgeX == FluidEdge.Periodic || grid.EdgeY == FluidEdge.Periodic || grid.EdgeZ == FluidEdge.Periodic)
            Array.Fill(used, true);
        else
        {
            wetness!(blocks, new WaterSpan { Size = blockSize, Per = 1, List = everywhere!.View }, state.View, flags!.View);
            var wet = flags.GetAsArray1D();
            for (var t = 0; t < blocks; t++)
            {
                if (wet[t] == 0)
                    continue;
                long a = (long)t * blockSize, b = Math.Min(a + blockSize, grid.Cells) - 1;
                // 区画を y と z にずらし、両端を x に広げた格子を含む区画。行の端を越えた分は、多めに選ぶことになる。
                for (var dz = -Reach; dz <= Reach; dz++)
                    for (var dy = -Reach; dy <= Reach; dy++)
                    {
                        var by = ((long)dz * grid.Y + dy) * grid.X;
                        long low = Math.Max(a + by - Reach, 0), high = Math.Min(b + by + Reach, grid.Cells - 1);
                        for (var n = low / blockSize; low <= high && n <= high / blockSize; n++)
                            used[n] = true;
                    }
            }
        }
        int[] list = [.. Enumerable.Range(0, blocks).Where(t => used[t])];
        if (list.AsSpan().SequenceEqual(tiles))
            return;
        tiles = list;
        active = list.Length;
        var padded = new int[blocks];
        list.CopyTo(padded, 0);
        activeList!.CopyFromCPU(padded);
        multigrid.Activate(list);
        // 水を動かす先は、計算する格子だけを書き換えるので、外した格子に前の水が残らないようにする。
        next.View.MemSetToZero();
    }
}
