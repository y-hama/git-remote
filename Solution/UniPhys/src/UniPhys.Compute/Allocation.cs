using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Compute;

/// <summary>
/// 計算に使うバッファの確保。ILGPU の確保は中身が前に使った値のままなので、書く前に読む所があると、結果が実行のたびに変わる。
/// 計算のバッファは必ず 0 で始める。
/// </summary>
public static class Allocation
{
    public static MemoryBuffer1D<T, Stride1D.Dense> AllocateZeroed<T>(this Accelerator accelerator, long length) where T : unmanaged
    {
        var buffer = accelerator.Allocate1D<T>(length);
        buffer.MemSetToZero();
        return buffer;
    }
}
