using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 表示や保存量のための、デバイスの値の写し。1回の表示で同じ大きさの配列を何度も読むので、配列は使い回す
/// （格子が多いと、読むたびに確保する手間が、計算の1ステップより長くなる）。値はステップの外でも書き換わるので、毎回写し直す。
/// </summary>
public sealed partial class WaterSolver<T, TReal>
{
    private sealed class Mirrored<TValue> where TValue : unmanaged
    {
        private TValue[]? values;

        public TValue[] Read(Accelerator accelerator, MemoryBuffer1D<TValue, Stride1D.Dense> from)
        {
            values ??= new TValue[from.Length];
            from.View.CopyToCPU(accelerator.DefaultStream, values);
            accelerator.Synchronize();
            return values;
        }
    }

    private readonly Mirrored<WaterState<T>> hostState = new(), hostPrevious = new();
    private readonly Mirrored<WaterCell<T>> hostCells = new();
    private readonly Mirrored<T> hostPressure = new();
}
