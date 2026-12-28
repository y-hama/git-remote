using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>水の外の気体の圧力。水面に、その圧力が働く。</summary>
public sealed partial class WaterSolver<T, TReal>
{
    private Action<Index1D, int, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>> vent = null!;
    private readonly Accelerator accelerator;
    private MemoryBuffer1D<T, Stride1D.Dense>? air;
    private T[] gauges = [];

    /// <summary>領域の角を原点とする点の、気体の圧力と外の圧力の差 [Pa]。気体が無ければ null。</summary>
    public Func<Vector3D, double>? Air { get; set; }

    /// <summary>圧力の初めの見積もりの、乾いた格子に、気体の圧力を入れる。</summary>
    /// <param name="force">圧力が力をかける時間。</param>
    private void Vent(double force)
    {
        solids = solids with { Aired = Air is null ? 0 : 1 };
        if (Air is null)
            return;
        if (air is null)
        {
            air = accelerator.Allocate1D<T>(grid.Cells);
            gauges = new T[grid.Cells];
        }
        Parallel.For(0, grid.Z, z =>
        {
            for (var y = 0; y < grid.Y; y++)
                for (var x = 0; x < grid.X; x++)
                    gauges[x + grid.X * (y + grid.Y * z)] = TReal.From(Air(new Vector3D(x + 0.5, y + 0.5, z + 0.5) * units.Length) / units.Stress);
        });
        air.CopyFromCPU(gauges);
        vent(active, blockSize, TReal.From(force), cells.View, air.View, pressure.View);
    }
}
