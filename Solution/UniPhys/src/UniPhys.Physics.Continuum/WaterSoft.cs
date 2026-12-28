using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>水の格子への、一片の配り方。一片の立方体と、格子の区画が重なる体積の割合で配る。</summary>
internal readonly struct SoftLattice(FluidGrid grid)
{
    /// <summary>区画が一片と重なる割合を visit に渡す。重なる割合の合計は、領域の中なら 1。</summary>
    /// <param name="center">一片の中心。水の格子の幅を1とし、領域の角を原点とする。</param>
    /// <param name="size">一片の1辺。格子の幅を1とする。</param>
    /// <param name="face">区画を半格子ずらす軸（面の周りの区画）。ずらさなければ −1。</param>
    public void Spread(Vector3D center, double size, int face, Action<int, double> visit)
    {
        Span<int> low = stackalloc int[3];
        Span<int> high = stackalloc int[3];
        for (var axis = 0; axis < 3; axis++)
        {
            var (at, shift) = (Component(center, axis), axis == face ? 0.5 : 0);
            (low[axis], high[axis]) = ((int)Math.Floor(at - size / 2 + shift), (int)Math.Floor(at + size / 2 + shift));
        }
        for (var z = low[2]; z <= high[2]; z++)
        for (var y = low[1]; y <= high[1]; y++)
        for (var x = low[0]; x <= high[0]; x++)
        {
            var share = Overlap(center.X, size, x - (face == 0 ? 0.5 : 0)) * Overlap(center.Y, size, y - (face == 1 ? 0.5 : 0)) * Overlap(center.Z, size, z - (face == 2 ? 0.5 : 0));
            if (share <= 0)
                continue;
            int i = Index(x, grid.X, grid.EdgeX), j = Index(y, grid.Y, grid.EdgeY), k = Index(z, grid.Z, grid.EdgeZ);
            // 壁の向こうと、壁の面は、数えない。
            if (i < 0 || j < 0 || k < 0 || face == 0 && i == 0 && grid.EdgeX != FluidEdge.Periodic || face == 1 && j == 0 && grid.EdgeY != FluidEdge.Periodic || face == 2 && k == 0 && grid.EdgeZ != FluidEdge.Periodic)
                continue;
            visit((k * grid.Y + j) * grid.X + i, share);
        }
    }

    private static double Overlap(double center, double size, double low) => Math.Max(0, Math.Min(center + size / 2, low + 1) - Math.Max(center - size / 2, low)) / size;
    private static int Index(int at, int size, FluidEdge edge) => edge == FluidEdge.Periodic ? ((at % size) + size) % size : at >= 0 && at < size ? at : -1;
    public static double Component(Vector3D v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
}
