using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>水の中の、変形する物の小さな一片。SI 単位。</summary>
/// <param name="Position">中心の位置。</param>
/// <param name="Size">一片を表す立方体の1辺。</param>
/// <param name="Volume">一片の体積。立方体を満たしていなければ、Size³ より小さい。</param>
/// <param name="Density">変形していない時の密度。</param>
public readonly record struct SoftPiece(Vector3D Position, double Size, double Volume, double Density, Vector3D Velocity);

/// <summary>
/// 水の中で変形する物。水の圧力の方程式に、この物の重さと動きも入れて、水と同時に解く。
/// </summary>
/// <remarks>
/// 物を小さな一片の集まりとして見せるだけなので、解き方（格子、粒子）にも、材質にもよらない。
/// 圧力は、水には水の密度で、物には物の密度で働く。物の中の圧力の合計は、表面の水圧を合計したものと等しいので、浮力の式を別に持たない。
/// 水圧による物の体積の変化は、数えない（水圧 ÷ 体積弾性率 の分の誤差）。
/// </remarks>
public interface IWaterSoft
{
    /// <summary>time だけ進める。触れる相手の剛体も、同じだけ進める。</summary>
    void Advance(double time);

    /// <summary>今ある一片。</summary>
    IReadOnlyList<SoftPiece> Read();

    /// <summary>直前の <see cref="Read"/> と同じ順で、速度の変化を加える。</summary>
    void Kick(IReadOnlyList<Vector3D> changes);

    /// <summary>この後の <see cref="Advance"/> で加え続ける加速度。引数は位置と密度。</summary>
    void Press(Func<Vector3D, double, Vector3D> acceleration);
}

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
