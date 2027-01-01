using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 計算する領域を、水のある所に合わせて広げる。
/// </summary>
/// <remarks>
/// 格子の幅を変えずに、整数の格子だけずらして状態を写すので、写した前後で水の量、運動量、温度は変わらない。
/// 広げるかは、水のある格子から領域の面まで、固体に塞がれずにたどれるかで決める。容器の壁などで水が届かない向きは広げない。
/// </remarks>
public sealed partial class WaterSolver<T, TReal>
{
    private readonly (FluidMaterial Material, Vector3D Acceleration, Func<Vector3D, double> Fill, Func<Vector3D, Vector3D> Velocity) given0;
    /// <summary>変形する物に力を加え続ける時の名前。領域を広げても同じ名前を使う。</summary>
    private readonly object pressKey;
    public object PressKey => pressKey;
    private Action<Index1D, int, WaterRules<T>, WaterSolids<T>, ArrayView<WaterCell<T>>, ArrayView<T>>? reach;
    private MemoryBuffer1D<T, Stride1D.Dense>? reaching;
    /// <summary>これより少ない水しか無い格子は、領域を広げる理由にしない（格子の体積に対する割合）。</summary>
    private const double Droplet = 1e-3;
    /// <summary>面の開いた面積がこれより小さければ、塞がれているとみなす（格子の面を1とする）。</summary>
    private const double Ajar = 0.02;
    /// <summary>面に近いとする格子の数。1ステップで水が進むのは半格子より短い。</summary>
    public const int Margins = 5;
    private const int TopMargin = 3;

    /// <summary>
    /// 広げた領域で続きを計算するソルバを作る。このソルバは、呼び出し側が Dispose する。
    /// </summary>
    /// <param name="shift">今の格子が、広げた領域で何格子ずれた所になるか。</param>
    /// <param name="origin">広げた領域の角のワールド座標。</param>
    public WaterSolver<T, TReal> Grown(FluidGrid larger, (int X, int Y, int Z) shift, IWaterBodies? immersed, Vector3D origin) =>
        new(accelerator, larger, given0.Material, given0.Fill, given0.Velocity, given0.Acceleration, immersed, tolerance, longest, heat, soft, origin, this, shift);

    private void Adopt(WaterSolver<T, TReal> from, (int X, int Y, int Z) shift)
    {
        void Move<E>(MemoryBuffer1D<E, Stride1D.Dense> source, MemoryBuffer1D<E, Stride1D.Dense> target) where E : unmanaged =>
            target.CopyFromCPU(Shifted(source.GetAsArray1D(), from.grid, shift));
        Move(from.state, state);
        Move(from.previous, previous);
        Move(from.velocity, velocity);
        Move(from.faces, faces);
        Move(from.change, change);
        Move(from.nearby, nearby);
        Move(from.pressure, pressure);
        if (waiting.Length > 0)
            Shifted(from.waiting, from.grid, shift).CopyTo(waiting, 0);
        isGiven = from.isGiven;
        if (from.pressing.Length > 0)
            pressing = Shifted(from.pressing, from.grid, shift);
        replies.View.CopyFrom(from.replies.View);
        from.motion.CopyTo(motion, 0);
        from.pending.CopyTo(pending, 0);
        (Air, AirBase, SoftGiven) = (from.Air, from.AirBase, from.SoftGiven);
        (TimeStep, Time, Steps, Iterations, Unfinished) = (from.TimeStep, from.Time, from.Steps, from.Iterations, from.Unfinished);
        (lastStep, fast, velocityTime, share) = (from.lastStep, from.fast, from.velocityTime, from.share);
        if (bodies.Count > 0 || soft is not null)
            Place(true);
        shape(Each(active), each, rules, solids, state.View, cells.View);
        if (grid.EdgeZ != FluidEdge.Periodic)
        {
            highest(active, blockSize, rules, cells.View, sums.View);
            Cover((int)reduction.Read(sums.View, active, 1, 1, 1, largest: true)[0] + 2 * Headroom);
        }
    }

    private E[] Shifted<E>(E[] source, FluidGrid small, (int X, int Y, int Z) shift)
    {
        var target = new E[grid.Cells];
        for (var z = 0; z < small.Z; z++)
            for (var y = 0; y < small.Y; y++)
                Array.Copy(source, (z * small.Y + y) * small.X, target, ((z + shift.Z) * grid.Y + y + shift.Y) * grid.X + shift.X, small.X);
        return target;
    }

    /// <summary>
    /// 領域の面の近くまで水が来ていて、面まで固体に塞がれていない向き。順は −x、+x、−y、+y、−z、+z。
    /// </summary>
    /// <remarks>面から <see cref="Margins"/> 格子以内を、近くとする。</remarks>
    public bool[] Near()
    {
        reach ??= accelerator.LoadKernel<int, WaterRules<T>, WaterSolids<T>, ArrayView<WaterCell<T>>, ArrayView<T>>(ReachBlock);
        reaching ??= accelerator.AllocateZeroed<T>(6 * blocks);
        reaching.View.MemSetToZero();
        reach(active, blockSize, rules, solids, cells.View, reaching.View);
        var found = reduction.Read(reaching.View, active, 6, 6, 1, largest: true);
        return [.. found.Select(v => v > 0)];
    }

    private static void ReachBlock(Index1D block, int size, WaterRules<T> rules, WaterSolids<T> solids, ArrayView<WaterCell<T>> cells, ArrayView<T> found)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
        {
            if (!(cells[i].Mass > TReal.From(Droplet)))
                continue;
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            for (var face = 0; face < 6; face++)
            {
                var (axis, sign) = (face / 2, face % 2 * 2 - 1);
                var at = axis == 0 ? x : axis == 1 ? y : z;
                var distance = sign < 0 ? at : rules.Size(axis) - 1 - at;
                // 上の面へ向かう水は重力で遅くなるので、近いとする範囲を狭くし、波が少し立つだけで広げないようにする。
                if (distance >= (face == 5 ? TopMargin : Margins))
                    continue;
                var open = 1;
                var next = i;
                var stride = axis == 0 ? 1 : axis == 1 ? rules.X : rules.X * rules.Y;
                // 領域の面まで、途中の面がすべて開いているか。固体が格子の一部を占めるだけでは塞がれないので、面の開いた面積で調べる。
                for (var k = 0; k <= distance && open == 1; k++)
                {
                    if (solids.Shaped == 1)
                    {
                        var gap = solids.Gaps[next];
                        if (!(Component(sign < 0 ? gap.Lower : gap.Upper, axis) > TReal.From(Ajar)))
                            open = 0;
                    }
                    if (k < distance)
                        next += sign * stride;
                }
                if (open == 1)
                    found[block * 6 + face] = T.One;
            }
        }
    }

    /// <summary>
    /// 領域の面の近くの水を、場面の外に出たものとして取り除く。取り除いた水の、位置（領域の角が原点）、速度、質量を返す。
    /// </summary>
    public IReadOnlyList<(Vector3D Position, Vector3D Velocity, double Mass)> Drain(IReadOnlyList<bool> faces, int margin)
    {
        var values = state.GetAsArray1D();
        var gone = new List<(Vector3D, Vector3D, double)>();
        for (var i = 0; i < values.Length; i++)
        {
            if (!(values[i].Mass > T.Zero))
                continue;
            int x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
            if (!(faces[0] && x < margin || faces[1] && x >= grid.X - margin || faces[2] && y < margin || faces[3] && y >= grid.Y - margin || faces[4] && z < margin || faces[5] && z >= grid.Z - margin))
                continue;
            var mass = TReal.ToDouble(values[i].Mass);
            gone.Add((grid.Center(i), ToVector(values[i].Momentum) * (units.Speed / mass), mass * units.Mass));
            values[i] = default;
        }
        if (gone.Count == 0)
            return gone;
        state.CopyFromCPU(values);
        shape(Each(active), each, rules, solids, state.View, cells.View);
        return gone;
    }
}
