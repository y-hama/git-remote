using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 表面張力。水面の圧力を、外の気体の圧力より σκ（κ は曲率）だけ高くする（Young–Laplace の式）。
/// 圧力を解く時の水面の条件に入れるので、静かな球の水滴では、力がつり合って流れが生まれない。
/// </summary>
/// <remarks>
/// 曲率は、水面の向きに沿う 3×3 の列の水の高さから求める（高さ関数法）。列の高さが決まらない所（格子より薄い水、
/// 半径が格子数個の滴）は、周りの水面の向きの広がり方から求め、精度が落ちる。固体や壁と水面は垂直に接する。
/// </remarks>
public sealed partial class WaterSolver<T, TReal>
{
    /// <summary>曲率を求められなかった格子の印。</summary>
    private const float Unknown = 1e30f;
    private const int Column = 3;

    private readonly double tension;
    private MemoryBuffer1D<T, Stride1D.Dense>? curvature;
    private Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>, ArrayView<T>>? bend;
    private Action<Index1D, WaterSpan, WaterRules<T>, T, T, int, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>>? stretch;

    /// <summary>表面張力の波が、1ステップで格子を越えない時間（Brackbill ら 1992 の条件）。単位は無次元の時間。</summary>
    private double CapillaryStep() => tension > 0
        ? Math.Sqrt(units.Density * Math.Pow(units.Length, 3) / (4 * Math.PI * tension)) / units.Time
        : double.PositiveInfinity;

    /// <summary>水の外の格子に、水面の圧力（気体の圧力と σκ の和）を入れる。</summary>
    private void Stretch(double force)
    {
        curvature ??= accelerator.AllocateZeroed<T>(grid.Cells);
        bend ??= accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>, ArrayView<T>>(BendBlock);
        stretch ??= accelerator.LoadKernel<WaterSpan, WaterRules<T>, T, T, int, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(StretchBlock);
        bend(Each(active), Fine, rules, solids, state.View, cells.View, curvature.View);
        var jump = TReal.From(tension / units.Length / units.Stress);
        stretch(Each(active), Fine, rules, TReal.From(force), jump, Air is null ? 0 : 1, cells.View, curvature.View, air!.View, pressure.View);
    }

    private static void BendBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids, ArrayView<WaterState<T>> states, ArrayView<WaterCell<T>> cells, ArrayView<T> curvature)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            var c = cells[i];
            if (c.Fill <= T.Zero || c.Fill >= T.One || Vec3<T>.Dot(c.Facing, c.Facing) == T.Zero)
            {
                curvature[i] = TReal.From(Unknown);
                continue;
            }
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var bent = ByHeight(states, rules, solids, x, y, z, c.Facing);
            curvature[i] = bent < TReal.From(Unknown) ? bent : ByFacing(cells, rules, x, y, z);
        }
    }

    /// <summary>列の高さから求めた曲率（単位は 1/格子）。水が膨らんでいれば正。決まらなければ <see cref="Unknown"/>。</summary>
    private static T ByHeight(ArrayView<WaterState<T>> states, WaterRules<T> rules, WaterSolids<T> solids, int x, int y, int z, Vec3<T> n)
    {
        T ax = T.Abs(n.X), ay = T.Abs(n.Y), az = T.Abs(n.Z);
        var axis = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
        var up = Component(n, axis) > T.Zero ? 1 : -1;
        var (first, second) = ((axis + 1) % 3, (axis + 2) % 3);
        var (wide, tall) = (rules.IsFlat(first) ? 0 : 1, rules.IsFlat(second) ? 0 : 1);
        T middle = T.Zero, left = T.Zero, right = T.Zero, down = T.Zero, above = T.Zero, mixed = T.Zero;
        for (var n9 = 0; n9 < 9; n9++)
            {
                // 真ん中の列から求める。
                var at = n9 == 0 ? 4 : n9 <= 4 ? n9 - 1 : n9;
                int a = at % 3 - 1, b = at / 3 - 1;
                if (a < -wide || a > wide || b < -tall || b > tall)
                    continue;
                var sum = T.Zero;
                var closed = false;
                for (var k = -Column; k <= Column; k++)
                {
                    var step = k * up;
                    var fill = Fill(states, rules, solids,
                        x + (axis == 0 ? step : first == 0 ? a : second == 0 ? b : 0),
                        y + (axis == 1 ? step : first == 1 ? a : second == 1 ? b : 0),
                        z + (axis == 2 ? step : first == 2 ? a : second == 2 ? b : 0), -T.One);
                    // 列の内側の端は水で、外側の端は空でなければ、この列の水面の高さは決まらない。
                    if (fill < T.Zero)
                    {
                        closed = true;
                        continue;
                    }
                    if (k == -Column && fill < TReal.From(0.99) || k == Column && fill > TReal.From(0.01))
                        return TReal.From(Unknown);
                    sum += fill;
                }
                if (closed)
                {
                    // 固体に塞がれた列は、水面が壁に垂直に接するとして、真ん中の列と同じ高さにする。
                    if (a == 0 && b == 0)
                        return TReal.From(Unknown);
                    sum = middle;
                }
                if (a == 0 && b == 0) middle = sum;
                else if (b == 0 && a < 0) left = sum;
                else if (b == 0) right = sum;
                else if (a == 0 && b < 0) down = sum;
                else if (a == 0) above = sum;
                else mixed += a * b > 0 ? sum : -sum;
            }
        var half = TReal.From(0.5);
        var p = wide == 1 ? (right - left) * half : T.Zero;
        var q = tall == 1 ? (above - down) * half : T.Zero;
        var pp = wide == 1 ? right - middle - middle + left : T.Zero;
        var qq = tall == 1 ? above - middle - middle + down : T.Zero;
        var pq = wide == 1 && tall == 1 ? mixed * TReal.From(0.25) : T.Zero;
        var slope = T.One + p * p + q * q;
        return -(pp * (T.One + q * q) + qq * (T.One + p * p) - (pq + pq) * p * q) / (slope * TReal.Sqrt(slope));
    }

    /// <summary>周りの水面の向き（単位ベクトル）の広がりから求めた曲率。両側に水面の無い軸は数えない。</summary>
    private static T ByFacing(ArrayView<WaterCell<T>> cells, WaterRules<T> rules, int x, int y, int z)
    {
        var own = Unit(cells[rules.Index(x, y, z)].Facing);
        var sum = T.Zero;
        for (var axis = 0; axis < 3; axis++)
        {
            if (rules.IsFlat(axis))
                continue;
            var (low, high) = (Neighbor(rules, x, y, z, axis, -1), Neighbor(rules, x, y, z, axis, 1));
            var below = low >= 0 && Vec3<T>.Dot(cells[low].Facing, cells[low].Facing) > T.Zero;
            var over = high >= 0 && Vec3<T>.Dot(cells[high].Facing, cells[high].Facing) > T.Zero;
            var from = below ? Component(Unit(cells[low].Facing), axis) : Component(own, axis);
            var to = over ? Component(Unit(cells[high].Facing), axis) : Component(own, axis);
            if (below && over)
                sum += (to - from) * TReal.From(0.5);
            else if (below || over)
                sum += to - from;
        }
        return sum;
    }

    private static Vec3<T> Unit(Vec3<T> v) => v * (T.One / TReal.Sqrt(Vec3<T>.Dot(v, v)));

    private static void StretchBlock(Index1D block, WaterSpan size, WaterRules<T> rules, T scale, T jump, int aired, ArrayView<WaterCell<T>> cells, ArrayView<T> curvature, ArrayView<T> air, ArrayView<T> p)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
        {
            if (IsWet(cells[i]))
                continue;
            var bent = curvature[i];
            if (bent >= TReal.From(Unknown))
            {
                // 水面がこの格子に無ければ、隣の格子の水面の曲率を使う。
                int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
                var (sum, count) = (T.Zero, T.Zero);
                for (var k = 0; k < 6; k++)
                {
                    var at = Neighbor(rules, x, y, z, k / 2, k % 2 * 2 - 1);
                    if (at >= 0 && curvature[at] < TReal.From(Unknown))
                        (sum, count) = (sum + curvature[at], count + T.One);
                }
                bent = count > T.Zero ? sum / count : T.Zero;
            }
            p[i] = ((aired == 1 ? air[i] : T.Zero) + jump * bent) * scale;
        }
    }
}
