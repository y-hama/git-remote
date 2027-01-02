using System.Diagnostics;
using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;

namespace UniPhys.Physics.Continuum;

/// <summary>並べ方の試し: 水面の形が読む値を、値ごとの配列にしたもの。</summary>
public struct SplitState<T> where T : unmanaged, INumber<T>
{
    public ArrayView<T> Mass, Heat, Volume, Distance;
    public ArrayView<T> X, Y, Z;
    public int Shaped, Soft;
    public ArrayView<int> Soak;
}

/// <summary>並べ方の試し: 水面の形の結果を、値ごとの配列にしたもの。</summary>
public struct SplitCells<T> where T : unmanaged, INumber<T>
{
    public ArrayView<T> Mass, Room, Fill, Cut, Warmth, Thickness, Soaked;
    public ArrayView<T> VelocityX, VelocityY, VelocityZ, FacingX, FacingY, FacingZ;
}

/// <summary>
/// 「水面の形」の計算だけを、値の並べ方を変えて同じデータで走らせ、時間を比べる（作り直すかを決めるための試し。計算の本体は使わない）。
/// </summary>
public sealed partial class WaterSolver<T, TReal>
{
    private static T SplitRoom(SplitState<T> s, int i) => s.Shaped == 0 ? T.One : s.Volume[i];

    private static WaterCell<T> SplitCell(WaterRules<T> rules, SplitState<T> s, int i)
    {
        var mass = s.Mass[i];
        var wet = mass > T.Zero;
        WaterCell<T> c;
        if (s.Shaped == 1 && SplitIsImmersed(s, rules, s, i))
            c = new() { Mass = mass, Room = s.Volume[i], Fill = T.One, Velocity = wet ? new Vec3<T>(s.X[i], s.Y[i], s.Z[i]) * (T.One / mass) : new(), Warmth = wet ? s.Heat[i] / mass : T.Zero };
        else
        {
            var n = SplitFacing(s, rules, s, i);
            var room = SplitRoom(s, i);
            if (!wet)
                c = new() { Room = room };
            else
            {
                var fill = Ratio(mass, room);
                var cut = Vec3<T>.Dot(n, n) == T.Zero ? T.Zero : Plane.Cut<T, TReal>(T.Abs(n.X), T.Abs(n.Y), T.Abs(n.Z), fill);
                c = new() { Mass = mass, Room = room, Fill = fill, Velocity = new Vec3<T>(s.X[i], s.Y[i], s.Z[i]) * (T.One / mass), Facing = n, Cut = cut, Warmth = s.Heat[i] / mass };
            }
        }
        c.Thickness = rules.Thickness<TReal>(c.Warmth);
        c.Soaked = s.Soft == 1 && s.Soak[i] == 1 ? T.One : T.Zero;
        return c;
    }

    private static void SplitInBlock(Index1D block, WaterSpan size, WaterRules<T> rules, SplitState<T> s, ArrayView<WaterCell<T>> cells)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.IntLength);
        for (var i = head; i < end; i++)
            cells[i] = SplitCell(rules, s, i);
    }

    private static void SplitBothBlock(Index1D block, WaterSpan size, WaterRules<T> rules, SplitState<T> s, SplitCells<T> cells)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, cells.Mass.IntLength);
        for (var i = head; i < end; i++)
        {
            var c = SplitCell(rules, s, i);
            cells.Mass[i] = c.Mass;
            cells.Room[i] = c.Room;
            cells.Fill[i] = c.Fill;
            cells.Cut[i] = c.Cut;
            cells.Warmth[i] = c.Warmth;
            cells.Thickness[i] = c.Thickness;
            cells.Soaked[i] = c.Soaked;
            cells.VelocityX[i] = c.Velocity.X;
            cells.VelocityY[i] = c.Velocity.Y;
            cells.VelocityZ[i] = c.Velocity.Z;
            cells.FacingX[i] = c.Facing.X;
            cells.FacingY[i] = c.Facing.Y;
            cells.FacingZ[i] = c.Facing.Z;
        }
    }

    /// <summary>今の状態で、並べ方ごとに <paramref name="times"/> 回走らせた時間と、結果が今の並べ方と一致するかを返す。</summary>
    public string Trial(int times = 40)
    {
        var count = grid.Cells;
        var q = state.GetAsArray1D();
        var g = gaps.GetAsArray1D();
        var buffers = new List<IDisposable>();
        ArrayView<T> Copy(Func<int, T> value)
        {
            var values = new T[count];
            for (var i = 0; i < count; i++)
                values[i] = value(i);
            var buffer = accelerator.Allocate1D(values);
            buffers.Add(buffer);
            return buffer.View;
        }
        var split = new SplitState<T>
        {
            Mass = Copy(i => q[i].Mass), Heat = Copy(i => q[i].Heat), Volume = Copy(i => g[i].Volume), Distance = Copy(i => g[i].Distance),
            X = Copy(i => q[i].Momentum.X), Y = Copy(i => q[i].Momentum.Y), Z = Copy(i => q[i].Momentum.Z),
            Shaped = solids.Shaped, Soft = solids.Soft, Soak = solids.Soak,
        };
        var apart = new SplitCells<T>
        {
            Mass = Copy(_ => T.Zero), Room = Copy(_ => T.Zero), Fill = Copy(_ => T.Zero), Cut = Copy(_ => T.Zero), Warmth = Copy(_ => T.Zero), Thickness = Copy(_ => T.Zero), Soaked = Copy(_ => T.Zero),
            VelocityX = Copy(_ => T.Zero), VelocityY = Copy(_ => T.Zero), VelocityZ = Copy(_ => T.Zero), FacingX = Copy(_ => T.Zero), FacingY = Copy(_ => T.Zero), FacingZ = Copy(_ => T.Zero),
        };
        var mixed = accelerator.Allocate1D<WaterCell<T>>(count);
        buffers.Add(mixed);
        mixed.MemSetToZero();
        cells.View.CopyTo(mixed.View);
        var inputs = accelerator.LoadKernel<WaterSpan, WaterRules<T>, SplitState<T>, ArrayView<WaterCell<T>>>(SplitInBlock);
        var both = accelerator.LoadKernel<WaterSpan, WaterRules<T>, SplitState<T>, SplitCells<T>>(SplitBothBlock);
        double Time(Action run)
        {
            run();
            accelerator.Synchronize();
            var watch = Stopwatch.StartNew();
            for (var n = 0; n < times; n++)
                run();
            accelerator.Synchronize();
            return watch.Elapsed.TotalMilliseconds / times;
        }
        // 熱の影響が片方に寄らないように、順に3回繰り返す。
        var text = new System.Text.StringBuilder($"水面の形の試し: {count} 格子、計算する格子 {Each(active)}、各 {times} 回の平均 [ms]");
        for (var round = 1; round <= 3; round++)
        {
            var now = Time(() => shape(Each(active), Fine, rules, solids, state.View, cells.View));
            var half = Time(() => inputs(Each(active), Fine, rules, split, mixed.View));
            var whole = Time(() => both(Each(active), Fine, rules, split, apart));
            text.Append($"\n  {round} 回目: 今の並べ方 {now:F2}、読む値を分ける {half:F2}、読み書きとも分ける {whole:F2}");
        }
        var (want, have) = (cells.GetAsArray1D(), mixed.GetAsArray1D());
        var (fill, facing) = (apart.Fill, apart.FacingZ);
        var fills = new T[count];
        var facings = new T[count];
        fill.CopyToCPU(accelerator.DefaultStream, fills);
        facing.CopyToCPU(accelerator.DefaultStream, facings);
        accelerator.Synchronize();
        var differ = Enumerable.Range(0, count).Count(i => want[i].Fill != have[i].Fill || want[i].Facing.Z != have[i].Facing.Z || want[i].Fill != fills[i] || want[i].Facing.Z != facings[i] || want[i].Cut != have[i].Cut);
        text.Append($"\n  今の並べ方と結果の違う格子: {differ}");
        foreach (var buffer in buffers)
            buffer.Dispose();
        return text.ToString();
    }

    private static bool SplitIsImmersed(SplitState<T> states, WaterRules<T> rules, SplitState<T> solids, int i)
    {
                if (solids.Volume[i] == T.Zero || solids.Distance[i] > TReal.From(2))
            return false;
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var count = 0;
        for (var k = 0; k < 6; k++)
        {
            var at = Neighbor(rules, x, y, z, k / 2, k % 2 * 2 - 1);
            if (at < 0 || solids.Volume[at] < TReal.From(0.5))
                continue;
            if (Ratio(states.Mass[at], solids.Volume[at]) < TReal.From(0.9))
                return false;
            count++;
        }
        return count > 0;
    }

    private static Vec3<T> SplitFacing(SplitState<T> states, WaterRules<T> rules, SplitState<T> solids, int i)
    {
        var mass = Ratio(states.Mass[i], SplitRoom(solids, i));
        if (mass <= T.Zero || mass >= T.One)
            return new();
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var n = new Vec3<T>();
        for (var k = 0; k < 27; k++)
        {
            int dx = k % 3 - 1, dy = k / 3 % 3 - 1, dz = k / 9 - 1;
            var weight = SplitFill(states, rules, solids, x + dx, y + dy, z + dz, mass) * TReal.From((dx == 0 ? 2 : 1) * (dy == 0 ? 2 : 1) * (dz == 0 ? 2 : 1) / 32.0);
            n += new Vec3<T>(TReal.From(-dx), TReal.From(-dy), TReal.From(-dz)) * weight;
        }
        var size = T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z);
        if (size < (mass > TReal.From(0.5) ? TReal.From(1e-2) : TReal.From(1e-20)))
            return new();
        n = SplitLeveled(states, rules, solids, x, y, z, n);
        return n * (T.One / (T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z)));
    }

    private static Vec3<T> SplitLeveled(SplitState<T> states, WaterRules<T> rules, SplitState<T> solids, int x, int y, int z, Vec3<T> n)
    {
        T ax = T.Abs(n.X), ay = T.Abs(n.Y), az = T.Abs(n.Z);
        var axis = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
        var up = Component(n, axis) > T.Zero ? 1 : -1;
        var slope = Unit(axis) * TReal.From(up);
        for (var k = 1; k <= 2; k++)
        {
            var side = (axis + k) % 3;
            var (low, high) = (SplitHeight(states, rules, solids, x, y, z, axis, up, side, -1), SplitHeight(states, rules, solids, x, y, z, axis, up, side, 1));
            if (low < T.Zero || high < T.Zero)
                return n;
            slope += Unit(side) * ((low - high) * TReal.From(0.5));
        }
        return slope;
    }

    private static T SplitHeight(SplitState<T> states, WaterRules<T> rules, SplitState<T> solids, int x, int y, int z, int axis, int up, int side, int shift)
    {
        const int reach = 3;
        var sum = T.Zero;
        for (var k = -reach; k <= reach; k++)
        {
            var step = k * up;
            var fill = SplitFill(states, rules, solids, x + (side == 0 ? shift : 0) + (axis == 0 ? step : 0), y + (side == 1 ? shift : 0) + (axis == 1 ? step : 0), z + (side == 2 ? shift : 0) + (axis == 2 ? step : 0), -T.One);
            // 固体に塞がれた格子があると、列の高さは決まらない。
            if (fill < T.Zero || k == -reach && fill < TReal.From(0.99) || k == reach && fill > TReal.From(0.01))
                return -T.One;
            sum += fill;
        }
        return sum;
    }

    private static T SplitFill(SplitState<T> states, WaterRules<T> rules, SplitState<T> solids, int x, int y, int z, T closed)
    {
        var at = rules.Index(Mirror(x, rules.X, rules.EdgeX), Mirror(y, rules.Y, rules.EdgeY), Mirror(z, rules.Z, rules.EdgeZ));
        var room = SplitRoom(solids, at);
        return room > T.Zero ? Ratio(states.Mass[at], room) : closed;
    }
}
