using UniPhys.Compute;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 水の中で変形する物（<see cref="IMatter"/>）との連成。
/// </summary>
/// <remarks>
/// 水と物を、場所ごとに割合を持つ、縮まない混ざりものとして、1つの圧力の方程式を解く。
/// 面を通る体積の流れは 水の分 + 物の分で、圧力の差は、水には水の密度で、物には物の密度で働く。
/// 物の重さが方程式に入るので、軽い物や柔らかい物でも、一緒に動く水の重さ（付加質量）が正しく効き、発散しない。
/// 物が自分で持つ力（重力、弾性の力、接触）は、物の解き方が細かい刻みで加える。その間、直前に求めた圧力の差を加え続け、
/// 次の圧力は、加えた分を除いた速度から求め直す。
/// </remarks>
public sealed partial class WaterSolver<T, TReal>
{
    private readonly IMatter? soft;
    /// <summary>水の領域の角のワールド座標。</summary>
    private readonly Vector3D softOrigin;
    /// <summary>今の一片。物を進めた後は、読み直す。</summary>
    private MatterPiece[]? pieces;
    private MemoryBuffer1D<T, Stride1D.Dense>? cover;
    private MemoryBuffer1D<Vec3<T>, Stride1D.Dense>? faceCover, flux, give;
    private MemoryBuffer1D<int, Stride1D.Dense>? soaked;
    private Action<Index1D, WaterSpan, WaterRules<T>, WaterSolids<T>>? soak, shut;
    /// <summary>物に加え続けている、面ごとの速度の変化を時間で割ったもの（水の密度の物についての値、無次元）。</summary>
    private Vector3D[] pressing = [];

    /// <summary>水が変形する物に与えた、運動量と原点のまわりの角運動量の合計。</summary>
    public (Vector3D Momentum, Vector3D Angular) SoftGiven { get; private set; }

    private WaterSolids<T> Softened(Accelerator accelerator, WaterSolids<T> solids)
    {
        var count = soft is null ? 1 : grid.Cells;
        cover = accelerator.Allocate1D(new T[count]);
        faceCover = accelerator.Allocate1D(new Vec3<T>[count]);
        flux = accelerator.Allocate1D(new Vec3<T>[count]);
        give = accelerator.Allocate1D(new Vec3<T>[count]);
        soaked = accelerator.Allocate1D(new int[count]);
        if (soft is not null)
        {
            soak = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>>(SoakBlock);
            shut = accelerator.LoadKernel<WaterSpan, WaterRules<T>, WaterSolids<T>>(ShutBlock);
            pressing = new Vector3D[grid.Cells];
        }
        return solids with { Soft = soft is null ? 0 : 1, Cover = cover.View, FaceCover = faceCover.View, Flux = flux.View, Drag = give.View, Soak = soaked.View };
    }

    private void Drift(double seconds)
    {
        if (soft is null)
            return;
        soft.Advance(seconds);
        pieces = null;
    }

    private MatterPiece[] Pieces() => pieces ??= [.. soft!.Read()];

    private double SoftSpeed() => soft is null ? 0 : Pieces().Select(p => p.Velocity.Length).DefaultIfEmpty().Max();

    private Vector3D Local(Vector3D world) => (world - softOrigin) * (1 / units.Length);

    /// <summary>一片のある所の、面の値。</summary>
    private Vector3D Sample(Vector3D[] field, Vector3D center, double size)
    {
        var lattice = new SoftLattice(grid);
        Span<double> at = stackalloc double[3];
        for (var axis = 0; axis < 3; axis++)
        {
            var (sum, a) = (0.0, axis);
            lattice.Spread(center, size, axis, (i, share) => sum += SoftLattice.Component(field[i], a) * share);
            at[axis] = sum;
        }
        return new(at[0], at[1], at[2]);
    }

    /// <summary>物が占める所を、水の格子に写す。</summary>
    private void Soak()
    {
        if (soft is null)
            return;
        var lattice = new SoftLattice(grid);
        var whole = new double[grid.Cells];
        var (faced, weight) = (new double[grid.Cells * 3], new double[grid.Cells * 3]);
        foreach (var p in Pieces())
        {
            var (center, size) = (Local(p.Position), p.Size / units.Length);
            var (part, ratio) = (p.Volume / Math.Pow(units.Length, 3), units.Density / p.Density);
            lattice.Spread(center, size, -1, (i, share) => whole[i] += share * part);
            for (var axis = 0; axis < 3; axis++)
            {
                var a = axis;
                lattice.Spread(center, size, axis, (i, share) =>
                {
                    faced[i * 3 + a] += share * part;
                    weight[i * 3 + a] += share * part * ratio;
                });
            }
        }
        cover!.CopyFromCPU([.. whole.Select(v => TReal.From(Math.Min(v, 1)))]);
        faceCover!.CopyFromCPU(Packed(faced));
        give!.CopyFromCPU(Packed(weight));
        soak!(Each(blocks), Everywhere, rules, solids);
        shut!(Each(blocks), Everywhere, rules, solids);
        Flood(whole);
    }

    private Vec3<T>[] Packed(double[] values) =>
        [.. Enumerable.Range(0, grid.Cells).Select(i => new Vec3<T>(TReal.From(values[i * 3]), TReal.From(values[i * 3 + 1]), TReal.From(values[i * 3 + 2])))];

    /// <summary>
    /// 水が無くても圧力を求める格子を決める。半分以上を物が占め、水のある格子から、横か下（重力の向き）へたどれる所。
    /// 上へはたどらないので、水面より上に出た部分や、濡れていない物には、水圧がかからない。
    /// </summary>
    private void Flood(double[] whole)
    {
        var (open, water) = (gaps.GetAsArray1D(), state.GetAsArray1D());
        var flags = new int[grid.Cells];
        var queue = new Queue<int>();
        for (var i = 0; i < grid.Cells; i++)
        {
            var room = TReal.ToDouble(open[i].Volume);
            if (room > 0 && TReal.ToDouble(water[i].Mass) >= 0.5 * room)
                queue.Enqueue(i);
        }
        var down = ToVector(rules.Acceleration);
        while (queue.TryDequeue(out var i))
        {
            int x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
            for (var k = 0; k < 6; k++)
            {
                var (axis, sign) = (k / 2, k % 2 * 2 - 1);
                if (rules.IsFlat(axis) || SoftLattice.Component(down, axis) * sign < 0)
                    continue;
                var at = Neighbor(rules, x, y, z, axis, sign);
                if (at < 0 || flags[at] != 0 || whole[at] < 0.5)
                    continue;
                flags[at] = 1;
                queue.Enqueue(at);
            }
        }
        soaked!.CopyFromCPU(flags);
    }

    /// <summary>圧力を求める前に、物が面を通る体積の流れを、直前の圧力の分を除いた速度で求める。</summary>
    private void Drive(double force)
    {
        if (soft is null)
            return;
        var lattice = new SoftLattice(grid);
        var carried = new double[grid.Cells * 3];
        foreach (var p in Pieces())
        {
            var (center, size) = (Local(p.Position), p.Size / units.Length);
            var (part, ratio) = (p.Volume / Math.Pow(units.Length, 3), units.Density / p.Density);
            var free = p.Velocity * (1 / units.Speed) - Sample(pressing, center, size) * (force * ratio);
            for (var axis = 0; axis < 3; axis++)
            {
                var a = axis;
                lattice.Spread(center, size, axis, (i, share) => carried[i * 3 + a] += share * part * SoftLattice.Component(free, a));
            }
        }
        flux!.CopyFromCPU(Packed(carried));
    }

    /// <summary>求めた圧力で物の速度を直し、次に物を進める間の加速度を渡す。</summary>
    private void Yield(double force)
    {
        if (soft is null)
            return;
        var (values, p) = (cells.GetAsArray1D(), pressure.GetAsArray1D());
        // 気体の圧力は、気体の側が物の全表面に加える。水が物に伝えるのは、そこからの差（水の深さと動きの分）。
        // 同じ圧力を2つの離散化に分けると、大きな圧力の下で、打ち消し合うはずの力が残る。
        var gas = solids.Aired == 1 ? air!.GetAsArray1D() : null;
        double Over(int i) => TReal.ToDouble(p[i]) - (gas is null ? 0 : TReal.ToDouble(gas[i]) * force);
        var found = new Vector3D[grid.Cells];
        var last = (int)Math.Min((long)active * blockSize, grid.Cells);
        Span<double> at = stackalloc double[3];
        for (var i = 0; i < last; i++)
        {
            int x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
            for (var axis = 0; axis < 3; axis++)
            {
                at[axis] = 0;
                var below = Neighbor(rules, x, y, z, axis, -1);
                if (below < 0 || rules.IsFlat(axis))
                    continue;
                var (wet, other) = (IsWet(values[i]), IsWet(values[below]));
                if (wet || other)
                    at[axis] = -TReal.ToDouble(Grip(Full(values[i]), Full(values[below]))) * ((wet ? Over(i) : 0) - (other ? Over(below) : 0));
            }
            found[i] = new(at[0], at[1], at[2]);
        }
        Extend(found, values, last);
        var list = Pieces();
        var changes = new Vector3D[list.Length];
        var (momentum, angular) = SoftGiven;
        for (var k = 0; k < list.Length; k++)
        {
            var piece = list[k];
            var (center, size) = (Local(piece.Position), piece.Size / units.Length);
            var ratio = units.Density / piece.Density;
            var given = Sample(found, center, size) * (ratio * units.Speed);
            changes[k] = given - Sample(pressing, center, size) * (force * ratio * units.Speed);
            var impulse = given * (piece.Density * piece.Volume);
            momentum += impulse;
            angular += Vector3D.Cross(piece.Position, impulse);
            list[k] = piece with { Velocity = piece.Velocity + changes[k] };
        }
        SoftGiven = (momentum, angular);
        soft.Kick(changes);
        if (!(force > 0))
            return;
        pressing = [.. found.Select(v => v * (1 / force))];
        var (field, length) = (pressing, list.Length > 0 ? list[0].Size / units.Length : 1);
        var scale = units.Density * units.Speed / units.Time;
        soft.Press(pressKey, (world, density) => Sample(field, Local(world), length) * (scale / density));
    }

    /// <summary>
    /// 動かない固体に塞がれた格子との面には、水圧が無い。そのまま使うと、底に置いた物の下の面に、水圧 0 との差が働いて浮力が足りなくなる。
    /// 面の値は、水の側の次の面と同じ（壁の中まで同じ圧力の勾配が続く）とする。
    /// </summary>
    private void Extend(Vector3D[] found, WaterCell<T>[] values, int last)
    {
        var fixtures = still.GetAsArray1D();
        if (fixtures.Length < grid.Cells)
            return;
        var from = (Vector3D[])found.Clone();
        for (var i = 0; i < last; i++)
        {
            int x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
            for (var axis = 0; axis < 3; axis++)
            {
                var below = Neighbor(rules, x, y, z, axis, -1);
                if (below < 0 || rules.IsFlat(axis))
                    continue;
                var (shut, under) = (fixtures[i].Volume == T.Zero, fixtures[below].Volume == T.Zero);
                if (shut == under || !IsWet(values[shut ? below : i]))
                    continue;
                // 水の側の格子の、反対の面。
                var next = shut ? below : Neighbor(rules, x, y, z, axis, 1);
                if (next < 0)
                    continue;
                var value = SoftLattice.Component(from[next], axis);
                var v = found[i];
                found[i] = axis == 0 ? new(value, v.Y, v.Z) : axis == 1 ? new(v.X, value, v.Z) : new(v.X, v.Y, value);
            }
        }
    }

    /// <summary>変形する物が占める分だけ、塞がれていない体積と面積を減らす。</summary>
    private static void SoakBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, solids.Gaps.IntLength);
        for (var i = head; i < end; i++)
        {
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var (gap, covered) = (solids.Gaps[i], solids.Cover[i]);
            if (covered > T.Zero)
            {
                gap.Volume = T.Min(gap.Volume, T.One - covered);
                if (gap.Volume < TReal.From(0.02))
                    gap.Volume = T.Zero;
                gap.Distance = T.Min(gap.Distance, T.One - covered - covered);
            }
            for (var axis = 0; axis < 3; axis++)
            {
                var above = Neighbor(rules, x, y, z, axis, 1);
                var lower = T.Max(T.Zero, T.One - Component(solids.FaceCover[i], axis));
                gap.Lower += Unit(axis) * T.Min(T.Zero, lower - Component(gap.Lower, axis));
                if (above < 0)
                    continue;
                var upper = T.Max(T.Zero, T.One - Component(solids.FaceCover[above], axis));
                gap.Upper += Unit(axis) * T.Min(T.Zero, upper - Component(gap.Upper, axis));
            }
            solids.Gaps[i] = gap;
        }
    }

    /// <summary>塞がれた格子との間の面を閉じる。剛体の表面の面積（Side）は変えない。</summary>
    private static void ShutBlock(Index1D block, WaterSpan size, WaterRules<T> rules, WaterSolids<T> solids)
    {
        var head = size.First(block);
        var end = IntrinsicMath.Min(head + size.Size, solids.Gaps.IntLength);
        for (var i = head; i < end; i++)
        {
            var gap = solids.Gaps[i];
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            for (var axis = 0; axis < 3; axis++)
            {
                int below = Neighbor(rules, x, y, z, axis, -1), above = Neighbor(rules, x, y, z, axis, 1);
                if (gap.Volume == T.Zero || below >= 0 && solids.Gaps[below].Volume == T.Zero)
                    gap.Lower += Unit(axis) * -Component(gap.Lower, axis);
                if (gap.Volume == T.Zero || above >= 0 && solids.Gaps[above].Volume == T.Zero)
                    gap.Upper += Unit(axis) * -Component(gap.Upper, axis);
            }
            solids.Gaps[i] = gap;
        }
    }

    /// <summary>変形する物が、格子から面を通って運び出す体積。</summary>
    private static T Carried(WaterSolids<T> solids, WaterRules<T> rules, int x, int y, int z)
    {
        var sum = T.Zero;
        for (var axis = 0; axis < 3; axis++)
        {
            int below = Neighbor(rules, x, y, z, axis, -1), above = Neighbor(rules, x, y, z, axis, 1);
            if (above >= 0)
                sum += Component(solids.Flux[above], axis);
            if (below >= 0)
                sum -= Component(solids.Flux[rules.Index(x, y, z)], axis);
        }
        return sum;
    }
}
