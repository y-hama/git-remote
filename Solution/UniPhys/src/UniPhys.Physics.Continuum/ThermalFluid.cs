using System.Numerics;
using UniPhys.Compute;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>ThermalFluid のカーネルに渡す値。長さは格子の幅、速さは √(kT ÷ 格子の質量) を1とする。</summary>
public struct ThermalRules<T> where T : unmanaged, INumber<T>
{
    public int X, Y, Z;
    public FluidEdge EdgeX, EdgeY, EdgeZ;
    /// <summary>ステップの半分の間に、粘性と圧力が速度を変える割合。</summary>
    public T Rub, Press;
    /// <summary>ステップの半分に加わる、ずれと膨らみのゆらぎの大きさ。</summary>
    public T Shake, Pulse;
    /// <summary>音速の2乗 × ステップの半分。</summary>
    public T Spring;
    /// <summary>ステップの長さ。</summary>
    public T Step;
    public uint Seed, Turn;

    public readonly int Index(int x, int y, int z) => (z * Y + y) * X + x;
    public readonly int Size(int axis) => axis == 0 ? X : axis == 1 ? Y : Z;
    public readonly FluidEdge Edge(int axis) => axis == 0 ? EdgeX : axis == 1 ? EdgeY : EdgeZ;
}

/// <summary>
/// 熱で震え続ける流体（線形の揺動流体力学。Landau–Lifshitz の方程式）。粘性で失われる分と、熱の揺れで加わる分がつり合う。
/// </summary>
/// <remarks>
/// 速度は格子の面に、密度は格子の中心に置く。粘性と音は中点の値で陰的に解く。線形の方程式では、この方法は時間刻みの長さによらず、
/// 熱平衡でのゆらぎの大きさを正しく保つ（揺動散逸定理が、離散化した方程式でもそのまま成り立つ）。
/// 流れが自分を運ぶ項は省く。格子の幅が、粘性率 ÷ (密度 × ゆらぎの速さ) より小さければ、無視できる。
/// </remarks>
public sealed class ThermalFluid<T, TReal> : IDisposable where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    /// <summary>ボルツマン定数 [J/K]。</summary>
    public const double Boltzmann = 1.380649e-23;
    private const int MostIterations = 1000;
    private readonly int blockSize, blocks;
    private readonly FluidGrid grid;
    private readonly double speed, tolerance;
    private ThermalRules<T> rules;
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> velocity, middle, residual, direction, image;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> excess, sums;
    private readonly Reduction<T> reduction;
    private readonly Action<Index1D, int, ThermalRules<T>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<Vec3<T>>> kick;
    private readonly Action<Index1D, int, ThermalRules<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>> apply;
    private readonly Action<Index1D, int, T, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>> descend;
    private readonly Action<Index1D, int, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> aim;
    private readonly Action<Index1D, int, ThermalRules<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>> finish;

    /// <param name="temperature">流体の温度 [K]。</param>
    /// <param name="bulk">体積粘性率 [Pa·s]。</param>
    /// <param name="timeStep">1ステップの長さ [s]。長くしても、ゆらぎの大きさは変わらない。渦の動きを追うには、粘性が格子1つに伝わる時間（幅² ÷ 動粘性率）より短くする。</param>
    public ThermalFluid(Accelerator accelerator, FluidGrid grid, FluidMaterial material, double temperature, double timeStep, double bulk = 0, uint seed = 1, double tolerance = 1e-5)
    {
        (this.grid, TimeStep, this.tolerance) = (grid, timeStep, tolerance);
        speed = Math.Sqrt(Boltzmann * temperature / (material.Density * Math.Pow(grid.CellSize, 3)));
        var time = grid.CellSize / speed;
        var step = timeStep / time;
        // 膨らむ動きには、ずれの粘性の 1/3 と体積粘性が働く。
        var (shear, swell) = (material.Viscosity / material.Density * time / (grid.CellSize * grid.CellSize), (material.Viscosity / 3 + bulk) / material.Density * time / (grid.CellSize * grid.CellSize));
        var sound = material.SoundSpeed / speed;
        rules = new()
        {
            X = grid.X, Y = grid.Y, Z = grid.Z, EdgeX = grid.EdgeX, EdgeY = grid.EdgeY, EdgeZ = grid.EdgeZ,
            Rub = TReal.From(shear * step / 2), Press = TReal.From(swell * step / 2 + sound * sound * step * step / 4), Spring = TReal.From(sound * sound * step / 2), Step = TReal.From(step),
            Shake = TReal.From(Math.Sqrt(2 * shear * step) / 2), Pulse = TReal.From(Math.Sqrt(2 * swell * step) / 2), Seed = seed,
        };
        blockSize = BlockSize.For(accelerator, grid.Cells);
        blocks = (grid.Cells + blockSize - 1) / blockSize;
        MemoryBuffer1D<Vec3<T>, Stride1D.Dense> Empty() => accelerator.Allocate1D(new Vec3<T>[grid.Cells]);
        (velocity, middle, residual, direction, image) = (Empty(), Empty(), Empty(), Empty(), Empty());
        excess = accelerator.Allocate1D(new T[grid.Cells]);
        sums = accelerator.AllocateZeroed<T>(blocks);
        reduction = new(accelerator);
        kick = accelerator.LoadKernel<int, ThermalRules<T>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<Vec3<T>>>(KickBlock);
        apply = accelerator.LoadKernel<int, ThermalRules<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(ApplyBlock);
        descend = accelerator.LoadKernel<int, T, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(DescendBlock);
        aim = accelerator.LoadKernel<int, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(AimBlock);
        finish = accelerator.LoadKernel<int, ThermalRules<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(FinishBlock);
    }

    public double TimeStep { get; }
    public double Time { get; private set; }
    /// <summary>連立方程式を解くための繰り返しの、これまでの合計。</summary>
    public long Iterations { get; private set; }
    /// <summary>反復の上限に達し、目標まで解けなかった連立方程式の数。0 でなければ、結果にその分の解き残しがある。</summary>
    public long Unfinished { get; private set; }

    public void Step(int count = 1)
    {
        for (var n = 0; n < count; n++)
        {
            rules.Turn++;
            // 右辺を residual に置く。初めの見積もりは今の速度。
            kick(blocks, blockSize, rules, velocity.View, excess.View, residual.View);
            middle.View.CopyFrom(velocity.View);
            apply(blocks, blockSize, rules, middle.View, image.View, sums.View);
            descend(blocks, blockSize, T.Zero, T.One, middle.View, image.View, middle.View, residual.View, sums.View);
            var rate = Sum();
            aim(blocks, blockSize, T.Zero, residual.View, direction.View);
            var goal = tolerance * tolerance * grid.Cells * 3;
            var i = 0;
            for (; i < MostIterations && rate > goal; i++)
            {
                apply(blocks, blockSize, rules, direction.View, image.View, sums.View);
                var curve = Sum();
                if (!(curve > 0))
                    break;
                var length = TReal.From(rate / curve);
                descend(blocks, blockSize, length, length, direction.View, image.View, middle.View, residual.View, sums.View);
                var now = Sum();
                aim(blocks, blockSize, TReal.From(now / rate), residual.View, direction.View);
                rate = now;
                Iterations++;
            }
            if (i == MostIterations && rate > goal)
                Unfinished++;
            finish(blocks, blockSize, rules, middle.View, velocity.View, excess.View);
            Time += TimeStep;
        }
    }

    /// <summary>格子の下側の面の速度 [m/s]。X 成分は X に垂直な面の値。</summary>
    public Vector3D[] Velocities() => Array.ConvertAll(velocity.GetAsArray1D(), v => new Vector3D(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z)) * speed);

    /// <summary>格子ごとの、密度の基準からのずれの割合。</summary>
    public double[] Densities() => Array.ConvertAll(excess.GetAsArray1D(), TReal.ToDouble);

    public void Dispose()
    {
        foreach (var buffer in new IDisposable[] { velocity, middle, residual, direction, image, excess, sums })
            buffer.Dispose();
        reduction.Dispose();
    }

    private double Sum() => reduction.Read(sums.View, blocks, 1, 1, 1)[0];

    /// <summary>連立方程式の右辺。今の速度に、圧力と熱の揺れの、ステップの半分の分を加える。</summary>
    private static void KickBlock(Index1D block, int size, ThermalRules<T> rules, ArrayView<Vec3<T>> velocity, ArrayView<T> excess, ArrayView<Vec3<T>> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, to.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var sum = velocity[i];
            for (var axis = 0; axis < 3; axis++)
            {
                var below = Neighbor(rules, i, axis, -1);
                // 壁の面の速度は、いつも 0。
                if (below < 0)
                    continue;
                var push = (excess[below] - excess[i]) * rules.Spring + (Noise(rules, i, 9) - Noise(rules, below, 9)) * rules.Pulse;
                var shake = Noise(rules, i, axis * 4) - Noise(rules, below, axis * 4);
                for (var k = 1; k < 3; k++)
                {
                    var side = (axis + k) % 3;
                    var above = Neighbor(rules, i, side, 1);
                    // 壁までの距離は格子の半分なので、粘性も、揺れの2乗も2倍になる。
                    shake += above < 0 ? Noise(rules, i, 10 + axis * 3 + side) * TReal.From(1.4142135623730951) : Noise(rules, above, axis * 3 + side);
                    shake -= Noise(rules, i, axis * 3 + side) * (Neighbor(rules, i, side, -1) < 0 ? TReal.From(1.4142135623730951) : T.One);
                }
                sum += Unit(axis) * (push + shake * rules.Shake);
            }
            to[i] = sum;
        }
    }

    /// <summary>image = (1 + 粘性 + 圧力) v。どの項も対称で、正の値だけを持つ。</summary>
    private static void ApplyBlock(Index1D block, int size, ThermalRules<T> rules, ArrayView<Vec3<T>> v, ArrayView<Vec3<T>> image, ArrayView<T> sums)
    {
        var (end, total) = (IntrinsicMath.Min((block + 1) * size, v.IntLength), T.Zero);
        for (var i = block * size; i < end; i++)
        {
            var sum = new Vec3<T>();
            var spread = Spread(rules, v, i);
            for (var axis = 0; axis < 3; axis++)
            {
                var below = Neighbor(rules, i, axis, -1);
                if (below < 0)
                    continue;
                var (own, drag) = (Component(v[i], axis), T.Zero);
                for (var side = 0; side < 3; side++)
                    for (var k = -1; k < 2; k += 2)
                    {
                        var at = Neighbor(rules, i, side, k);
                        // 自分の向きでは、壁の面そのものが1格子先にある。横の向きでは、壁は半格子先にある。
                        drag += at < 0 ? own * (side == axis ? T.One : TReal.From(2)) : own - Component(v[at], axis);
                    }
                sum += Unit(axis) * (own + drag * rules.Rub + (Spread(rules, v, below) - spread) * rules.Press);
            }
            image[i] = sum;
            total += Vec3<T>.Dot(sum, v[i]);
        }
        sums[block] = total;
    }

    private static void DescendBlock(Index1D block, int size, T step, T cut, ArrayView<Vec3<T>> direction, ArrayView<Vec3<T>> image, ArrayView<Vec3<T>> answer, ArrayView<Vec3<T>> residual, ArrayView<T> sums)
    {
        var (end, total) = (IntrinsicMath.Min((block + 1) * size, answer.IntLength), T.Zero);
        for (var i = block * size; i < end; i++)
        {
            answer[i] += direction[i] * step;
            var rest = residual[i] - image[i] * cut;
            residual[i] = rest;
            total += Vec3<T>.Dot(rest, rest);
        }
        sums[block] = total;
    }

    private static void AimBlock(Index1D block, int size, T keep, ArrayView<Vec3<T>> residual, ArrayView<Vec3<T>> direction)
    {
        var end = IntrinsicMath.Min((block + 1) * size, direction.IntLength);
        for (var i = block * size; i < end; i++)
            direction[i] = residual[i] + direction[i] * keep;
    }

    /// <summary>中点の速度から、次の時刻の速度と密度を求める。</summary>
    private static void FinishBlock(Index1D block, int size, ThermalRules<T> rules, ArrayView<Vec3<T>> middle, ArrayView<Vec3<T>> velocity, ArrayView<T> excess)
    {
        var end = IntrinsicMath.Min((block + 1) * size, velocity.IntLength);
        for (var i = block * size; i < end; i++)
        {
            velocity[i] = middle[i] * TReal.From(2) - velocity[i];
            excess[i] = excess[i] - Spread(rules, middle, i) * rules.Step;
        }
    }

    /// <summary>格子から出ていく流れ（速度の発散）。</summary>
    private static T Spread(ThermalRules<T> rules, ArrayView<Vec3<T>> v, int i)
    {
        var sum = T.Zero;
        for (var axis = 0; axis < 3; axis++)
        {
            var above = Neighbor(rules, i, axis, 1);
            sum += (above < 0 ? T.Zero : Component(v[above], axis)) - Component(v[i], axis);
        }
        return sum;
    }

    /// <summary>場所と種類ごとの、平均 0、標準偏差 1 の乱数。隣り合う面が同じ場所の値を逆向きに受けるので、運動量の合計は変わらない。</summary>
    private static T Noise(ThermalRules<T> rules, int at, int kind) => TReal.From(Dice.Normal(rules.Seed, rules.Turn, (uint)(at * 20 + kind)).Item1);

    /// <summary>axis の方向に offset だけ離れた格子の番号。壁の向こうは −1。</summary>
    private static int Neighbor(ThermalRules<T> rules, int i, int axis, int offset)
    {
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        int at = (axis == 0 ? x : axis == 1 ? y : z) + offset, size = rules.Size(axis);
        if (rules.Edge(axis) == FluidEdge.Periodic)
            at = (at + size) % size;
        if (at < 0 || at >= size)
            return -1;
        return axis == 0 ? rules.Index(at, y, z) : axis == 1 ? rules.Index(x, at, z) : rules.Index(x, y, at);
    }

    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);
    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
}
