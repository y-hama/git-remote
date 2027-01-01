using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Physics;

namespace UniPhys.Physics.Continuum;

/// <summary>多重格子の1段の大きさ。</summary>
public struct MultigridShape
{
    public int X, Y, Z;
    /// <summary>反対側の端とつながる軸は 1。</summary>
    public int PeriodicX, PeriodicY, PeriodicZ;

    public readonly int Cells => X * Y * Z;

    /// <summary>番号 index の格子から、axis の方向に offset（±1）だけ離れた格子の番号。端の外は、つながっていなければ −1。</summary>
    /// <param name="at">番号 index の格子の、axis の方向の位置。</param>
    public readonly int Neighbor(int index, int at, int axis, int offset)
    {
        var size = axis == 0 ? X : axis == 1 ? Y : Z;
        var stride = axis == 0 ? 1 : axis == 1 ? X : X * Y;
        var to = at + offset;
        if (to >= 0 && to < size)
            return index + offset * stride;
        return (axis == 0 ? PeriodicX : axis == 1 ? PeriodicY : PeriodicZ) == 1 ? index - offset * (size - 1) * stride : -1;
    }
}

/// <summary>1段の係数と、解く右辺と、その近似解。</summary>
public struct MultigridLevel<T> where T : unmanaged, INumber<T>
{
    public MultigridShape Shape;
    /// <summary>格子と、x、y、z の下側の隣との結び付き。</summary>
    public ArrayView<Vec3<T>> Lower;
    /// <summary>対角の係数。解かない格子では 0。</summary>
    public ArrayView<T> Diagonal;
    public ArrayView<T> Right, Answer;
}

/// <summary>
/// 隣り合う6つの格子と結び付いた対称な連立方程式（対角 D、結び付き w で (A p)ᵢ = Dᵢ pᵢ − Σ w pⱼ）の、多重格子による前処理。
/// 粗い格子で遠くまで届く誤りをまとめて直すので、共役勾配法の繰り返しが、格子が細かくても少なくて済む。
/// </summary>
/// <remarks>
/// 2×2×2 の格子を1つにまとめ、まとめた中で一定の値を足して直す。粗い段の係数も同じ形になるので、切り取られた格子や水面があっても、同じ計算を重ねられる。
/// 各段は、重み付きの Jacobi 法を前後に1回ずつ行う。前後が同じなので前処理は対称で正定値になり、共役勾配法が収束する値は変わらない。
/// 前後の1回を、残りを粗い段へ集める計算と、直した値を戻す計算に含めるので、起動は1段につき2回で、途中でデバイスを待たない。
/// </remarks>
public sealed class Multigrid<T, TReal> : IDisposable where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    /// <summary>ならす1回の重み（1未満）と、粗い段で直す量の倍率。一定の値で直すと足りない分を、倍率で補う。</summary>
    private const double Weight = 0.8, Stretch = 1.8;
    private readonly List<IDisposable> buffers = [];
    private readonly MultigridLevel<T>[] levels;
    private readonly int size;
    private readonly Action<Index1D, int, MultigridLevel<T>, MultigridLevel<T>> coarsen;
    private readonly Action<Index1D, int, T, MultigridLevel<T>, MultigridLevel<T>> gather;
    private readonly Action<Index1D, int, T, T, MultigridLevel<T>, MultigridLevel<T>> restore;

    /// <param name="lower">最も細かい段の結び付き。</param>
    /// <param name="right">最も細かい段の右辺。</param>
    /// <param name="answer">最も細かい段の近似解を書く先。</param>
    /// <param name="size">1回のカーネル呼び出しで解く格子の数。</param>
    public Multigrid(Accelerator accelerator, MultigridShape shape, ArrayView<Vec3<T>> lower, ArrayView<T> diagonal, ArrayView<T> right, ArrayView<T> answer, int size)
    {
        this.size = size;
        List<MultigridLevel<T>> found = [new() { Shape = shape, Lower = lower, Diagonal = diagonal, Right = right, Answer = answer }];
        while (shape.Cells > 64 && (shape.X > 2 || shape.Y > 2 || shape.Z > 2))
        {
            (shape.X, shape.Y, shape.Z) = ((shape.X + 1) / 2, (shape.Y + 1) / 2, (shape.Z + 1) / 2);
            var grips = accelerator.AllocateZeroed<Vec3<T>>(shape.Cells);
            var values = Enumerable.Range(0, 3).Select(_ => accelerator.AllocateZeroed<T>(shape.Cells)).ToArray();
            buffers.Add(grips);
            buffers.AddRange(values);
            found.Add(new() { Shape = shape, Lower = grips.View, Diagonal = values[0].View, Right = values[1].View, Answer = values[2].View });
        }
        levels = [.. found];
        coarsen = accelerator.LoadKernel<int, MultigridLevel<T>, MultigridLevel<T>>(CoarsenBlock);
        gather = accelerator.LoadKernel<int, T, MultigridLevel<T>, MultigridLevel<T>>(GatherBlock);
        restore = accelerator.LoadKernel<int, T, T, MultigridLevel<T>, MultigridLevel<T>>(RestoreBlock);
    }

    /// <summary>粗い段を持つか。持たない小さな格子では、前処理は対角で割るだけになる。</summary>
    public bool Coarsens => levels.Length > 1;

    /// <summary>最も細かい段の、計算する z の層の数。その上の層の係数は 0 のままであること。</summary>
    public int Top { get; set; } = int.MaxValue;

    private int Blocks(int level)
    {
        var shape = levels[level].Shape;
        var layers = Math.Min(shape.Z, (int)((Math.Min((long)Top, levels[0].Shape.Z) + (1L << level) - 1) >> level));
        return (int)(((long)layers * shape.X * shape.Y + size - 1) / size);
    }

    /// <summary>最も細かい段の係数が変わった後に、粗い段の係数を作り直す。</summary>
    public void Prepare()
    {
        for (var k = 1; k < levels.Length; k++)
            coarsen(Blocks(k), size, levels[k - 1], levels[k]);
    }

    /// <summary>右辺から近似解を求める。answer には、先に右辺を対角で割った値が入っていること。</summary>
    public void Solve()
    {
        // 段が1つしか無い小さな格子では何もしない（呼ぶ側が、対角で割った残りを先に書いている）。
        if (levels.Length == 1)
            return;
        for (var k = 1; k < levels.Length; k++)
            gather(Blocks(k), size, TReal.From(Weight), levels[k - 1], levels[k]);
        var last = levels.Length - 1;
        // 最も粗い段は、ならすだけにする。
        restore(Blocks(last), size, TReal.From(Weight), T.Zero, levels[last], levels[last]);
        for (var k = last - 1; k >= 0; k--)
            restore(Blocks(k), size, TReal.From(Weight), TReal.From(Stretch), levels[k], levels[k + 1]);
    }

    public void Dispose()
    {
        foreach (var buffer in buffers)
            buffer.Dispose();
    }

    private static void CoarsenBlock(Index1D block, int size, MultigridLevel<T> fine, MultigridLevel<T> coarse)
    {
        var end = IntrinsicMath.Min((block + 1) * size, coarse.Shape.Cells);
        for (var c = block * size; c < end; c++)
        {
            int cx = c % coarse.Shape.X, cy = c / coarse.Shape.X % coarse.Shape.Y, cz = c / (coarse.Shape.X * coarse.Shape.Y);
            var (own, inside) = (T.Zero, T.Zero);
            var (lx, ly, lz) = (T.Zero, T.Zero, T.Zero);
            for (var child = 0; child < 8; child++)
            {
                int x = 2 * cx + (child & 1), y = 2 * cy + (child >> 1 & 1), z = 2 * cz + (child >> 2);
                if (x >= fine.Shape.X || y >= fine.Shape.Y || z >= fine.Shape.Z)
                    continue;
                var i = (z * fine.Shape.Y + y) * fine.Shape.X + x;
                if (fine.Diagonal[i] <= T.Zero)
                    continue;
                own += fine.Diagonal[i];
                for (var axis = 0; axis < 3; axis++)
                {
                    var at = axis == 0 ? x : axis == 1 ? y : z;
                    var below = fine.Shape.Neighbor(i, at, axis, -1);
                    if (below < 0 || fine.Diagonal[below] <= T.Zero)
                        continue;
                    var grip = Component(fine.Lower[i], axis);
                    // 下の隣が同じまとまりにあるのは、奇数の位置の格子だけ。端で反対側とつながる時は、まとまりが軸に1つなら同じ。
                    if ((at & 1) == 1 || at == 0 && (axis == 0 ? coarse.Shape.X : axis == 1 ? coarse.Shape.Y : coarse.Shape.Z) == 1)
                        inside += grip + grip;
                    else if (axis == 0) lx += grip;
                    else if (axis == 1) ly += grip;
                    else lz += grip;
                }
            }
            var diagonal = own - inside;
            // 外と結び付かないまとまりは、一定の値が決まらないので解かない（丸めだけの値が残る）。
            coarse.Diagonal[c] = diagonal > own * TReal.From(1e-4) ? diagonal : T.Zero;
            coarse.Lower[c] = new(lx, ly, lz);
        }
    }

    /// <summary>細かい段を右辺からならした時の残りを、まとまりごとに足して、粗い段の右辺にする。</summary>
    private static void GatherBlock(Index1D block, int size, T weight, MultigridLevel<T> fine, MultigridLevel<T> coarse)
    {
        var end = IntrinsicMath.Min((block + 1) * size, coarse.Shape.Cells);
        for (var c = block * size; c < end; c++)
        {
            int cx = c % coarse.Shape.X, cy = c / coarse.Shape.X % coarse.Shape.Y, cz = c / (coarse.Shape.X * coarse.Shape.Y);
            var sum = T.Zero;
            for (var child = 0; child < 8; child++)
            {
                int x = 2 * cx + (child & 1), y = 2 * cy + (child >> 1 & 1), z = 2 * cz + (child >> 2);
                if (x >= fine.Shape.X || y >= fine.Shape.Y || z >= fine.Shape.Z)
                    continue;
                var i = (z * fine.Shape.Y + y) * fine.Shape.X + x;
                if (fine.Diagonal[i] <= T.Zero)
                    continue;
                sum += (T.One - weight) * fine.Right[i];
                for (var axis = 0; axis < 3; axis++)
                {
                    var at = axis == 0 ? x : axis == 1 ? y : z;
                    var below = fine.Shape.Neighbor(i, at, axis, -1);
                    if (below >= 0 && fine.Diagonal[below] > T.Zero)
                        sum += Component(fine.Lower[i], axis) * weight * fine.Right[below] / fine.Diagonal[below];
                    var above = fine.Shape.Neighbor(i, at, axis, 1);
                    if (above >= 0 && fine.Diagonal[above] > T.Zero)
                        sum += Component(fine.Lower[above], axis) * weight * fine.Right[above] / fine.Diagonal[above];
                }
            }
            coarse.Right[c] = coarse.Diagonal[c] > T.Zero ? sum : T.Zero;
        }
    }

    /// <summary>ならした値に粗い段の答えを足し、もう1回ならして、この段の答えにする。stretch が 0 なら、粗い段は使わない。</summary>
    private static void RestoreBlock(Index1D block, int size, T weight, T stretch, MultigridLevel<T> fine, MultigridLevel<T> coarse)
    {
        var shape = fine.Shape;
        var end = IntrinsicMath.Min((block + 1) * size, shape.Cells);
        for (int i = block * size; i < end; i++)
        {
            var diagonal = fine.Diagonal[i];
            if (diagonal <= T.Zero)
            {
                fine.Answer[i] = T.Zero;
                continue;
            }
            int x = i % shape.X, y = i / shape.X % shape.Y, z = i / (shape.X * shape.Y);
            var here = Guess(i, x, y, z, weight, stretch, fine, coarse);
            var rest = fine.Right[i] - diagonal * here;
            for (var axis = 0; axis < 3; axis++)
            for (var side = -1; side <= 1; side += 2)
            {
                var own = axis == 0 ? x : axis == 1 ? y : z;
                var at = shape.Neighbor(i, own, axis, side);
                if (at < 0 || fine.Diagonal[at] <= T.Zero)
                    continue;
                var to = own + side;
                var length = axis == 0 ? shape.X : axis == 1 ? shape.Y : shape.Z;
                to = to < 0 ? length - 1 : to >= length ? 0 : to;
                rest += Component(fine.Lower[side < 0 ? i : at], axis) * Guess(at, axis == 0 ? to : x, axis == 1 ? to : y, axis == 2 ? to : z, weight, stretch, fine, coarse);
            }
            fine.Answer[i] = here + weight * rest / diagonal;
        }
    }

    /// <summary>1回ならした値に、粗い段の答えを足した値。</summary>
    private static T Guess(int i, int x, int y, int z, T weight, T stretch, MultigridLevel<T> fine, MultigridLevel<T> coarse)
    {
        var value = weight * fine.Right[i] / fine.Diagonal[i];
        return stretch == T.Zero ? value : value + stretch * coarse.Answer[(z / 2 * coarse.Shape.Y + y / 2) * coarse.Shape.X + x / 2];
    }

    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
}
