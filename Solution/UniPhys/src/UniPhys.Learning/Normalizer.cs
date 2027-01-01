using UniPhys.Compute;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Physics;

namespace UniPhys.Learning;

/// <summary>観測の項目ごとに、今までの平均と広がりを覚え、どの項目もおおよそ −1〜1 にそろえる。</summary>
public sealed class Normalizer : IDisposable
{
    private readonly Algebra<float, Fp32> algebra;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> statistics, parts, work, sums;
    private readonly Action<Index1D, int, ArrayView<float>, ArrayView<float>, ArrayView<float>> square;
    private readonly Action<Index1D, int, float, float, ArrayView<float>, ArrayView<float>> learn;
    private readonly Action<Index1D, int, ArrayView<float>, ArrayView<float>, ArrayView<float>> apply;

    public Normalizer(Accelerator accelerator, Algebra<float, Fp32> algebra, int items, int rows)
    {
        (this.algebra, Items) = (algebra, items);
        statistics = accelerator.Allocate1D(Enumerable.Repeat(0f, items).Concat(Enumerable.Repeat(1f, items)).ToArray());
        parts = accelerator.AllocateZeroed<float>((long)rows * items * 2);
        work = accelerator.AllocateZeroed<float>(Algebra<float, Fp32>.SumSize(rows, items * 2));
        sums = accelerator.AllocateZeroed<float>(items * 2);
        square = algebra.Launcher.Load<int, ArrayView<float>, ArrayView<float>, ArrayView<float>>(SquareKernel);
        learn = algebra.Launcher.Load<int, float, float, ArrayView<float>, ArrayView<float>>(LearnKernel);
        apply = algebra.Launcher.Load<int, ArrayView<float>, ArrayView<float>, ArrayView<float>>(ApplyKernel);
    }

    public int Items { get; }
    /// <summary>項目ごとの平均の後に、項目ごとの分散。</summary>
    public ArrayView<float> Statistics => statistics.View;
    /// <summary>今までに見た行の数。</summary>
    public double Seen { get; set; }

    public void Dispose()
    {
        foreach (var buffer in new[] { statistics, parts, work, sums })
            buffer.Dispose();
    }

    public void Learn(ArrayView<float> rows, int count)
    {
        square(count * Items * 2, Items, statistics.View, rows, parts.View);
        algebra.Sum(count, Items * 2, parts.View, work.View, sums.View);
        Seen += count;
        learn(Items, Items, 1f / count, (float)(count / Seen), sums.View, statistics.View);
    }

    /// <summary>そろえた値を、行の最後に 1 を付けて書く。</summary>
    public void Apply(ArrayView<float> rows, ArrayView<float> to, int count) => apply(count * (Items + 1), Items, statistics.View, rows, to);

    /// <summary>数でない値は 0 とみなす。壊れた世界の観測が、ほかの世界に広がらないようにする。</summary>
    private static float Clean(float x) => x - x == 0 ? x : 0;

    /// <summary>今の平均からのずれと、その2乗。平均から測るので、FP32 でも桁が落ちにくい。</summary>
    private static void SquareKernel(Index1D index, int items, ArrayView<float> statistics, ArrayView<float> rows, ArrayView<float> to)
    {
        int row = index / (2 * items), k = index % (2 * items), item = k % items;
        var off = Clean(rows[row * items + item]) - statistics[item];
        to[index] = k < items ? off : off * off;
    }

    private static void LearnKernel(Index1D item, int items, float one, float weight, ArrayView<float> sums, ArrayView<float> statistics)
    {
        float shift = sums[item] * one, square = sums[item + items] * one;
        statistics[item] += weight * shift;
        // 新しい行の平均 2 乗から、平均が動いた分を引く。
        statistics[item + items] = (1 - weight) * statistics[item + items] + weight * square - weight * weight * shift * shift;
    }

    private static void ApplyKernel(Index1D index, int items, ArrayView<float> statistics, ArrayView<float> rows, ArrayView<float> to)
    {
        int row = index / (items + 1), item = index % (items + 1);
        if (item == items)
        {
            to[index] = 1;
            return;
        }
        var value = (Clean(rows[row * items + item]) - statistics[item]) / XMath.Sqrt(statistics[item + items] + 1e-4f);
        to[index] = XMath.Clamp(value, -10f, 10f);
    }
}
