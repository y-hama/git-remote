using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Physics;

namespace UniPhys.Learning;

/// <summary>行列の積 C[r, c] = Σk A[r, k] B[c, k] の、大きさと並び方。</summary>
public struct Product
{
    public int Rows, Columns, Inner;
    /// <summary>A の r と k、B の c と k が1つ進むごとに、番号がいくつ進むか。</summary>
    public int RowA, StepA, ColumnB, StepB;
}

/// <summary>網の計算に使う、行列の積と、列ごとの合計。</summary>
/// <remarks>GPU では、答えの1つの要素を1つの処理が受け持つ。CPU では、行ごとにスレッドで分け、SIMD で直接計算する。</remarks>
public sealed class Algebra<T, TReal> where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    /// <summary>合計を2段に分ける時の、1段目の行の数。1つの処理が長くならないようにする。</summary>
    private const int block = 1024;
    /// <summary>これより少ない掛け算は、スレッドに分けない。分ける手間の方が大きい。</summary>
    private const long heavy = 50_000;

    private readonly Action<Index1D, Product, ArrayView<T>, ArrayView<T>, ArrayView<T>> multiply;
    private readonly Action<Index1D, int, ArrayView<T>, ArrayView<T>> sumBlock, sumRest;

    /// <param name="kernel">CPU でも、GPU と同じカーネルを使う。遅いので、確認だけに使う。</param>
    public Algebra(Accelerator accelerator, bool kernel = false)
    {
        Launcher = new(accelerator, kernel);
        multiply = Launcher.Load<Product, ArrayView<T>, ArrayView<T>, ArrayView<T>>(MultiplyKernel);
        sumBlock = Launcher.Load<int, ArrayView<T>, ArrayView<T>>(SumBlockKernel);
        sumRest = Launcher.Load<int, ArrayView<T>, ArrayView<T>>(SumRestKernel);
    }

    internal Launcher Launcher { get; }

    public void Multiply(Product p, ArrayView<T> a, ArrayView<T> b, ArrayView<T> c)
    {
        if (!Launcher.Direct)
        {
            multiply(p.Rows * p.Columns, p, a, b, c);
            return;
        }
        nint first = Pointer(a), second = Pointer(b), result = Pointer(c);
        if ((long)p.Rows * p.Columns * p.Inner < heavy)
            for (var r = 0; r < p.Rows; r++)
                Row(p, r, first, second, result);
        else
            Parallel.For(0, p.Rows, r => Row(p, r, first, second, result));
    }

    /// <summary>行ごとに並んだ値の、列ごとの合計。</summary>
    /// <param name="work">途中の値。SumSize の大きさが要る。</param>
    public void Sum(int rows, int columns, ArrayView<T> values, ArrayView<T> work, ArrayView<T> to)
    {
        var blocks = Blocks(rows);
        sumBlock(blocks * columns, columns, values.SubView(0, (long)rows * columns), work.SubView(0, blocks * columns));
        sumRest(columns, columns, work.SubView(0, blocks * columns), to);
    }

    public static int SumSize(int rows, int columns) => Blocks(rows) * columns;
    private static int Blocks(int rows) => (rows + block - 1) / block;

    private static unsafe nint Pointer(ArrayView<T> view) => view.LoadEffectiveAddressAsPtr();

    private static unsafe void Row(Product p, int r, nint first, nint second, nint result)
    {
        T* a = (T*)first + (long)r * p.RowA, b = (T*)second;
        var c = new Span<T>((T*)result + (long)r * p.Columns, p.Columns);
        if (p.StepA == 1 && p.StepB == 1)
        {
            var own = new ReadOnlySpan<T>(a, p.Inner);
            for (var i = 0; i < p.Columns; i++)
                c[i] = Dot(own, new(b + (long)i * p.ColumnB, p.Inner));
            return;
        }
        if (p.ColumnB != 1)
            throw new ArgumentException("この並びの積は用意していない");
        c.Clear();
        for (var k = 0; k < p.Inner; k++)
            if (a[(long)k * p.StepA] is var scale && scale != T.Zero)
                Add(scale, new(b + (long)k * p.StepB, p.Columns), c);
    }

    private static T Dot(ReadOnlySpan<T> a, ReadOnlySpan<T> b)
    {
        var sum = Vector<T>.Zero;
        var i = 0;
        for (; i <= a.Length - Vector<T>.Count; i += Vector<T>.Count)
            sum += new Vector<T>(a[i..]) * new Vector<T>(b[i..]);
        var whole = Vector.Sum(sum);
        for (; i < a.Length; i++)
            whole += a[i] * b[i];
        return whole;
    }

    private static void Add(T scale, ReadOnlySpan<T> from, Span<T> to)
    {
        var all = new Vector<T>(scale);
        var i = 0;
        for (; i <= to.Length - Vector<T>.Count; i += Vector<T>.Count)
            (new Vector<T>(to[i..]) + all * new Vector<T>(from[i..])).CopyTo(to[i..]);
        for (; i < to.Length; i++)
            to[i] += scale * from[i];
    }

    private static void MultiplyKernel(Index1D index, Product p, ArrayView<T> a, ArrayView<T> b, ArrayView<T> c)
    {
        int atA = index / p.Columns * p.RowA, atB = index % p.Columns * p.ColumnB;
        var sum = T.Zero;
        for (var k = 0; k < p.Inner; k++)
            sum += a[atA + k * p.StepA] * b[atB + k * p.StepB];
        c[index] = sum;
    }

    private static void SumBlockKernel(Index1D index, int columns, ArrayView<T> values, ArrayView<T> to)
    {
        int start = index / columns * block, column = index % columns;
        var end = Math.Min(start + block, values.IntLength / columns);
        var sum = T.Zero;
        for (var r = start; r < end; r++)
            sum += values[r * columns + column];
        to[index] = sum;
    }

    private static void SumRestKernel(Index1D column, int columns, ArrayView<T> values, ArrayView<T> to)
    {
        var sum = T.Zero;
        for (var i = (int)column; i < values.IntLength; i += columns)
            sum += values[i];
        to[column] = sum;
    }
}
