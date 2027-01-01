using UniPhys.Compute;
using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Physics;

namespace UniPhys.Learning;

/// <summary>画像を小さな窓で見る層。窓を Stride 画素ずつずらす。</summary>
public sealed record Convolution(int Channels, int Window, int Stride);

/// <summary>入力の画像の大きさ。並びは [色][行][列]。</summary>
public sealed record ImageSize(int Channels, int Height, int Width)
{
    public int Count => Channels * Height * Width;
}

/// <summary>網の形。入力は、数値の後に画像を並べたもの。画像は畳み込みの層を通ってから、数値とつながる。</summary>
/// <param name="Extra">網の計算には使わないが、一緒に学習する値の数。</param>
public sealed record NetworkShape(int Numbers, IReadOnlyList<int> Hidden, int Outputs, ImageSize? Image = null, IReadOnlyList<Convolution>? Convolutions = null, int Extra = 0)
{
    public int Inputs => Numbers + (Image?.Count ?? 0);
}

/// <summary>畳み込みの1つの層の大きさ。</summary>
public struct WindowLayout
{
    public int Channels, Height, Width, Outputs, OutputHeight, OutputWidth, Window, Stride;
    public readonly int Inputs => Channels * Height * Width;
    public readonly int Count => Outputs * OutputHeight * OutputWidth;
    /// <summary>1つの出力の色が持つ重みの数。最後の1つは、入力によらない値。</summary>
    public readonly int Weights => Channels * Window * Window + 1;
}

/// <summary>全結合の層と、画像用の畳み込みの層を重ねた網と、その勾配。層の間は ELU。</summary>
/// <remarks>入力によらない値（バイアス）は、いつも 1 の入力を1つ足して表す。だから層の入力の幅は、値の数より1つ多い。</remarks>
public sealed class Network<T, TReal> : IDisposable where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private readonly Accelerator accelerator;
    private readonly Algebra<T, TReal> algebra;
    private readonly (int Inputs, int Outputs, int At)[] layers;
    private readonly (WindowLayout Size, int At)[] windows;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> weights, gradients;
    private readonly Action<Index1D, int, ArrayView<T>, ArrayView<T>> activate;
    private readonly Action<Index1D, ArrayView<T>, ArrayView<T>, ArrayView<T>> slope;
    private readonly Action<Index1D, int, int, int, ArrayView<T>, ArrayView<T>, ArrayView<T>> join;
    private readonly Action<Index1D, int, int, ArrayView<T>, ArrayView<T>, ArrayView<T>> split;
    private readonly Action<Index1D, WindowLayout, int, int, ArrayView<T>, ArrayView<T>, ArrayView<T>> look;
    private readonly Action<Index1D, WindowLayout, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> lookBack;
    private readonly Action<Index1D, WindowLayout, int, int, int, ArrayView<T>, ArrayView<T>, ArrayView<T>> lookSlope;

    /// <param name="lastGain">最後の層の初めの重みの大きさ。小さくすると、初めの出力がほぼ 0 になる。</param>
    public Network(Accelerator accelerator, Algebra<T, TReal> algebra, NetworkShape shape, int seed, double lastGain = 1)
    {
        if (shape.Numbers < 0 || shape.Outputs < 1 || shape.Inputs < 1 || (shape.Image is null) != (shape.Convolutions is null or []))
            throw new ArgumentException("網の形が正しくない", nameof(shape));
        (this.accelerator, this.algebra, Shape) = (accelerator, algebra, shape);
        var random = new Random(seed);
        var values = new List<T>();
        var seen = new List<(WindowLayout, int)>();
        var image = shape.Image;
        foreach (var c in shape.Convolutions ?? [])
        {
            var size = new WindowLayout
            {
                Channels = image!.Channels, Height = image.Height, Width = image.Width, Window = c.Window, Stride = c.Stride,
                Outputs = c.Channels, OutputHeight = (image.Height - c.Window) / c.Stride + 1, OutputWidth = (image.Width - c.Window) / c.Stride + 1,
            };
            if (c.Window > Math.Min(image.Height, image.Width) || c.Stride < 1)
                throw new ArgumentException("畳み込みの窓が、画像より大きい", nameof(shape));
            seen.Add((size, values.Count));
            Fill(size.Weights - 1, size.Outputs, 1);
            image = new(size.Outputs, size.OutputHeight, size.OutputWidth);
        }
        windows = [.. seen];
        var width = shape.Numbers + (image?.Count ?? 0);
        var dense = new List<(int, int, int)>();
        foreach (var (outputs, last) in shape.Hidden.Select(h => (h, false)).Append((shape.Outputs, true)))
        {
            dense.Add((width, outputs, values.Count));
            Fill(width, outputs, last ? lastGain : 1);
            width = outputs;
        }
        layers = [.. dense];
        ExtraAt = values.Count;
        values.AddRange(new T[shape.Extra]);
        weights = accelerator.Allocate1D(values.ToArray());
        gradients = accelerator.AllocateZeroed<T>(values.Count);
        gradients.MemSetToZero();
        activate = algebra.Launcher.Load<int, ArrayView<T>, ArrayView<T>>(ActivateKernel);
        slope = algebra.Launcher.Load<ArrayView<T>, ArrayView<T>, ArrayView<T>>(SlopeKernel);
        join = algebra.Launcher.Load<int, int, int, ArrayView<T>, ArrayView<T>, ArrayView<T>>(JoinKernel);
        split = algebra.Launcher.Load<int, int, ArrayView<T>, ArrayView<T>, ArrayView<T>>(SplitKernel);
        look = algebra.Launcher.Load<WindowLayout, int, int, ArrayView<T>, ArrayView<T>, ArrayView<T>>(LookKernel);
        lookBack = algebra.Launcher.Load<WindowLayout, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(LookBackKernel);
        lookSlope = algebra.Launcher.Load<WindowLayout, int, int, int, ArrayView<T>, ArrayView<T>, ArrayView<T>>(LookSlopeKernel);

        void Fill(int inputs, int outputs, double gain)
        {
            // 入力の数によらず、次の層の値の大きさがそろうようにする。
            var spread = gain / Math.Sqrt(inputs);
            for (var o = 0; o < outputs; o++)
            {
                for (var i = 0; i < inputs; i++)
                    values.Add(TReal.From(spread * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble())));
                values.Add(T.Zero);
            }
        }
    }

    public NetworkShape Shape { get; }
    public ArrayView<T> Weights => weights.View;
    public ArrayView<T> Gradients => gradients.View;
    /// <summary>Extra の値が始まる番号。</summary>
    public int ExtraAt { get; }

    public void Dispose()
    {
        weights.Dispose();
        gradients.Dispose();
    }

    /// <summary>途中の値を置く場所。1度に Rows 個までの入力を計算できる。</summary>
    public sealed class Workspace : IDisposable
    {
        internal readonly MemoryBuffer1D<T, Stride1D.Dense>[] Sums, Values, Slopes, WindowSums, WindowValues, WindowSlopes;
        internal readonly MemoryBuffer1D<T, Stride1D.Dense> Back;
        internal ArrayView<T> Input;

        internal Workspace(Network<T, TReal> network, int rows, bool learns)
        {
            var accelerator = network.accelerator;
            Rows = rows;
            // 学習しない時は、勾配のための場所を取らない。
            MemoryBuffer1D<T, Stride1D.Dense> Take(long count) => accelerator.AllocateZeroed<T>(rows * count);
            Sums = [.. network.layers.Select(l => Take(l.Outputs))];
            Values = [.. network.layers.Select((l, i) => Take(i == 0 && network.windows.Length == 0 ? 1 : l.Inputs + 1))];
            WindowSums = [.. network.windows.Select(w => Take(w.Size.Count))];
            WindowValues = [.. network.windows.Select(w => Take(w.Size.Count + 1))];
            Slopes = learns ? [.. network.layers.Select(l => Take(l.Outputs))] : [];
            WindowSlopes = learns ? [.. network.windows.Select(w => Take(w.Size.Count))] : [];
            Back = Take(learns ? network.layers.Max(l => l.Inputs) : 1);
        }

        public int Rows { get; }
        /// <summary>網の出力。[入力][出力]。</summary>
        public ArrayView<T> Output => Sums[^1].View;
        /// <summary>損失を網の出力で微分した値を、Backward の前に入れる所。</summary>
        public ArrayView<T> OutputSlope => Slopes[^1].View;

        public void Dispose()
        {
            foreach (var buffer in Sums.Concat(Values).Concat(Slopes).Concat(WindowSums).Concat(WindowValues).Concat(WindowSlopes).Append(Back))
                buffer.Dispose();
        }
    }

    public Workspace Prepare(int rows, bool learns) => new(this, rows, learns);

    /// <summary>出力を求める。</summary>
    /// <param name="input">[行][Shape.Inputs + 1]。各行の最後は 1。Backward まで変えないこと。</param>
    public ArrayView<T> Forward(Workspace w, ArrayView<T> input, int rows)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(rows, w.Rows);
        w.Input = input;
        var given = input;
        for (var i = 0; i < windows.Length; i++)
        {
            var (size, at) = windows[i];
            var (width, start) = i == 0 ? (Shape.Inputs + 1, Shape.Numbers) : (size.Inputs + 1, 0);
            look(rows * size.Count, size, width, start, given, weights.View.SubView(at, size.Weights * size.Outputs), w.WindowSums[i].View);
            activate(rows * (size.Count + 1), size.Count, w.WindowSums[i].View, w.WindowValues[i].View);
            given = w.WindowValues[i].View;
        }
        if (windows.Length > 0)
        {
            join(rows * (layers[0].Inputs + 1), Shape.Numbers, Shape.Inputs + 1, layers[0].Inputs + 1, input, given, w.Values[0].View);
            given = w.Values[0].View;
        }
        for (var i = 0; i < layers.Length; i++)
        {
            var (inputs, outputs, at) = layers[i];
            algebra.Multiply(new() { Rows = rows, Columns = outputs, Inner = inputs + 1, RowA = inputs + 1, StepA = 1, ColumnB = inputs + 1, StepB = 1 }, given, Of(weights, layers[i]), w.Sums[i].View);
            if (i + 1 == layers.Length)
                break;
            activate(rows * (outputs + 1), outputs, w.Sums[i].View, w.Values[i + 1].View);
            given = w.Values[i + 1].View;
        }
        return w.Output;
    }

    /// <summary>直前の Forward について、OutputSlope から、すべての重みの勾配を求める。Extra の分は変えない。</summary>
    public void Backward(Workspace w, int rows)
    {
        for (var i = layers.Length - 1; i >= 0; i--)
        {
            var (inputs, outputs, _) = layers[i];
            ArrayView<T> given = i == 0 && windows.Length == 0 ? w.Input : (ArrayView<T>)w.Values[i].View;
            algebra.Multiply(new() { Rows = outputs, Columns = inputs + 1, Inner = rows, RowA = 1, StepA = outputs, ColumnB = 1, StepB = inputs + 1 }, w.Slopes[i].View, given, Of(gradients, layers[i]));
            if (i == 0 && windows.Length == 0)
                return;
            algebra.Multiply(new() { Rows = rows, Columns = inputs, Inner = outputs, RowA = outputs, StepA = 1, ColumnB = 1, StepB = inputs + 1 }, w.Slopes[i].View, Of(weights, layers[i]), w.Back.View);
            if (i > 0)
                slope(rows * inputs, w.Back.View, w.Sums[i - 1].View, w.Slopes[i - 1].View);
        }
        var last = windows[^1].Size.Count;
        split(rows * last, Shape.Numbers, last, w.Back.View, w.WindowSums[^1].View, w.WindowSlopes[^1].View);
        for (var i = windows.Length - 1; i >= 0; i--)
        {
            var (size, at) = windows[i];
            var (width, start) = i == 0 ? (Shape.Inputs + 1, Shape.Numbers) : (size.Inputs + 1, 0);
            lookSlope(size.Weights * size.Outputs, size, rows, width, start, i == 0 ? w.Input : w.WindowValues[i - 1].View, w.WindowSlopes[i].View, gradients.View.SubView(at, size.Weights * size.Outputs));
            if (i > 0)
                lookBack(rows * size.Inputs, size, w.WindowSlopes[i].View, weights.View.SubView(at, size.Weights * size.Outputs), w.WindowSums[i - 1].View, w.WindowSlopes[i - 1].View);
        }
    }

    /// <summary>直前の Backward について、損失を入力の値で微分した値。[行][Shape.Numbers]。画像の無い網だけ。</summary>
    public ArrayView<T> InputSlope(Workspace w, int rows)
    {
        if (windows.Length > 0)
            throw new InvalidOperationException("画像のある網では求めない");
        var (inputs, outputs, _) = layers[0];
        algebra.Multiply(new() { Rows = rows, Columns = inputs, Inner = outputs, RowA = outputs, StepA = 1, ColumnB = 1, StepB = inputs + 1 }, w.Slopes[0].View, Of(weights, layers[0]), w.Back.View);
        return w.Back.View;
    }

    private static ArrayView<T> Of(MemoryBuffer1D<T, Stride1D.Dense> buffer, (int Inputs, int Outputs, int At) layer) =>
        buffer.View.SubView(layer.At, (layer.Inputs + 1) * layer.Outputs);

    // ---- カーネル ----

    private static T Elu(T x) => x > T.Zero ? x : TReal.Exp(x) - T.One;
    private static T EluSlope(T x) => x > T.Zero ? T.One : TReal.Exp(x);

    /// <summary>層の値を求め、行の最後に 1 を置く。</summary>
    private static void ActivateKernel(Index1D index, int width, ArrayView<T> sums, ArrayView<T> to)
    {
        int row = index / (width + 1), column = index % (width + 1);
        to[index] = column < width ? Elu(sums[row * width + column]) : T.One;
    }

    private static void SlopeKernel(Index1D index, ArrayView<T> back, ArrayView<T> sums, ArrayView<T> to) =>
        to[index] = back[index] * EluSlope(sums[index]);

    /// <summary>数値と、畳み込みの層の値（最後の 1 を含む）をつなぐ。</summary>
    private static void JoinKernel(Index1D index, int numbers, int inputWidth, int width, ArrayView<T> input, ArrayView<T> seen, ArrayView<T> to)
    {
        int row = index / width, column = index % width;
        to[index] = column < numbers ? input[row * inputWidth + column] : seen[row * (width - numbers) + column - numbers];
    }

    private static void SplitKernel(Index1D index, int numbers, int width, ArrayView<T> back, ArrayView<T> sums, ArrayView<T> to) =>
        to[index] = back[index / width * (numbers + width) + numbers + index % width] * EluSlope(sums[index]);

    private static void LookKernel(Index1D index, WindowLayout s, int inputWidth, int start, ArrayView<T> input, ArrayView<T> weights, ArrayView<T> to)
    {
        int row = index / s.Count, rest = index % s.Count;
        int plane = s.OutputHeight * s.OutputWidth, output = rest / plane, y = rest % plane / s.OutputWidth * s.Stride, x = rest % s.OutputWidth * s.Stride;
        int from = row * inputWidth + start, at = output * s.Weights;
        var sum = weights[at + s.Weights - 1];
        for (var c = 0; c < s.Channels; c++)
            for (var v = 0; v < s.Window; v++)
                for (var u = 0; u < s.Window; u++)
                    sum += weights[at + (c * s.Window + v) * s.Window + u] * input[from + (c * s.Height + y + v) * s.Width + x + u];
        to[index] = sum;
    }

    /// <summary>1つの入力の画素に触れた、すべての窓から勾配を集める。</summary>
    private static void LookBackKernel(Index1D index, WindowLayout s, ArrayView<T> slopes, ArrayView<T> weights, ArrayView<T> sums, ArrayView<T> to)
    {
        int row = index / s.Inputs, rest = index % s.Inputs, area = s.Height * s.Width;
        int c = rest / area, y = rest % area / s.Width, x = rest % s.Width;
        int fromY = Math.Max(0, (y - s.Window + s.Stride) / s.Stride), toY = Math.Min(s.OutputHeight - 1, y / s.Stride);
        int fromX = Math.Max(0, (x - s.Window + s.Stride) / s.Stride), toX = Math.Min(s.OutputWidth - 1, x / s.Stride);
        var sum = T.Zero;
        for (var o = 0; o < s.Outputs; o++)
            for (var j = fromY; j <= toY; j++)
                for (var i = fromX; i <= toX; i++)
                    sum += slopes[row * s.Count + (o * s.OutputHeight + j) * s.OutputWidth + i] * weights[o * s.Weights + (c * s.Window + y - j * s.Stride) * s.Window + x - i * s.Stride];
        to[index] = sum * EluSlope(sums[index]);
    }

    private static void LookSlopeKernel(Index1D index, WindowLayout s, int rows, int inputWidth, int start, ArrayView<T> input, ArrayView<T> slopes, ArrayView<T> to)
    {
        int output = index / s.Weights, rest = index % s.Weights;
        int c = rest / (s.Window * s.Window), v = rest / s.Window % s.Window, u = rest % s.Window;
        var bias = rest == s.Weights - 1;
        var sum = T.Zero;
        for (var row = 0; row < rows; row++)
            for (var y = 0; y < s.OutputHeight; y++)
                for (var x = 0; x < s.OutputWidth; x++)
                {
                    var given = bias ? T.One : input[row * inputWidth + start + (c * s.Height + y * s.Stride + v) * s.Width + x * s.Stride + u];
                    sum += given * slopes[row * s.Count + (output * s.OutputHeight + y) * s.OutputWidth + x];
                }
        to[index] = sum;
    }
}
