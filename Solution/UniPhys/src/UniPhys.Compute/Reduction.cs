using UniPhys.Compute;
using System.Numerics;
using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Compute;

/// <summary>
/// 区画ごとに求めた途中の値を、全体の合計（または最大）にする。区画が多い時は、デバイスの上で <see cref="Group"/> 個ずつ段階的にまとめてから読み戻す。
/// </summary>
/// <remarks>
/// 区画を小さくするとカーネルは速くなるが、途中の値が増える。CPU へ全部読み戻して足すと、増えた分だけ直列の計算が伸びる。
/// 段階的にまとめると、足す順番が変わって丸めが変わる。そこで和は、丸めで落ちる分を別の値に持つ（Knuth の誤差の無い足し算）。
/// これで単精度のままでも、倍精度で順に足すのと同じ程度の正確さになる。
/// 区画が <see cref="Most"/> 個以下なら、まとめずに読み戻して順に足す。
/// 途中の値は records 個の区画 × channels 個の量で、区画 r の量 c は r × recordStride + c × channelStride の位置にある。
/// </remarks>
public sealed class Reduction<T> : IDisposable where T : unmanaged, INumber<T>
{
    public const int Group = 64, Most = 512;

    /// <summary>まとめた結果の並び。Width が 2 なら、値の次の位置に、丸めで落ちた分がある。</summary>
    public readonly record struct Folded(ArrayView<T> Values, int Records, int RecordStride, int ChannelStride, int Width);

    public struct Stage
    {
        public int Records, Channels, RecordStride, ChannelStride, Width, Largest;
    }

    private readonly Accelerator accelerator;
    private readonly Action<Index1D, Stage, ArrayView<T>, ArrayView<T>> fold;
    private MemoryBuffer1D<T, Stride1D.Dense>? first, second;

    public Reduction(Accelerator accelerator)
    {
        this.accelerator = accelerator;
        fold = accelerator.LoadKernel<Stage, ArrayView<T>, ArrayView<T>>(FoldKernel);
    }

    /// <summary>区画が多ければ、<see cref="Most"/> 個以下になるまでデバイスの上でまとめる。待たない。</summary>
    /// <param name="largest">和ではなく最大を求める。</param>
    public Folded Fold(ArrayView<T> values, int records, int channels, int recordStride, int channelStride, bool largest = false)
    {
        var found = new Folded(values, records, recordStride, channelStride, 1);
        for (var turn = 0; found.Records > Most; turn++)
        {
            var groups = (found.Records + Group - 1) / Group;
            ref var buffer = ref turn % 2 == 0 ? ref first : ref second;
            if (buffer is null || buffer.Length < 2L * groups * channels)
            {
                buffer?.Dispose();
                buffer = accelerator.AllocateZeroed<T>(2L * groups * channels);
            }
            var stage = new Stage { Records = found.Records, Channels = channels, RecordStride = found.RecordStride, ChannelStride = found.ChannelStride, Width = found.Width, Largest = largest ? 1 : 0 };
            fold(groups * channels, stage, found.Values, buffer.View);
            found = new(buffer.View.SubView(0, 2L * groups * channels), groups, 2 * channels, 2, 2);
        }
        return found;
    }

    /// <summary>量ごとの、全部の区画の和（largest なら最大）を読み戻す。</summary>
    public double[] Read(ArrayView<T> values, int records, int channels, int recordStride, int channelStride, bool largest = false)
    {
        var found = Fold(values, records, channels, recordStride, channelStride, largest);
        var length = (long)(found.Records - 1) * found.RecordStride + (long)(channels - 1) * found.ChannelStride + found.Width;
        var read = found.Values.SubView(0, length).GetAsArray();
        var totals = new double[channels];
        for (var c = 0; c < channels; c++)
            for (var r = 0; r < found.Records; r++)
            {
                var at = r * found.RecordStride + c * found.ChannelStride;
                var value = double.CreateTruncating(read[at]);
                if (!largest)
                    totals[c] += found.Width == 2 ? value + double.CreateTruncating(read[at + 1]) : value;
                else if (r == 0 || value > totals[c])
                    totals[c] = value;
            }
        return totals;
    }

    public void Dispose()
    {
        first?.Dispose();
        second?.Dispose();
    }

    private static void FoldKernel(Index1D index, Stage stage, ArrayView<T> from, ArrayView<T> to)
    {
        int group = index / stage.Channels, channel = index % stage.Channels;
        var (sum, lost) = (T.Zero, T.Zero);
        var end = IntrinsicMath.Min((group + 1) * Group, stage.Records);
        for (var r = group * Group; r < end; r++)
        {
            var at = r * stage.RecordStride + channel * stage.ChannelStride;
            var value = from[at];
            if (stage.Largest == 1)
            {
                sum = r == group * Group ? value : T.Max(sum, value);
                continue;
            }
            var next = sum + value;
            var taken = next - sum;
            lost += (sum - (next - taken)) + (value - taken);
            sum = next;
            if (stage.Width == 2)
                lost += from[at + 1];
        }
        to[2 * index.X] = sum;
        to[2 * index.X + 1] = lost;
    }
}
