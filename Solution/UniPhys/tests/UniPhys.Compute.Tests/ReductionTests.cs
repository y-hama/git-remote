using ILGPU.Runtime;

namespace UniPhys.Compute.Tests;

public class ReductionTests
{
    /// <summary>区画が多くてデバイスの上でまとめる時も、倍精度で順に足した結果と変わらない。</summary>
    [Theory]
    [InlineData(100, 1, false)]
    [InlineData(5000, 3, false)]
    [InlineData(70_000, 3, true)]
    public void Folded_totals_match_adding_in_order(int records, int channels, bool planar)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        var random = new Random(1);
        // 大きさも向きもまちまちな値。単精度のまま順に足すと、下の桁が落ちる。
        var values = Enumerable.Range(0, records * channels).Select(_ => (float)((random.NextDouble() - 0.3) * Math.Pow(10, random.Next(-3, 4)))).ToArray();
        var (recordStride, channelStride) = planar ? (1, records) : (channels, 1);
        using var buffer = accelerator.Allocate1D(values);
        using var reduction = new Reduction<float>(accelerator);
        var totals = reduction.Read(buffer.View, records, channels, recordStride, channelStride);
        var largest = reduction.Read(buffer.View, records, channels, recordStride, channelStride, largest: true);
        for (var c = 0; c < channels; c++)
        {
            var own = Enumerable.Range(0, records).Select(r => (double)values[r * recordStride + c * channelStride]).ToArray();
            Assert.Equal(own.Sum(), totals[c], own.Sum(Math.Abs) * 1e-11);
            Assert.Equal(own.Max(), largest[c]);
        }
    }
}
