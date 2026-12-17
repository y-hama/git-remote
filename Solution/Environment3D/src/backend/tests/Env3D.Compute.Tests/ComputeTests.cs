using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Compute.Tests;

public class ComputeTests
{
    [Fact]
    public void Create_CpuDevice()
    {
        using var d = ComputeDevice.Create(DevicePreference.Cpu);
        Assert.Equal(DeviceKind.Cpu, d.Kind);
        Assert.True(d.SupportsFp64);
    }

    [Fact]
    public void DF64_HostAccuracy()
    {
        var rng = new Random(12345);
        double maxRel = 0;
        for (int i = 0; i < 100_000; i++)
        {
            double a = (rng.NextDouble() - 0.5) * Math.Pow(10, rng.Next(-6, 6));
            double b = (rng.NextDouble() - 0.5) * Math.Pow(10, rng.Next(-6, 6));
            var da = DF64.FromDouble(a); var db = DF64.FromDouble(b);
            // 入力そのものが DF64 で表せる値に丸められるので、丸めた入力で基準値を作る
            double ra = da.ToDouble(), rb = db.ToDouble();
            maxRel = Math.Max(maxRel, Rel(ra * rb, (da * db).ToDouble()));
            maxRel = Math.Max(maxRel, Rel(ra / rb, (da / db).ToDouble()));
            maxRel = Math.Max(maxRel, Rel(Math.Sqrt(Math.Abs(ra)), DF64.Sqrt(DF64.FromDouble(Math.Abs(ra))).ToDouble()));
            if (Math.Sign(ra) == Math.Sign(rb)) maxRel = Math.Max(maxRel, Rel(ra + rb, (da + db).ToDouble()));
        }
        Assert.True(maxRel <= 1e-13, $"最大相対誤差 {maxRel:E3}");
    }

    private static double Rel(double expected, double actual) => expected == 0 ? Math.Abs(actual) : Math.Abs(actual - expected) / Math.Abs(expected);

    private static void MulKernel(Index1D i, ArrayView<float> ah, ArrayView<float> al, ArrayView<float> bh, ArrayView<float> bl, ArrayView<float> oh, ArrayView<float> ol)
    {
        var r = new DF64(ah[i], al[i]) * new DF64(bh[i], bl[i]) + new DF64(ah[i], al[i]);
        oh[i] = r.Hi; ol[i] = r.Lo;
    }

    [Fact]
    public void DF64_KernelMatchesHost()
    {
        using var d = ComputeDevice.Create(DevicePreference.Cpu);
        var k = d.Accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>>(MulKernel);
        const int n = 4096;
        var rng = new Random(7);
        var a = Enumerable.Range(0, n).Select(_ => DF64.FromDouble(rng.NextDouble() * 100)).ToArray();
        var b = Enumerable.Range(0, n).Select(_ => DF64.FromDouble(rng.NextDouble())).ToArray();
        using var ah = d.Accelerator.Allocate1D(a.Select(x => x.Hi).ToArray());
        using var al = d.Accelerator.Allocate1D(a.Select(x => x.Lo).ToArray());
        using var bh = d.Accelerator.Allocate1D(b.Select(x => x.Hi).ToArray());
        using var bl = d.Accelerator.Allocate1D(b.Select(x => x.Lo).ToArray());
        using var oh = d.Accelerator.Allocate1D<float>(n);
        using var ol = d.Accelerator.Allocate1D<float>(n);
        k(n, ah.View, al.View, bh.View, bl.View, oh.View, ol.View);
        d.Accelerator.Synchronize();
        var h = oh.GetAsArray1D(); var l = ol.GetAsArray1D();
        for (int i = 0; i < n; i++)
        {
            double expected = a[i].ToDouble() * b[i].ToDouble() + a[i].ToDouble();
            Assert.True(Rel(expected, h[i] + (double)l[i]) <= 1e-13);
        }
    }

    [Fact]
    public void DeterministicReduce_MatchesHostBitwise_AndIsOrderStable()
    {
        using var d = ComputeDevice.Create(DevicePreference.Cpu);
        using var red = new DeterministicReduce(d.Accelerator);
        var rng = new Random(99);
        foreach (int n in new[] { 1, 255, 256, 257, 100_000, 1_000_003 })
        {
            var data = Enumerable.Range(0, n).Select(_ => (rng.NextDouble() - 0.5) * Math.Pow(10, rng.Next(-8, 8))).ToArray();
            using var buf = d.Accelerator.Allocate1D(data);
            double gpu1 = red.Sum(buf.View);
            double gpu2 = red.Sum(buf.View);
            double host = DeterministicReduce.SumHost(data);
            Assert.Equal(BitConverter.DoubleToInt64Bits(host), BitConverter.DoubleToInt64Bits(gpu1));
            Assert.Equal(BitConverter.DoubleToInt64Bits(gpu1), BitConverter.DoubleToInt64Bits(gpu2));
            // 精度の目安: Kahan 総和との差が小さい
            Assert.True(Math.Abs(host - KahanSum(data)) <= 1e-9 * data.Sum(Math.Abs) + 1e-300);
        }
    }

    private static double KahanSum(double[] a)
    {
        double s = 0, c = 0;
        foreach (var x in a) { double y = x - c, t = s + y; c = (t - s) - y; s = t; }
        return s;
    }
}
