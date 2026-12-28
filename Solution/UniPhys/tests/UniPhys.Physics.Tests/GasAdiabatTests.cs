using UniPhys.Core;
using UniPhys.Physics.Common;

namespace UniPhys.Physics.Tests;

/// <summary>比熱が温度で変わる理想気体の断熱変化。</summary>
public sealed class GasAdiabatTests
{
    [Fact]
    public void A_constant_heat_capacity_gives_the_power_law()
    {
        var law = new GasAdiabat(new([(300, 3.5 * GasAdiabat.Air)]), GasAdiabat.Air, 293.15);
        Assert.Equal(293.15 * Math.Pow(20, 0.4), law.Temperature(20), 8);
        Assert.Equal(1.4, law.Ratio(500), 12);
    }

    /// <summary>表の比熱でも、内部エネルギーの増えた分は、圧力がした仕事に等しい。</summary>
    [Theory]
    [InlineData(20)]
    [InlineData(0.5)]
    public void The_energy_gained_equals_the_work_done(double squeeze)
    {
        var law = new GasAdiabat(new(MaterialLibrary.Entry("air", "capacity")!.Table), GasAdiabat.Air, 293.15);
        // 1 kg の気体。圧力 = R T ÷ 体積。体積を対数で等分して、シンプソン則で仕事を足す。
        const int parts = 2000;
        var work = 0.0;
        for (var i = 0; i <= parts; i++)
            work += (i == 0 || i == parts ? 1 : i % 2 == 1 ? 4 : 2) * GasAdiabat.Air * law.Temperature(Math.Pow(squeeze, (double)i / parts));
        work *= Math.Log(squeeze) / parts / 3;
        Assert.InRange(law.Gain(law.Temperature(squeeze)) / work, 1 - 1e-6, 1 + 1e-6);
    }

    [Fact]
    public void The_inverses_return_the_starting_values()
    {
        var law = new GasAdiabat(new(MaterialLibrary.Entry("air", "capacity")!.Table), GasAdiabat.Air, 293.15);
        Assert.Equal(20, law.Squeeze(law.Temperature(20)), 8);
        Assert.Equal(700, law.AtGain(law.Gain(700)), 8);
    }

    /// <summary>ディーゼル機関の圧縮のように強く縮めると、比熱比 1.4 一定の式より、温度がはっきり低くなる。</summary>
    [Fact]
    public void Strong_compression_is_cooler_than_with_a_constant_ratio()
    {
        var law = new GasAdiabat(new(MaterialLibrary.Entry("air", "capacity")!.Table), GasAdiabat.Air, 293.15);
        var (table, constant) = (law.Temperature(20), 293.15 * Math.Pow(20, 0.4));
        Console.WriteLine($"20倍の圧縮: 表 {table:F1} K、一定 {constant:F1} K");
        Assert.InRange(constant - table, 30, 80);
    }
}
