using UniPhys.Backend;

namespace UniPhys.Api.Tests;

public class FrameGovernorTests
{
    private static List<int> Run(FrameGovernor governor, double renderSeconds, double seconds, double from = 0)
    {
        var rates = new List<int> { governor.Current };
        for (var t = from; t < from + seconds; t += 1.0 / governor.Current)
        {
            governor.Report(renderSeconds, t);
            if (governor.Current != rates[^1])
                rates.Add(governor.Current);
        }
        return rates;
    }

    [Fact]
    public void Lowers_one_step_at_a_time_until_within_the_limit()
    {
        var governor = new FrameGovernor();
        governor.Select(60);
        // 1枚20 ms: 60fps で120%、30fps で60%、15fps で30%。
        Assert.Equal([60, 30, 15], Run(governor, 0.02, 10));
        Assert.False(governor.Overloaded);
    }

    [Fact]
    public void Stays_when_load_is_low_and_warns_at_the_lowest_rate()
    {
        var governor = new FrameGovernor();
        Assert.Equal([30], Run(governor, 0.01, 5));
        Assert.Equal([30, 15, 5], Run(governor, 0.2, 10, 5));
        Assert.True(governor.Overloaded);
        governor.Select(15);
        Assert.Equal(15, governor.Current);
    }

    [Fact]
    public void Short_spikes_are_ignored()
    {
        var governor = new FrameGovernor();
        Run(governor, 0.005, 1);
        governor.Report(0.06, 1);
        Assert.Equal([30], Run(governor, 0.005, 3, 1.03));
    }
}
