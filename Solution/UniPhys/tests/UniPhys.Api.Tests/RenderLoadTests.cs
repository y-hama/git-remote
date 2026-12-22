using UniPhys.Backend;

namespace UniPhys.Api.Tests;

public class RenderLoadTests
{
    [Fact]
    public void Heavy_load_warns_but_never_changes_the_selected_rate()
    {
        var load = new RenderLoad();
        load.Select(60);
        for (var i = 0; i < 600; i++)
            load.Report(0.2, 0.01, 0.01);
        Assert.Equal(60, load.Fps);
        Assert.True(load.Overloaded);
    }

    [Fact]
    public void Warning_follows_the_load()
    {
        var load = new RenderLoad();
        load.Report(0.004, 0.001, 0.01);   // 30fps で 15%
        Assert.False(load.Overloaded);
        load.SetLimit(0.1);
        Assert.True(load.Overloaded);
        load.SetLimit(0.4);
        for (var i = 0; i < 50; i++)
            load.Report(0.001, 0.001, 0.05);   // 圧縮が 30fps に間に合わない
        Assert.True(load.Overloaded);
        load.Select(15);
        Assert.False(load.Overloaded);
    }
}
