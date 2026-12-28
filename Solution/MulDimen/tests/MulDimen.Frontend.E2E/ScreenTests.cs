using System.Globalization;
using Microsoft.Playwright;
using static Microsoft.Playwright.Assertions;

namespace MulDimen.Frontend.E2E;

public class ScreenTests(AppFixture app) : IClassFixture<AppFixture>
{
    private static Task<string> Picture(IPage page) => page.EvaluateAsync<string>("document.querySelector('canvas').toDataURL()");

    private static async Task<double> Time(IPage page) =>
        double.Parse((await page.Locator("canvas").GetAttributeAsync("data-time"))!, CultureInfo.InvariantCulture);

    /// <summary>止まっている画面で操作し、その結果の画像が前と違うことを確かめる。</summary>
    private static async Task Changes(IPage page, Func<Task> act)
    {
        var before = await Picture(page);
        await act();
        await page.WaitForFunctionAsync("old => document.querySelector('canvas').toDataURL() !== old", before);
        await Settle(page);
    }

    /// <summary>続けて届く画像が無くなるまで待つ。</summary>
    private static async Task Settle(IPage page)
    {
        string? last = null;
        var clock = System.Diagnostics.Stopwatch.StartNew();
        for (var same = 0; same < 3;)
        {
            Assert.True(clock.Elapsed < TimeSpan.FromSeconds(10), "画像が届き続けている");
            var now = await page.Locator("canvas").GetAttributeAsync("data-frame");
            same = now == last ? same + 1 : 0;
            last = now;
            await Task.Delay(100);
        }
    }

    /// <summary>止めて、時刻と姿勢を始めに戻した画面。</summary>
    private async Task<IPage> OpenStill()
    {
        var page = await app.Open();
        if (await page.GetByTestId("play").InnerTextAsync() == "一時停止")
            await page.GetByTestId("play").ClickAsync();
        await Expect(page.GetByTestId("play")).ToHaveTextAsync("再生");
        // 図形を選び直すと、姿勢、投影、時刻がすべて始めに戻る。別の図形を挟み、必ず選び直しになるようにする。
        await page.GetByTestId("shape-select").SelectOptionAsync("hypercube-3");
        await Expect(page.GetByTestId("shape")).ToHaveTextAsync("立方体");
        await page.GetByTestId("shape-select").SelectOptionAsync("hypercube-4");
        await Expect(page.GetByTestId("shape")).ToHaveTextAsync("4次元の超立方体");
        await Settle(page);
        return page;
    }

    [Fact]
    public async Task Shape_and_every_plane_are_shown()
    {
        var page = await OpenStill();
        await Expect(page.GetByTestId("shape")).ToHaveTextAsync("4次元の超立方体");
        await Expect(page.GetByTestId("vertices")).ToHaveTextAsync("16");
        await Expect(page.GetByTestId("edges")).ToHaveTextAsync("32");
        await Expect(page.Locator("[data-testid^=plane-]")).ToHaveCountAsync(6);
    }

    [Fact]
    public async Task Turning_and_projecting_change_the_picture_and_reset_restores_it()
    {
        var page = await OpenStill();
        var first = await Picture(page);
        await Changes(page, () => page.GetByLabel("XW平面で 5 度回す").ClickAsync());
        await Changes(page, () => page.GetByTestId("parallel").ClickAsync());
        await Expect(page.GetByTestId("distance")).ToBeDisabledAsync();
        await Changes(page, () => page.GetByTestId("perspective").ClickAsync());
        await Changes(page, () => page.GetByTestId("reset").ClickAsync());
        Assert.Equal(first, await Picture(page));
    }

    [Fact]
    public async Task Dragging_and_the_wheel_move_the_view()
    {
        var page = await OpenStill();
        var first = await Picture(page);
        async Task Drag(MouseButton button)
        {
            await page.Mouse.MoveAsync(300, 250);
            await page.Mouse.DownAsync(new() { Button = button });
            await page.Mouse.MoveAsync(360, 270, new() { Steps = 4 });
            await page.Mouse.UpAsync(new() { Button = button });
        }
        await Changes(page, () => Drag(MouseButton.Left));
        await Changes(page, () => Drag(MouseButton.Right));
        await Changes(page, async () =>
        {
            await page.Mouse.MoveAsync(300, 250);
            await page.Mouse.WheelAsync(0, -300);
        });
        await Changes(page, () => page.Mouse.DblClickAsync(300, 250));
        Assert.Equal(first, await Picture(page));
        await Changes(page, async () =>
        {
            await page.Keyboard.DownAsync("Shift");
            await Drag(MouseButton.Left);
            await page.Keyboard.UpAsync("Shift");
        });
    }

    [Fact]
    public async Task Playing_pausing_and_going_back_in_time()
    {
        var page = await OpenStill();
        var first = await Picture(page);
        await page.GetByLabel("YW平面の回る速さ").FillAsync("45");
        await page.GetByTestId("play").ClickAsync();
        await page.WaitForFunctionAsync("Number(document.querySelector('canvas').dataset.time) > 0.5");
        await page.GetByTestId("play").ClickAsync();
        await Expect(page.GetByTestId("play")).ToHaveTextAsync("再生");
        await Settle(page);
        var paused = await Time(page);
        await Task.Delay(400);
        Assert.Equal(paused, await Time(page));
        Assert.NotEqual(first, await Picture(page));

        await page.GetByTestId("time").FillAsync("0");
        await Settle(page);
        Assert.Equal(first, await Picture(page));
        await page.GetByTestId("time").FillAsync("2");
        await Expect(page.GetByTestId("time-text")).ToHaveTextAsync("2.00 秒");
        await page.GetByTestId("stop").ClickAsync();
    }

    [Fact]
    public async Task E8_can_be_chosen_thinned_colored_and_brought_to_its_symmetric_view()
    {
        var page = await OpenStill();
        await Changes(page, () => page.GetByTestId("shape-select").SelectOptionAsync("e8-8"));
        await Expect(page.GetByTestId("vertices")).ToHaveTextAsync("240");
        await Expect(page.GetByTestId("shown-edges")).ToHaveTextAsync("6720 本");
        await Expect(page.GetByTestId("shadow-mean")).ToHaveTextAsync("5.84");
        await Expect(page.Locator("[data-testid^=plane-]")).ToHaveCountAsync(28);
        await Changes(page, () => page.GetByTestId("line-share").FillAsync("0.1"));
        await Expect(page.GetByTestId("shown-edges")).Not.ToHaveTextAsync("6720 本");
        await Changes(page, () => page.GetByTestId("coloring").SelectOptionAsync("height"));
        await Expect(page.GetByTestId("scale")).ToContainTextAsync("29");
        var symmetric = await Picture(page);
        for (var i = 0; i < 3; i++)
            await Changes(page, () => page.GetByLabel("XV平面で 5 度回す").ClickAsync());
        await page.GetByTestId("symmetric").ClickAsync();
        await page.WaitForFunctionAsync("Number(document.querySelector('canvas').dataset.time) > 4.1");
        await page.GetByTestId("play").ClickAsync();
        await Expect(page.GetByTestId("play")).ToHaveTextAsync("再生");
        await Settle(page);
        Assert.Equal(symmetric, await Picture(page));
    }

    [Fact]
    public async Task The_picture_fits_the_window_without_distortion()
    {
        var page = await OpenStill();
        await page.SetViewportSizeAsync(1100, 500);
        await page.WaitForFunctionAsync("""
            () => { const c = document.querySelector('canvas'), h = c.parentElement;
                return c.width === h.clientWidth && c.height === h.clientHeight && Math.abs(c.clientWidth / c.clientHeight - c.width / c.height) < 0.01; }
            """);
    }
}

/// <summary>専用の画面で起動した時の終わり方。アプリを終えるため、別に起動する。</summary>
public class WindowTests : IAsyncLifetime
{
    private readonly AppFixture app = new() { ExitWithWindow = true };

    public Task InitializeAsync() => app.InitializeAsync();
    public Task DisposeAsync() => app.DisposeAsync();

    [Fact]
    public async Task Closing_the_window_ends_the_app_but_reloading_does_not()
    {
        var page = await app.Open();
        await page.ReloadAsync();
        await page.Locator("canvas[data-frame]").WaitForAsync();
        await Task.Delay(4000);
        Assert.False(app.Frontend.HasExited);

        await page.CloseAsync(new() { RunBeforeUnload = true });
        await app.Frontend.WaitForExitAsync().WaitAsync(TimeSpan.FromSeconds(10));
        Assert.Equal(0, app.Frontend.ExitCode);
    }
}
