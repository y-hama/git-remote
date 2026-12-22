using Microsoft.Playwright;
using static Microsoft.Playwright.Assertions;

// CPU での描画が重く、同時に動かすと互いに遅れて待ち時間を超える。
[assembly: CollectionBehavior(DisableTestParallelization = true)]

namespace UniPhys.Frontend.E2E;

/// <summary>専用の画面で起動した時の、画面とアプリの終わり方。アプリを終えるため、試験ごとに起動する。</summary>
public class WindowTests : IAsyncLifetime
{
    private readonly AppFixture app = new() { ExitWithWindow = true };

    public Task InitializeAsync() => app.InitializeAsync();
    public Task DisposeAsync() => app.DisposeAsync();

    private Task Exited() => app.Frontend.WaitForExitAsync().WaitAsync(TimeSpan.FromSeconds(10));

    [Fact]
    public async Task Closing_the_window_ends_the_app_but_reloading_does_not()
    {
        var page = await app.Open();
        await page.ReloadAsync();
        await page.Locator("canvas[data-frame]").WaitForAsync();
        await Task.Delay(4500);
        Assert.False(app.Frontend.HasExited);

        await page.CloseAsync(new() { RunBeforeUnload = true });
        await Exited();
        Assert.Equal(0, app.Frontend.ExitCode);
    }

    [Fact]
    public async Task Closing_with_unsaved_changes_asks_first()
    {
        var page = await app.Open();
        await page.GetByTestId("add").ClickAsync();
        await page.GetByTestId("add-Sphere").ClickAsync();
        await Expect(page.Locator("[data-unsaved]")).ToHaveCountAsync(1);

        var asked = new TaskCompletionSource<string>();
        void Dismiss(object? sender, IDialog dialog)
        {
            asked.TrySetResult(dialog.Type);
            _ = dialog.DismissAsync();
        }
        page.Dialog += Dismiss;
        await page.CloseAsync(new() { RunBeforeUnload = true });
        Assert.Equal("beforeunload", await asked.Task.WaitAsync(TimeSpan.FromSeconds(5)));
        await Task.Delay(4000);
        Assert.False(app.Frontend.HasExited);
        Assert.False(page.IsClosed);

        page.Dialog -= Dismiss;
        page.Dialog += (_, dialog) => _ = dialog.AcceptAsync();
        await page.CloseAsync(new() { RunBeforeUnload = true });
        await Exited();
    }
}
