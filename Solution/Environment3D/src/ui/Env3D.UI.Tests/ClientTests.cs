using System.Text.Json;
using Env3D.Protocol;
using Env3D.UI.Services;
using Microsoft.JSInterop;

namespace Env3D.UI.Tests;

/// <summary>Env3DClient の状態遷移の単体テスト (旧 scene.test.tsx / app.test.tsx の移植)。サーバの代わりに偽の接続口でメッセージを流す。</summary>
public class ClientTests
{
    private sealed class FakeLink : ILocalLink
    {
        public List<string> Sent { get; } = [];
        public Task SendAsync(string json) { Sent.Add(json); return Task.CompletedTask; }
        public ValueTask DisposeAsync() => ValueTask.CompletedTask;
    }

    private sealed class FakeFactory : ILocalLinkFactory
    {
        public FakeLink Link { get; } = new();
        public Func<string, Task>? OnMessage { get; private set; }
        public Task<ILocalLink> OpenAsync(Func<string, Task> onMessage) { OnMessage = onMessage; return Task.FromResult<ILocalLink>(Link); }
    }

    private sealed class FakeJs(bool confirmAnswer) : IJSRuntime
    {
        public List<string> Confirms { get; } = [];
        public ValueTask<T> InvokeAsync<T>(string identifier, object?[]? args)
        {
            if (identifier == "confirm") { Confirms.Add((string)args![0]!); return new((T)(object)confirmAnswer); }
            return new(default(T)!);
        }
        public ValueTask<T> InvokeAsync<T>(string identifier, CancellationToken cancellationToken, object?[]? args) => InvokeAsync<T>(identifier, args);
    }

    private static string Ent(int id)
        => "{\"id\":" + id + ",\"name\":\"e" + id + "\",\"transform\":{},\"components\":{}}";

    private static string State(int[] ids, long[]? created = null, string? path = null)
        => ProtocolJson.Serialize("scene.state", new SceneState(
            JsonDocument.Parse("{\"entities\":[" + string.Join(",", ids.Select(Ent)) + "]}").RootElement.Clone(),
            1, true, false, "追加", null, true, created ?? [], path, null));

    private static async Task<(Env3DClient c, FakeFactory f, FakeJs js)> Start(bool confirm = false)
    {
        var f = new FakeFactory(); var js = new FakeJs(confirm);
        var c = new Env3DClient(f, js);
        await c.EnsureStartedAsync();
        return (c, f, js);
    }

    [Fact]
    public async Task 作られたものを選択し_消えたものは選択から外す()
    {
        var (c, f, _) = await Start();
        await f.OnMessage!(State([1, 2], [2]));
        Assert.Equal([2L], c.Selection);
        c.Select([1, 2]);
        await f.OnMessage!(State([1]));
        Assert.Equal([1L], c.Selection);
    }

    [Fact]
    public async Task 選択はクリックで置き換え_追加で追加解除_何もない所で解除()
    {
        var (c, _, _) = await Start();
        c.ApplyPick(1, false); c.ApplyPick(2, true);
        Assert.Equal([1L, 2L], c.Selection);
        c.ApplyPick(1, true); Assert.Equal([2L], c.Selection);
        c.ApplyPick(null, true); Assert.Equal([2L], c.Selection);
        c.ApplyPick(null, false); Assert.Empty(c.Selection);
    }

    [Fact]
    public async Task 一時停止中の編集は確認する()
    {
        var (c, f, js) = await Start(confirm: false);
        Status(f, SimStatusKind.Ready);
        Assert.True(await c.ConfirmEditIfPausedAsync());
        Assert.Empty(js.Confirms);
        Status(f, SimStatusKind.Paused);
        Assert.False(await c.ConfirmEditIfPausedAsync());
        Assert.Single(js.Confirms);
    }

    [Fact]
    public async Task 一時停止中に確認を拒否すると編集は送られない()
    {
        var (c, f, _) = await Start(confirm: false);
        Status(f, SimStatusKind.Paused);
        var before = f.Link.Sent.Count;
        await c.EditAsync([new SceneEditOp("remove", 1)]);
        Assert.Equal(before, f.Link.Sent.Count);
    }

    [Fact]
    public async Task 未保存の変更があれば破棄の確認が出る()
    {
        var (c, f, js) = await Start(confirm: true);
        await f.OnMessage!(State([1]));   // dirty = true
        Assert.True(await c.ConfirmDiscardAsync());
        Assert.Single(js.Confirms);
    }

    [Fact]
    public async Task 診断イベントは500件まで()
    {
        var (c, f, _) = await Start();
        for (var i = 0; i < 520; i++) await f.OnMessage!(ProtocolJson.Serialize("diag.event", new DiagEvent(SeverityKind.Info, "t", $"m{i}", [], i)));
        Assert.Equal(500, c.Events.Count);
        Assert.Equal("m519", c.Events[^1].Message);
    }

    [Fact]
    public async Task 速さの分布を受け取る()
    {
        var (c, f, _) = await Start();
        Assert.Null(c.SpeedDistribution);
        await f.OnMessage!(ProtocolJson.Serialize("diag.speedDistribution", new DiagSpeedDistribution(0.5, [0.1, 0.9], [0.2, 0.8], 1.5, 100)));
        Assert.Equal(100, c.SpeedDistribution!.Count);
        Assert.Equal([0.1, 0.9], c.SpeedDistribution.Measured);
    }

    private static void Status(FakeFactory f, SimStatusKind k)
        => f.OnMessage!(ProtocolJson.Serialize("sim.status", new SimStatus(k, 0, 0, 1, 1, false, 0, 0, null, 0))).Wait();
}
