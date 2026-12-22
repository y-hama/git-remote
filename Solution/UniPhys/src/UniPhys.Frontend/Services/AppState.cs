using System.Collections.Immutable;
using Grpc.Core;
using Grpc.Net.Client;
using UniPhys.Contracts;
using Status = UniPhys.Contracts.Status;

namespace UniPhys.Frontend.Services;

/// <summary>確認の表示。Accept を選ぶと処理を続ける。</summary>
public sealed record Confirmation(string Title, string Message, string Accept, Func<Task> OnAccept, Action? OnCancel = null);

public sealed record FileDialog(bool Save, ImmutableArray<string> Extensions, string Name, Func<string, Task> OnChoose);

public sealed record Sample(DateTime At, double Fps, double Occupancy);
/// <summary>シミュレーションの時刻と、その時の値。</summary>
public sealed record PhysicsSample(double Time, PhysicsData Data);

/// <summary>
/// バックエンドの状態の写しと、画面だけの状態。1人で使うため、全タブで共有する。
/// 値の先回りの書き換えはせず、バックエンドの結果だけを表示する。
/// </summary>
public sealed class AppState : BackgroundService
{
    public static readonly ImmutableArray<string> SceneFiles = [".uniphys.json"], MeshFiles = [".stl", ".obj"];

    private readonly SceneService.SceneServiceClient scenes;
    private readonly SimulationService.SimulationServiceClient simulation;
    private readonly ViewService.ViewServiceClient view;
    private readonly StreamService.StreamServiceClient streams;
    private readonly DeviceService.DeviceServiceClient devices;
    private readonly IHostApplicationLifetime lifetime;
    private readonly ILogger<AppState> logger;
    private readonly SemaphoreSlim refresh = new(1);

    public AppState(GrpcChannel channel, IHostApplicationLifetime lifetime, ILogger<AppState> logger)
    {
        (scenes, simulation, view, streams, devices) = (new(channel), new(channel), new(channel), new(channel), new(channel));
        (this.lifetime, this.logger) = (lifetime, logger);
    }

    public event Action? Changed;

    public Texts L { get; } = new();
    public SceneData? Scene { get; private set; }
    public Schema? Schema { get; private set; }
    public StatusData? Status { get; private set; }
    public bool Connected { get; private set; }
    public bool Exited { get; private set; }
    public ImmutableArray<string> Selected { get; private set; } = [];
    public Confirmation? Confirmation { get; private set; }
    public FileDialog? FileDialog { get; private set; }
    public DeviceList? DeviceDialog { get; private set; }
    public (string Message, bool IsError, long Id)? Notice { get; private set; }
    public ImmutableQueue<Sample> Samples { get; private set; } = [];
    /// <summary>時刻0から今までの物理量。多くなったら1つおきに間引き、全体の形を残す。</summary>
    public ImmutableList<PhysicsSample> History { get; private set; } = [];

    public ViewService.ViewServiceClient View => view;
    public StreamService.StreamServiceClient Streams => streams;
    public bool CanEdit => Connected && Status is not null && Status.State != RunStateData.RunRunning;
    /// <summary>プロパティやハンドルの対象。状態の配信は最大0.1秒遅れるため、画面側で最後に選んだものを使う。</summary>
    public string? Primary => Selected.LastOrDefault();
    public NodeData? PrimaryNode => Primary is { } id ? Node(id) : null;
    public NodeData? Node(string id) => Scene?.Nodes.FirstOrDefault(n => n.Id == id);
    public IEnumerable<NodeData> Children(string parent) => Scene?.Nodes.Where(n => n.Parent == parent) ?? [];

    protected override async Task ExecuteAsync(CancellationToken stop)
    {
        while (!stop.IsCancellationRequested)
        {
            try
            {
                using var call = streams.Status(new(), cancellationToken: stop);
                await foreach (var status in call.ResponseStream.ReadAllAsync(stop))
                    await Receive(status);
            }
            catch (RpcException e) when (!stop.IsCancellationRequested)
            {
                if (Connected)
                    logger.LogWarning("バックエンドとの接続が切れました: {Reason}", e.Status);
            }
            catch (Exception) when (stop.IsCancellationRequested)
            {
                return;
            }
            Connected = false;
            Scene = null;
            Changed?.Invoke();
            await Task.Delay(500, stop).ConfigureAwait(ConfigureAwaitOptions.SuppressThrowing);
        }
    }

    private async Task Receive(StatusData status)
    {
        var reconnected = !Connected;
        var halted = status.Halt is not null && Status?.Halt is null;
        Status = status;
        if (reconnected || Scene is null || Scene.Revision != status.Revision)
            await RefreshScene();
        Connected = true;
        if (reconnected)
            Selected = status.Selection.Length > 0 ? [status.Selection] : [];
        Selected = Selected.RemoveAll(id => Node(id) is null);
        // 時刻0に戻った時と、別の計算が始まった時は、初めから取り直す。
        if (status.Physics is null || History.Count > 0 && status.Time < History[^1].Time)
            History = [];
        if (status.Physics is { } physics && (History.Count == 0 || status.Time > History[^1].Time))
        {
            const int most = 400;
            History = History.Add(new(status.Time, physics));
            if (History.Count > most)
                History = [.. History.Where((_, i) => i % 2 == 0 || i == most)];
        }
        if (halted)
            Notify(L[status.Halt], true);
        var now = DateTime.UtcNow;
        Samples = Samples.Enqueue(new(now, status.ActualFps, status.Occupancy));
        while (now - Samples.Peek().At > TimeSpan.FromSeconds(60))
            Samples = Samples.Dequeue();
        Changed?.Invoke();
    }

    private async Task RefreshScene()
    {
        await refresh.WaitAsync();
        try
        {
            var scene = await scenes.GetSceneAsync(new());
            if (Schema is null || Scene?.Scale != scene.Scale)
                Schema = await scenes.GetSchemaAsync(new() { Scale = scene.Scale });
            Scene = scene;
        }
        finally
        {
            refresh.Release();
        }
    }

    /// <summary>通信の異常を画面に出し、画面の回路は止めない。</summary>
    private async Task<Result?> Call(AsyncUnaryCall<Result> call)
    {
        try
        {
            var result = await call;
            await RefreshScene();
            Changed?.Invoke();
            return result;
        }
        catch (RpcException e)
        {
            logger.LogError(e, "バックエンドの呼び出しに失敗しました");
            Notify(e.StatusCode == StatusCode.Unavailable ? L["Disconnected"] : e.Status.Detail, true);
            return null;
        }
    }

    /// <summary>編集を送る。戻り値は検査で見つかった問題。onCancel は、リセットの確認で取り消された時に呼ぶ。</summary>
    public async Task<Result?> Edit(IEnumerable<EditItem> edits, Action? onCancel = null, bool allowReset = false)
    {
        var request = new EditRequest { Edits = { edits }, BaseRevision = Scene?.Revision ?? 0, AllowReset = allowReset };
        var result = await Call(scenes.EditAsync(request));
        switch (result?.Status)
        {
            case Contracts.Status.ResetRequired:
                Confirm(new(L["ResetTitle"], L["ResetMessage"], L["ResetAndEdit"], () => Edit(request.Edits, onCancel, true), onCancel));
                break;
            case Contracts.Status.Stale:
                Notify(L["Stale"], true);
                break;
            case Contracts.Status.NotEditable:
                Notify(L["RunningReadOnly"], true);
                break;
            case Contracts.Status.Invalid:
                Notify(L[result.Message], true);
                return result;
        }
        return null;
    }

    public Task<Result?> Edit(params EditItem[] edits) => Edit(edits, null);

    public async Task Select(string? id, bool toggle = false)
    {
        Selected = id is null ? [] : !toggle ? [id] : Selected.Contains(id) ? Selected.Remove(id) : Selected.Add(id);
        await SetView(new() { Selection = Selected.LastOrDefault() ?? "" });
    }

    /// <summary>描画領域でのクリックで、バックエンドが選んだものを反映する。</summary>
    public void SetPicked(string id)
    {
        Selected = id.Length > 0 ? [id] : [];
        Changed?.Invoke();
    }

    public Task SetView(ViewRequest request) => Call(view.SetViewAsync(request));

    public async Task Control(ControlRequest.Types.Action action, double timeScale = 1) =>
        Report(await Call(simulation.ControlAsync(new() { Action = action, TimeScale = timeScale })));

    /// <summary>新しいオブジェクトを加えて選択する。</summary>
    public async Task Add(string name, IEnumerable<string> traits, bool group = false, params (string Trait, string Property, string Value)[] values)
    {
        var id = Guid.NewGuid().ToString();
        var parent = PrimaryNode is { IsGroup: true } g ? g.Id : "";
        var used = Scene?.Nodes.Select(n => n.Name).ToHashSet() ?? [];
        var number = Enumerable.Range(1, int.MaxValue).First(i => !used.Contains($"{name}{i:00}"));
        var add = new AddNode { Id = id, Name = $"{name}{number:00}", Parent = parent, IsGroup = group, Traits = { traits } };
        async Task Run(bool allowReset)
        {
            var edits = new List<EditItem> { new() { AddNode = add } };
            edits.AddRange(values.Select(v => new EditItem { SetProperty = new() { Id = id, Trait = v.Trait, Property = v.Property, Value = new() { Text = v.Value } } }));
            var request = new EditRequest { Edits = { edits }, BaseRevision = Scene?.Revision ?? 0, AllowReset = allowReset };
            var result = await Call(scenes.EditAsync(request));
            if (result?.Status == Contracts.Status.ResetRequired)
                Confirm(new(L["ResetTitle"], L["ResetMessage"], L["ResetAndEdit"], () => Run(true)));
            else if (result?.Status == Contracts.Status.Applied)
                await Select(id);
            else if (result is not null)
                Notify(result.Status == Contracts.Status.Invalid ? L[result.Message] : result.Status == Contracts.Status.Stale ? L["Stale"] : L["RunningReadOnly"], true);
        }
        await Run(false);
    }

    // ---- ファイル ----

    public void New(Scale scale) => IfSaved(() => Call(scenes.NewSceneAsync(new() { Scale = scale })));

    public void Open() => IfSaved(() =>
    {
        ShowFiles(new(false, SceneFiles, "", async path => Report(await Call(scenes.LoadSceneAsync(new() { Path = path })))));
        return Task.CompletedTask;
    });

    public async Task Save()
    {
        if (Scene is { Path.Length: > 0 } scene)
            await SaveTo(scene.Path);
        else
            SaveAs();
    }

    public void SaveAs() => ShowFiles(new(true, SceneFiles, FileTitle, SaveTo));

    public string FileTitle => Scene is { Path.Length: > 0 } s ? s.Path.Split('/', '\\')[^1].Replace(SceneFiles[0], "") : L["Untitled"];

    private async Task SaveTo(string path)
    {
        var result = await Call(scenes.SaveSceneAsync(new() { Path = path }));
        if (result?.Status == Contracts.Status.Applied)
            Notify(L["Saved"], false);
        else
            Report(result);
    }

    public async Task<FileList?> List(string directory, IEnumerable<string> extensions)
    {
        try
        {
            return await scenes.ListFilesAsync(new() { Directory = directory, Extensions = { extensions } });
        }
        catch (RpcException e)
        {
            Notify(e.Status.Detail, true);
            return null;
        }
    }

    public void Exit() => IfSaved(() =>
    {
        Exited = true;
        Changed?.Invoke();
        // 終了の表示が画面に届いてから止める。
        _ = Task.Delay(500).ContinueWith(_ => lifetime.StopApplication());
        return Task.CompletedTask;
    });

    private void IfSaved(Func<Task> action)
    {
        if (Status?.Dirty == true)
            Confirm(new(L["UnsavedTitle"], L["UnsavedMessage"], L["Discard"], action));
        else
            _ = action();
    }

    private void Report(Result? result)
    {
        if (result?.Message is { } message)
            Notify(L[message], true);
    }

    // ---- 表示 ----

    public void Confirm(Confirmation? value)
    {
        Confirmation = value;
        Changed?.Invoke();
    }

    public void ShowFiles(FileDialog? value)
    {
        FileDialog = value;
        Changed?.Invoke();
    }

    public async Task ShowDevices()
    {
        try
        {
            DeviceDialog = await devices.GetDevicesAsync(new());
            Changed?.Invoke();
        }
        catch (RpcException e)
        {
            Notify(e.Status.Detail, true);
        }
    }

    public void HideDevices()
    {
        DeviceDialog = null;
        Changed?.Invoke();
    }

    public async Task AssignDevice(int role, string device)
    {
        var result = await Call(devices.AssignDeviceAsync(new() { Role = role, Device = device }));
        if (result?.Status == Contracts.Status.ResetRequired)
            Notify(L["StopToChange"], true);
        else
            Report(result);
        await ShowDevices();
    }

    public void SetEnglish(bool value)
    {
        L.English = value;
        Changed?.Invoke();
    }

    public void Notify(string message, bool isError)
    {
        var id = DateTime.UtcNow.Ticks;
        Notice = (message, isError, id);
        Changed?.Invoke();
        _ = Task.Delay(isError ? 8000 : 4000).ContinueWith(_ =>
        {
            if (Notice?.Id != id)
                return;
            Notice = null;
            Changed?.Invoke();
        });
    }
}
