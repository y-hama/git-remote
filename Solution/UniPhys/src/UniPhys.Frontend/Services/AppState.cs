using System.Collections.Immutable;
using Grpc.Core;
using Grpc.Net.Client;
using UniPhys.Contracts;
using Status = UniPhys.Contracts.Status;

namespace UniPhys.Frontend.Services;

/// <summary>確認の表示。Accept を選ぶと処理を続ける。</summary>
public sealed record Confirmation(string Title, string Message, string Accept, Func<Task> OnAccept, Action? OnCancel = null);

/// <param name="Parts">グループやメッシュを置く、共通のフォルダを初めに開く。</param>
/// <param name="Current">今使っているファイル。あれば、そのフォルダを初めに開き、そのファイルを選んでおく。</param>
public sealed record FileDialog(bool Save, ImmutableArray<string> Extensions, string Name, Func<string, Task> OnChoose, bool Parts = false, string Current = "", FileChoice? Choice = null, bool Samples = false);

/// <summary>保存の画面で、名前と一緒に選ぶ項目。</summary>
/// <param name="Options">選択肢の文言のキー。</param>
public sealed record FileChoice(string Label, ImmutableArray<string> Options, int Initial)
{
    public int Index { get; set; } = Initial;
}

public sealed record LoadSample(DateTime At, double Fps, double Occupancy);
/// <summary>シミュレーションの時刻と、その時の値。</summary>
public sealed record PhysicsSample(double Time, PhysicsData Data);

/// <summary>
/// バックエンドの状態の写しと、画面だけの状態。1人で使うため、全タブで共有する。
/// 値の先回りの書き換えはせず、バックエンドの結果だけを表示する。
/// </summary>
public sealed partial class AppState : BackgroundService
{
    public static readonly ImmutableArray<string> SceneFiles = [".uniphys.json"], MeshFiles = [".stl", ".obj"], GroupFiles = [".uniphys-group.json"], LearningFiles = [".uniphys-learn.json"], ResultFiles = [".uniphys-policy.json"], PlanFiles = [".uniphys-plan.json"];
    /// <summary>シーンとして開けるファイル。学習設定もユニットのシーンを持つので、開いて学んだ結果を試せる。</summary>
    public static readonly ImmutableArray<string> OpenableFiles = [.. SceneFiles, .. LearningFiles];

    private readonly SceneService.SceneServiceClient scenes;
    private readonly SimulationService.SimulationServiceClient simulation;
    private readonly ViewService.ViewServiceClient view;
    private readonly StreamService.StreamServiceClient streams;
    private readonly DeviceService.DeviceServiceClient devices;
    private readonly OutputService.OutputServiceClient outputs;
    private readonly LearningService.LearningServiceClient learning;
    private readonly IHostApplicationLifetime lifetime;
    private readonly ILogger<AppState> logger;
    private readonly SemaphoreSlim refresh = new(1), editing = new(1);

    public AppState(GrpcChannel channel, IHostApplicationLifetime lifetime, ILogger<AppState> logger)
    {
        (scenes, simulation, view, streams, devices, outputs) = (new(channel), new(channel), new(channel), new(channel), new(channel), new(channel));
        learning = new(channel);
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
    public OutputKindData? OutputDialog { get; private set; }
    public OutputForm OutputForm { get; } = new();
    public OutputOptions? OutputOptions { get; private set; }
    public (string Message, bool IsError, long Id)? Notice { get; private set; }
    public ImmutableQueue<LoadSample> Samples { get; private set; } = [];
    /// <summary>時刻0から今までの物理量。多くなったら1つおきに間引き、全体の形を残す。</summary>
    public ImmutableList<PhysicsSample> History { get; private set; } = [];

    public ViewService.ViewServiceClient View => view;

    /// <summary>学習設定の画面で編集中のコードと回し方。画面を開いていない時は null。</summary>
    public LearningSetupData? Setup { get; private set; }
    /// <summary>学習設定の画面のタブがコードか。false ならユニット。</summary>
    public bool CodeTab { get; private set; }
    /// <summary>確かめた結果か、できなかった理由。</summary>
    public (string Text, bool IsError)? CodeReport { get; private set; }
    /// <summary>コンパイルや世界の準備を待っている。</summary>
    public bool Preparing { get; private set; }

    /// <summary>ユニットを直した後に、コードで指せる名前だけを取り直す。打っているコードは変えない。</summary>
    public async Task RefreshNames()
    {
        try
        {
            var latest = await learning.GetAsync(new());
            if (Setup is not { } now)
                return;
            latest.Code = now.Code;
            (latest.Units, latest.Speed, latest.TrialTime, latest.Every, latest.ImageSize, latest.Seed, latest.Fluid, latest.Method) = (now.Units, now.Speed, now.TrialTime, now.Every, now.ImageSize, now.Seed, now.Fluid, now.Method);
            latest.Variations.Clear();
            latest.Variations.Add(now.Variations);
            Setup = latest;
            Changed?.Invoke();
        }
        catch (RpcException e)
        {
            logger.LogWarning("名前を取り直せませんでした: {Reason}", e.Status);
        }
    }

    public async Task ShowTab(bool code)
    {
        // ユニットを直した後は、コードで指せる名前が変わる。
        if (code && !CodeTab)
            await LoadSetup();
        CodeTab = code;
        Changed?.Invoke();
    }

    /// <summary>体に合わせたひな形のコードを作る。自分で書いたコードがある時は、置き換えてよいか確かめる。</summary>
    public async Task DraftCode(int goal, bool replace = false)
    {
        try
        {
            if (Setup is { } edited && !await SaveSetup(edited))
                return;
            var result = await learning.DraftAsync(new() { Goal = goal, Replace = replace });
            if (result.Status == Contracts.Status.ResetRequired)
                Confirm(new(L["DraftTitle"], L["DraftMessage"], L["DraftReplace"], () => DraftCode(goal, true)));
            else if (result.Status == Contracts.Status.Applied)
                await LoadSetup();
            else
                CodeReport = (L[result.Message], true);
            Changed?.Invoke();
        }
        catch (RpcException e)
        {
            logger.LogError(e, "ひな形を作れませんでした");
            Notify(e.Status.Detail, true);
        }
    }

    public async Task LearningAct(LearningAction action)
    {
        var slow = action is LearningAction.LearningCheck or LearningAction.LearningRun;
        if (slow && Preparing)
            return;
        try
        {
            if (slow)
            {
                (Preparing, CodeReport) = (true, null);
                Changed?.Invoke();
                if (Setup is { } edited && !await SaveSetup(edited))
                    return;
            }
            if (action == LearningAction.LearningClose && Setup is { } last)
                await SaveSetup(last);
            var answer = await learning.ActAsync(new() { Action = action });
            await RefreshScene();
            if (answer.Result.Status != Contracts.Status.Applied)
            {
                CodeReport = (L[answer.Result.Message], true);
                if (action == LearningAction.LearningRun)
                    CodeTab = true;
                else if (!slow)
                    Notify(CodeReport.Value.Text, true);
            }
            else if (action == LearningAction.LearningCheck)
                CodeReport = (answer.Report, false);
            else if (action is LearningAction.LearningOpen or LearningAction.LearningRecopy)
            {
                Selected = [];
                CodeReport = null;
            }
            else if (action is LearningAction.LearningClose or LearningAction.LearningRun)
            {
                (Selected, Setup, CodeTab, CodeReport) = ([], null, false, null);
                if (action == LearningAction.LearningRun)
                    Notify(L["LearningStarted"], false);
            }
            if (action == LearningAction.LearningOpen && answer.Result.Status == Contracts.Status.Applied)
                Setup = await learning.GetAsync(new());
        }
        catch (RpcException e)
        {
            logger.LogError(e, "学習の呼び出しに失敗しました");
            Notify(e.Status.Detail, true);
        }
        finally
        {
            if (slow)
                Preparing = false;
            Changed?.Invoke();
        }
    }

    /// <summary>画面を読み込み直した時などに、開いている学習設定を取り直す。</summary>
    private async Task LoadSetup()
    {
        Setup = await learning.GetAsync(new());
        Changed?.Invoke();
    }

    public void SaveLearning() => ShowFiles(new(true, LearningFiles, L["LearningUnit"], async path =>
    {
        if (Setup is { } now && !await SaveSetup(now))
            return;
        if (Report(await Call(learning.SaveAsync(new() { Path = path }))))
            Notify(L["LearningSaved"], false);
    }));

    public void RunPlan() => ShowFiles(new(false, PlanFiles, "", async path =>
    {
        if (Setup is { } now && !await SaveSetup(now))
            return;
        if (!Report(await Call(learning.RunPlanAsync(new() { Path = path }))))
            return;
        (Selected, Setup, CodeTab, CodeReport) = ([], null, false, null);
        await RefreshScene();
        Notify(L["LearningPlanStarted"], false);
    }));

    public void LoadLearning() => ShowFiles(new(false, LearningFiles, "", async path =>
    {
        if (!Report(await Call(learning.LoadAsync(new() { Path = path }))))
            return;
        (Selected, CodeReport) = ([], null);
        Setup = await learning.GetAsync(new());
        Changed?.Invoke();
    }));

    /// <summary>コードのエディタの支援。結果は JSON のまま画面の部品に渡す。</summary>
    public async Task<string?> Assist(string kind, string code, int offset, string text)
    {
        try
        {
            return (await learning.AssistAsync(new() { Kind = kind, Code = code, Offset = offset, Text = text })).Json;
        }
        catch (RpcException e)
        {
            logger.LogWarning("コードを調べられませんでした: {Reason}", e.Status);
            return null;
        }
    }

    /// <summary>学習結果の一覧。開いていなければ null。</summary>
    public ResultList? Results { get; private set; }

    public async Task ShowResults()
    {
        try
        {
            Results = await learning.ListResultsAsync(new());
            // 一覧から消えた学習は、選択から外す。
            for (var i = 0; i < Compared.Length; i++)
                if (Compared[i] is { } name && !Results.Runs.Any(r => r.Name == name))
                    Compared[i] = null;
            await LoadComparison();
        }
        catch (RpcException e)
        {
            logger.LogWarning("学習結果の一覧を取得できませんでした: {Reason}", e.Status);
        }
        Changed?.Invoke();
    }

    /// <summary>学習結果の一覧を、引き継ぐ元を選ぶために開いているか。</summary>
    public bool PickingSource { get; private set; }

    /// <summary>現実とのずれを決める欄を開いているか。</summary>
    public bool VariationsOpen { get; private set; }

    public async Task ShowVariations(bool open)
    {
        if (open)
            await LoadSetup();
        VariationsOpen = open;
        Changed?.Invoke();
    }

    public async Task PickSource()
    {
        PickingSource = true;
        await ShowResults();
    }

    public async Task SetSource(string path)
    {
        (Results, PickingSource) = (null, false);
        if (Report(await Call(learning.SetSourceAsync(new() { Path = path }))) && Setup is { } now)
            now.Source = path.Length == 0 ? "" : (await learning.GetAsync(new())).Source;
        Changed?.Invoke();
    }

    /// <summary>一度に見比べられる数。系列の色の数と同じ。</summary>
    public const int ComparedMost = 5;

    /// <summary>見比べる学習。添字が系列の色で、外しても、残りの色は変わらない。</summary>
    public string?[] Compared { get; } = new string?[ComparedMost];
    /// <summary>見比べている学習の記録。何も選んでいなければ null。</summary>
    public Comparison? Comparison { get; private set; }

    public async Task Compare(string name, bool on)
    {
        var at = Array.IndexOf(Compared, on ? null : name);
        if (at < 0 || on && Compared.Contains(name))
            return;
        Compared[at] = on ? name : null;
        await LoadComparison();
    }

    /// <summary>選んだ学習の記録を読み直す。学習中のものは、点が増える。</summary>
    public async Task LoadComparison()
    {
        var request = new CompareRequest();
        request.Runs.Add(Compared.OfType<string>());
        try
        {
            Comparison = request.Runs.Count == 0 ? null : await learning.CompareResultsAsync(request);
        }
        catch (RpcException e)
        {
            logger.LogWarning("学習結果の記録を取得できませんでした: {Reason}", e.Status);
        }
        Changed?.Invoke();
    }

    public void CloseResults()
    {
        PickingSource = false;
        Results = null;
        Changed?.Invoke();
    }

    public async Task RunResult(string path)
    {
        Results = null;
        if (Report(await Call(learning.LoadResultAsync(new() { Path = path }))))
            Notify(L["LearningAutonomyStarted"], false);
        Changed?.Invoke();
    }

    public void SaveResult() => ShowFiles(new(true, ResultFiles, L["LearningResultName"], async path =>
    {
        if (Report(await Call(learning.SaveResultAsync(new() { Path = path }))))
            Notify(L["LearningResultSaved"], false);
    }));

    public void LoadResult()
    {
        Results = null;
        var pick = PickingSource;
        PickingSource = false;
        ShowFiles(new(false, ResultFiles, "", pick ? SetSource : RunResult));
    }

    /// <summary>動いている体に指示を与える。</summary>
    public async Task Give(CommandData command) => Report(await Call(learning.GiveAsync(command)));

    public async Task<bool> SaveSetup(LearningSetupData setup)
    {
        Setup = setup;
        var result = await Call(learning.SetAsync(setup));
        if (result?.Status == Contracts.Status.Invalid)
        {
            Notify(L[result.Message], true);
            Setup = await learning.GetAsync(new());
        }
        return result?.Status == Contracts.Status.Applied;
    }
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
        var finished = status.Output is { Phase: not OutputPhaseData.OutputWorking } o && Status?.Output is { Phase: OutputPhaseData.OutputWorking } before && before.Id == o.Id;
        var halted = status.Halt is not null && Status?.Halt is null;
        Status = status;
        if (reconnected || Scene is null || Scene.Revision != status.Revision)
            await RefreshScene();
        Connected = true;
        if (status.Learning?.Editing == true && Setup is null && !Preparing)
            await LoadSetup();
        else if (status.Learning?.Editing == false && !Preparing)
            Setup = null;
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
        if (finished)
            Notify(status.Output.Phase == OutputPhaseData.OutputFailed ? L[status.Output.Message]
                : string.Format(L["OutputDone"], status.Output.Path) + (status.Output.Message is { } reason ? $" — {L[reason]}" : ""), status.Output.Phase == OutputPhaseData.OutputFailed || status.Output.Message is not null);
        else if (halted && status.Output is not { Phase: OutputPhaseData.OutputWorking })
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
            Schema ??= await scenes.GetSchemaAsync(new());
            if (Scene is null)
                await RefreshSamples();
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

    /// <summary>
    /// 編集を1つずつ順番に送る。send は、前の編集の結果が Scene に入ってから呼ぶ。
    /// 続けて素早く編集しても、前の編集で版が進んだために断られることがないようにする。
    /// </summary>
    private async Task<T> InTurn<T>(Func<Task<T>> send)
    {
        await editing.WaitAsync();
        try
        {
            return await send();
        }
        finally
        {
            editing.Release();
        }
    }

    /// <summary>編集が使われなかった回数。選択欄などの @key に入れて作り直し、選んだ値を元に戻す。</summary>
    public int Refusals { get; private set; }

    private void Refuse()
    {
        Refusals++;
        Changed?.Invoke();
    }

    /// <summary>編集を送る。戻り値は検査で見つかった問題。</summary>
    /// <param name="edits">送る直前に呼ぶ。今の値をもとに作る編集は、この中で Scene を読む。</param>
    /// <param name="allowReset">時刻0に戻してよいか。</param>
    public async Task<Result?> Edit(Func<IEnumerable<EditItem>> edits, bool allowReset = false)
    {
        var result = await InTurn(() => Call(scenes.EditAsync(new() { Edits = { edits() }, BaseRevision = Scene?.Revision ?? 0, AllowReset = allowReset })));
        if (result?.Status is not (Contracts.Status.Applied or Contracts.Status.ResetRequired))
            Refuse();
        switch (result?.Status)
        {
            case Contracts.Status.ResetRequired:
                Confirm(new(L["ResetTitle"], L["ResetMessage"], L["ResetAndEdit"], () => Edit(edits, true), Refuse));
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

    public Task<Result?> Edit(params EditItem[] edits) => Edit(() => edits);

    // ---- 元に戻す、キー操作 ----

    public bool CanUndo => CanEdit && Status!.CanUndo;
    public bool CanRedo => CanEdit && Status!.CanRedo;

    public async Task Undo(bool redo, bool allowReset = false)
    {
        var result = await InTurn(() => Call(scenes.UndoAsync(new() { Redo = redo, AllowReset = allowReset })));
        switch (result?.Status)
        {
            case Contracts.Status.ResetRequired:
                Confirm(new(L["ResetTitle"], L["ResetMessage"], L["ResetAndEdit"], () => Undo(redo, true)));
                break;
            case Contracts.Status.Applied:
                Selected = Selected.RemoveAll(id => Node(id) is null);
                // 値を表示している欄を作り直し、戻した値を出す。
                Refuse();
                await SetView(SelectionView());
                break;
            case Contracts.Status.NotEditable:
                Notify(L["RunningReadOnly"], true);
                break;
            default:
                Report(result);
                break;
        }
    }

    /// <summary>名前を変える欄を開いてほしい物を、一覧に伝える。</summary>
    public event Action<string>? RenameRequested;

    public Task DeleteSelected() => CanEdit && Selected.Length > 0 ? Edit(new EditItem { Delete = new() { Ids = { Selected } } }) : Task.CompletedTask;

    /// <summary>選択オブジェクトを元の隣へ複製し、写しを選ぶ。続けて動かしたり、変えたりできるように。</summary>
    public async Task DuplicateSelected()
    {
        if (!CanEdit || Selected.Length == 0)
            return;
        var copies = Selected.ToDictionary(id => id, _ => Guid.NewGuid().ToString());
        await Edit(new EditItem { Duplicate = new() { Ids = { copies.Keys }, Copies = { copies.Values } } });
        if (Confirmation is null)
            await SelectCopies([.. copies.Values]);
    }

    private async Task SelectCopies(string[] copies)
    {
        await RefreshScene();
        // ほかの選択オブジェクトの中にある物は、写しが別の ID になるので、外れる。
        if (copies.Where(id => Node(id) is not null).ToImmutableArray() is { Length: > 0 } made)
            await SelectAll(made);
    }

    /// <summary>今の選択を、描画領域に伝える。最後に選択オブジェクトがハンドルを持ち、ほかの物は一緒に動く。</summary>
    private ViewRequest SelectionView() => new() { Selection = Selected.LastOrDefault() ?? "", AlsoSelected = { Selected.SkipLast(1) } };

    /// <summary>物を選ぶ操作の回数。同じ物を選び直した時も増える。</summary>
    public int Picks { get; private set; }

    /// <summary>下の欄(値とグラフ)を開いている。閉じている間は、描画領域を広く使う。</summary>
    public bool StatsOpen { get; private set; }

    public void ShowStats(bool open)
    {
        StatsOpen = open;
        Changed?.Invoke();
    }

    public async Task SelectAll(ImmutableArray<string> ids)
    {
        Picks++;
        Selected = ids;
        await SetView(SelectionView());
        Changed?.Invoke();
    }

    /// <summary>次に「追加」で加える物を置く位置。描画領域を右クリックした所。null なら、空いた所に置く。</summary>
    public Vec3? AddPoint { get; set; }

    /// <summary>何も無いシーンから、地面と地球の重力のあるシーンを始める。</summary>
    public async Task StartOnGround()
    {
        await RefreshSamples();
        if (Groups.Samples.FirstOrDefault(s => s.Name.En == "Ground") is { } ground)
            await AddSample(ground);
        await Edit(new EditItem { SetGravity = new() { Z = -9.80665 } });
    }

    /// <summary>範囲で囲んだ物を、選択に加える。</summary>
    public async Task AddSelected(IEnumerable<string> ids)
    {
        ImmutableArray<string> all = [.. Selected, .. ids.Where(i => !Selected.Contains(i))];
        if (all.Length > Selected.Length)
            await SelectAll(all);
    }

    /// <summary>id の値を変える時に、一緒に変える物。まとめて選んでいれば、その中で has に合う物すべて。</summary>
    public IReadOnlyList<string> EditTargets(string id, Func<NodeData, bool> has) =>
        Selected.Length > 1 && Selected.Contains(id) ? [.. Selected.Where(i => Node(i) is { } node && has(node))] : [id];

    /// <summary>右クリックのメニューを開いてほしい所を、一覧に伝える。</summary>
    public event Action<double, double>? MenuRequested;

    /// <summary>描画領域でのクリック。toggle は Ctrl か Shift を押しながら、menu は右クリック。</summary>
    public async Task ClickPicked(string id, bool toggle, (double X, double Y)? menu, Vec3? point = null)
    {
        // 描画領域のメニューから加える物は、指した所に置く。
        AddPoint = menu is null ? null : point;
        if (toggle)
            await SelectAll(id.Length == 0 ? Selected : Selected.Contains(id) ? Selected.Remove(id) : Selected.Add(id));
        else if (menu is not null && Selected.Contains(id))
            await SelectAll(Selected.Remove(id).Add(id));   // まとめて選んだ上で右クリックした時は、選んだまま。
        else
            SetPicked(id);
        if (menu is { } at && CanEdit)
            MenuRequested?.Invoke(at.X, at.Y);
    }

    public Task GroupSelected() => CanEdit && Selected.Length > 0 ? Edit(new EditItem { Group = new() { Id = Guid.NewGuid().ToString(), Name = L["Group"], Ids = { Selected } } }) : Task.CompletedTask;

    /// <summary>画面全体のキー操作。どれを押したかは、layout.js が決めて渡す。</summary>
    public async Task Shortcut(string command)
    {
        if (Status is null || !Connected)
            return;
        // 学習設定の画面では、保存と読み込みは、ユニットとコードのファイルが対象。
        var learningScreen = Status.Learning?.Editing == true;
        switch (command)
        {
            case "escape": Dismiss(); break;
            case "help": ShowHelp(!Helping); break;
            case "play-pause": if (!learningScreen) await TogglePlay(); break;
            case "step": if (!learningScreen && !Recording && Status.State != RunStateData.RunRunning) await Control(ControlRequest.Types.Action.Step); break;
            case "reset": if (!learningScreen && !Recording && Status.State != RunStateData.RunStopped) await Control(ControlRequest.Types.Action.Reset); break;
            case "save": if (learningScreen) SaveLearning(); else await Save(); break;
            case "save-as": if (learningScreen) SaveLearning(); else SaveAs(); break;
            case "open": if (learningScreen) LoadLearning(); else Open(); break;
            case "undo": await Undo(false); break;
            case "redo": await Undo(true); break;
            case "delete": await DeleteSelected(); break;
            case "duplicate": await DuplicateSelected(); break;
            case "drop": if (!learningScreen && CanEdit && Selected.Length > 0) await Edit(new EditItem { Arrange = new() { Ids = { Selected }, Kind = ArrangeEdit.Types.Kind.Rest } }); break;
            case "group": await GroupSelected(); break;
            case "rename": if (CanEdit && Primary is { } id) RenameRequested?.Invoke(id); break;
            case "focus": if (!learningScreen && Selected.Length > 0) await FitView(); break;
        }
    }

    private bool Recording => Status?.Output is { Kind: OutputKindData.OutputRecording, Phase: OutputPhaseData.OutputWorking };

    private Task TogglePlay() => Recording ? Task.CompletedTask
        : Control(Status?.State == RunStateData.RunRunning ? ControlRequest.Types.Action.Pause : ControlRequest.Types.Action.Play);

    /// <summary>操作方法の一覧を出している。</summary>
    public bool Helping { get; private set; }

    /// <summary>開いている小窓（設定のまとまりや、材質エディタ）の名前。無ければ null。同時に開くのは1つ。</summary>
    public string? Popup { get; private set; }

    public void ShowPopup(string? key)
    {
        Popup = key;
        Changed?.Invoke();
    }

    /// <summary>材質エディタを開いた元の項目。設計した材質を、その場で使えるようにする。</summary>
    public (string Node, string Trait, string Property)? MaterialTarget { get; private set; }

    public void ShowMaterialEditor(string node, string trait, string property)
    {
        MaterialTarget = (node, trait, property);
        ShowPopup("materials");
    }

    public void ShowHelp(bool shown)
    {
        Helping = shown;
        Changed?.Invoke();
    }

    /// <summary>Esc で、開いている画面を閉じる。何かを実行する方は選ばない。</summary>
    private void Dismiss()
    {
        if (Confirmation is { } c)
        {
            Confirm(null);
            c.OnCancel?.Invoke();
        }
        else if (Helping)
            ShowHelp(false);
        else if (FileDialog is not null)
            ShowFiles(null);
        else if (DeviceDialog is not null)
            HideDevices();
        else if (DetailDialog is not null)
            HideDetail();
        else if (ChoosingStructure is not null)
            ChooseStructureProperties(null);
        else if (Results is not null)
            CloseResults();
        else if (OutputDialog is not null)
            _ = ShowOutput(null);
        else if (Popup is not null)
            ShowPopup(null);
    }

    public async Task Select(string? id, bool toggle = false)
    {
        Picks++;
        Selected = id is null ? [] : !toggle ? [id] : Selected.Contains(id) ? Selected.Remove(id) : Selected.Add(id);
        await SetView(SelectionView());
    }

    /// <summary>描画領域でのクリックで、バックエンドが選んだものを反映する。</summary>
    public void SetPicked(string id)
    {
        Picks++;
        Selected = id.Length > 0 ? [id] : [];
        Changed?.Invoke();
    }

    /// <summary>選択オブジェクトの全体が見える所へ、カメラを動かす。</summary>
    public Task FitView() => Call(view.MoveCameraAsync(new() { Kind = CameraInput.Types.Kind.Fit }));

    public Task<Result?> SetView(ViewRequest request) => Call(view.SetViewAsync(request));

    public async Task Control(ControlRequest.Types.Action action, double timeScale = 1) =>
        Report(await Call(simulation.ControlAsync(new() { Action = action, TimeScale = timeScale })));

    /// <summary>関節のモーターとブレーキを操作する。何度も送るので、シーンは取り直さない。</summary>
    public async Task Operate(OperateRequest request)
    {
        try
        {
            await simulation.OperateAsync(request);
        }
        catch (RpcException e)
        {
            logger.LogWarning("操作を送れませんでした: {Reason}", e.Status);
        }
    }

    // ---- Structure ----

    /// <summary>編集画面で開いている Structure。開いていなければ null。</summary>
    public NodeData? Editing => Status?.EditingStructure is { Length: > 0 } id ? Node(id) : null;

    /// <summary>作ったばかりの Structure。調整できる項目を選ぶ画面を出す。</summary>
    public string? ChoosingStructure { get; private set; }

    public void ChooseStructureProperties(string? id)
    {
        ChoosingStructure = id;
        Changed?.Invoke();
    }

    /// <summary>選択オブジェクトを1つの Structure にまとめ、調整できる項目を選ぶ画面を出す。</summary>
    public async Task MakeStructure(string name)
    {
        var single = Selected.Length == 1 && PrimaryNode is { IsGroup: true };
        var id = single ? Selected[0] : Guid.NewGuid().ToString();
        List<EditItem> edits = [];
        if (!single)
        {
            var used = Scene?.Nodes.Select(n => n.Name).ToHashSet() ?? [];
            var number = Enumerable.Range(1, int.MaxValue).First(i => !used.Contains($"{name}{i:00}"));
            edits.Add(new() { Group = new() { Id = id, Name = $"{name}{number:00}", Ids = { Selected } } });
        }
        edits.Add(new() { SetStructure = new() { Id = id, Value = true } });
        if (await Edit([.. edits]) is null && Confirmation is null)
        {
            // 状態の通知より先に、作った Structure を選べるようにする。
            await RefreshScene();
            await Select(id);
            ChooseStructureProperties(id);
        }
    }

    public async Task OpenStructure(string id)
    {
        await SetView(new() { EditingStructure = id });
        // 状態の通知を待たずに、続く操作が正しい所に加わるようにする。
        if (Status is not null)
            Status.EditingStructure = id;
        await Select(id);
        await FitView();
    }

    public async Task CloseStructure()
    {
        var id = Status?.EditingStructure ?? "";
        await SetView(new() { EditingStructure = "" });
        if (Status is not null)
            Status.EditingStructure = "";
        if (Node(id) is not null)
            await Select(id);
    }

    /// <summary>調整できる項目の名前。「関節の強さ」のように、特性と項目の名前を合わせる。</summary>
    public string StructurePropertyName(string trait, string property)
    {
        var t = Schema!.Traits.First(x => x.Key == trait);
        return string.Format(L["StructurePropertyName"], L[t.Name], L[t.Properties.First(p => p.Key == property).Name]);
    }

    public Task<Result?> Expose(string structure, string name, string trait, string property, params string[] targets) =>
        Edit(new EditItem { AddStructureProperty = new() { Structure = structure, Id = Guid.NewGuid().ToString(), Name = name, Trait = trait, Property = property, Targets = { targets } } });

    public Task<Result?> Unexpose(string structure, string id) => Edit(new EditItem { RemoveStructureProperty = new() { Structure = structure, Id = id } });

    /// <summary>新しいオブジェクトを加えて選択する。</summary>
    public async Task Add(string name, IEnumerable<string> traits, bool group = false, params (string Trait, string Property, string Value)[] values)
    {
        var id = Guid.NewGuid().ToString();
        var at = AddPoint;
        // 編集画面で加えた物は、開いている Structure に入れる。
        // 指した所に置く時は、選んでいたグループには入れない。
        var parent = at is null && PrimaryNode is { IsGroup: true } g && (g.Structure is null || g.Id == Editing?.Id) ? g.Id : Editing?.Id ?? "";
        EditRequest Request(bool allowReset)
        {
            var used = Scene?.Nodes.Select(n => n.Name).ToHashSet() ?? [];
            var number = Enumerable.Range(1, int.MaxValue).First(i => !used.Contains($"{name}{i:00}"));
            var edits = new List<EditItem> { new() { AddNode = new() { Id = id, Name = $"{name}{number:00}", Parent = parent, IsGroup = group, Traits = { traits }, Place = !group, At = at } } };
            edits.AddRange(values.Select(v => new EditItem { SetProperty = new() { Id = id, Trait = v.Trait, Property = v.Property, Value = v.Property is "radius" or "young" ? new() { Real = double.Parse(v.Value, System.Globalization.CultureInfo.InvariantCulture) } : new() { Text = v.Value } } }));
            return new() { Edits = { edits }, BaseRevision = Scene?.Revision ?? 0, AllowReset = allowReset };
        }
        async Task Run(bool allowReset)
        {
            var result = await InTurn(() => Call(scenes.EditAsync(Request(allowReset))));
            if (result?.Status == Contracts.Status.ResetRequired)
                Confirm(new(L["ResetTitle"], L["ResetMessage"], L["ResetAndEdit"], () => Run(true)));
            else if (result?.Status == Contracts.Status.Applied)
            {
                // 加えた物は、まず置き方を決めるので、「配置」を出す。
                WantedTab = (WantedTab.Number + 1, "");
                await Select(id);
            }
            else if (result is not null)
                Notify(result.Status == Contracts.Status.Invalid ? L[result.Message] : result.Status == Contracts.Status.Stale ? L["Stale"] : L["RunningReadOnly"], true);
        }
        await Run(false);
    }

    /// <summary>開いてほしいプロパティのタブと、頼んだ回数。同じ状態を複数の画面が見るので、画面ごとに、自分がまだ従っていないかを回数で見分ける。</summary>
    public (int Number, string Trait) WantedTab { get; private set; }

    /// <summary>選択オブジェクトを関節でつなぎ、加えた関節を選択する。相手、位置、軸はバックエンドが決める。</summary>
    public Task Connect(string kind) => Connect([.. Selected], kind, false);

    private async Task Connect(string[] ids, string kind, bool allowReset)
    {
        ConnectResult answer;
        try
        {
            answer = await InTurn(async () =>
            {
                var answer = await scenes.ConnectAsync(new() { Ids = { ids }, Kind = kind, Name = L["Joint"], BaseRevision = Scene?.Revision ?? 0, AllowReset = allowReset });
                await RefreshScene();
                return answer;
            });
        }
        catch (RpcException e)
        {
            logger.LogError(e, "関節を加えられませんでした");
            Notify(e.Status.Detail, true);
            return;
        }
        switch (answer.Result.Status)
        {
            case Contracts.Status.ResetRequired:
                Confirm(new(L["ResetTitle"], L["ResetMessage"], L["ResetAndEdit"], () => Connect(ids, kind, true)));
                break;
            case Contracts.Status.Applied:
                WantedTab = (WantedTab.Number + 1, "joint");
                Selected = [.. answer.Joints];
                await SetView(SelectionView());
                Notify(string.Format(L["Joined"], answer.Joints.Count), false);
                break;
            case Contracts.Status.Stale:
                Notify(L["Stale"], true);
                break;
            case Contracts.Status.NotEditable:
                Notify(L["RunningReadOnly"], true);
                break;
            default:
                Report(answer.Result);
                break;
        }
    }

    // ---- ファイル ----

    public void New() => IfSaved(() => Call(scenes.NewSceneAsync(new())));

    public void Open() => IfSaved(() =>
    {
        ShowFiles(new(false, OpenableFiles, "", async path => Report(await Call(scenes.LoadSceneAsync(new() { Path = path })))));
        return Task.CompletedTask;
    });

    /// <summary>見本のシーンのフォルダを開く。自分のファイルを開いた後でも、見本へ戻れる。</summary>
    public void OpenSamples() => IfSaved(() =>
    {
        ShowFiles(new(false, OpenableFiles, "", async path => Report(await Call(scenes.LoadSceneAsync(new() { Path = path }))), Samples: true));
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

    // ---- グループ ----

    public void SaveGroup(NodeData group) => ShowFiles(new(true, GroupFiles, FileName(group.Name), async path =>
    {
        Finish(await Call(scenes.SaveGroupAsync(new() { Id = group.Id, Path = path })), group.Structure is null ? "GroupSaved" : "StructureSaved");
        await RefreshSamples();
    }, true));

    /// <summary>「追加」に並べる一覧を取り直す。保存したファイルは、外で増減することもある。</summary>
    public async Task RefreshSamples()
    {
        Groups = await scenes.ListSamplesAsync(new());
    }

    /// <summary>グループの凸包を作り、メッシュとして保存する。</summary>
    public void SaveHull(NodeData group) => ShowFiles(new(true, MeshFiles, FileName(group.Name), async path =>
        Finish(await Call(scenes.SaveHullAsync(new() { Id = group.Id, Path = path })), "HullSaved"), true));

    /// <summary>グループの物体どうしの間をなめらかにつなぎ、1つのメッシュとして保存する。</summary>
    public void SaveJoined(NodeData group)
    {
        JoinWidth[] widths = [JoinWidth.Thin, JoinWidth.Normal, JoinWidth.Thick];
        var width = new FileChoice("JoinWidth", [.. widths.Select(w => $"JoinWidth{w}")], 1);
        ShowFiles(new(true, MeshFiles, FileName(group.Name), async path =>
            Finish(await Call(scenes.SaveJoinedAsync(new() { Id = group.Id, Path = path, Width = widths[width.Index] })), "JoinedSaved"), true, Choice: width));
    }

    /// <summary>グループの外側の面を、凹みも残してメッシュとして保存する。</summary>
    public void SaveOutline(NodeData group) => ShowFiles(new(true, MeshFiles, FileName(group.Name), async path =>
        Finish(await Call(scenes.SaveOutlineAsync(new() { Id = group.Id, Path = path })), "OutlineSaved"), true));

    /// <summary>グループからメッシュを作り、「追加」に並べる。</summary>
    public async Task MakeMesh(NodeData group, MeshKind kind, JoinWidth width, string name)
    {
        var result = await InTurn(() => Call(scenes.MakeMeshAsync(new() { Id = group.Id, Kind = kind, Width = width, Name = name, BaseRevision = Scene?.Revision ?? 0 })));
        if (result?.Status == Contracts.Status.Applied)
        {
            await RefreshScene();
            Notify(string.Format(L["MeshMade"], Scene?.Meshes.LastOrDefault()?.Name ?? name) + (result.Message is { } note ? " " + L[note] : ""), false);
        }
        else
            Report(result);
    }

    /// <summary>作ったメッシュをシーンに置いて選択する。</summary>
    public async Task PlaceMesh(string mesh, bool allowReset = false)
    {
        var id = Guid.NewGuid().ToString();
        var result = await InTurn(() => Call(scenes.PlaceMeshAsync(new() { Mesh = mesh, Id = id, BaseRevision = Scene?.Revision ?? 0, AllowReset = allowReset })));
        switch (result?.Status)
        {
            case Contracts.Status.ResetRequired:
                Confirm(new(L["ResetTitle"], L["ResetMessage"], L["ResetAndEdit"], () => PlaceMesh(mesh, true)));
                break;
            case Contracts.Status.Applied:
                await RefreshScene();
                if (Editing is { } editing)
                    await Edit(new EditItem { Move = new() { Ids = { id }, Parent = editing.Id, Index = Children(editing.Id).Count() } });
                await Select(id);
                break;
            default:
                Report(result);
                break;
        }
    }

    /// <summary>保存したグループをシーンに加えて選択する。</summary>
    public void AddGroupFile() => ShowFiles(new(false, GroupFiles, "", path => InsertGroup(path, false), true));

    /// <summary>初めから用意したグループ。</summary>
    public SampleList Groups { get; private set; } = new();

    public Task AddSample(Sample sample) => InsertGroup(sample.Path, false);

    private async Task InsertGroup(string path, bool allowReset)
    {
        var id = Guid.NewGuid().ToString();
        var at = AddPoint;
        var result = await InTurn(() => Call(scenes.InsertGroupAsync(new() { Path = path, Id = id, BaseRevision = Scene?.Revision ?? 0, AllowReset = allowReset, At = at })));
        switch (result?.Status)
        {
            case Contracts.Status.ResetRequired:
                Confirm(new(L["ResetTitle"], L["ResetMessage"], L["ResetAndEdit"], () => InsertGroup(path, true)));
                break;
            case Contracts.Status.Applied:
                // 編集画面で加えた物は、開いている Structure に入れる。
                await RefreshScene();
                if (Editing is { } editing)
                    await Edit(new EditItem { Move = new() { Ids = { id }, Parent = editing.Id, Index = Children(editing.Id).Count() } });
                await Select(id);
                Report(result);
                break;
            case Contracts.Status.Stale:
                Notify(L["Stale"], true);
                break;
            case Contracts.Status.NotEditable:
                Notify(L["RunningReadOnly"], true);
                break;
            default:
                Report(result);
                break;
        }
    }

    private void Finish(Result? result, string done)
    {
        if (result?.Status == Contracts.Status.Applied)
            Notify((result.GroupFile is { Length: > 0 } group ? string.Format(L["JointedSaved"], group) : L[done]) + (result.Message is { } note ? " " + L[note] : ""), false);
        else
            Report(result);
    }

    /// <summary>ファイル名に使えない文字を置き換える。</summary>
    private static string FileName(string name) => string.Concat(name.Select(c => char.IsControl(c) || "/\\:*?\"<>|".Contains(c) ? '_' : c));

    public async Task<FileList?> List(string directory, IEnumerable<string> extensions, bool parts = false, bool samples = false)
    {
        try
        {
            return await scenes.ListFilesAsync(new() { Directory = directory, Extensions = { extensions }, Parts = parts, Samples = samples });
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

    /// <summary>理由があれば知らせる。できたら true。</summary>
    private bool Report(Result? result)
    {
        if (result?.Message is { } message)
            Notify(L[message], true);
        return result?.Status == Contracts.Status.Applied;
    }

    // ---- 静止画、録画、CSV ----

    public void ExportCsv() => ShowFiles(new(true, [".csv"], FileTitle, async path =>
    {
        var result = await Call(outputs.ExportCsvAsync(new() { Path = path, English = L.English }));
        if (result?.Status == Contracts.Status.Applied)
            Notify(L["Saved"], false);
        else
            Report(result);
    }));

    /// <summary>設定を開く。開いている間は、出力する範囲がすべて見えるように画面を描く。</summary>
    public async Task ShowOutput(OutputKindData? kind)
    {
        OutputDialog = kind;
        if (kind is not null)
        {
            var sides = kind == OutputKindData.OutputRecording ? OutputForm.VideoSides : OutputForm.StillSides;
            if (!sides.Any(s => s.Side == OutputForm.LongSide))
                OutputForm.LongSide = 1920;
            try
            {
                OutputOptions = await outputs.GetOptionsAsync(new());
                OutputForm.View = (OutputOptions.WindowWidth, OutputOptions.WindowHeight);
            }
            catch (RpcException e)
            {
                Notify(e.Status.Detail, true);
            }
        }
        await Preview();
    }

    public Task Preview() => Call(outputs.SetPreviewAsync(new() { Aspect = OutputDialog is null ? 0 : OutputForm.Ratio }));

    /// <summary>今の視点を、録画のカメラが通る点に加える。時刻は、最後の点から動画の終わりまでの間に置く。</summary>
    public async Task AddCameraKey()
    {
        try
        {
            var key = await outputs.GetCameraAsync(new());
            key.Time = OutputForm.Keys.Count == 0 ? 0 : Math.Max(OutputForm.Keys.Max(k => k.Time) + 1, OutputForm.Keys.Count == 1 ? Math.Round(OutputForm.Duration / OutputForm.Speed, 3) : 0);
            OutputForm.Keys.Add(key);
            Changed?.Invoke();
        }
        catch (RpcException e)
        {
            Notify(e.Status.Detail, true);
        }
    }

    public void StartOutput()
    {
        var f = OutputForm;
        var video = OutputDialog == OutputKindData.OutputRecording;
        ShowFiles(new(true, [video ? ".mp4" : f.Jpeg ? ".jpg" : ".png"], FileTitle, async path =>
        {
            var result = await Call(video
                ? outputs.StartRecordingAsync(new()
                {
                    Path = path, Duration = f.Duration, Speed = f.Speed, Width = f.Width, Height = f.Height, Fps = f.Fps, Samples = f.Samples,
                    Guides = f.Guides, Csv = f.Csv, English = L.English, Keys = { f.Keys },
                })
                : outputs.SaveStillAsync(new() { Path = path, Width = f.Width, Height = f.Height, Samples = f.Samples, Jpeg = f.Jpeg }));
            if (result?.Status == Contracts.Status.Applied)
                await ShowOutput(null);
            else
                Report(result);
        }));
    }

    public Task CancelOutput() => Call(outputs.CancelAsync(new()));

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
