using System.Globalization;
using Grpc.Core;
using UniPhys.Contracts;
using UniPhys.Core;
using UniPhys.Learning;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;
using ILGPU.Runtime;
using P = UniPhys.Contracts;

namespace UniPhys.Backend;

/// <summary>学習設定の画面と、裏で回す学習。</summary>
public sealed class LearningApi(Engine engine, IConfiguration configuration) : LearningService.LearningServiceBase
{
    // コンパイルと世界の準備は時間がかかるので、1つずつ行う。
    private static readonly SemaphoreSlim building = new(1);

    public override async Task<LearningSetupData> Get(Empty request, ServerCallContext context)
    {
        var setup = await engine.Invoke(e => e.LearningSetup);
        var p = setup.Properties;
        var data = new LearningSetupData { Code = setup.Code, Units = p.Units, Speed = p.Speed, TrialTime = p.TrialTime, Every = p.Every, ImageSize = p.ImageSize, Seed = p.Seed, Method = p.Method, Fluid = p.Fluid, Source = engine.LearningSource };
        data.Variations.Add(setup.Variations.Select(v => new VariationData { Quantity = v.Quantity, Target = v.Target, Spread = (int)v.Spread, Low = v.Low, High = v.High }));
        data.VariationKinds.Add(VariedQuantities.All.Select(q => new VariationKind
        {
            Key = q.Key, Part = (int)q.Part, Name = new() { Ja = q.Name.Ja, En = q.Name.En }, Hint = new() { Ja = q.Hint.Ja, En = q.Hint.En }, Unit = q.Unit, Low = q.Low, High = q.High,
        }));
        data.Groups.Add(System.Text.RegularExpressions.Regex.Matches(setup.Code, "\\.Group\\(\"([^\"]+)\"\\)").Select(m => m.Groups[1].Value).Distinct());
        try
        {
            var names = Names(setup.Unit);
            data.Bodies.Add(names.Bodies);
            data.Joints.Add(names.Joints);
            data.Cameras.Add(names.Cameras);
            data.BodyIds.Add(names.BodyIds.Select(i => i.ToString()));
            data.JointIds.Add(names.JointIds.Select(i => i.ToString()));
            data.CameraIds.Add(names.CameraIds.Select(i => i.ToString()));
        }
        // 学習できないユニットは、理由を画面に出す。
        catch (Exception e) when (e is BatchException or WorldException)
        {
            data.Reason = new() { Ja = e.Message, En = e.Message };
        }
        return data;
    }

    public override Task<Result> Set(LearningSetupData r, ServerCallContext context)
    {
        if (r.Units is < 1 or > 65536 || !(r.TrialTime is > 0 and <= 3600) || !(r.Speed is >= 0 and < double.PositiveInfinity) || r.Every is < 1 or > 1000 || r.ImageSize is < 4 or > 256)
            return Task.FromResult(Mapping.Invalid(new("ユニット数は 1〜65536、試しの長さは 3600 秒まで、判断の間隔は 1〜1000、画像は 4〜256 画素にしてください",
                "Units 1-65536, trial up to 3600 s, interval 1-1000, image 4-256 pixels")));
        // 古い画面からは、手法が来ない。
        var method = r.Method.Length == 0 ? LearningMethods.Ppo : r.Method;
        if (!LearningMethods.Known(method))
            return Task.FromResult(Mapping.Invalid(new("不明な学習手法です", "Unknown learning method")));
        Variation[] variations = [.. r.Variations.Select(v => new Variation(v.Quantity, v.Target.Trim(), (Spread)v.Spread, v.Low, v.High))];
        if (variations.Select(v => v.Problem()).FirstOrDefault(p => p is not null) is { } wrong)
            return Task.FromResult(Mapping.Invalid(wrong));
        return engine.Invoke(e =>
        {
            var before = e.LearningSetup;
            var after = before with { Code = r.Code.ReplaceLineEndings("\n"), Properties = new(r.Units, r.Speed, r.TrialTime, r.Every, r.ImageSize, r.Seed, r.Fluid, method) };
            if (!before.Variations.SequenceEqual(variations))
                after = after with { Variations = [.. variations] };
            if (after != before)
                e.SetSetup(after);
            return new Result();
        });
    }

    /// <summary>直前に調べたユニットの名前。打つたびに世界を作らないように覚えておく。</summary>
    private static (Scene Unit, UnitNames Names)? known;

    private UnitNames Names(Scene unit)
    {
        if (known is { } k && ReferenceEquals(k.Unit.Nodes, unit.Nodes))
            return k.Names;
        using var accelerator = engine.Devices.CreateCpuAccelerator();
        var names = UserWorld.NamesOf(accelerator, unit, f => engine.Meshes.Find(f)?.Mesh);
        known = (unit, names);
        return names;
    }

    public override async Task<Result> Draft(DraftRequest request, ServerCallContext context)
    {
        var (unit, code) = await engine.Invoke(e => (e.LearningSetup.Unit, e.LearningSetup.Code));
        if (!request.Replace && code.ReplaceLineEndings("\n").Trim() != UserCode.Template.ReplaceLineEndings("\n").Trim())
            return new() { Status = Contracts.Status.ResetRequired };
        string draft;
        try
        {
            draft = CodeDraft.Write(unit, Names(unit), request.Goal == 1 ? DraftGoal.Stand : DraftGoal.Advance, f => engine.Meshes.Find(f)?.Mesh);
        }
        catch (Exception e) when (e is UserCodeException or BatchException or WorldException)
        {
            return Mapping.Invalid(new(e.Message, e.Message));
        }
        return await engine.Invoke(e =>
        {
            e.SetSetup(e.LearningSetup with { Code = draft.ReplaceLineEndings("\n") });
            return new Result();
        });
    }

    public override async Task<AssistReply> Assist(AssistRequest request, ServerCallContext context)
    {
        var unit = await engine.Invoke(e => e.LearningSetup.Unit);
        UnitNames names;
        try
        {
            names = Names(unit);
        }
        // 学習できないユニットでも、コードの支援は続ける。理由は Get が画面に出す。
        catch (Exception e) when (e is BatchException or WorldException)
        {
            names = new([], [], []);
        }
        return new() { Json = CodeAssist.Answer(request.Kind, request.Code, request.Offset, request.Text, names) };
    }

    /// <summary>ユニット、コード、回し方の組のファイル。中身は、学習設定を持つシーンと同じ形式。</summary>
    public const string Extension = ".uniphys-learn.json";

    public override async Task<Result> Save(PathRequest request, ServerCallContext context)
    {
        var path = Path.GetFullPath(request.Path);
        if (!path.EndsWith(Extension, StringComparison.OrdinalIgnoreCase))
            path += Extension;
        var setup = await engine.Invoke(e => e.LearningSetup);
        try
        {
            SceneSerializer.Save(setup.Unit with { Learning = setup }, path);
            return new();
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Mapping.Invalid(new("ファイルに保存できません", "Cannot save the file"));
        }
    }

    public override async Task<Result> Load(PathRequest request, ServerCallContext context)
    {
        try
        {
            var path = Path.GetFullPath(request.Path);
            if (SceneSerializer.Load(path, out var changed).Learning is not { } setup)
                return Mapping.Invalid(new("学習設定のファイルではありません", "This is not a learning setup file"));
            engine.Meshes.LoadAll(setup.Unit);
            return await engine.Invoke(e =>
            {
                if (e.Busy)
                    return SceneApi.Recording;
                e.LoadLearning(setup);
                return setup.Unit.Medium.Kind == MediumKind.Air && SceneSerializer.LacksMedium(File.ReadAllText(path))
                    ? new() { Message = new() { Ja = "この学習設定は、空気の力を加える前に保存されています。ユニットに空気を入れて開きました。前の条件で学ぶには、ユニットの「周りの媒質」で「真空」を選んでください", En = "This learning setup was saved before air forces existed. The unit was opened with air; choose Vacuum to train as before" } }
                    : new Result();
            });
        }
        catch (SceneFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (MeshFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Mapping.Invalid(new("ファイルを開けません", "Cannot open the file"));
        }
    }

    /// <summary>学習結果のファイル。</summary>
    public const string ResultExtension = ".uniphys-policy.json";

    /// <summary>学習中の学習結果を記録するフォルダ。</summary>
    private string RecordsRoot => Path.GetFullPath(Path.Combine(configuration["folder"] is { Length: > 0 } folder ? folder : "scenes", "results"));

    private static readonly SemaphoreSlim recording = new(1);

    public override async Task<ResultList> ListResults(Empty request, ServerCallContext context)
    {
        await recording.WaitAsync(context.CancellationToken);
        recording.Release();
        var list = new ResultList();
        list.Runs.Add(LearningRecords.List(RecordsRoot).Select(r =>
        {
            var run = new ResultRun { Name = Path.GetFileName(r.Folder) };
            run.Results.Add(r.Results.Select(e => new ResultEntry { Path = Path.Combine(r.Folder, e.File), Round = e.Round, Score = e.Score, Best = e.Best, Title = e.Title }));
            return run;
        }));
        return list;
    }

    /// <summary>画面の幅より細かい点は見えないので、記録はこの点数までにまとめて返す。</summary>
    private const int comparedPoints = 240;

    public override Task<Comparison> CompareResults(CompareRequest request, ServerCallContext context)
    {
        var comparison = new Comparison();
        var setups = new List<LearningSetup>();
        foreach (var name in request.Runs)
        {
            // 名前は記録のフォルダの中だけを指す。
            var folder = Path.Combine(RecordsRoot, Path.GetFileName(name));
            LearnedPolicy policy;
            try
            {
                policy = LearnedPolicy.Load(Path.Combine(folder, LearningRecords.Latest));
            }
            catch (Exception e) when (e is SceneFormatException or IOException or UnauthorizedAccessException)
            {
                continue;
            }
            var run = new ComparedRun { Name = Path.GetFileName(name), Title = RecordedResult.TitleOf(policy.Setup.Code) };
            var history = LearningComparison.Read(folder, comparedPoints);
            run.Rounds.Add(history.Select(p => p.Round));
            run.Rewards.Add(history.Select(p => p.Reward));
            run.Ended.Add(history.Select(p => p.Ended));
            if (setups.Count > 0)
                run.Changes.Add(LearningComparison.Difference(setups[0].Code, policy.Setup.Code));
            comparison.Runs.Add(run);
            setups.Add(policy.Setup);
        }
        void Setting(string key, Func<LearningSetup, IFormattable> value)
        {
            var setting = new ComparedSetting { Key = key };
            setting.Values.Add(setups.Select(s => value(s).ToString(null, CultureInfo.InvariantCulture)));
            comparison.Settings.Add(setting);
        }
        var method = new ComparedSetting { Key = "method" };
        method.Values.Add(setups.Select(s => LearningMethods.Title(s.Properties.Method)));
        comparison.Settings.Add(method);
        Setting("units", s => s.Properties.Units);
        Setting("trialTime", s => s.Properties.TrialTime);
        Setting("every", s => s.Properties.Every);
        Setting("imageSize", s => s.Properties.ImageSize);
        Setting("seed", s => s.Properties.Seed);
        Setting("variations", s => s.Variations.Length);
        return Task.FromResult(comparison);
    }

    public override Task<Result> SetSource(PathRequest request, ServerCallContext context)
    {
        var path = request.Path.Length == 0 ? "" : Path.GetFullPath(request.Path);
        try
        {
            if (path.Length > 0)
                LearnedPolicy.Load(path);
            engine.LearningSource = path;
            return Task.FromResult(new Result());
        }
        catch (SceneFormatException e)
        {
            return Task.FromResult(Mapping.Invalid(e.Text));
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Task.FromResult(Mapping.Invalid(new("ファイルを開けません", "Cannot open the file")));
        }
    }

    public override Task<Result> Give(CommandData r, ServerCallContext context)
    {
        var board = engine.Autonomy?.Commands ?? engine.Learning?.Commands;
        return Task.FromResult(r.Value.Count == 3 && board?.Give(r.Owner, r.Name, r.Value[0], r.Value[1], r.Value[2]) == true
            ? new Result()
            : Mapping.Invalid(new("その指示を受ける体がありません", "No body takes that command")));
    }

    public override async Task<Result> RunPlan(PathRequest request, ServerCallContext context)
    {
        await building.WaitAsync(context.CancellationToken);
        try
        {
            if (await engine.Invoke(e => e.Busy))
                return SceneApi.Recording;
            var plan = LearningPlan.Load(Path.GetFullPath(request.Path));
            foreach (var setup in plan.Setups)
                engine.Meshes.LoadAll(setup.Unit);
            engine.SwapPlan(null)?.Dispose();
            (await engine.Invoke(e => e.TakeLearning()))?.Dispose();
            var watching = false;
            var records = Path.Combine(RecordsRoot, DateTime.Now.ToString("yyyy-MM-dd_HH-mm-ss", CultureInfo.InvariantCulture));
            engine.SwapPlan(new PlanRun(engine.Devices, plan, engine.Meshes.Find, engine.Redraw, records,
                started: run =>
                {
                    run.Watching = watching;
                    engine.Invoke(e => { e.SetLearning(run)?.Dispose(); return true; }).Wait();
                },
                ended: () =>
                {
                    if (engine.Invoke(e => e.TakeLearning()).Result is not { } before)
                        return;
                    watching = before.Watching;
                    before.Dispose();
                }));
            await engine.Invoke(e => { e.CloseLearning(); return true; });
            return new();
        }
        catch (UserCodeException e)
        {
            return Mapping.Invalid(new(e.Message, e.Message));
        }
        finally
        {
            building.Release();
        }
    }

    public override Task<Result> SaveResult(PathRequest request, ServerCallContext context)
    {
        if (engine.Learning?.Result is not { } result)
            return Task.FromResult(Mapping.Invalid(new("保存できる学習結果がありません。学習を実行して、更新が1回以上進んでから保存してください", "There is no learned result yet")));
        var path = Path.GetFullPath(request.Path);
        if (!path.EndsWith(ResultExtension, StringComparison.OrdinalIgnoreCase))
            path += ResultExtension;
        try
        {
            result.Save(path);
            return Task.FromResult(new Result());
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Task.FromResult(Mapping.Invalid(new("ファイルに保存できません", "Cannot save the file")));
        }
    }

    public override async Task<Result> LoadResult(PathRequest request, ServerCallContext context)
    {
        await building.WaitAsync(context.CancellationToken);
        try
        {
            var policy = LearnedPolicy.Load(Path.GetFullPath(request.Path));
            var (scene, editing, busy) = await engine.Invoke(e => (e.Session.Scene, e.View.EditingUnit, e.Busy));
            if (editing || busy)
                return Mapping.Invalid(new("学習設定の画面を閉じ、出力を終えてから読み込んでください", "Close the learning screen and finish the output first"));
            engine.Meshes.LoadAll(scene);
            engine.Meshes.LoadAll(policy.Setup.Unit);
            // 学んだ物がシーンに無ければ、ほかの物と重ならない所へ呼び出す。
            var parts = await Task.Run(() =>
            {
                using var accelerator = engine.Devices.CreateCpuAccelerator();
                return Deployment.Missing(accelerator, policy, scene, f => engine.Meshes.Find(f)?.Mesh);
            });
            if (parts.Count > 0)
            {
                var added = await engine.Invoke(e =>
                {
                    foreach (var part in parts)
                    {
                        var place = GroupShape.FreePlace(e.Session.Scene, part, f => engine.Meshes.Find(f)?.Mesh);
                        var outcome = e.Session.Edit(new SceneEdit.InsertGroup(Guid.NewGuid(), part, place), e.Session.Revision, true).ToProto();
                        if (outcome.Status != P.Status.Applied)
                            return outcome;
                    }
                    return new Result();
                });
                if (added.Status != P.Status.Applied)
                    return added;
                scene = await engine.Invoke(e => e.Session.Scene);
            }
            // 学んだ動きを体に持たせる。体を保存すると一緒に付いていき、置いた先でも動く。
            var held = await Task.Run(() =>
            {
                using var accelerator = engine.Devices.CreateCpuAccelerator();
                return Skills.Attach(accelerator, policy, scene, f => engine.Meshes.Find(f)?.Mesh);
            });
            foreach (var (body, skill) in held)
            {
                var outcome = await engine.Invoke(e => e.Session.Edit(new SceneEdit.SetSkill(body, skill), e.Session.Revision, true).ToProto());
                if (outcome.Status != P.Status.Applied)
                    return outcome;
            }
            scene = await engine.Invoke(e => e.Session.Scene);
            // まとまった体が無い学習結果は、持たせられないので、そのまま動かす。
            var run = await Task.Run(() => held.Count > 0
                ? new PolicyRun(engine.Devices, scene, engine.Meshes.Find, engine.Redraw)
                : new PolicyRun(engine.Devices, policy, scene, engine.Meshes.Find, engine.Redraw));
            var before = await engine.Invoke(e =>
            {
                if (engine.Learning is { } watched)
                    watched.Watching = false;
                return e.SetAutonomy(run);
            });
            before?.Dispose();
            return policy.Setup.Unit.Medium.Kind == scene.Medium.Kind ? new() : new()
            {
                Message = new()
                {
                    Ja = "この学習結果は、今のシーンと違う周りの媒質で学んでいます。動きが悪くなることがあります。同じ媒質にするか、学び直してください",
                    En = "This result was trained in a different surrounding medium and may perform worse. Use the same medium or train again",
                },
            };
        }
        catch (SceneFormatException e)
        {
            return Mapping.Invalid(e.Text);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Mapping.Invalid(new("ファイルを開けません", "Cannot open the file"));
        }
        // 書いたコードを動かすので、どんな失敗も、理由を画面に返す。
        catch (Exception e) when (e is not OperationCanceledException)
        {
            var text = $"このシーンでは動かせません: {e.Message}";
            return Mapping.Invalid(new(text, $"Cannot run in this scene: {e.Message}"));
        }
        finally
        {
            building.Release();
        }
    }

    public override async Task<LearningResult> Act(LearningRequest request, ServerCallContext context)
    {
        var done = new LearningResult { Result = new() };
        switch (request.Action)
        {
            case LearningAction.LearningOpen:
            case LearningAction.LearningClose:
            case LearningAction.LearningRecopy:
                return await engine.Invoke(e =>
                {
                    if (e.Busy)
                        return new LearningResult { Result = SceneApi.Recording };
                    if (request.Action == LearningAction.LearningOpen)
                    {
                        if (e.TakeAutonomy() is { } autonomy)
                            _ = Task.Run(autonomy.Dispose);
                        if (engine.Learning is { } run)
                            run.Watching = false;
                        e.OpenLearning();
                    }
                    else if (request.Action == LearningAction.LearningClose)
                        e.CloseLearning();
                    else
                        e.RecopyUnit();
                    return done;
                });
            case LearningAction.LearningCheck:
            case LearningAction.LearningRun:
                await building.WaitAsync(context.CancellationToken);
                try
                {
                    var setup = await engine.Invoke(e => e.LearningSetup);
                    engine.Meshes.LoadAll(setup.Unit);
                    if (request.Action == LearningAction.LearningCheck)
                        done.Report = await Task.Run(() => Check(setup));
                    else
                    {
                        var from = engine.LearningSource is { Length: > 0 } source ? LearnedPolicy.Load(source) : null;
                        if (from is not null)
                            engine.Meshes.LoadAll(from.Setup.Unit);
                        // 前の学習と計画を先に終え、デバイスのメモリを空ける。
                        engine.SwapPlan(null)?.Dispose();
                        var before = await engine.Invoke(e => e.TakeLearning());
                        before?.Dispose();
                        var run = await Task.Run(() => new LearningRun(engine.Devices, setup, engine.Meshes.Find, engine.Redraw,
                            Path.Combine(RecordsRoot, DateTime.Now.ToString("yyyy-MM-dd_HH-mm-ss", CultureInfo.InvariantCulture)), from: from));
                        await engine.Invoke(e =>
                        {
                            e.SetLearning(run)?.Dispose();
                            e.CloseLearning();
                            return true;
                        });
                    }
                    return done;
                }
                // 書いたコードは CPU でも動くので、どんな失敗も、理由を画面に返す。
                catch (Exception e) when (e is not OperationCanceledException)
                {
                    var text = e is MeshFormatException m ? m.Text.Ja : e is SceneFormatException f ? f.Text.Ja : e.InnerException is { } inner ? $"{e.Message}\n{inner.Message}" : e.Message;
                    return new() { Result = Mapping.Invalid(new(text, text)) };
                }
                finally
                {
                    building.Release();
                }
            case LearningAction.LearningStop:
                // 止める時に学習結果を書き終えるまで、一覧を返さない。
                await recording.WaitAsync();
                try
                {
                    engine.SwapPlan(null)?.Dispose();
                    (await engine.Invoke(e => e.TakeLearning()))?.Dispose();
                }
                finally
                {
                    recording.Release();
                }
                engine.Redraw();
                return done;
            case LearningAction.LearningStopAutonomy:
                (await engine.Invoke(e => e.TakeAutonomy()))?.Dispose();
                engine.Redraw();
                return done;
            default:
                if (request.Action == LearningAction.LearningWatch)
                    (await engine.Invoke(e => e.TakeAutonomy()))?.Dispose();
                if (engine.Learning is { } watched)
                    watched.Watching = request.Action == LearningAction.LearningWatch;
                engine.Redraw();
                return done;
        }
    }

    /// <summary>1ユニットだけを CPU で作り、今の値を文にする。</summary>
    private string Check(LearningSetup setup)
    {
        using var accelerator = engine.Devices.CreateCpuAccelerator();
        using var world = new UserWorld(accelerator, setup.Unit, setup.Code, setup.Properties, engine.Meshes.Find, f => engine.Meshes.Find(f)?.Mesh, 1, variations: setup.Variations);
        var names = UserWorld.NamesOf(accelerator, setup.Unit, f => engine.Meshes.Find(f)?.Mesh);
        var (observations, features) = world.Look();
        using var actions = accelerator.Allocate1D<float>(world.Actions);
        using var rewards = accelerator.Allocate1D<float>(1);
        using var ends = accelerator.Allocate1D<int>(1);
        actions.MemSetToZero();
        world.Act(actions.View, rewards.View, ends.View);
        accelerator.Synchronize();
        static string List(IEnumerable<float> values) => string.Join(", ", values.Select(v => v.ToString("0.###", CultureInfo.InvariantCulture)));
        return string.Join('\n',
        [
            $"① 行動（{world.Actions}個）: {string.Join(", ", world.ActionJoints)}",
            $"判断の間隔: {world.Time:0.####} s",
            .. features.Select((f, i) => $"③ {(i < names.Cameras.Count ? names.Cameras[i] : $"カメラ{i}")} の画像から取り出した値: {List(f)}"),
            $"④ 方策に見せる値（{observations.Length}個）: {List(observations)}",
            $"⑤ 行動が 0 の時の、1回目の報酬: {List(rewards.GetAsArray1D())}",
            $"⑥ 1回目で試しを打ち切るか: {(ends.GetAsArray1D()[0] == (int)WorldEnd.Ended ? "打ち切る" : "続ける")}",
        ]);
    }
}
