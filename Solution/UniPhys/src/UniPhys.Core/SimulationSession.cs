using System.Collections.Immutable;

namespace UniPhys.Core;

public enum RunState { Stopped, Running, Paused }

public enum EditStatus { Applied, ResetRequired, Invalid, NotEditable, Stale }

public sealed record EditOutcome(EditStatus Status, ValidationError? Error = null);

/// <summary>
/// 1つのシーンの編集と実行の状態。シミュレーションスレッドだけから使う（スレッドセーフではない）。
/// </summary>
/// <param name="scene">初めのシーン。</param>
/// <param name="build">時刻0のシーンから物理の状態を作る。動かせないシーンなら WorldException を投げる。null なら時刻だけが進む。</param>
public sealed class SimulationSession(Scene scene, Func<Scene, IWorld>? build = null)
{
    public Scene Scene { get; private set; } = scene;
    public RunState State { get; private set; } = RunState.Stopped;
    /// <summary>編集のたびに増える番号。表示の変更では増えないので、視点を動かしても編集の元の版は古くならない。</summary>
    public long Revision { get; private set; } = 1;
    public long Step { get; private set; }
    /// <summary>動く物体が無い時の、1ステップの長さ [s]。</summary>
    public const double IdleTimeStep = 1.0 / 240;
    /// <summary>1ステップの長さ [s]。最初に動かす時に、物体の大きさと材質から決まる。</summary>
    public double TimeStep => world?.TimeStep ?? IdleTimeStep;
    /// <summary>誤差が溜まらないよう、足し込まずに求める。</summary>
    public double Time => Step * TimeStep;
    /// <summary>シーンとともに保存する。物理の結果には影響しない。</summary>
    public double TimeScale => Scene.TimeScale;
    /// <summary>計算を続けられずに止まった理由。</summary>
    public LocalizedText? Halt => world?.Halt;
    /// <summary>再生中の操作。時刻0に戻すと、何もしていない状態に戻る。</summary>
    public Controls Controls { get; private set; }
    private IWorld? world;
    private CheckRunner? checks;
    /// <summary>光の確かめを、カメラで測る手段（描画の側が与える）。</summary>
    public Func<Scene, Guid, string, double?>? Light { get; set; }
    /// <summary>確かめの今の値。順はシーンの確かめと同じ。まだ動かしていなければ空。</summary>
    public IReadOnlyList<CheckPoint> CheckPoints => checks?.Points ?? [];

    /// <summary>元に戻せる回数の上限。古いものから捨てる。</summary>
    public const int HistoryLimit = 100;

    /// <summary>元に戻す・やり直すための、編集の前後のシーン。シーンは不変なので、変わらない部分は共有する。</summary>
    public sealed record EditHistory(ImmutableList<Scene> Undo, ImmutableList<Scene> Redo)
    {
        public static readonly EditHistory Empty = new([], []);
    }

    public EditHistory History { get; set; } = EditHistory.Empty;

    /// <summary>動いた物体の今の状態。時刻0で、まだ物理の状態を作っていなければ null。</summary>
    public WorldView? Look() => world?.Look();

    public bool CanEdit => State != RunState.Running;

    /// <param name="record">元に戻せるようにするか。ドラッグのように続けて送る編集は、最初の1回だけにする。</param>
    public EditOutcome Edit(SceneEdit edit, long baseRevision, bool allowReset = false, bool record = true)
    {
        if (!CanEdit && !IsLive(edit))
            return new(EditStatus.NotEditable);
        if (baseRevision != Revision)
            return new(EditStatus.Stale);
        EditResult result;
        try
        {
            result = SceneEditor.Apply(Scene, edit);
        }
        catch (SceneEditException e)
        {
            return new(EditStatus.Invalid, e.Error);
        }
        if (result.RequiresReset && State == RunState.Paused)
        {
            if (!allowReset)
                return new(EditStatus.ResetRequired);
            Reset();
        }
        if (record && !ReferenceEquals(result.Scene, Scene))
        {
            var undo = History.Undo.Add(Scene);
            History = new(undo.Count > HistoryLimit ? undo.RemoveAt(0) : undo, []);
        }
        Scene = result.Scene;
        world?.Adapt(Scene);
        Revision++;
        return new(EditStatus.Applied);
    }

    /// <summary>直前の編集を元に戻すか、やり直す。表示、時間倍率、学習設定は今のままにする。</summary>
    public EditOutcome Undo(bool redo, bool allowReset = false)
    {
        if (!CanEdit)
            return new(EditStatus.NotEditable);
        var from = redo ? History.Redo : History.Undo;
        if (from.Count == 0)
            return new(EditStatus.Applied);
        if (State == RunState.Paused)
        {
            if (!allowReset)
                return new(EditStatus.ResetRequired);
            Reset();
        }
        var rest = from.RemoveAt(from.Count - 1);
        History = redo ? new(History.Undo.Add(Scene), rest) : new(rest, History.Redo.Add(Scene));
        var restored = from[^1] with { View = Scene.View, TimeScale = Scene.TimeScale, Learning = Scene.Learning };
        if (restored.View.ActiveCamera is { } camera && (restored.Nodes.GetValueOrDefault(camera) as SceneObject)?.Trait(TraitKeys.Camera) is null)
            restored = restored with { View = restored.View with { ActiveCamera = null } };
        Scene = restored;
        Revision++;
        return new(EditStatus.Applied);
    }

    /// <summary>直前に記録した編集を、戻せるものから外す。取り消したドラッグに使う。</summary>
    public void DropUndo()
    {
        if (History.Undo.Count > 0)
            History = History with { Undo = History.Undo.RemoveAt(History.Undo.Count - 1) };
    }

    /// <summary>実行中でも受け付ける編集か。見え方だけを変えるカメラの設定などと、関節のモーター。</summary>
    private static bool IsLive(SceneEdit edit) => edit switch
    {
        SceneEdit.Batch { Edits: [_, ..] edits } => edits.All(IsLive),
        SceneEdit.SetProperty p => SchemaCatalog.Find(p.Trait) is { } trait && (trait.EditableWhileRunning || trait.Properties.FirstOrDefault(q => q.Key == p.Property)?.EditableWhileRunning == true),
        _ => false,
    };

    /// <summary>カメラや補助線など、物理に関わらない表示の変更。実行中でもできる。</summary>
    public void SetView(ViewSettings view)
    {
        if (view.ActiveCamera is { } id && (Scene.Nodes.GetValueOrDefault(id) as SceneObject)?.Trait(TraitKeys.Camera) is null)
            throw new ArgumentException("カメラ特性を持つオブジェクトではない", nameof(view));
        Scene = Scene with { View = view };
    }

    public void Operate(Controls controls)
    {
        Controls = controls.Clamped();
        world?.Operate(Controls);
    }

    /// <summary>別のシーンに置き換え、時刻0で停止する。</summary>
    /// <summary>学習設定だけを差し替える。物理の計算には関わらないので、実行中でも状態を変えない。</summary>
    public void SetLearning(LearningSetup setup) => Scene = Scene with { Learning = setup };

    public void Load(Scene next)
    {
        Reset();
        Scene = next;
        History = EditHistory.Empty;
        Revision++;
    }

    /// <summary>実行を始める。始められない時は、その理由を返す。</summary>
    public ValidationError? Play()
    {
        if (Prepare() is { } error)
            return error;
        State = RunState.Running;
        return null;
    }

    private ValidationError? Prepare()
    {
        try
        {
            if (world is null)
            {
                world = build?.Invoke(Scene);
                world?.Operate(Controls);
                checks = world is null || Scene.Checks.IsEmpty ? null : new(Scene, Light);
                checks?.Add(0, world!.Look());
            }
            if (world?.Halt is not { } halt)
                return null;
            // まだ進めていなければ、作った状態を残さない。停止中の編集を、次に反映させるため。
            if (Step == 0)
                Reset();
            return new(null, null, halt);
        }
        catch (WorldException e)
        {
            return e.Error;
        }
    }

    public void Pause()
    {
        if (State == RunState.Running)
            State = RunState.Paused;
    }

    public void Reset()
    {
        State = RunState.Stopped;
        Step = 0;
        Controls = default;
        world?.Dispose();
        world = null;
        checks = null;
    }

    public void SetTimeScale(double value) => Scene = double.IsFinite(value) && value > 0
        ? Scene with { TimeScale = value }
        : throw new ArgumentOutOfRangeException(nameof(value));

    /// <summary>停止中・一時停止中に1ステップだけ進める。</summary>
    /// <returns>進められない時は、その理由。</returns>
    public ValidationError? StepOnce()
    {
        if (State == RunState.Running)
            return null;
        if (Prepare() is { } error)
            return error;
        State = RunState.Paused;
        Advance();
        return null;
    }

    /// <summary>実行中に1ステップ進める。進めたら true。</summary>
    public bool Tick()
    {
        if (State != RunState.Running)
            return false;
        Advance();
        return true;
    }

    private void Advance()
    {
        world?.Step();
        Step++;
        // 値を読むのにも時間がかかるので、1/240 秒より細かくは読まない。
        // 値は、画面の時間で 1/240 秒ごとに取る（惑星や電子のように、時間倍率が大きく違うシーンでも同じ細かさになる）。
        var every = TimeScale is > 1 or < 1e-3 ? TimeScale / 240 : 1.0 / 240;
        if (checks is not null && Step % Math.Max(1, (long)(every / TimeStep)) == 0)
            checks.Add(Time, world!.Look());
        if (Halt is not null)
            Pause();
    }
}
