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

    /// <summary>動いた物体の今の状態。時刻0で、まだ物理の状態を作っていなければ null。</summary>
    public WorldView? Look() => world?.Look();

    public bool CanEdit => State != RunState.Running;

    public EditOutcome Edit(SceneEdit edit, long baseRevision, bool allowReset = false)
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
        Scene = result.Scene;
        world?.Adapt(Scene);
        Revision++;
        return new(EditStatus.Applied);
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
        if (Halt is not null)
            Pause();
    }
}
