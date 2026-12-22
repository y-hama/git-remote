namespace UniPhys.Core;

public enum RunState { Stopped, Running, Paused }

public enum EditStatus { Applied, ResetRequired, Invalid, NotEditable, Stale }

public sealed record EditOutcome(EditStatus Status, ValidationError? Error = null);

/// <summary>
/// 1つのシーンの編集と実行の状態。シミュレーションスレッドだけから使う（スレッドセーフではない）。
/// </summary>
public sealed class SimulationSession(Scene scene)
{
    public Scene Scene { get; private set; } = scene;
    public RunState State { get; private set; } = RunState.Stopped;
    /// <summary>シーンが変わるたびに増える番号。</summary>
    public long Revision { get; private set; } = 1;
    public long Step { get; private set; }
    /// <summary>1ステップの長さ [s]。物理の無い M0 では固定値。</summary>
    public double TimeStep { get; } = 1.0 / 240;
    /// <summary>誤差が溜まらないよう、足し込まずに求める。</summary>
    public double Time => Step * TimeStep;
    public double TimeScale { get; private set; } = 1;

    public bool CanEdit => State != RunState.Running;

    public EditOutcome Edit(SceneEdit edit, long baseRevision, bool allowReset = false)
    {
        if (!CanEdit)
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
        Revision++;
        return new(EditStatus.Applied);
    }

    /// <summary>カメラや補助線など、物理に関わらない表示の変更。実行中でもできる。</summary>
    public void SetView(ViewSettings view)
    {
        if (view.ActiveCamera is { } id && (Scene.Nodes.GetValueOrDefault(id) as SceneObject)?.Trait(TraitKeys.Camera) is null)
            throw new ArgumentException("カメラ特性を持つオブジェクトではない", nameof(view));
        if (view == Scene.View)
            return;
        Scene = Scene with { View = view };
        Revision++;
    }

    /// <summary>別のシーンに置き換え、時刻0で停止する。</summary>
    public void Load(Scene next)
    {
        Reset();
        Scene = next;
        Revision++;
    }

    public void Play() => State = RunState.Running;

    public void Pause()
    {
        if (State == RunState.Running)
            State = RunState.Paused;
    }

    public void Reset()
    {
        State = RunState.Stopped;
        Step = 0;
    }

    public void SetTimeScale(double value) => TimeScale = double.IsFinite(value) && value > 0
        ? value
        : throw new ArgumentOutOfRangeException(nameof(value));

    /// <summary>停止中・一時停止中に1ステップだけ進める。</summary>
    public bool StepOnce()
    {
        if (State == RunState.Running)
            return false;
        Advance();
        State = RunState.Paused;
        return true;
    }

    /// <summary>実行中に1ステップ進める。進めたら true。</summary>
    public bool Tick()
    {
        if (State != RunState.Running)
            return false;
        Advance();
        return true;
    }

    private void Advance() => Step++;
}
