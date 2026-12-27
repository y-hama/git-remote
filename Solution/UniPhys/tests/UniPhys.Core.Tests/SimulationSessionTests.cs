using System.Collections.Immutable;

namespace UniPhys.Core.Tests;

public class SimulationSessionTests
{
    [Fact]
    public void Edits_can_be_undone_and_redone_without_changing_the_view()
    {
        var session = new SimulationSession(Scene.Create());
        var id = Guid.NewGuid();
        session.Edit(new SceneEdit.AddObject(id, "a", null, []), session.Revision);
        session.Edit(new SceneEdit.Delete([id]), session.Revision);
        session.SetView(session.Scene.View with { ShowGrid = false });

        Assert.Equal(EditStatus.Applied, session.Undo(false).Status);
        Assert.True(session.Scene.Nodes.ContainsKey(id));
        Assert.False(session.Scene.View.ShowGrid);
        session.Undo(false);
        Assert.Empty(session.Scene.Nodes);
        session.Undo(true);
        Assert.True(session.Scene.Nodes.ContainsKey(id));

        // 新しく編集すると、やり直せるものは無くなる。
        session.Edit(new SceneEdit.Rename(id, "b"), session.Revision);
        Assert.Empty(session.History.Redo);
        session.Load(Scene.Create());
        Assert.Empty(session.History.Undo);
    }

    [Fact]
    public void Undo_is_refused_while_running_and_asks_before_resetting()
    {
        var session = new SimulationSession(Scene.Create());
        session.Edit(new SceneEdit.AddObject(Guid.NewGuid(), "a", null, []), session.Revision);
        session.Play();
        Assert.Equal(EditStatus.NotEditable, session.Undo(false).Status);
        session.Pause();
        Assert.Equal(EditStatus.ResetRequired, session.Undo(false).Status);
        Assert.Equal(EditStatus.Applied, session.Undo(false, true).Status);
        Assert.Equal(RunState.Stopped, session.State);
        Assert.Empty(session.Scene.Nodes);
    }

    private static readonly Guid Ball = Guid.NewGuid();

    private static SimulationSession Create(RunState state)
    {
        var session = new SimulationSession(SceneEditor.Apply(Scene.Create(),
            new SceneEdit.AddObject(Ball, "球", null, [TraitKeys.Shape, TraitKeys.Appearance])).Scene);
        if (state != RunState.Stopped)
        {
            session.Play();
            session.Tick();
        }
        if (state == RunState.Paused)
            session.Pause();
        return session;
    }

    private static readonly SceneEdit Physical = new SceneEdit.SetPose(Ball, new(Vector3D.UnitZ, QuaternionD.Identity));
    private static readonly SceneEdit Cosmetic = new SceneEdit.Rename(Ball, "別名");

    [Theory]
    [InlineData(RunState.Stopped, EditStatus.Applied, EditStatus.Applied)]
    [InlineData(RunState.Running, EditStatus.NotEditable, EditStatus.NotEditable)]
    [InlineData(RunState.Paused, EditStatus.ResetRequired, EditStatus.Applied)]
    public void Editing_follows_run_state(RunState state, EditStatus physical, EditStatus cosmetic)
    {
        var session = Create(state);
        var before = session.Scene;
        Assert.Equal(physical, session.Edit(Physical, session.Revision).Status);
        Assert.Equal(physical == EditStatus.Applied, !ReferenceEquals(before, session.Scene));
        Assert.Equal(cosmetic, session.Edit(Cosmetic, session.Revision).Status);
        Assert.Equal(state, session.State);

        session.SetView(session.Scene.View with { ShowGrid = false });
        Assert.False(session.Scene.View.ShowGrid);
    }

    /// <summary>カメラの値は実行中でも変えられる。物理に関わる編集と一緒に送っても、抜け道にはならない。</summary>
    [Fact]
    public void Camera_settings_are_editable_while_running()
    {
        var eye = Guid.NewGuid();
        var session = new SimulationSession(SceneEditor.Apply(Create(RunState.Stopped).Scene, new SceneEdit.AddObject(eye, "カメラ", null, [TraitKeys.Camera])).Scene);
        session.Play();
        session.Tick();
        SceneEdit follow = new SceneEdit.SetProperty(eye, TraitKeys.Camera, "follow", new PropertyValue.Text("lookAt")), target = new SceneEdit.SetProperty(eye, TraitKeys.Camera, "target", new PropertyValue.Reference(Ball));
        Assert.Equal(EditStatus.Applied, session.Edit(new SceneEdit.Batch([follow, target]), session.Revision).Status);
        Assert.Equal(Ball, ((SceneObject)session.Scene.Nodes[eye]).Trait(TraitKeys.Camera)!.Reference("target"));
        Assert.Equal((RunState.Running, 1L), (session.State, session.Step));

        foreach (var edit in new[] { new SceneEdit.Batch([target, Physical]), new SceneEdit.Batch([]), new SceneEdit.RemoveTrait(eye, TraitKeys.Camera), new SceneEdit.SetProperty(Ball, TraitKeys.Shape, "radius", new PropertyValue.Real(2)), Cosmetic })
            Assert.Equal(EditStatus.NotEditable, session.Edit(edit, session.Revision).Status);
    }

    [Fact]
    public void Accepted_reset_returns_to_time_zero_and_applies_edit()
    {
        var session = Create(RunState.Paused);
        Assert.Equal(EditStatus.Applied, session.Edit(Physical, session.Revision, allowReset: true).Status);
        Assert.Equal((RunState.Stopped, 0.0), (session.State, session.Time));
        Assert.Equal(Vector3D.UnitZ, session.Scene.Nodes[Ball].Pose.Position);
    }

    [Fact]
    public void Invalid_edit_does_not_reset()
    {
        var session = Create(RunState.Paused);
        var outcome = session.Edit(new SceneEdit.SetScale(Ball, Vector3D.Zero), session.Revision, allowReset: true);
        Assert.Equal(EditStatus.Invalid, outcome.Status);
        Assert.NotNull(outcome.Error);
        Assert.Equal((RunState.Paused, 1L), (session.State, session.Step));
    }

    [Fact]
    public void Stale_revision_is_rejected()
    {
        var session = Create(RunState.Stopped);
        var revision = session.Revision;
        session.Edit(Cosmetic, revision);
        Assert.Equal(EditStatus.Stale, session.Edit(Cosmetic, revision).Status);
    }

    [Fact]
    public void Single_step_pauses_and_reset_keeps_cosmetic_edits()
    {
        var session = Create(RunState.Stopped);
        Assert.Null(session.StepOnce());
        Assert.Equal((RunState.Paused, 1L), (session.State, session.Step));
        session.Edit(Cosmetic, session.Revision);
        session.Reset();
        Assert.Equal((RunState.Stopped, "別名"), (session.State, session.Scene.Nodes[Ball].Name));

        session.Play();
        Assert.Null(session.StepOnce());
        Assert.Equal((RunState.Running, 0L), (session.State, session.Step));
    }

    /// <summary>1ステップ 0.1 秒で、haltAt ステップ目に止まる物理。</summary>
    private sealed class FakeWorld(long haltAt) : IWorld
    {
        private long steps;
        public bool Disposed;
        public double TimeStep => 0.1;
        public LocalizedText? Halt => steps >= haltAt ? new("停止", "Stopped") : null;
        public void Step() => steps++;
        public WorldView Look() => new(ImmutableDictionary<Guid, Pose>.Empty.Add(Ball, new(new(steps, 0, 0), QuaternionD.Identity)), ImmutableDictionary<Guid, BodyReport>.Empty, new(0, 0, 0, 0, 0, 0, 0));
        public void Dispose() => Disposed = true;
    }

    [Fact]
    public void World_moves_objects_until_it_halts_and_reset_restores_the_scene()
    {
        FakeWorld? world = null;
        var session = new SimulationSession(Create(RunState.Stopped).Scene, _ => world = new(3));
        Assert.Null(session.Look());
        Assert.Null(session.Play());
        for (var i = 0; i < 5; i++)
            session.Tick();
        Assert.Equal((RunState.Paused, 3L), (session.State, session.Step));
        Assert.Equal(0.3, session.Time, 1e-12);
        Assert.Equal(3, session.Look()!.Place(session.Scene).WorldPose(Ball).Position.X);
        Assert.Equal(0, session.Scene.WorldPose(Ball).Position.X);
        Assert.Equal("Stopped", session.Play()!.Message.En);
        Assert.Equal(RunState.Paused, session.State);

        session.Reset();
        Assert.True(world!.Disposed);
        Assert.Equal((RunState.Stopped, 0L, SimulationSession.IdleTimeStep), (session.State, session.Step, session.TimeStep));
        Assert.Null(session.Look());
        Assert.Null(session.Halt);
    }

    /// <summary>関節のモーターは、実行中でも一時停止中でも、時刻0に戻さずに変えられる。つなぎ方と範囲は変えられない。</summary>
    [Fact]
    public void Motor_of_a_joint_can_change_without_reset()
    {
        var id = Guid.NewGuid();
        var session = new SimulationSession(SceneEditor.Apply(Scene.Create(), new SceneEdit.AddObject(id, "関節", null, [TraitKeys.Joint])).Scene);
        session.Play();
        session.Tick();
        EditStatus Set(string key, PropertyValue value) => session.Edit(new SceneEdit.SetProperty(id, TraitKeys.Joint, key, value), session.Revision).Status;
        Assert.Equal(EditStatus.Applied, Set("turnMotor", new PropertyValue.Text("place")));
        Assert.Equal(EditStatus.Applied, Set("angle", new PropertyValue.Real(1)));
        Assert.Equal(EditStatus.NotEditable, Set("kind", new PropertyValue.Text("ball")));
        Assert.Equal(EditStatus.NotEditable, Set("high", new PropertyValue.Real(1)));
        session.Pause();
        Assert.Equal(EditStatus.Applied, Set("torque", new PropertyValue.Real(5)));
        Assert.Equal(1, session.Step);
    }

    /// <summary>操作は範囲に収め、時刻0に戻すと無くなる。操作に従う関節があるシーンだけを、操作できるとみなす。</summary>
    [Fact]
    public void Controls_are_clamped_and_cleared_by_reset()
    {
        var id = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.AddObject(id, "関節", null, [TraitKeys.Joint])).Scene;
        Assert.False(Controls.Fits(scene));
        Assert.True(Controls.Fits(SceneEditor.Apply(scene, new SceneEdit.SetProperty(id, TraitKeys.Joint, "control", new PropertyValue.Text("signed"))).Scene));
        var session = new SimulationSession(scene);
        session.Play();
        session.Operate(new(3, -2, 5));
        Assert.Equal(new Controls(1, -1, 1), session.Controls);
        session.Reset();
        Assert.Equal(default, session.Controls);
    }

    [Fact]
    public void Scene_that_cannot_move_is_refused_and_stays_editable()
    {
        var error = new ValidationError(Ball, null, new("重なっています", "Overlapping"));
        var session = new SimulationSession(Create(RunState.Stopped).Scene, _ => throw new WorldException(error));
        Assert.Equal(error, session.Play());
        Assert.Equal(error, session.StepOnce());
        Assert.Equal((RunState.Stopped, 0L), (session.State, session.Step));
        Assert.Equal(EditStatus.Applied, session.Edit(Physical, session.Revision).Status);
    }

    /// <summary>操作は選んだグループだけに効き、グループに入っていない関節はいつも従う。</summary>
    [Fact]
    public void Controls_reach_only_the_chosen_group()
    {
        var (first, second) = (Guid.NewGuid(), Guid.NewGuid());
        var controls = new Controls(1, -1, 1, first);
        Assert.Equal(controls, controls.For(first));
        Assert.Equal(default, controls.For(second));
        Assert.Equal(controls, controls.For(null));
        Assert.Equal(new Controls(1, 0, 0), new Controls(1, 0, 0).For(second));
    }
}
