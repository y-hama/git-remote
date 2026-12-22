namespace UniPhys.Core.Tests;

public class SimulationSessionTests
{
    private static readonly Guid Ball = Guid.NewGuid();

    private static SimulationSession Create(RunState state)
    {
        var session = new SimulationSession(SceneEditor.Apply(Scene.Create(SceneScale.Normal),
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
        Assert.True(session.StepOnce());
        Assert.Equal((RunState.Paused, 1L), (session.State, session.Step));
        session.Edit(Cosmetic, session.Revision);
        session.Reset();
        Assert.Equal((RunState.Stopped, "別名"), (session.State, session.Scene.Nodes[Ball].Name));

        session.Play();
        Assert.False(session.StepOnce());
    }
}
