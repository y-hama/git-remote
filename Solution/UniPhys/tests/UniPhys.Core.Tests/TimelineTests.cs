using System.Collections.Immutable;

namespace UniPhys.Core.Tests;

/// <summary>現れる時刻と消える時刻、過去の時刻を見る、世界線、光の遅れ。</summary>
public class TimelineTests
{
    private static readonly Guid Ball = Guid.NewGuid();

    private static Scene Start(params (string Key, PropertyValue Value)[] time)
    {
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.AddObject(Ball, "球", null, [TraitKeys.Shape, TraitKeys.Lifetime])).Scene;
        foreach (var (key, value) in time)
            scene = SceneEditor.Apply(scene, new SceneEdit.SetProperty(Ball, TraitKeys.Lifetime, key, value)).Scene;
        return scene;
    }

    /// <summary>x の向きに 1 m/s で動く球の、時刻 t の状態。</summary>
    private static WorldView At(double t) => new(ImmutableDictionary<Guid, Pose>.Empty.Add(Ball, new(new(t, 0, 0), QuaternionD.Identity)),
        ImmutableDictionary<Guid, BodyReport>.Empty.Add(Ball, new(Vector3D.UnitX, Vector3D.Zero, 1, 0.5, 0)), new(0.5, 0, 0, 0, 0, 0, 0));

    private static History Recorded(double end, double step)
    {
        var history = new History();
        for (var i = 0; i * step <= end + 1e-9; i++)
            history.Add(i * step, At(i * step));
        return history;
    }

    private static bool Drawn(Scene scene) => ((SceneObject)scene.Nodes[Ball]).Trait(TraitKeys.Shape) is not null;

    [Fact]
    public void An_object_is_drawn_only_while_it_exists()
    {
        var scene = Start(("appear", new PropertyValue.Real(1)), ("end", new PropertyValue.Text("at")), ("disappear", new PropertyValue.Real(2)));
        Assert.False(Drawn(Spacetime.Present(scene, 0.5)));
        Assert.True(Drawn(Spacetime.Present(scene, 1.5)));
        Assert.False(Drawn(Spacetime.Present(scene, 2)));
    }

    [Fact]
    public void Disappearing_before_appearing_is_an_error()
    {
        var error = Assert.ThrowsAny<Exception>(() => Start(("appear", new PropertyValue.Real(3)), ("end", new PropertyValue.Text("at")), ("disappear", new PropertyValue.Real(2))));
        Assert.Contains("after the time it appears", error.Message);
    }

    [Fact]
    public void Past_states_are_kept_from_time_zero_even_when_thinned()
    {
        var history = Recorded(50, 0.01);
        Assert.InRange(history.Count, 100, 1201);
        Assert.Equal((0, 50), (history.First, Math.Round(history.Last, 6)));
        Assert.Equal(12.345, history.At(12.345)!.Poses[Ball].Position.X, 6);
    }

    [Fact]
    public void Slow_light_shows_where_the_object_was()
    {
        var scene = Start();
        var history = Recorded(4, 0.05);
        var slow = scene with { View = scene.View with { LightSpeed = 2 } };
        var shown = At(4).Place(slow);
        var past = Spacetime.Delayed(shown, slow, history, 4, new(4, -2, 0)).Nodes[Ball].Past;
        // 2 m 離れた目には、約1秒前の光が届く。その時刻を含む区間は、当時の位置と速度を表す。
        var passage = past.Single(p => p.Since <= 1 && p.Until > 1);
        Assert.Equal(3, passage.Pose.Position.X - passage.Velocity.X * 1, 6);
        Assert.Equal(1, passage.Velocity.X, 6);
    }

    /// <summary>光が再生の開始より前に出るほど遠くても、初めからある物は見える。後から現れた物は、光が届くまで見えない。</summary>
    [Theory]
    [InlineData(0, true)]
    [InlineData(1, false)]
    public void An_object_there_from_the_start_is_seen_even_by_light_sent_before_it(double appear, bool seen)
    {
        var scene = Start(("appear", new PropertyValue.Real(appear)));
        var slow = scene with { View = scene.View with { LightSpeed = 2 } };
        var shown = Spacetime.Delayed(At(4).Place(slow), slow, Recorded(4, 0.05), 4, new(4, -20, 0));
        // 20 m 先の光は、約 10 秒前に出たもの。
        Assert.Equal(seen, shown.Nodes[Ball].Past.Any(q => q.Since <= 10 && q.Until > 10));
    }

    [Fact]
    public void The_world_line_and_other_times_are_added_for_the_selected_object()
    {
        var scene = Start();
        var history = Recorded(2, 0.05);
        var surfaces = ImmutableDictionary<Guid, Surface>.Empty;
        var shown = Spacetime.WithTrail(At(2).Place(scene), scene, history, Ball, 2, 0.01, ref surfaces);
        var added = shown.Nodes.Values.OfType<SceneObject>().Where(n => n.Id != Ball).ToArray();
        Assert.Contains(added, n => n.Trait(TraitKeys.Shape)!.Text("kind") == "cylinder");
        Assert.Contains(added, n => n.Trait(TraitKeys.Appearance)?.Text("material") == "veil");
        Assert.All(added, n => Assert.Contains(n.Id, shown.Roots));
    }
}
