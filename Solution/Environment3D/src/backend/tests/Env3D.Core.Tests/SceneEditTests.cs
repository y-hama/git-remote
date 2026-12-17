using System.Text.Json;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Core.Tests;

public class SceneEditTests
{
    private static string Json(SceneDocument s) => SceneSerializer.Serialize(s);

    private static SceneDocument Initial()
    {
        var s = new SceneDocument();
        for (int i = 1; i <= 5; i++)
        {
            var e = new EntityDocument { Id = new EntityId(i), Name = $"e{i}", Parent = i > 3 ? new EntityId(1) : null };
            e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box" });
            s.Entities.Add(e);
        }
        return s;
    }

    /// <summary>今のシーンに適用できる編集をでたらめに作る (失敗する編集も混ぜる)。</summary>
    private static SceneEdit RandomEdit(SceneDocument s, Random rng, ref long nextId)
    {
        EntityId Pick() => s.Entities.Count == 0 ? new EntityId(999) : s.Entities[rng.Next(s.Entities.Count)].Id;
        Vec3d V() => new(rng.NextDouble() * 10 - 5, rng.NextDouble() * 10 - 5, rng.NextDouble() * 10 - 5);
        switch (rng.Next(8))
        {
            case 0:
                var e = new EntityDocument { Id = new EntityId(nextId++), Name = "new", Parent = rng.Next(2) == 0 && s.Entities.Count > 0 ? Pick() : null };
                return new AddEntityEdit(e, rng.Next(2) == 0 ? rng.Next(s.Entities.Count + 1) : null);
            case 1: return new RemoveEntityEdit(Pick());
            case 2:
                return new SetTransformEdit(Pick(), new Transform(V(), Quatd.FromAxisAngle(V().Normalized(), rng.NextDouble() * 6), new Vec3d(1 + rng.NextDouble(), 1, 2)));
            case 3:
                return new SetComponentEdit(Pick(), rng.Next(2) == 0 ? CommonComponents.Shape : "Custom",
                    rng.Next(3) == 0 ? null : JsonSerializer.SerializeToElement(new { v = rng.Next() }));
            case 4: return new ReparentEdit(Pick(), rng.Next(3) == 0 ? null : Pick(), keepWorld: rng.Next(2) == 0);
            case 5: return new RenameEdit(Pick(), $"n{rng.Next(100)}");
            case 6: return new SetVisibleEdit(Pick(), rng.Next(2) == 0);
            default:
                return new GroupEdit([new RenameEdit(Pick(), "g"), new SetVisibleEdit(Pick(), false), new RemoveEntityEdit(Pick())]);
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    public void V03_3_RandomEdits_RevertAll_RestoresOriginal_AndRedoRestoresFinal(int seed)
    {
        var rng = new Random(seed);
        var scene = Initial();
        var original = Json(scene);
        var hist = new EditHistory();
        long nextId = 100;
        int applied = 0;
        for (int i = 0; i < 300; i++)
        {
            var before = Json(scene);
            var edit = RandomEdit(scene, rng, ref nextId);
            try { hist.Do(scene, edit); applied++; }
            catch (SceneEditException) { Assert.Equal(before, Json(scene)); }   // 失敗した編集はシーンを変えない
        }
        Assert.True(applied > 80, $"適用できた編集が少なすぎる: {applied}");
        var final = Json(scene);
        while (hist.Undo(scene)) { }
        Assert.Equal(original, Json(scene));
        Assert.False(hist.Dirty);
        while (hist.Redo(scene)) { }
        Assert.Equal(final, Json(scene));
    }

    [Fact]
    public void Reparent_KeepWorld_PreservesWorldTransform_AndRejectsCycle()
    {
        var s = Initial();
        var hist = new EditHistory();
        hist.Do(s, new SetTransformEdit(new EntityId(1), new Transform(new Vec3d(1, 2, 3), Quatd.FromAxisAngle(new Vec3d(0, 1, 0), 0.7), new Vec3d(2, 2, 2))));
        hist.Do(s, new SetTransformEdit(new EntityId(2), new Transform(new Vec3d(-4, 0, 1), Quatd.FromAxisAngle(new Vec3d(1, 0, 0), 0.3), new Vec3d(1, 1, 1))));
        var e2 = s.Find(new EntityId(2))!;
        var before = SceneGraph.WorldTransform(s, e2);
        hist.Do(s, new ReparentEdit(e2.Id, new EntityId(1)));
        var after = SceneGraph.WorldTransform(s, e2);
        Assert.True((after.Position - before.Position).Length < 1e-12);
        Assert.True(Math.Abs(Math.Abs(after.Rotation.X * before.Rotation.X + after.Rotation.Y * before.Rotation.Y + after.Rotation.Z * before.Rotation.Z + after.Rotation.W * before.Rotation.W) - 1) < 1e-12);
        // 1 の子 4 を 1 の親にはできない
        Assert.Throws<SceneEditException>(() => hist.Do(s, new ReparentEdit(new EntityId(1), new EntityId(4))));
        Assert.Throws<SceneEditException>(() => hist.Do(s, new ReparentEdit(new EntityId(1), new EntityId(1))));
    }

    [Fact]
    public void RemoveParent_RemovesSubtree_AndUndoRestoresOrder()
    {
        var s = Initial();
        var orig = Json(s);
        var hist = new EditHistory();
        hist.Do(s, new RemoveEntityEdit(new EntityId(1)));
        Assert.Equal([2, 3], s.Entities.Select(e => (int)e.Id.Value));
        hist.Undo(s);
        Assert.Equal(orig, Json(s));
    }

    [Fact]
    public void Group_FailsAtomically()
    {
        var s = Initial();
        var orig = Json(s);
        var g = new GroupEdit([new RenameEdit(new EntityId(1), "x"), new RemoveEntityEdit(new EntityId(2)), new RenameEdit(new EntityId(42), "y")]);
        Assert.Throws<SceneEditException>(() => new EditHistory().Do(s, g));
        Assert.Equal(orig, Json(s));
    }

    [Fact]
    public void History_Capacity_RedoCleared_AndDirtyTracking()
    {
        var s = Initial();
        var hist = new EditHistory(capacity: 3);
        for (int i = 0; i < 5; i++) hist.Do(s, new RenameEdit(new EntityId(1), $"n{i}"));
        Assert.Equal(3, hist.UndoCount);
        while (hist.Undo(s)) { }
        Assert.Equal("n1", s.Find(new EntityId(1))!.Name);   // 古い 2 件は戻せない
        Assert.True(hist.Dirty);

        hist.Clear();
        hist.Do(s, new RenameEdit(new EntityId(1), "a"));
        hist.MarkSaved();
        Assert.False(hist.Dirty);
        hist.Undo(s);
        Assert.True(hist.Dirty);
        hist.Redo(s);
        Assert.False(hist.Dirty);
        hist.Undo(s);
        hist.Do(s, new RenameEdit(new EntityId(1), "b"));   // 保存時点はやり直し側だったので消える
        Assert.False(hist.CanRedo);
        Assert.True(hist.Dirty);
        hist.Undo(s);
        Assert.True(hist.Dirty);
    }

    [Fact]
    public void SetTransform_RejectsNaNAndZeroScale()
    {
        var s = Initial();
        Assert.Throws<SceneEditException>(() => new SetTransformEdit(new EntityId(1), new Transform(new Vec3d(double.NaN, 0, 0), Quatd.Identity, new Vec3d(1, 1, 1))).Apply(s));
        Assert.Throws<SceneEditException>(() => new SetTransformEdit(new EntityId(1), new Transform(Vec3d.Zero, Quatd.Identity, new Vec3d(0, 1, 1))).Apply(s));
    }
}
