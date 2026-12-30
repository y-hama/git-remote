using UniPhys.Contracts;
using UniPhys.Core;

namespace UniPhys.Api.Tests;

/// <summary>シーンを作る時の置き方と、まとめて扱う操作。</summary>
public sealed class EditorTests : IDisposable
{
    private readonly Backend backend = new();

    public void Dispose() => backend.Dispose();

    private async Task<NodeData> Place(string name, Vec3? at = null, double? scale = null)
    {
        var id = Guid.NewGuid().ToString();
        List<EditItem> edits = [new() { AddNode = new() { Id = id, Name = name, Traits = { "shape" }, Place = true, At = at } }];
        edits.Add(new() { SetProperty = new() { Id = id, Trait = "shape", Property = "kind", Value = new() { Text = "box" } } });
        if (scale is { } factor)
            edits.Add(new() { SetTransform = new() { Id = id, Scale = new() { X = factor, Y = factor, Z = factor } } });
        Assert.Equal(Status.Applied, (await backend.Edit(false, [.. edits])).Status);
        return await Node(id);
    }

    private async Task<NodeData> Node(string id) => (await backend.Scene.GetSceneAsync(new())).Nodes.Single(n => n.Id == id);

    [Fact]
    public async Task Added_shapes_rest_on_the_floor_and_go_where_they_are_pointed_without_overlapping()
    {
        var first = await Place("台");
        Assert.Equal(0.5, first.Position.Z, 6);

        // 台の上の面を指して加えると、台の上に乗る。
        var top = await Place("積み木", new() { Z = 1 });
        Assert.Equal((0, 0, 1.5), (top.Position.X, top.Position.Y, Math.Round(top.Position.Z, 6)));

        // 何も無い床を指せば、そこに置く。
        var beside = await Place("離れた物", new() { X = 5, Y = 2 });
        Assert.Equal((5, 2, 0.5), (beside.Position.X, beside.Position.Y, Math.Round(beside.Position.Z, 6)));

        // 指した所が別の物と重なる時は、同じ高さの近くの空いた所に置く。
        var near = await Place("近くの物", new() { X = 5.4, Y = 2 });
        Assert.Equal(0.5, near.Position.Z, 6);
        Assert.True(Math.Abs(near.Position.X - 5) >= 1 - 0.011 || Math.Abs(near.Position.Y - 2) >= 1 - 0.011);
        Assert.True(Math.Abs(near.Position.X - 5.4) < 1.5 && Math.Abs(near.Position.Y - 2) < 1.5);
    }

    [Fact]
    public async Task Copies_are_placed_beside_the_originals_keeping_their_arrangement()
    {
        var a = await Place("a");
        var b = await Place("b");
        var (copyA, copyB) = (Guid.NewGuid().ToString(), Guid.NewGuid().ToString());
        Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { Duplicate = new() { Ids = { a.Id, b.Id }, Copies = { copyA, copyB } } })).Status);
        var (c, d) = (await Node(copyA), await Node(copyB));
        Assert.True(c.Position.X > b.Position.X + 0.99);
        Assert.Equal(b.Position.X - a.Position.X, d.Position.X - c.Position.X, 6);
        Assert.Equal((a.Position.Y, a.Position.Z), (c.Position.Y, c.Position.Z));
    }

    [Fact]
    public async Task Size_is_given_in_metres_and_sets_the_scale()
    {
        var box = await Place("板");
        Assert.Equal((1, 1, 1), (Math.Round(box.Size.X, 6), Math.Round(box.Size.Y, 6), Math.Round(box.Size.Z, 6)));
        Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { SetTransform = new() { Id = box.Id, Size = new() { X = 1.2, Y = 0.6, Z = 0.05 } } })).Status);
        var after = await Node(box.Id);
        Assert.Equal((1.2, 0.6, 0.05), (Math.Round(after.Size.X, 6), Math.Round(after.Size.Y, 6), Math.Round(after.Size.Z, 6)));
        Assert.Equal(Status.Invalid, (await backend.Edit(false, new EditItem { SetTransform = new() { Id = box.Id, Size = new() { X = 0, Y = 1, Z = 1 } } })).Status);
    }

    [Fact]
    public async Task Resizing_keeps_an_object_on_what_it_rests_on()
    {
        var box = await Place("柱");
        Assert.Equal(0.5, box.Position.Z, 6);
        await backend.Edit(false, new EditItem { SetTransform = new() { Id = box.Id, Size = new() { X = 0.2, Y = 0.2, Z = 2.4 } } });
        Assert.Equal(1.2, (await Node(box.Id)).Position.Z, 6);
        await backend.Edit(false, new EditItem { SetTransform = new() { Id = box.Id, Position = new() { X = 0, Y = 0, Z = 5 } } });
        await backend.Edit(false, new EditItem { SetTransform = new() { Id = box.Id, Scale = new() { X = 1, Y = 1, Z = 1 } } });
        Assert.Equal(5, (await Node(box.Id)).Position.Z, 6);
    }

    [Fact]
    public async Task Selection_is_repeated_on_a_grid()
    {
        var box = await Place("脚");
        await backend.Edit(false, new EditItem { SetTransform = new() { Id = box.Id, Size = new() { X = 0.1, Y = 0.1, Z = 0.7 } } });
        var before = (await backend.Scene.GetSceneAsync(new())).Nodes.Count;
        var result = await backend.Edit(false, new EditItem { Repeat = new() { Ids = { box.Id }, CountX = 2, CountY = 2, Pitch = new() { X = 1.1, Y = 0.6 } } });
        Assert.Equal(Status.Applied, result.Status);
        var nodes = (await backend.Scene.GetSceneAsync(new())).Nodes;
        Assert.Equal(before + 3, nodes.Count);
        var at = nodes.Skip(before - 1).Select(n => (Math.Round(n.Position.X - box.Position.X, 6), Math.Round(n.Position.Y - box.Position.Y, 6))).Order().ToList();
        Assert.Equal([(0, 0), (0, 0.6), (1.1, 0), (1.1, 0.6)], at);
        // 間隔を指定しない向きは、すき間なく積む。
        await backend.Edit(false, new EditItem { Repeat = new() { Ids = { box.Id }, CountZ = 2 } });
        Assert.Contains((await backend.Scene.GetSceneAsync(new())).Nodes, n => Math.Abs(n.Position.Z - 1.05) < 1e-6);
        Assert.Equal(Status.Invalid, (await backend.Edit(false, new EditItem { Repeat = new() { Ids = { box.Id }, CountX = 2000 } })).Status);
    }

    [Fact]
    public async Task Code_written_for_a_body_can_be_learned_as_it_is()
    {
        var body = await Place("胴");
        await backend.Edit(false, new EditItem { SetTransform = new() { Id = body.Id, Size = new() { X = 0.6, Y = 0.3, Z = 0.1 } } });
        await backend.Edit(false, new EditItem { SetTransform = new() { Id = body.Id, Position = new() { Z = 0.4 } } });
        var leg = await Place("脚", new() { X = 3 });
        await backend.Edit(false, new EditItem { SetTransform = new() { Id = leg.Id, Size = new() { X = 0.06, Y = 0.06, Z = 0.34 } } });
        await backend.Edit(false, new EditItem { SetTransform = new() { Id = leg.Id, Position = new() { X = 0.2, Z = 0.17 } } });
        foreach (var id in new[] { body.Id, leg.Id })
            Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { AddTrait = new() { Id = id, Trait = "dynamics" } })).Status);
        var scene = await backend.Scene.GetSceneAsync(new());
        var joined = await backend.Scene.ConnectAsync(new() { Ids = { body.Id, leg.Id }, Kind = "hinge", Name = "関節", BaseRevision = scene.Revision });
        Assert.Equal(Status.Applied, joined.Result.Status);
        await backend.Learning.ActAsync(new() { Action = LearningAction.LearningOpen });

        Assert.Equal(Status.Applied, (await backend.Learning.DraftAsync(new() { Goal = 0 })).Status);
        var code = (await backend.Learning.GetAsync(new())).Code;
        Assert.Contains("actions.Angle(", code);
        // 1行目は学習結果の名前になるので、体と目的が分かる。
        Assert.StartsWith("// ", code);
        Assert.Contains("が前へ進む", code.Split('\n')[0]);
        var check = await backend.Learning.ActAsync(new() { Action = LearningAction.LearningCheck });
        Assert.True(check.Result.Status == Status.Applied, check.Result.Message?.Ja);
        // 書いたコードがある時は、確かめてから置き換える。
        Assert.Equal(Status.ResetRequired, (await backend.Learning.DraftAsync(new() { Goal = 1 })).Status);
        Assert.Equal(Status.Applied, (await backend.Learning.DraftAsync(new() { Goal = 1, Replace = true })).Status);
        check = await backend.Learning.ActAsync(new() { Action = LearningAction.LearningCheck });
        Assert.True(check.Result.Status == Status.Applied, check.Result.Message?.Ja);
    }

    [Fact]
    public async Task A_leg_at_the_corner_of_a_body_gets_a_level_hinge()
    {
        var body = await Place("胴");
        var leg = await Place("脚", new() { X = 3 });
        foreach (var (id, size, at) in new[] { (body.Id, (0.6, 0.3, 0.1), (0.0, 0.0, 0.4)), (leg.Id, (0.06, 0.06, 0.34), (0.25, 0.12, 0.18)) })
        {
            await backend.Edit(false, new EditItem { SetTransform = new() { Id = id, Size = new() { X = size.Item1, Y = size.Item2, Z = size.Item3 } } });
            await backend.Edit(false, new EditItem { SetTransform = new() { Id = id, Position = new() { X = at.Item1, Y = at.Item2, Z = at.Item3 } } });
            await backend.Edit(false, new EditItem { AddTrait = new() { Id = id, Trait = "dynamics" } });
        }
        var scene = await backend.Scene.GetSceneAsync(new());
        var made = await backend.Scene.ConnectAsync(new() { Ids = { body.Id, leg.Id }, Kind = "hinge", Name = "関節", BaseRevision = scene.Revision });
        var joint = await Node(made.Joints.Single());
        // 軸(関節の Z)は、脚の伸びる向きに垂直な、左右の向き。
        var turn = QuaternionD.FromEuler(new(joint.Euler.X, joint.Euler.Y, joint.Euler.Z));
        var axis = turn.Rotate(Vector3D.UnitZ);
        Assert.Equal((0, 1, 0), (Math.Round(axis.X, 6), Math.Round(Math.Abs(axis.Y), 6), Math.Round(axis.Z, 6)));
    }
}
