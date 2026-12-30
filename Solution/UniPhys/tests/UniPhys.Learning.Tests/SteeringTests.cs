namespace UniPhys.Learning.Tests;

public sealed class SteeringTests
{
    private static CommandBoard Board(params CommandSpec[] specs)
    {
        var board = new CommandBoard();
        board.Offer(specs.Select(s => ("", s)));
        return board;
    }

    [Fact]
    public void 場所の指示は矢印で動き_体から離れすぎず_高さは学んだ範囲に収まる()
    {
        var board = Board(new CommandSpec("goal", CommandKind.Point, (-1, -1, 0.6f), (1, 1, 1.8f)));
        board.Hold("", new(1, 0, 0, false), MathF.PI / 2);
        Assert.Equal(1.2f, board.States[0].Value.Z, 3);
        board.Steer("", (0, 0, 1.2f), 0.5f);
        Assert.Equal(0.5f, board.States[0].Value.Y, 3);
        board.Steer("", (0, 0, 1.2f), 5);
        Assert.Equal(1, MathF.Sqrt(board.States[0].Value.X * board.States[0].Value.X + board.States[0].Value.Y * board.States[0].Value.Y), 3);
        board.Hold("", new(0, 0, 1, false), 0);
        for (var i = 0; i < 100; i++)
            board.Steer("", (0, 1, board.States[0].Value.Z), 0.1f);
        Assert.Equal(1.8f, board.States[0].Value.Z, 3);
        board.Hold("", new(0, 0, 0, true), 0);
        board.Steer("", (0.3f, 0.2f, 1.5f), 0.02f);
        Assert.Equal((0.3f, 0.2f, 1.5f), board.States[0].Value);
    }

    [Fact]
    public void 場所の指示は置いた場所を基準にし_体ごとに別で_置き直すと付いていく()
    {
        var spec = new CommandSpec("goal", CommandKind.Point, (-1, -1, 0.6f), (1, 1, 1.8f));
        var board = new CommandBoard();
        board.Offer([new("a", spec, null, (3, 2), (0, 0)), new OfferedCommand("b", spec, null, (-4, 0), (0, 0))]);
        Assert.Equal((3, 2, 1.2f), board.States[0].Value);
        Assert.Equal((-4, 0, 1.2f), board.States[1].Value);
        Assert.True(board.Give("a", "goal", 3.5f, 2, 1));
        board.Offer([new("a", spec, null, (10, 0), (0, 0)), new OfferedCommand("b", spec, null, (-4, 0), (0, 0))]);
        Assert.Equal((10.5f, 0, 1), board.States[0].Value);
    }

    [Fact]
    public void 速さと向きの指示は_前を押している間だけ進み_左右で向きが回る()
    {
        var board = Board(new CommandSpec("v", CommandKind.Value, (0, 0, 0), (1, 0, 0)), new CommandSpec("h", CommandKind.Direction, (-MathF.PI, 0, 0), (MathF.PI, 0, 0)));
        board.Hold("", new(1, 1, 0, false), 0);
        board.Steer("", default, 1);
        Assert.Equal(1, board.States[0].Value.X);
        Assert.Equal(MathF.PI / 2, board.States[1].Value.X, 3);
        board.Hold("", default, 0);
        board.Steer("", default, 1);
        Assert.Equal(0, board.States[0].Value.X);
        Assert.Equal(MathF.PI / 2, board.States[1].Value.X, 3);
    }
}
