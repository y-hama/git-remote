using System.Collections.Immutable;

namespace UniPhys.Core.Tests;

/// <summary>細かさごとの速さと誤差の測り方。誤差が分かっている計算で確かめる。</summary>
public sealed class DetailStudyTests
{
    private static readonly Guid body = Guid.NewGuid();

    /// <summary>位置が (1 + 格子の幅の2乗) に比例してずれる、等速の物体。刻みは格子の幅に比例する。</summary>
    private sealed class Moving(int level, bool grid) : IWorld
    {
        private int steps;
        private double Error => Detail.Width(level) * Detail.Width(level) * 0.01;
        public double TimeStep => 0.001 * Detail.Width(level);
        public LocalizedText? Halt => null;
        public IReadOnlyList<GridUse> Grids => grid ? [new(new("格子", "Grid"), 1000, 0.01 * Detail.Width(level))] : [];
        public void Step()
        {
            steps++;
            Thread.Sleep(1);
        }
        public WorldView Look()
        {
            var x = (1 + Error) * steps * TimeStep;
            return new(ImmutableDictionary<Guid, Pose>.Empty.Add(body, new(new(x, 0, 0), QuaternionD.Identity)), ImmutableDictionary<Guid, BodyReport>.Empty,
                new(1 + Error, 0, 0, 0, 0, 0, 0));
        }
        public void Dispose()
        {
        }
    }

    [Fact]
    public void Levels_are_compared_with_the_finest_at_the_same_simulation_time()
    {
        var measures = DetailStudy.Run(level => new Moving(level, true), () => { }, 2, 0.05).ToArray();

        Assert.Equal([2, 1, 0, -1, -2], measures.Select(m => m.Level));
        Assert.All(measures, m => Assert.Null(m.Failure));
        Assert.Null(measures[0].Difference);
        var end = measures[0].Reached;
        foreach (var m in measures.Skip(1))
        {
            // 時刻 t の位置の差は (誤差の差) × t。
            var expected = (Detail.Width(m.Level) * Detail.Width(m.Level) - 0.5 * 0.5) * 0.01;
            Assert.Equal(expected * end, m.Difference!.Position, 1e-9);
            Assert.Equal(expected / (1 + 0.0025), m.Difference.Energy!.Value, 1e-9);
            Assert.True(m.Reached >= end * (1 - 1e-9));
        }
    }

    [Fact]
    public void A_world_without_grids_is_measured_once() =>
        Assert.Single(DetailStudy.Run(level => new Moving(level, false), () => { }, 2, 0.05));

    [Fact]
    public void A_level_that_cannot_be_computed_is_reported_and_the_others_are_measured()
    {
        var measures = DetailStudy.Run(level => level == 1 ? throw new WorldException(new(null, null, new("多すぎる", "too many"))) : new Moving(level, true), () => { }, 1, 0.02).ToArray();

        Assert.Equal("too many", measures[0].Failure!.Value.En);
        Assert.Null(measures[1].Difference);
        Assert.NotNull(measures[2].Difference);
        Assert.Equal(0, DetailStudy.Recommend(measures, 0));
        Assert.Null(DetailStudy.Recommend(measures, 1e9));
    }
}
