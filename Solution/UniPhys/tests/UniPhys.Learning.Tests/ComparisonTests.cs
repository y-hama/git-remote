using UniPhys.Learning;

namespace UniPhys.Learning.Tests;

public class ComparisonTests
{
    [Fact]
    public void 記録を書いて読み_多い時は区間の平均にまとめる()
    {
        var folder = Directory.CreateTempSubdirectory().FullName;
        try
        {
            Assert.Empty(LearningComparison.Read(folder, 10));
            for (var i = 1; i <= 6; i++)
                LearningComparison.Append(folder, new(i, i * 0.5, 0.25));
            File.AppendAllText(Path.Combine(folder, LearningComparison.History), "7,0.");

            Assert.Equal(6, LearningComparison.Read(folder, 10).Count);
            Assert.Equal([new(2, 0.75, 0.25), new(4, 1.75, 0.25), new(6, 2.75, 0.25)], LearningComparison.Read(folder, 3));
        }
        finally
        {
            Directory.Delete(folder, true);
        }
    }

    [Fact]
    public void コードの違う行だけを返し_字下げと空行は数えない()
    {
        Assert.Empty(LearningComparison.Difference("a\n  b\n", "a\n\nb"));
        Assert.Equal(["- return speed;", "+ return speed - effort;"],
            LearningComparison.Difference("x\nreturn speed;\ny", "x\nreturn speed - effort;\ny"));
    }
}
