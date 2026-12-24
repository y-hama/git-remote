using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

public sealed class PolicyTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private static Scene Quadruped()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "m2-quadruped.uniphys.json"), out _);
    }

    private const string Code = """
        static void Setup(Setup s) => s.Angle("左前の股", reach: 0.3f, most: 45);
        static void Image(Pixels p, ref Features f) => f.Add(p.R(0, 0));
        static void Observe(Unit u, ref Observation o) => o.Add(u.Joint("左前の股").Angle, u.Camera("頭のカメラ", 0));
        static float Reward(Unit u) => 0;
        static bool Done(Unit u) => true;
        """;

    [Fact]
    public async Task 学習結果を保存して読み込み_普段のシーンを動かす()
    {
        var file = Path.GetTempFileName();
        try
        {
            var setup = new LearningSetup(Quadruped(), Code, new(4, ImageSize: 4));
            LearnedPolicy saved;
            using (var run = new LearningRun(devices, setup, _ => null, () => { }))
            {
                while (run.Result is null)
                {
                    Assert.Equal("", run.Progress.Error);
                    await Task.Delay(50);
                }
                saved = run.Result;
            }
            saved.Save(file);
            var loaded = LearnedPolicy.Load(file);
            Assert.Equal(saved.Weights, loaded.Weights);
            Assert.Equal(Code, loaded.Setup.Code);

            var moves = 0;
            using var acting = new PolicyRun(devices, loaded, Quadruped(), _ => null, () => Interlocked.Increment(ref moves));
            // 打ち切りの条件があっても、初めに戻さずに動かし続ける。
            while (Volatile.Read(ref moves) < 5)
            {
                Assert.Equal("", acting.Error);
                await Task.Delay(20);
            }
            Assert.NotNull(acting.Placed);
            Assert.Throws<UserCodeException>(() => new PolicyRun(devices, loaded, Scene.Create(SceneScale.Normal), _ => null, () => { }).Dispose());
        }
        finally
        {
            File.Delete(file);
        }
    }
}
