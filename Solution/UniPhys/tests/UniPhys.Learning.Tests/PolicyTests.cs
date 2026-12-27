using System.Collections.Immutable;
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
        static void Setup(Setup s) => s.Angle("FrontLeftHip", reach: 0.3f, most: 45);
        static void Image(Pixels p, ref Features f) => f.Add(p.R(0, 0));
        static void Observe(Unit u, ref Observation o) => o.Add(u.Joint("FrontLeftHip").Angle, u.Camera("HeadCamera", 0));
        static float Reward(Unit u) => u.Body("Sphere1").Position.X;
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
            Assert.Throws<UserCodeException>(() => new PolicyRun(devices, loaded, Scene.Create(), _ => null, () => { }).Dispose());
        }
        finally
        {
            File.Delete(file);
        }
    }

    [Fact]
    public async Task 学習中に記録し_ロボットのないシーンに呼び出して動かす()
    {
        var folder = Directory.CreateTempSubdirectory().FullName;
        try
        {
            var setup = new LearningSetup(Quadruped(), Code, new(4, ImageSize: 4));
            using (var run = new LearningRun(devices, setup, _ => null, () => { }, Path.Combine(folder, "a"), recordEvery: 1))
                while (!run.Recorded || run.Progress.Rounds < 3)
                {
                    Assert.Equal("", run.Progress.Error);
                    await Task.Delay(50);
                }
            var (at, results) = Assert.Single(LearningRecords.List(folder));
            // 何回記録しても、学習結果は最新と一番よいものの2つ。ほかは一覧と、回ごとの記録。
            Assert.Equal([false, true], results.Select(r => r.Best));
            Assert.Equal(4, Directory.GetFiles(at).Length);
            var policy = LearnedPolicy.Load(Path.Combine(at, results[0].File));
            Assert.Equal(results[0].Round, policy.Round);

            // ロボットも、Reward が指す箱も無い、床だけのシーン。
            var unit = Quadruped();
            var session = new SimulationSession(unit);
            var others = unit.Roots.Where(id => unit.Nodes[id].Name is not "地面").ToImmutableArray();
            Assert.Equal(EditStatus.Applied, session.Edit(new SceneEdit.Delete(others), session.Revision).Status);
            using var accelerator = devices.CreateCpuAccelerator();
            var part = Assert.Single(Deployment.Missing(accelerator, policy, session.Scene, _ => null));
            var added = session.Edit(new SceneEdit.InsertGroup(Guid.NewGuid(), part, Vector3D.Zero), session.Revision);
            Assert.Equal(EditStatus.Applied, added.Status);
            Assert.Empty(Deployment.Missing(accelerator, policy, session.Scene, _ => null));

            var moves = 0;
            using var acting = new PolicyRun(devices, policy, session.Scene, _ => null, () => Interlocked.Increment(ref moves));
            while (Volatile.Read(ref moves) < 3)
            {
                Assert.Equal("", acting.Error);
                await Task.Delay(20);
            }
        }
        finally
        {
            Directory.Delete(folder, true);
        }
    }
}
