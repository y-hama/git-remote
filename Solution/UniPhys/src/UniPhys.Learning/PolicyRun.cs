using System.Diagnostics;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Learning;

/// <summary>
/// 学習結果で、普段のシーンの体を自律で動かす。シーンから1つの世界を作り、学んだ時と同じコードで観測を作って、実時間で動かす。
/// 学習はしない。報酬、打ち切り、ばらつきは使わない。
/// </summary>
public sealed class PolicyRun : IDisposable
{
    private readonly CancellationTokenSource stop = new();
    private readonly Accelerator accelerator;
    private readonly LearnedPolicy policy;
    private readonly Func<string, MeshBvh?> meshes;
    private readonly Thread thread;
    private Scene wanted;
    private volatile Scene? placed;
    private volatile string error = "";

    /// <param name="moved">動くたびに呼ぶ。</param>
    /// <exception cref="UserCodeException">コードをこのシーンで使えないか、学習結果と合わない。</exception>
    /// <exception cref="UniPhys.Physics.Continuum.BatchException">まだ扱えない物がある。</exception>
    public PolicyRun(ComputeDevices devices, LearnedPolicy policy, Scene scene, Func<string, MeshBvh?> meshes, Action moved)
    {
        (this.policy, this.meshes, wanted) = (policy, meshes, scene);
        accelerator = devices.CreateCpuAccelerator();
        Running first;
        try
        {
            first = new(this, scene);
        }
        catch
        {
            accelerator.Dispose();
            throw;
        }
        thread = new(() => Run(first, moved)) { IsBackground = true, Name = "Policy" };
        thread.Start();
    }

    /// <summary>今の姿勢に置いたシーン。まだ無いか、動かせない時は null。</summary>
    public Scene? Placed => placed;
    /// <summary>動かせない理由。</summary>
    public string Error => error;

    /// <summary>普段のシーンが変わったら呼ぶ。明かりを動かしただけなら続きから、物を変えたら初めから動かす。</summary>
    public void Update(Scene scene) => Volatile.Write(ref wanted, scene);

    public void Dispose()
    {
        stop.Cancel();
        thread.Join();
        accelerator.Dispose();
    }

    /// <summary>シーンから作った世界と、その方策。</summary>
    private sealed class Running : IDisposable
    {
        public readonly UserWorld World;
        public readonly PpoTrainer Policy;
        public readonly MemoryBuffer1D<float, ILGPU.Stride1D.Dense> Observed, States, Actions, Rewards;
        public readonly MemoryBuffer1D<int, ILGPU.Stride1D.Dense> Ends;

        public Running(PolicyRun run, Scene scene)
        {
            var (setup, accelerator) = (run.policy.Setup, run.accelerator);
            var meshes = run.meshes;
            World = new(accelerator, scene, setup.Code, setup.Properties, meshes, f => meshes(f)?.Mesh, 1, free: true);
            var settings = new PpoSettings(Seed: setup.Properties.Seed);
            Policy = new(accelerator, World, settings with { Steps = settings.Batches });
            var (weights, statistics) = Policy.Export();
            if (weights.Length != run.policy.Weights.Length || statistics.Length != run.policy.Statistics.Length)
            {
                Policy.Dispose();
                World.Dispose();
                throw new UserCodeException("学習結果が、コードの観測や行動の数と合いません");
            }
            Policy.Import((run.policy.Weights, run.policy.Statistics));
            Observed = accelerator.Allocate1D<float>(World.Observations);
            States = accelerator.Allocate1D<float>(World.States);
            Actions = accelerator.Allocate1D<float>(World.Actions);
            Rewards = accelerator.Allocate1D<float>(1);
            Ends = accelerator.Allocate1D<int>(1);
        }

        public void Dispose()
        {
            Policy.Dispose();
            World.Dispose();
            foreach (var buffer in new MemoryBuffer[] { Observed, States, Actions, Rewards, Ends })
                buffer.Dispose();
        }
    }

    private void Run(Running first, Action moved)
    {
        Running? running = first;
        var scene = Volatile.Read(ref wanted);
        var clock = Stopwatch.StartNew();
        var due = 0.0;
        try
        {
            while (!stop.IsCancellationRequested)
            {
                var next = Volatile.Read(ref wanted);
                if (!ReferenceEquals(next, scene))
                {
                    try
                    {
                        if (running is not null && SameBodies(scene, next))
                        {
                            if (!ReferenceEquals(scene.Nodes, next.Nodes))
                                running.World.Relight(next);
                        }
                        else
                        {
                            running?.Dispose();
                            running = null;
                            running = new(this, next);
                        }
                        error = "";
                    }
                    // 直せるように、止めずに理由を出して、次の変更を待つ。
                    catch (Exception e)
                    {
                        (error, placed) = (e.Message, null);
                        moved();
                    }
                    scene = next;
                }
                if (running is null)
                {
                    stop.Token.WaitHandle.WaitOne(100);
                    continue;
                }
                running.World.Observe(running.Observed.View, running.States.View);
                running.Policy.Decide(running.Observed.View, running.Actions.View, 1);
                running.World.Act(running.Actions.View, running.Rewards.View, running.Ends.View);
                accelerator.Synchronize();
                placed = Placement.Of(scene, running.World.Poses());
                moved();
                due = Math.Max(due + running.World.Time, clock.Elapsed.TotalSeconds - 0.25);
                stop.Token.WaitHandle.WaitOne(TimeSpan.FromSeconds(Math.Max(0, due - clock.Elapsed.TotalSeconds)));
            }
        }
        catch (Exception e)
        {
            (error, placed) = (e.Message, null);
            moved();
        }
        finally
        {
            running?.Dispose();
        }
    }

    /// <summary>動きに関わる物（形、力学、関節を持つ物）が、どれも変わらず、同じ位置にあるか。</summary>
    private static bool SameBodies(Scene a, Scene b)
    {
        static IEnumerable<SceneObject> Solid(Scene s) => s.InTreeOrder().OfType<SceneObject>()
            .Where(o => o.Trait(TraitKeys.Shape) is not null || o.Trait(TraitKeys.Dynamics) is not null || o.Trait(TraitKeys.Joint) is not null);
        return a.Gravity == b.Gravity && Solid(a).Select(o => (o, a.WorldPose(o.Id))).SequenceEqual(Solid(b).Select(o => (o, b.WorldPose(o.Id))));
    }
}
