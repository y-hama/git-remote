using System.Diagnostics;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Learning;

/// <summary>実際の流体の計算と、式の水の計算の比較。</summary>
/// <param name="Time">動かし始めてからの時間 [s]。</param>
/// <param name="Fluid">実際の流体の中で、体の中心が始まりの所から進んだ距離 [m]。</param>
/// <param name="Formula">式の水の中で進んだ距離 [m]。</param>
/// <param name="Apart">2つの計算の、進んだ先のずれ [m]。</param>
/// <param name="Turn">体の向きのずれ [rad]。</param>
public sealed record FluidCheck(double Time, double Fluid, double Formula, double Apart, double Turn);

/// <summary>
/// 学習結果で、普段のシーンの体を自律で動かす。シーンから1つの世界を作り、学んだ時と同じコードで観測を作って、実時間で動かす。
/// 学習はしない。報酬、打ち切り、ばらつきは使わない。
/// </summary>
public sealed class PolicyRun : IDisposable
{
    private readonly CancellationTokenSource stop = new();
    private readonly Accelerator accelerator;
    private readonly Func<Scene, IReadOnlyList<Mind>> minds;
    private readonly Func<string, MeshBvh?> meshes;
    private readonly Thread thread;
    private Scene wanted;
    private volatile Scene? placed;
    private volatile string error = "";
    private volatile FluidCheck? check;
    private volatile Measured measured = new([], 0);

    private sealed record Measured(CheckPoint[] Points, double Time);

    /// <param name="moved">動くたびに呼ぶ。</param>
    /// <exception cref="UserCodeException">コードをこのシーンで使えないか、学習結果と合わない。</exception>
    /// <exception cref="UniPhys.Physics.Continuum.BatchException">まだ扱えない物がある。</exception>
    public PolicyRun(ComputeDevices devices, LearnedPolicy policy, Scene scene, Func<string, MeshBvh?> meshes, Action moved)
        : this(devices, _ => [new(policy, null)], scene, meshes, moved) { }

    /// <summary>シーンの体が持つ、学んだ動きで動かす。</summary>
    /// <exception cref="UserCodeException">どの体も動きを持たないか、このシーンで使えない。</exception>
    public PolicyRun(ComputeDevices devices, Scene scene, Func<string, MeshBvh?> meshes, Action moved)
        : this(devices, Skills.Minds, scene, meshes, moved) => FromBodies = true;

    /// <summary>体が持つ動きで動かしている。持つ体が無くなれば、終わってよい。</summary>
    public bool FromBodies { get; }

    /// <summary>人が与える指示。体ごとに分かれる。</summary>
    public CommandBoard Commands { get; } = new();

    private PolicyRun(ComputeDevices devices, Func<Scene, IReadOnlyList<Mind>> minds, Scene scene, Func<string, MeshBvh?> meshes, Action moved)
    {
        (this.minds, this.meshes, wanted) = (minds, meshes, scene);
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
    /// <summary>流体のあるシーンで、実際の流体の計算と、式の水の計算を比べた今の値。比べていなければ null。</summary>
    public FluidCheck? Check => check;
    /// <summary>シーンの確かめ（答えのわかる量）の、今の値と、動かし始めてからの時間。</summary>
    public (IReadOnlyList<CheckPoint> Points, double Time) Checks => (measured.Points, measured.Time);

    /// <summary>普段のシーンが変わったら呼ぶ。明かりを動かしただけなら続きから、物を変えたら初めから動かす。</summary>
    public void Update(Scene scene) => Volatile.Write(ref wanted, scene);

    public void Dispose()
    {
        stop.Cancel();
        thread.Join();
        accelerator.Dispose();
    }

    /// <summary>シーンから作った1つの世界と、その中で体を動かす方策。方策が複数あれば、同じ世界で一緒に動く。</summary>
    private sealed class Running : IDisposable
    {
        private readonly List<Agent> agents = [];
        private long tick;

        public UserWorld World => agents[0].World;
        private CheckRunner? checks;
        private double time;

        /// <summary>シーンの確かめを、今の状態で調べる。</summary>
        public CheckPoint[] Measure()
        {
            if (checks is null)
                return [];
            checks.Add(time, World.View());
            return [.. checks.Points];
        }

        public double Time => time;

        /// <summary>指示の今の値で、画面に出す印。</summary>
        public IEnumerable<(CommandSpec Spec, (float X, float Y, float Z) Value, Guid? Body)> Marks() => agents.SelectMany(a => a.Marks());

        public IEnumerable<PushMark> Pushes() => agents.SelectMany(a => a.World.Pushes());

        public Running(PolicyRun run, Scene scene, bool fluid = false)
        {
            try
            {
                var minds = run.minds(scene);
                foreach (var mind in minds)
                    agents.Add(new(run, scene, mind, fluid, agents.Count > 0 ? World : null, minds.Count > 1 ? Owner(scene, mind) : ""));
                if (scene.Checks.Length > 0 && agents.Count > 0)
                {
                    World.KeepTally();
                    checks = new(scene);
                }
                run.Commands.Offer(agents.SelectMany(a => a.World.Commands.Select(c => new OfferedCommand(a.Name, c, a.Body, a.Origin, a.Home))));
            }
            catch
            {
                Dispose();
                throw;
            }
            if (agents.Count == 0)
                throw new UserCodeException("このシーンには、学んだ動きを持つ体がありません");
        }

        /// <summary>体が複数ある時の、体の呼び名。</summary>
        private static string Owner(Scene scene, Mind mind) =>
            mind.Own?.Keys.Select(id => scene.Nodes[id]).FirstOrDefault(n => n.Skill is not null) is { } body ? CodeNames.Full(scene, body.Id) : "";

        public void Relight(Scene next)
        {
            foreach (var agent in agents)
                agent.World.Relight(next);
        }

        /// <summary>最初の体の判断1回分の時間だけ、動かす。</summary>
        public void Advance(Accelerator accelerator)
        {
            for (var i = 0; i < World.Every; i++, tick++)
            {
                foreach (var agent in agents)
                    if (tick % agent.World.Every == 0)
                        agent.Decide(tick > 0);
                World.Tick();
            }
            World.Sense();
            accelerator.Synchronize();
            time += World.Time;
        }

        public void Dispose()
        {
            // 世界を共有しているので、持ち主（最初）を最後に捨てる。
            for (var i = agents.Count - 1; i >= 0; i--)
                agents[i].Dispose();
        }
    }

    /// <summary>1つの方策と、それが見て動かすもの。</summary>
    private sealed class Agent : IDisposable
    {
        public readonly UserWorld World;
        private readonly ITrainer policy;
        private readonly CommandBoard board;
        public readonly Guid? Body;
        /// <summary>学んだ時の場所から置いた場所までのずれと、学んだ時の体の水平の位置。体に持たせた動きでなければ、ずれは無い。</summary>
        public readonly (float X, float Y) Origin;
        public readonly (float X, float Y)? Home;
        public readonly string Name;
        private readonly MemoryBuffer1D<float, ILGPU.Stride1D.Dense> observed, states, actions, rewards;
        private readonly MemoryBuffer1D<int, ILGPU.Stride1D.Dense> ends;

        public Agent(PolicyRun run, Scene scene, Mind mind, bool fluid, UserWorld? host, string name)
        {
            var (setup, accelerator) = (mind.Policy.Setup, run.accelerator);
            var meshes = run.meshes;
            (board, Name) = (run.Commands, name);
            World = new(accelerator, scene, setup.Code, setup.Properties, meshes, f => meshes(f)?.Mesh, 1, free: true, fluid: fluid, own: mind.Own, host: host);
            policy = Trainers.Follower(accelerator, World, setup.Properties.Method, setup.Properties.Seed);
            var (weights, statistics) = policy.Export();
            if (weights.Length != mind.Policy.Weights.Length || statistics.Length != mind.Policy.Statistics.Length)
            {
                policy.Dispose();
                World.Dispose();
                throw new UserCodeException("学習結果が、コードの観測や行動の数と合いません");
            }
            policy.Import((mind.Policy.Weights, mind.Policy.Statistics));
            observed = accelerator.AllocateZeroed<float>(World.Observations);
            states = accelerator.AllocateZeroed<float>(World.States);
            actions = accelerator.AllocateZeroed<float>(World.Actions);
            rewards = accelerator.AllocateZeroed<float>(1);
            ends = accelerator.AllocateZeroed<int>(1);
            Body = World.MovedBodies.FirstOrDefault();
            if (Skills.Placement(scene, mind) is { } placed)
                (Origin, Home) = (placed.Offset, placed.Trained);
        }

        public IEnumerable<(CommandSpec, (float, float, float), Guid?)> Marks() =>
            World.Commands.Zip(World.Given(), (spec, value) => (spec, value, Body));

        /// <param name="moved">前の判断から、物が進んだか。</param>
        public void Decide(bool moved)
        {
            if (moved)
                World.Finish(rewards.View, ends.View);
            if (board.Steered(Name))
            {
                // 体が複数ある世界では、自分の体の位置を使う。
                var at = World.Poses().Where(p => p.Id == Body).Select(p => (Vector3D?)p.Pose.Position).FirstOrDefault() ?? World.Posture().Center;
                board.Steer(Name, ((float)at.X, (float)at.Y, (float)at.Z), (float)World.Time);
            }
            board.Apply(World, Name);
            World.Observe(observed.View, states.View);
            policy.Decide(observed.View, actions.View, 1);
            World.Apply(actions.View);
        }

        public void Dispose()
        {
            policy.Dispose();
            World.Dispose();
            foreach (var buffer in new MemoryBuffer[] { observed, states, actions, rewards, ends })
                buffer.Dispose();
        }
    }

    private void Run(Running first, Action moved)
    {
        Running? running = first;
        // 流体のあるシーンでは、実際の流体の中で動かして画面に出し、同じ方策を式の水でも動かして比べる。
        Running? real = null;
        (Vector3D Fluid, Vector3D Formula) start = default;
        var elapsed = 0.0;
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
                                running.Relight(next);
                        }
                        else
                        {
                            running?.Dispose();
                            running = null;
                            real?.Dispose();
                            (real, check) = (null, null);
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
                if (real is null && running.World.Wet)
                {
                    real = new(this, scene, fluid: true);
                    (start, elapsed) = ((real.World.Posture().Center, running.World.Posture().Center), 0);
                    // 流体の初めの一区切りは、CPU では 10 秒を超えることがある。比べ始めたことを、時刻 0 の値で先に知らせる。
                    check = new(0, 0, 0, 0, 0);
                    moved();
                }
                running.Advance(accelerator);
                real?.Advance(accelerator);
                if (real is not null)
                {
                    var (a, b) = (real.World.Posture(), running.World.Posture());
                    var (went, guessed) = (a.Center - start.Fluid, b.Center - start.Formula);
                    var q = a.Turn.Conjugate() * b.Turn;
                    check = new(elapsed += running.World.Time, went.Length, guessed.Length, (went - guessed).Length, 2 * Math.Acos(Math.Min(1, Math.Abs(q.W))));
                }
                // 画面に映している方の世界で調べる。実際の流体の世界では、位置だけで分かる量が出る。
                var shown = real ?? running;
                measured = new(shown.Measure(), shown.Time);
                placed = Placement.Of(scene, (real ?? running).World.Poses(), running.Marks(), running.Pushes(), f => meshes(f)?.Mesh);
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
            real?.Dispose();
        }
    }

    /// <summary>動きに関わる物（形、力学、関節を持つ物）が、どれも変わらず、同じ位置にあるか。</summary>
    private static bool SameBodies(Scene a, Scene b)
    {
        static IEnumerable<SceneObject> Solid(Scene s) => s.InTreeOrder().OfType<SceneObject>()
            .Where(o => o.Trait(TraitKeys.Shape) is not null || o.Trait(TraitKeys.Dynamics) is not null || o.Trait(TraitKeys.Joint) is not null);
        static IEnumerable<Skill?> Held(Scene s) => s.InTreeOrder().Select(n => n.Skill).Where(k => k is not null);
        return a.Gravity == b.Gravity && a.Checks.SequenceEqual(b.Checks) && Held(a).SequenceEqual(Held(b)) && Solid(a).Select(o => (o, a.WorldPose(o.Id))).SequenceEqual(Solid(b).Select(o => (o, b.WorldPose(o.Id))));
    }
}
