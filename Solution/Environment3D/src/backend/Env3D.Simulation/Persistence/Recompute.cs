using System.Diagnostics;
using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Persistence;

public sealed record RecomputeProgress(double Fraction, double ElapsedSeconds, double? RemainingSeconds);

/// <summary>
/// 精密再計算の結果 (設計 06 §6.3)。差は同じ物体どうしの位置・速度の差の最大。
/// SystemSize は画面の状態での物体の位置の広がり (外接箱の対角線)。RelativeDiff = MaxPositionDiff / SystemSize。
/// </summary>
public sealed record RecomputeResult(
    Refinement Refinement, double TargetTime, double ReachedTime, long Steps,
    double MaxPositionDiff, double MaxVelocityDiff, double SystemSize, double RelativeDiff,
    double Tolerance, bool Warning, EntityId? Worst, int Compared, double ElapsedSeconds);

/// <summary>
/// 精密再計算 (設計 06 §6.3)。操作履歴 (Run) を頭から、刻みを 1/TimeFactor にした別のホストで再生し、
/// 画面の状態 (reference) と比べる。コマンドは記録した時刻に適用する (刻みが違っても同じ時刻になる)。
/// </summary>
public sealed class Recomputation : IDisposable
{
    public const double DefaultTolerance = 1e-3;

    private Recomputation(SimulationHost host, RecomputeResult result) { Host = host; Result = result; }

    /// <summary>再計算したホスト (結果の状態)。表示の切り替えに使う。</summary>
    public SimulationHost Host { get; }
    public RecomputeResult Result { get; }

    public void Dispose() => Host.Dispose();

    /// <summary>所要時間の見込み (秒)。画面の実行の 1 ステップの平均 × ステップ数 × 倍率。測っていなければ null。</summary>
    public static double? Estimate(SimulationHost reference, Refinement r)
    {
        if (reference.AverageStepSeconds is not { } per) return null;
        double space = r.SpaceFactor == 1 ? 1 : Math.Pow(r.SpaceFactor, 3);
        return per * reference.Step.Value * r.TimeFactor * space;
    }

    /// <summary>再計算用のシーン: 基本刻みを 1/TimeFactor にし、各モジュールの分解能を上げる。</summary>
    public static SceneDocument RefineScene(SceneDocument scene, IEnumerable<IPhysicsModule> modules, Refinement r)
    {
        var s = scene.Clone();
        s.Settings.BaseDt /= r.TimeFactor;
        foreach (var m in modules.OfType<IRefinable>()) m.RefineScene(s, r);
        return s;
    }

    /// <summary>
    /// 再計算する。reference は画面の状態 (一時停止中) で、その時刻まで進める。
    /// IRefinable でないモジュールはそのまま使う (刻みは基本刻みで細かくなる)。
    /// </summary>
    public static Recomputation Run(
        Run run, IReadOnlyList<IPhysicsModule> modules, ComputeDevice? device, Refinement r, SimulationHost reference,
        double tolerance = DefaultTolerance, IProgress<RecomputeProgress>? progress = null, CancellationToken cancel = default)
    {
        if (!r.IsValid) throw new ArgumentException($"再計算の倍率が正しくありません (時間 1/{r.TimeFactor}, 空間 ×{r.SpaceFactor})");
        var sw = Stopwatch.StartNew();
        var original = SceneSerializer.Deserialize(run.SceneJson);
        double coarseDt = original.Settings.BaseDt;
        double target = reference.Time;
        // 環境モジュールはホストが自分で加えるので除く (host.Modules をそのまま渡せるように)
        modules = [.. modules.Where(m => m is not EnvironmentModule)];
        var fineModules = modules.Select(m => m is IRefinable f ? f.Refined(r) : m).ToList();
        var host = new SimulationHost(fineModules, device);
        try
        {
            var scene = RefineScene(original, modules, r);
            host.Load(scene);
            var factory = CommandFactory.FromModules(fineModules);
            // 時刻の比較の許容: 細かい刻みの 1e-6 (刻みの和の丸め誤差より十分大きく、刻みより十分小さい)
            double eps = scene.Settings.BaseDt * 1e-6;
            var cmds = run.Commands;
            int next = 0;
            double lastReport = 0;
            while (host.Time < target - eps)
            {
                cancel.ThrowIfCancellationRequested();
                while (next < cmds.Count && (cmds[next].Time ?? cmds[next].Step * coarseDt) <= host.Time + eps)
                {
                    var c = cmds[next++];
                    host.Enqueue(factory.Create(c.Type, c.Payload));
                }
                host.StepFrames(1);
                if (host.Status == SimStatus.Faulted) throw new InvalidOperationException($"再計算が停止しました: {host.FaultMessage}");
                double el = sw.Elapsed.TotalSeconds;
                if (progress is not null && el - lastReport > 0.2)
                {
                    lastReport = el;
                    double f = target > 0 ? Math.Clamp(host.Time / target, 0, 1) : 1;
                    progress.Report(new RecomputeProgress(f, el, f > 0 ? el * (1 - f) / f : null));
                }
            }
            var result = Compare(reference, host, r, target, tolerance, sw.Elapsed.TotalSeconds);
            progress?.Report(new RecomputeProgress(1, sw.Elapsed.TotalSeconds, 0));
            return new Recomputation(host, result);
        }
        catch
        {
            host.Dispose();
            throw;
        }
    }

    /// <summary>物体ごとの位置・速度 (IKinematicsState を持つモジュールから)。</summary>
    public static Dictionary<EntityId, (Vec3d X, Vec3d V)> Kinematics(SimulationHost host) =>
        host.WithLock(h =>
        {
            var d = new Dictionary<EntityId, (Vec3d, Vec3d)>();
            if (h.State is { } st)
                foreach (var s in st.Modules.Values.OfType<IKinematicsState>())
                    s.ReadKinematics((id, x, v, _) => d[id] = (x, v));
            return d;
        });

    private static RecomputeResult Compare(SimulationHost reference, SimulationHost fine, Refinement r, double target, double tolerance, double elapsed)
    {
        var a = Kinematics(reference);
        var b = Kinematics(fine);
        double dx = 0, dv = 0;
        EntityId? worst = null;
        int n = 0;
        var lo = new Vec3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        var hi = -lo;
        foreach (var (id, (x, v)) in a)
        {
            lo = new Vec3d(Math.Min(lo.X, x.X), Math.Min(lo.Y, x.Y), Math.Min(lo.Z, x.Z)); hi = new Vec3d(Math.Max(hi.X, x.X), Math.Max(hi.Y, x.Y), Math.Max(hi.Z, x.Z));
            if (!b.TryGetValue(id, out var f)) continue;
            n++;
            double e = (f.X - x).Length;
            if (e > dx || worst is null) { dx = Math.Max(dx, e); worst = id; }
            dv = Math.Max(dv, (f.V - v).Length);
        }
        // 系の大きさ: 位置の広がり。物体が 1 つなどで広がりがなければ原点からの距離、それもなければ 1 m
        double size = n > 0 ? (hi - lo).Length : 0;
        if (!(size > 0)) size = a.Values.Select(p => p.X.Length).DefaultIfEmpty(0).Max();
        if (!(size > 0)) size = 1;
        double rel = dx / size;
        return new RecomputeResult(r, target, fine.Time, fine.Step.Value, dx, dv, size, rel, tolerance,
            !(rel <= tolerance), worst, n, elapsed);
    }
}
