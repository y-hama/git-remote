using System.Diagnostics;
using System.Text;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>
/// 何に時間がかかり、GPU がいつ働いているかを1回で調べる（run.bat -Diagnose）。1つのシーンで、アプリと同じく
/// 計算を1つのスレッドで進めながら、別のスレッドで描画を準備して描く。続けて、水の見本 mb-water-spill を
/// 決まった時刻まで通して計算し、速さと結果を測る。ある部分が失敗しても次へ進み、そこまでの結果は残る。
/// </summary>
public static class Diagnosis
{
    private const int Width = 1280, Height = 720, Steps = 8;
    /// <summary>通しで測るシーン（調べるシーンと同じフォルダ）と、その時刻 [s]。長くかかる時は打ち切る。</summary>
    private const string Through = "mb-water-spill.uniphys.json";
    private const double Until = 1.4, Limit = 600;

    public static int Run(string file, string output, ComputeDevices devices)
    {
        var text = new StringBuilder();
        var clock = Stopwatch.StartNew();
        void Line(string line)
        {
            var stamped = $"[{clock.Elapsed.TotalSeconds,7:F1} s] {line}";
            Console.WriteLine(stamped);
            text.AppendLine(stamped);
            File.WriteAllText(output, text.ToString());
        }
        var listed = 0;
        void Failed(Exception e) => Line($"この部分は失敗しました（次へ進みます）: {e}");
        void Loads()
        {
            var done = KernelLoads.Done;
            var fresh = done.Skip(listed).ToArray();
            listed = done.Count;
            if (fresh.Length == 0)
                return;
            Line($"  カーネルの変換: {fresh.Length} 個、合計 {fresh.Sum(k => k.Seconds):F1} 秒");
            foreach (var (name, seconds) in fresh.Where(k => k.Seconds >= 0.5).OrderByDescending(k => k.Seconds))
                Line($"    {name}: {seconds:F1} 秒");
        }

        var result = 0;
        void Part(Action action)
        {
            try
            {
                action();
            }
            catch (Exception e)
            {
                Failed(e);
                result = 1;
            }
        }
        // 並べ方の試しだけを行う時は、通しの計算を 0.4 秒まで進めて、その状態で比べる。
        var trial = Environment.GetEnvironmentVariable("UNIPHYS_LAYOUT_TRIAL") == "1";
        if (!trial)
            Part(Measure);
        Part(Whole);
        Line("終わりました。");
        return result;

        void Whole()
        {
            var path = Path.Combine(Path.GetDirectoryName(Path.GetFullPath(file))!, Through);
            if (!File.Exists(path))
            {
                Line($"通しの計算は省きます（{Through} がありません）。");
                return;
            }
            Line($"通しの計算: {Through} を {Until} 秒まで（画面の状態は 0.1 秒ごとに読む）");
            var scene = SceneSerializer.Load(path, out _);
            var meshes = new MeshStore();
            meshes.LoadAll(scene);
            var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
            using var busy = new GpuBusy();
            var time = Stopwatch.StartNew();
            using var world = Worlds.Create(scene, accelerator, meshes, WorldDetail.For(accelerator).At(scene.Detail));
            Line($"  計算の準備: {time.Elapsed.TotalSeconds:F1} 秒");
            var (reached, next, steps, reading) = (0.0, 0.1, 0, 0.0);
            var look = new Stopwatch();
            busy.Reset();
            // 区間ごとに、時間のかかったカーネルを記録する。呼び出しのたびにデバイスを待つので、全体の時間は少し長くなる。
            var probe = KernelProbe.Start();
            time.Restart();
            var from = 0.0;
            var until = trial ? 0.4 : Until;
            while (reached < until - 1e-9 && world.Halt is null && time.Elapsed.TotalSeconds < Limit)
            {
                world.Step();
                (reached, steps) = (reached + world.TimeStep, steps + 1);
                if (reached < next - 1e-9 && reached < Until - 1e-9)
                    continue;
                next += 0.1;
                look.Restart();
                var view = world.Look();
                reading += look.Elapsed.TotalSeconds;
                Line($"  {reached:F2} 秒まで: 経過 {time.Elapsed.TotalSeconds:F1} 秒、{steps} 歩、水の量の誤差 {view.Total.MassError:E1}、運動エネルギー {view.Total.KineticEnergy:F2} J");
                var now = time.Elapsed.TotalSeconds;
                Line($"    この区間 {now - from:F1} 秒（カーネル {probe.Seconds:F1} 秒 {probe.Launches} 回）。長い順: {string.Join("、", probe.Longest.Take(6).Select(k => $"{k.Name} {k.Seconds:F1} 秒/{k.Launches} 回"))}");
                from = now;
                probe.Dispose();
            if (trial && (world as SceneWorld)?.Trial() is { } report)
                Line(report);
                probe = KernelProbe.Start();
            }
            probe.Dispose();
            Loads();
            var end = world.Halt is { } halt ? $"途中で止まりました（{halt.Ja}）" : reached < until - 1e-9 ? $"{Limit:F0} 秒で打ち切りました" : "終わりました";
            Line($"通しの計算は{end}: 全体 {time.Elapsed.TotalSeconds:F1} 秒（うち状態の読み出し {reading:F1} 秒）、{reached:F2} 秒まで {steps} 歩。GPU の使用率 {busy.Take()}");
        }

        void Measure()
        {
            var physics = devices.DeviceFor(DeviceRole.Physics);
            var drawing = devices.DeviceFor(DeviceRole.Rendering);
            Line($"シーン {Path.GetFileName(file)}、計算 {physics.Name}（{physics.Kind}）、描画 {drawing.Name}（{drawing.Kind}）、CPU {Environment.ProcessorCount} スレッド");
            using var busy = new GpuBusy();
            var scene = SceneSerializer.Load(file, out _);
            var meshes = new MeshStore();
            meshes.LoadAll(scene);

            var time = Stopwatch.StartNew();
            var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
            using var world = Worlds.Create(scene, accelerator, meshes, WorldDetail.For(accelerator).At(scene.Detail));
            Line($"計算の準備: {time.Elapsed.TotalSeconds:F1} 秒");
            Loads();

            void Step(string label)
            {
                using var probe = KernelProbe.Start();
                time.Restart();
                world.Step();
                var (wall, device) = (time.Elapsed.TotalSeconds, probe.Seconds);
                var slow = string.Join("、", probe.Longest.Take(3).Select(k => $"{k.Name} {k.Seconds:F2}"));
                time.Restart();
                var view = world.Look();
                Line($"{label}: {wall:F2} 秒（カーネル {device:F2} 秒 {probe.Launches} 回、ほか {wall - device:F2} 秒）、状態の読み出し {time.Elapsed.TotalSeconds:F2} 秒。長い順: {slow}");
                foreach (var a in view.Approximations.Where(a => a.Target.Ja == "流体を計算する領域"))
                    Line($"  領域: {a.Basis.Ja.Split('。')[0]}");
            }
            busy.Reset();
            for (var i = 1; i <= Steps; i++)
                Step($"計算だけ {i} 歩目");
            Loads();
            Line($"  この間の GPU の使用率: {busy.Take()}");

            // アプリと同じく、計算を進めながら描画を準備する。変換が計算も止めるかは、この間に進んだ歩数でわかる。
            var (steps, longest) = (0, 0.0);
            Exception? broken = null;
            using var stop = new CancellationTokenSource();
            var stepping = new Thread(() =>
            {
                var one = new Stopwatch();
                try
                {
                    while (!stop.IsCancellationRequested && world.Halt is null)
                    {
                        one.Restart();
                        world.Step();
                        (steps, longest) = (steps + 1, Math.Max(longest, one.Elapsed.TotalSeconds));
                    }
                }
                catch (Exception e)
                {
                    // 別のスレッドの例外はプロセスを落とすので、持ち帰って報告に書く。
                    broken = e;
                }
            });
            var view = world.Look();
            var placed = view.Place(scene);
            using var own = devices.CreateAccelerator(DeviceRole.Rendering);
            stepping.Start();
            void Draw(string label, Func<RayTracer?> action)
            {
                var (before, from) = (steps, clock.Elapsed.TotalSeconds);
                longest = 0;
                var tracer = action();
                var parts = tracer is null ? "" : $"（デバイス {tracer.LastTimes.Compute.TotalSeconds:F2} 秒、読み出し {tracer.LastTimes.Transfer.TotalSeconds:F2} 秒）";
                Line($"{label}: {clock.Elapsed.TotalSeconds - from:F2} 秒{parts}。この間に計算は {steps - before} 歩、いちばん長い1歩 {longest:F2} 秒。GPU の使用率 {busy.Take()}");
                Loads();
            }
            RayTracer? tracer = null;
            try
            {
                busy.Reset();
                Draw("描画の準備（計算と同時）", () =>
                {
                    tracer = new RayTracer(own, meshes.Find);
                    tracer.PrepareSmoothing();
                    return null;
                });
                for (var i = 1; i <= 4; i++)
                    Draw($"描画 {i} 枚目（計算と同時）", () =>
                    {
                        tracer!.Render(placed, Camera.Of(placed), Width, Height, surfaces: view.Surfaces, heat: view.Heat, smooth: scene.View.Denoise, playing: true);
                        return tracer;
                    });
            }
            finally
            {
                stop.Cancel();
                stepping.Join();
                tracer?.Dispose();
            }
            if (broken is not null)
                throw new InvalidOperationException("同時に進めていた計算が失敗しました。", broken);
        }
    }

    /// <summary>nvidia-smi が使えれば、GPU の使用率を 0.5 秒ごとに読む。CUDA の働きはタスクマネージャーの初めの表示に出ないことがあるため。</summary>
    private sealed class GpuBusy : IDisposable
    {
        private readonly List<int> samples = [];
        private readonly Process? process;

        public GpuBusy()
        {
            try
            {
                process = Process.Start(new ProcessStartInfo("nvidia-smi", "--query-gpu=utilization.gpu --format=csv,noheader,nounits -lms 500") { RedirectStandardOutput = true, UseShellExecute = false });
                process!.OutputDataReceived += (_, e) =>
                {
                    if (int.TryParse(e.Data?.Trim(), out var value))
                        lock (samples)
                            samples.Add(value);
                };
                process.BeginOutputReadLine();
            }
            catch (System.ComponentModel.Win32Exception)
            {
                // NVIDIA の道具が無い PC では、使用率を出さない。
            }
        }

        public void Reset()
        {
            lock (samples)
                samples.Clear();
        }

        public string Take()
        {
            lock (samples)
            {
                var result = samples.Count == 0 ? "測れません" : $"平均 {samples.Average():F0}%（働いていた割合 {100.0 * samples.Count(s => s > 0) / samples.Count:F0}%、{samples.Count} 回）";
                samples.Clear();
                return result;
            }
        }

        public void Dispose()
        {
            if (process is null)
                return;
            process.Kill();
            process.Dispose();
        }
    }
}
