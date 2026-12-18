// Env3D.Bench: 実機計測ツール (設計 01 §12, NFR-07)。結果を Markdown で bench-results/ に書き出す。
// 使い方: Env3D.Bench [--device auto|cuda|opencl|cpu] [--quick] [--out <フォルダ>] [--bodies <B7 の体数>] [--scene <名前の一部>] [--no-scenes] [--scenes-only]
using System.Diagnostics;
using System.Globalization;
using System.Text;
using Env3D.Compute;
using ILGPU;
using ILGPU.Runtime;

CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
var pref = DevicePreference.Auto;
bool quick = false;
string outDir = "bench-results";
int? bodies = null;
string? sceneFilter = null;   // B11 のシーンの絞り込み
bool noScenes = false, scenesOnly = false;   // B7 の体数 (既定: 通常 10 万、小 2 万)
for (int i = 0; i < args.Length; i++)
{
    switch (args[i])
    {
        case "--device": pref = ComputeDevice.ParsePreference(args[++i]); break;
        case "--quick": quick = true; break;
        case "--out": outDir = args[++i]; break;
        case "--bodies": bodies = int.Parse(args[++i], CultureInfo.InvariantCulture); break;
        case "--scene": sceneFilter = args[++i]; break;
        case "--no-scenes": noScenes = true; break;
        case "--scenes-only": scenesOnly = true; break;
    }
}

using var dev = ComputeDevice.Create(pref);
// CPU アクセラレータは遅いので規模を小さくする
bool small = quick || dev.Kind == DeviceKind.Cpu;
var b = new Benchmarks(dev.Accelerator, small);
var report = new StringBuilder();
report.AppendLine("# Environment3D 実機計測結果");
report.AppendLine();
report.AppendLine($"- 日時: {DateTime.Now:yyyy-MM-dd HH:mm:ss}");
report.AppendLine($"- デバイス: {dev.Kind} / {dev.Name}");
report.AppendLine($"- OS: {Environment.OSVersion} / .NET {Environment.Version}");
report.AppendLine($"- 規模: {(small ? "小 (CPU または --quick。参考値)" : "通常")}");
report.AppendLine();
report.AppendLine("| 計測 | 結果 | 目安 | 判定 |");
report.AppendLine("|---|---|---|---|");

void Row(string name, string result, string target, bool? ok)
{
    var line = $"| {name} | {result} | {target} | {(ok is null ? "—" : ok.Value ? "合格" : "不合格")} |";
    report.AppendLine(line);
    Console.WriteLine(line);
}

bool gpu = dev.Kind != DeviceKind.Cpu;
Console.WriteLine($"デバイス: {dev.Kind} / {dev.Name}");

if (!scenesOnly)
{
var (gD, gF, gX) = b.B1_Flops();
Row("B1 倍精度 (double) の実効性能", $"{gD:G4} GFLOPS", "≥ 300 GFLOPS", gpu ? gD >= 300 : null);
Row("B1 単精度 (float) の実効性能", $"{gF:G4} GFLOPS", "(参考)", null);
Row("B1 DF64 の実効性能", $"{gX:G4} GFLOPS (DF64 演算を 2 FLOP と数える)", "(参考)", null);

double maxErr = b.B2_Df64Accuracy();
Row("B2 DF64 の精度 (相対誤差の最大値)", $"{maxErr:E2}", "≤ 1e-13", maxErr <= 1e-13);

double ratio = gX / gD;
Row("B3 DF64 / double の速度比", $"{ratio:F2}", "> 1 なら DF64 を採用候補", null);

double bw = b.B4_Bandwidth();
Row("B4 メモリ帯域 (配列コピー)", $"{bw:G4} GB/s", "≥ 350 GB/s", gpu ? bw >= 350 : null);

var (slowD, slowF) = b.B5_Concurrency();
Row("B5 同時実行の低下率 (物理 double)", $"{slowD * 100:F1} %", "≤ 20 %", gpu ? slowD <= 0.2 : null);
Row("B5 同時実行の低下率 (描画 float)", $"{slowF * 100:F1} %", "≤ 20 %", gpu ? slowF <= 0.2 : null);

// B7 (S06-T11 / V06-11): Barnes-Hut (10 万体のプラマー球、1 回の力の計算 = 速度ベルレの 1 ステップ)。30 fps なら 1 ステップ 33 ms 以内
{
    int n = bodies ?? (small ? 20000 : 100000);
    var bh = BenchBodies.BarnesHut(dev.Accelerator, n);
    Row($"B7 Barnes-Hut {n} 体: 木の構築 (CPU)", $"{bh.Build * 1e3:F1} ms", "(参考)", null);
    Row($"B7 Barnes-Hut {n} 体: 木の辿り ({(gpu ? "GPU" : "CPU の ILGPU")})", $"{bh.Traverse * 1e3:F1} ms", "(参考)", null);
    int dn = small ? 1000 : 10000, ds = small ? 20 : 1000;
    var (dl, dp, per) = BenchBodies.AngularMomentum(dev.Accelerator, dn, ds);
    Row($"B8 V06-5 直接総和 {dn} 体 × {ds} ステップ: 角運動量の相対変化", $"{dl:E2}", "≤ 1e-10", dl <= 1e-10);
    Row($"B8 V06-5 直接総和 {dn} 体 × {ds} ステップ: 運動量の相対変化", $"{dp:E2} (1 ステップ {per * 1e3:F1} ms)", "≤ 1e-10", dp <= 1e-10);
    Row($"B7 Barnes-Hut {n} 体: 1 ステップ合計", $"{(bh.Build + bh.Traverse) * 1e3:F1} ms", "≤ 33 ms (10 万体 30 fps)", gpu && !small ? bh.Build + bh.Traverse <= 1.0 / 30 : null);
}
// B9 (S07-T07 / V07-9): 荷電粒子 10 万個 (Barnes-Hut) で 30 fps。1 フレーム 33 ms 以内
{
    int n = small ? 30000 : 100000;
    double fr = BenchEm.PlasmaFrame(dev, n);
    Row($"B9 V07-9 荷電粒子 {n} 個 (Barnes-Hut、{(gpu ? "GPU" : "CPU")}): 1 フレーム", $"{fr * 1e3:F1} ms ({1 / fr:F1} fps)", "≤ 33 ms (10 万個 30 fps)", small ? null : fr <= 1.0 / 30);
}
// B10 (S08-T08): 熱浴付きの気体 10 万個で 30 fps。1 フレーム 33 ms 以内
{
    int n = small ? 30000 : 100000;
    double fr = BenchStat.GasFrame(dev, n);
    Row($"B10 熱浴付きの気体 {n} 個 ({(gpu ? "GPU" : "CPU")}): 1 フレーム", $"{fr * 1e3:F1} ms ({1 / fr:F1} fps)", "≤ 33 ms (10 万個 30 fps)", small ? null : fr <= 1.0 / 30);
}
}
// B11 (S13-T01): サンプルをアプリと同じ組み立てで動かしたときの 1 フレームの内訳 (ms)。--scene 名前の一部 で絞れる。--no-scenes で省く
if (!noScenes)
{
    report.AppendLine();
    report.AppendLine($"## B11 シーンの 1 フレームの内訳 (ms、描画 {(small ? "320×180" : "1280×720")})");
    report.AppendLine();
    report.AppendLine("| シーン | フレーム数 | 1 フレーム | 最大 | 物理 | 監視 | 公開 | 描画の準備 | 描画 | ステップ/フレーム | 判定 |");
    report.AppendLine("|---|---|---|---|---|---|---|---|---|---|---|");
    foreach (var r in BenchScenes.Run(dev, small, sceneFilter))
    {
        string ok = r.Error is not null ? $"エラー: {r.Error}" : small ? "—" : r.FrameMs <= 1000.0 / 30 ? "30fps 以上" : "30fps 未満";
        var line = $"| {r.Name} | {r.Frames} | {r.FrameMs:F1} | {r.MaxFrameMs:F1} | {r.PhysicsMs:F1} | {r.MonitorMs:F1} | {r.PublishMs:F1} | {r.ViewMs:F1} | {r.RenderMs:F1} | {r.StepsPerFrame:F1} | {ok} |";
        report.AppendLine(line);
        Console.WriteLine(line);
    }
}
report.AppendLine();
report.AppendLine("- B11 は 1 フレーム = 物理 (実時間 1/60 秒分) + 監視 + 公開 + 描画の準備 + 描画。最大は計測中で最も重かったフレームで、監視の引っかかりを見る。");
report.AppendLine("- B5 の低下率 = 同時に動かしたときの実行時間 / 単独の実行時間 − 1 (同じ処理量)。両方とも GPU を使い切る負荷なので、");
report.AppendLine("  合計の処理時間が単独 2 回分より短ければ同時実行の効果がある。目安の 20% は「描画が物理に邪魔されすぎない」ことの確認。");
report.AppendLine("- B6 (フレーム転送) は Windows ホストアプリ (S02) ができてから計測する。");
report.AppendLine("- 判定が「—」の項目は参考値 (CPU 実行では GPU の目安を当てはめない)。");

Directory.CreateDirectory(outDir);
var path = Path.Combine(outDir, $"bench-{DateTime.Now:yyyyMMdd-HHmmss}-{dev.Kind.ToString().ToLowerInvariant()}.md");
File.WriteAllText(path, report.ToString(), new UTF8Encoding(false));
Console.WriteLine($"結果: {Path.GetFullPath(path)}");
return 0;

sealed class Benchmarks
{
    private const int Iter = 1024;     // 1 スレッドあたりのループ回数 (各ループで 4 本の FMA 連鎖)
    private readonly Accelerator _a;
    private readonly int _threads;
    private readonly long _copyElems;
    private readonly Action<Index1D, ArrayView<double>, int> _kD;
    private readonly Action<Index1D, ArrayView<float>, int> _kF;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<float>, int> _kX;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<float>> _kCopy;

    public Benchmarks(Accelerator a, bool small)
    {
        _a = a;
        _threads = small ? 1 << 12 : 1 << 22;
        _copyElems = small ? 1L << 22 : 1L << 26;   // float の個数 (通常 256 MB)
        _kD = a.LoadAutoGroupedStreamKernel<Index1D, ArrayView<double>, int>(FmaDouble);
        _kF = a.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, int>(FmaFloat);
        _kX = a.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>, int>(FmaDf64);
        _kCopy = a.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>>(Copy);
    }

    private static void FmaDouble(Index1D i, ArrayView<double> o, int iter)
    {
        double x0 = i * 1e-9, x1 = x0 + 1, x2 = x0 + 2, x3 = x0 + 3;
        const double m = 0.999999, c = 1e-7;
        for (int k = 0; k < iter; k++)
        {
            x0 = x0 * m + c; x1 = x1 * m + c; x2 = x2 * m + c; x3 = x3 * m + c;
        }
        o[i] = x0 + x1 + x2 + x3;
    }

    private static void FmaFloat(Index1D i, ArrayView<float> o, int iter)
    {
        float x0 = i * 1e-9f, x1 = x0 + 1, x2 = x0 + 2, x3 = x0 + 3;
        const float m = 0.999999f, c = 1e-7f;
        for (int k = 0; k < iter; k++)
        {
            x0 = x0 * m + c; x1 = x1 * m + c; x2 = x2 * m + c; x3 = x3 * m + c;
        }
        o[i] = x0 + x1 + x2 + x3;
    }

    private static void FmaDf64(Index1D i, ArrayView<float> oh, ArrayView<float> ol, int iter)
    {
        var x0 = new DF64(i * 1e-9f, 0); var x1 = x0 + new DF64(1, 0); var x2 = x0 + new DF64(2, 0); var x3 = x0 + new DF64(3, 0);
        var m = new DF64(0.999999f, 0); var c = new DF64(1e-7f, 0);
        for (int k = 0; k < iter; k++)
        {
            x0 = x0 * m + c; x1 = x1 * m + c; x2 = x2 * m + c; x3 = x3 * m + c;
        }
        var s = x0 + x1 + x2 + x3;
        oh[i] = s.Hi; ol[i] = s.Lo;
    }

    private static void Copy(Index1D i, ArrayView<float> src, ArrayView<float> dst) => dst[i] = src[i];

    /// <summary>ウォームアップ 1 回の後、5 回のうち最短の秒数。</summary>
    private double Best(Action run)
    {
        run(); _a.Synchronize();
        double best = double.MaxValue;
        for (int r = 0; r < 5; r++)
        {
            var sw = Stopwatch.StartNew();
            run(); _a.Synchronize();
            best = Math.Min(best, sw.Elapsed.TotalSeconds);
        }
        return best;
    }

    public (double D, double F, double X) B1_Flops()
    {
        using var od = _a.Allocate1D<double>(_threads);
        using var of = _a.Allocate1D<float>(_threads);
        using var oh = _a.Allocate1D<float>(_threads);
        using var ol = _a.Allocate1D<float>(_threads);
        double flops = 2.0 * 4 * Iter * _threads;
        double tD = Best(() => _kD(_threads, od.View, Iter));
        double tF = Best(() => _kF(_threads, of.View, Iter));
        double tX = Best(() => _kX(_threads, oh.View, ol.View, Iter));
        return (flops / tD / 1e9, flops / tF / 1e9, flops / tX / 1e9);
    }

    public double B2_Df64Accuracy()
    {
        // ComputeTests と同じ方式: DF64 で表せる値に丸めた入力で double の基準値を作り、積・和・商・平方根を比べる
        var rng = new Random(20261216);
        double maxRel = 0;
        for (int i = 0; i < 1_000_000; i++)
        {
            double a = (rng.NextDouble() - 0.5) * Math.Pow(10, rng.Next(-6, 6));
            double b = (rng.NextDouble() - 0.5) * Math.Pow(10, rng.Next(-6, 6));
            var da = DF64.FromDouble(a); var db = DF64.FromDouble(b);
            double ra = da.ToDouble(), rb = db.ToDouble();
            maxRel = Math.Max(maxRel, Rel(ra * rb, (da * db).ToDouble()));
            maxRel = Math.Max(maxRel, Rel(ra / rb, (da / db).ToDouble()));
            maxRel = Math.Max(maxRel, Rel(Math.Sqrt(Math.Abs(ra)), DF64.Sqrt(DF64.FromDouble(Math.Abs(ra))).ToDouble()));
            if (Math.Sign(ra) == Math.Sign(rb)) maxRel = Math.Max(maxRel, Rel(ra + rb, (da + db).ToDouble()));
        }
        return maxRel;
    }

    private static double Rel(double e, double a) => e == 0 ? Math.Abs(a) : Math.Abs(a - e) / Math.Abs(e);

    public double B4_Bandwidth()
    {
        using var src = _a.Allocate1D<float>(_copyElems);
        using var dst = _a.Allocate1D<float>(_copyElems);
        src.MemSetToZero();
        double t = Best(() => _kCopy((int)_copyElems, src.View, dst.View));
        return 2.0 * _copyElems * sizeof(float) / t / 1e9;
    }

    public (double SlowD, double SlowF) B5_Concurrency()
    {
        using var od = _a.Allocate1D<double>(_threads);
        using var of = _a.Allocate1D<float>(_threads);
        using var sD = _a.CreateStream();
        using var sF = _a.CreateStream();
        var kD = _a.LoadAutoGroupedKernel<Index1D, ArrayView<double>, int>(FmaDouble);
        var kF = _a.LoadAutoGroupedKernel<Index1D, ArrayView<float>, int>(FmaFloat);
        // 描画側は float を double の 1/8 程度の時間で終わる量にして、複数回投入する (フレーム描画の模擬)
        int fRepeat = 8;
        double soloD = Best(() => kD(sD, _threads, od.View, Iter));
        double soloF = Best(() => { for (int r = 0; r < fRepeat; r++) kF(sF, _threads, of.View, Iter / 8); });
        double bothD = double.MaxValue, bothF = double.MaxValue;
        for (int r = 0; r < 5; r++)
        {
            _a.Synchronize();
            var sw = Stopwatch.StartNew();
            kD(sD, _threads, od.View, Iter);
            for (int k = 0; k < fRepeat; k++) kF(sF, _threads, of.View, Iter / 8);
            sF.Synchronize();
            double tF = sw.Elapsed.TotalSeconds;
            sD.Synchronize();
            double tD = sw.Elapsed.TotalSeconds;
            bothD = Math.Min(bothD, tD); bothF = Math.Min(bothF, tF);
        }
        return (Math.Max(0, bothD / soloD - 1), Math.Max(0, bothF / soloF - 1));
    }
}
