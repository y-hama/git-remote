using System.Runtime.InteropServices;
using UniPhys.Bench;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Learning;

// 実機のデバイスと物理の計算の速さを調べ、結果を Markdown の表で出力する。`verify [格子の数]` で、物理の合格基準（docs/plan/M1.md）、`fluid [格子の数]` で流体の合格基準（docs/plan/M2.md）、`elastic [段階の数]` で弾性体の理論との差と計算量、`field` で電磁気の合格基準（docs/plan/M5.md）、`detail <シーンのファイル> [段階] [秒]` で計算の細かさごとの速さと誤差、`learning <計画のファイル> [ユニット数] [ppo|sac]` で、学習の計画の段階を順に学んで試す。`report [出力先]` で、正しさを確かめる1ページを作る。
Console.OutputEncoding = System.Text.Encoding.UTF8;
// report [出力先]: 正しさを見るだけで確かめる1ページ（HTML）を作る。Solution/UniPhys で実行する
if (args is ["report", ..])
{
    UniPhys.Bench.CorrectnessReport.Run(args.Length > 1 ? args[1] : Path.Combine("scenes", "results", "report"));
    return;
}
if (args is ["verify", ..])
{
    PhysicsVerification.Run(args.Length > 1 ? int.Parse(args[1]) : 16);
    return;
}
if (args is ["fluid", ..])
{
    PhysicsVerification.RunFluid(args.Length > 1 ? int.Parse(args[1]) : 16);
    return;
}
if (args is ["water", ..])
{
    PhysicsVerification.RunWater(args.Length > 1 ? int.Parse(args[1]) : 16);
    return;
}
// elastic [段階の数] [名前の一部]: 弾性体の、理論との差と計算量を、細かさを変えて測る
if (args is ["elastic", ..])
{
    ElasticStudy.Run(args.Length > 1 ? int.Parse(args[1]) : 3, args.Length > 2 ? args[2] : "");
    return;
}
// split [格子の段階] [名前の一部]: 圧力の波を分ける解き方（網目）と格子の解き方を、ポアソン比 0.3 と 0.4999 で比べる
if (args is ["split", ..])
{
    UniPhys.Bench.SplitStudy.Run(args.Length > 1 ? int.Parse(args[1]) : 2, args.Length > 2 ? args[2] : "");
    return;
}
// detail <シーンのファイル> [いちばん細かい段階] [測る時間 s]: 細かさごとの速さと誤差を測る
if (args is ["detail", var sceneFile, ..])
{
    DetailVerification.Run(sceneFile, args.Length > 2 ? int.Parse(args[2]) : 1, args.Length > 3 ? double.Parse(args[3], System.Globalization.CultureInfo.InvariantCulture) : 10);
    return;
}
// learning <計画のファイル> [ユニット数] [ppo|sac]: 学習の計画の段階を順に学び、試す
// 使い方: robust <学習設定> <ばらつきと条件の JSON> [回数] [乱数の種の数] [ユニット数]
if (args is ["robust", var setupFile, var planFile, ..])
{
    var setup = UniPhys.Core.SceneSerializer.Load(setupFile, out _).Learning ?? throw new ArgumentException("学習設定のファイルではありません");
    RobustnessVerification.Run(setup, planFile, args.Length > 3 ? int.Parse(args[3]) : 100, args.Length > 4 ? int.Parse(args[4]) : 1, args.Length > 5 ? int.Parse(args[5]) : 0);
    return;
}
if (args is ["learning", var file, ..])
{
    LearningVerification.Plan(LearningPlan.Load(file), args.Length > 2 ? int.Parse(args[2]) : 0,
        Path.Combine("scenes", "results", $"plan-{DateTime.Now:yyyy-MM-dd_HH-mm-ss}"), args.Length > 3 ? args[3] : LearningMethods.Ppo);
    return;
}
if (args is ["field"])
{
    FieldVerification.Run();
    return;
}
using var devices = new ComputeDevices();
Console.WriteLine($"OS: {RuntimeInformation.OSDescription} / {RuntimeInformation.FrameworkDescription}\n");
Console.WriteLine("| デバイス | 種類 | メモリ GB | FP32 GFLOPS | FP64 GFLOPS | 帯域 GB/s | ティア | 状態 |");
Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- | --- |");
foreach (var device in devices.Devices)
{
    var head = $"| {device.Name} | {device.Kind} | {device.MemoryBytes / 1e9:F1} |";
    if (!device.IsUsable)
    {
        Console.WriteLine($"{head} | | | | 使用不可: {device.Failure} |");
        continue;
    }
    // CPU は遅いため、計測量を減らす。
    var r = DeviceBenchmark.Run(devices.Accelerator(device), device.Kind == DeviceKind.Cpu ? 1 << 16 : 1 << 24);
    Console.WriteLine($"{head} {r.Fp32Gflops:F1} | {r.Fp64Gflops:F1} | {r.BandwidthGBps:F1} | {DeviceBenchmark.Classify(device, r)} | 正常 |");
}
Console.WriteLine($"\n物理: {devices.DeviceFor(DeviceRole.Physics).Name} / 描画: {devices.DeviceFor(DeviceRole.Rendering).Name} / 解析: {devices.DeviceFor(DeviceRole.Analysis).Name}");
PhysicsSpeed.Run(devices);
