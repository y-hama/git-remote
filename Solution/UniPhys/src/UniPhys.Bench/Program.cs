using System.Runtime.InteropServices;
using UniPhys.Bench;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Learning;

// 実機のデバイスと物理の計算の速さを調べ、結果を Markdown の表で出力する。`verify [格子の数]` で、物理の合格基準（docs/plan/M1.md）、`fluid [格子の数]` で流体の合格基準（docs/plan/M2.md）、`field` で電磁気の合格基準（docs/plan/M5.md）、`learning` で振り子の学習の合格基準（docs/plan/M10.md の L-4）、`learning quadruped [更新の回数]` で四足歩行の学習（L-5）を測る。`learning plan <計画のファイル> [ユニット数]` で、学習の計画の段階を順に学ぶ。
Console.OutputEncoding = System.Text.Encoding.UTF8;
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
if (args is ["learning", "plan", var file, ..])
{
    LearningVerification.Plan(LearningPlan.Load(file), args.Length > 3 ? int.Parse(args[3]) : 0,
        Path.Combine("scenes", "results", $"plan-{DateTime.Now:yyyy-MM-dd_HH-mm-ss}"));
    return;
}
// learning compare <ppo|sac> [回数] [成績を測る間隔]: 振り子で、経験の数と時間を比べる
if (args is ["learning", "compare", var method, ..])
{
    LearningVerification.Pendulum("scenes", args.Length > 3 ? int.Parse(args[3]) : 200, 1, method, args.Length > 4 ? int.Parse(args[4]) : 20);
    return;
}
// learning stand <ppo|sac> [回数] [ユニット数]: 四足歩行ロボットの「立つ」段階を学ぶ
if (args is ["learning", "stand", var how, ..])
{
    var count = args.Length > 3 ? int.Parse(args[3]) : 300;
    var setup = SceneSerializer.Load(Path.Combine("scenes", "learning", "hidden-light-quadruped-1-stand.uniphys-learn.json"), out _).Learning!;
    LearningVerification.Plan(new LearningPlan([new("立つ", "", count)]) { Setups = [setup] }, args.Length > 4 ? int.Parse(args[4]) : 256,
        Path.Combine("scenes", "results", $"stand-{how}-{DateTime.Now:yyyy-MM-dd_HH-mm-ss}"), how);
    return;
}
if (args is ["learning", "quadruped", ..])
{
    LearningVerification.Quadruped("scenes", args.Length > 2 ? int.Parse(args[2]) : 1500);
    return;
}
if (args is ["learning", ..])
{
    LearningVerification.Pendulum(args.Length > 1 ? args[1] : "scenes");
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
