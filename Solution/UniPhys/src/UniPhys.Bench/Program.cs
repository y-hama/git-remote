using System.Runtime.InteropServices;
using UniPhys.Bench;
using UniPhys.Compute;

// 実機のデバイスと物理の計算の速さを調べ、結果を Markdown の表で出力する。`verify [格子の数]` で、物理の合格基準（docs/plan/M1.md）、`fluid [格子の数]` で流体の合格基準（docs/plan/M2.md）、`micro [ステップの数]` でミクロの合格基準（docs/plan/M3.md）、`micro melt` で融点、`micro waves` で波動関数だけ、`field` で電磁気の合格基準（docs/plan/M5.md）、`learning` で振り子の学習の合格基準（docs/plan/M10.md の L-4）、`learning quadruped [更新の回数]` で四足歩行の学習（L-5）を測る。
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
if (args is ["micro", "waves"])
{
    MicroVerification.Waves();
    return;
}
if (args is ["micro", "melt"])
{
    MicroVerification.Melt();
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
if (args is ["merger"])
{
    MergerVerification.Run();
    return;
}
if (args is ["micro", ..])
{
    MicroVerification.Run(args.Length > 1 ? int.Parse(args[1]) : 48_000);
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
