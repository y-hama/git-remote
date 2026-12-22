using System.Runtime.InteropServices;
using UniPhys.Compute;

// 実機のデバイスを調べ、結果を Markdown の表で出力する。
Console.OutputEncoding = System.Text.Encoding.UTF8;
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
