using System.Diagnostics;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Bench;

/// <summary>2つのゴム球が触れている間の、物理の計算の速さ。デモシーン m1-rubber と同じ大きさと速さで測る。</summary>
internal static class PhysicsSpeed
{
    public static void Run(ComputeDevices devices)
    {
        Console.WriteLine("\n半径 10 cm のゴム球2つの衝突（近づく速さ 6 m/s、FP32）。実時間の割合が 1 以上なら、現実と同じ速さで動かせる。\n");
        Console.WriteLine("| デバイス | 解き方 | 半径あたりの格子 | 格子の数 | 1ステップ ms | 時間刻み ms | 実時間の割合 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- |");
        foreach (var device in devices.Devices.Where(d => d.IsUsable))
            foreach (var cells in device.Kind == DeviceKind.Cpu ? new[] { 6 } : [6, 10, 16, 24])
            {
                Row(device, devices.Accelerator(device), "GPR", cells, (a, b, s, h, o, g, r) => new ElasticField(a, b, s, h, o, g, r));
                Row(device, devices.Accelerator(device), "MPM", cells, (a, b, s, h, o, g, r) => new MpmField(a, b, s, h, o, g, r));
            }
    }

    private static void Row(DeviceInfo device, Accelerator accelerator, string method, int cells, ElasticFieldFactory create)
    {
        const double radius = 0.1;
        ContinuumBody Ball(double x, double speed)
        {
            var center = new Vector3D(x, 0, 0);
            return new(Scenarios.Rubber, p => (p - center).Length < radius, center - Vector3D.One * radius, center + Vector3D.One * radius, _ => new(speed, 0, 0));
        }
        try
        {
            using var field = create(accelerator, [Ball(-1.02 * radius, 3), Ball(1.02 * radius, -3)], [false, false], radius / cells, null, Vector3D.Zero, null);
            // 初めの数ステップは、カーネルの準備を含む。
            for (var i = 0; i < 4; i++)
                field.Step();
            var clock = Stopwatch.StartNew();
            var steps = 0;
            while (clock.Elapsed.TotalSeconds < 2 && steps < 400)
            {
                field.Step();
                steps++;
            }
            var each = clock.Elapsed.TotalSeconds / steps;
            Console.WriteLine($"| {device.Name} | {method} | {cells} | {field.Cells:N0} | {each * 1000:F2} | {field.TimeStep * 1000:F4} | {field.TimeStep / each:G2} |");
        }
        catch (Exception e)
        {
            // 1つのデバイスの不具合で、残りの計測を止めない。
            Console.WriteLine($"| {device.Name} | {method} | {cells} | | 失敗: {e.Message} | | |");
        }
    }
}
