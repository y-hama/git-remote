using System.Globalization;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Bench;

/// <summary>1つのシーンの、細かさごとの速さと、いちばん細かい段階との差を表にする。画面の「速さと誤差を測る」と同じ測り方。</summary>
internal static class DetailVerification
{
    public static void Run(string path, int finest, double budget)
    {
        var scene = SceneSerializer.Load(path, out _);
        using var devices = new ComputeDevices();
        using var accelerator = devices.CreateAccelerator(DeviceRole.Physics);
        Mesh? Find(string file) => SceneMeshes.IsKey(file) ? scene.Meshes.GetValueOrDefault(file) : MeshFile.Load(file);
        IWorld Make(int level) => RadioWorld.Fits(scene) ? new RadioWorld(scene with { Detail = level }, accelerator, Find)
            : new SceneWorld(scene with { Detail = level }, accelerator, Find);

        Console.WriteLine($"{Path.GetFileName(path)} / {devices.DeviceFor(DeviceRole.Physics).Name} / いちばん細かい段階を {budget} 秒\n");
        Console.WriteLine("| 段階 | 格子の数（幅 mm） | 準備 s | 1ステップ ms | 実時間の割合 | 進めた時間 s | 位置の差 mm | エネルギーの差 % | 温度の差 K | 保存則のずれ % | 失敗 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |");
        static string F(double? value, double scale = 1) => value is { } v ? (v * scale).ToString("G3", CultureInfo.InvariantCulture) : "—";
        foreach (var m in DetailStudy.Run(Make, accelerator.Synchronize, finest, budget))
        {
            if (m.Failure is null && m.Grids.IsEmpty)
            {
                Console.WriteLine("\n細かさで変わる格子がないため、どの段階でも同じ。");
                break;
            }
            var grids = string.Join("、", m.Grids.Select(g => $"{g.Name.Ja} {g.Cells:N0}（{F(g.Size, 1000)}）"));
            Console.WriteLine(m.Failure is { } failure
                ? $"| {m.Level} | | | | | | | | | | {failure.Ja} |"
                : $"| {m.Level} | {grids} | {F(m.Preparation)} | {F(m.StepSeconds, 1000)} | {F(m.Speed)} | {F(m.Reached)} | {F(m.Difference?.Position, 1000)} | {F(m.Difference?.Energy, 100)} | {F(m.Difference?.Temperature)} | {F(Math.Max(m.MassError, Math.Max(m.MomentumError, m.EnergyError)), 100)} | |");
        }
    }
}
