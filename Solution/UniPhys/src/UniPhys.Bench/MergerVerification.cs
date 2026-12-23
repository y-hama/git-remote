using UniPhys.Compute;
using UniPhys.Physics.Validation;

namespace UniPhys.Bench;

/// <summary>数値相対論の合格基準（docs/plan/M9.md）のうち、時間のかかるものを測る。</summary>
internal static class MergerVerification
{
    public static void Run()
    {
        using var devices = new ComputeDevices();
        var device = devices.AcceleratorFor(DeviceRole.Physics);
        Console.WriteLine("| # | 確かめたこと | 結果 | 比べる値 | 差 | 合格とする差 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- |");
        foreach (var cells in (int[])[48, 64, 80])
        {
            var (turn, lost) = SpacetimeScenarios.Merge(device, cells);
            MicroVerification.Row("Q-4", $"合体した後の自転（{cells} 格子）", turn, 0.69, 0.02, false);
            MicroVerification.Row("Q-5", $"失った質量の割合（{cells} 格子）", lost, 0.027, 0.01, false);
        }
        var (pitch, fade) = SpacetimeScenarios.HeadOn(device);
        MicroVerification.Row("Q-6", "鳴り終わりの角振動数 × M", pitch, 0.3737, 0.05);
        MicroVerification.Row("Q-6", "弱まる速さ × M", fade, 0.089, 0.1);
    }
}
