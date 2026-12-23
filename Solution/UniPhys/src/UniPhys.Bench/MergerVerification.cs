using UniPhys.Compute;
using UniPhys.Core;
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

        var star = new RelativisticStar(1.28e-3);
        double Pitch(double square) => Math.Sqrt(square) / (2 * Math.PI * RelativisticStar.Second);
        MicroVerification.Row("Q-7", "釣り合った星の質量（太陽を 1）", star.Mass, 1.4, 0.001);
        MicroVerification.Row("Q-7", "同じ星の半径 [km]", star.Radius * RelativisticStar.Meter / 1e3, 14.15, 0.001);
        MicroVerification.Row("Q-7", "小さな揺れの式から求めた振動数 [Hz]", Pitch(star.Pulse()), 1450, 0.01);
        MicroVerification.Row("Q-7", "同じく、2番めの揺れ [Hz]", Pitch(star.Pulse(1)), 3958, 0.01);
        foreach (var cells in (int[])[48, 64])
        {
            var signal = NeutronStarScenarios.Breathe(device, star, cells, 0.01, 430);
            var turn = NeutronStarScenarios.Pitch([.. signal.Where(s => s.Time > 30)], 0.03, 0.06);
            MicroVerification.Row("Q-8", $"時空と一緒に解いた時の振動数 [Hz]（{cells} 格子）", Pitch(turn * turn), Pitch(star.Pulse()), 0.02);
            MicroVerification.Row("Q-9", $"つぶれてできたブラックホールの質量 ÷ 始めの質量（{cells} 格子）", NeutronStarScenarios.Collapse(device, cells).Mass, 1, 0.01);
        }
    }
}
