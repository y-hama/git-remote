using UniPhys.Compute;
using UniPhys.Physics.Validation;

namespace UniPhys.Bench;

/// <summary>ミクロの合格基準（docs/plan/M3.md）を測る。</summary>
internal static class MicroVerification
{
    public static void Run(int steps)
    {
        using var devices = new ComputeDevices();
        var device = devices.AcceleratorFor(DeviceRole.Physics);
        Console.WriteLine($"分子動力学（500 粒子、{steps} ステップ、{devices.DeviceFor(DeviceRole.Physics).Name}）\n");
        Console.WriteLine("| # | 確かめたこと | 結果 | 比べる値 | 差 | 合格とする差 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- |");
        static void Row(string id, string what, double value, double expected, double limit, bool relative = true)
        {
            var difference = relative ? value / expected - 1 : value - expected;
            Console.WriteLine($"| {id} | {what} | {value:G5} | {expected:G5} | {(relative ? $"{difference:P2}" : $"{difference:G3}")} | {(relative ? $"{limit:P2}" : $"{limit:G3}")} |");
        }
        foreach (var (density, temperature, energy, pressure, diffusion) in ((double, double, double, double, double)[])[(0.776, 0.851, -5.517, 0.030, 0.061), (0.820, 0.852, -5.803, 0.573, 0.048), (0.860, 0.849, -6.027, 1.282, 0.035)])
        {
            var s = LiquidScenarios.Measure(device, density, temperature, steps: steps);
            var where = $"（密度 {density}、温度 {s.Temperature:F4}）";
            Row("H-1", "内部エネルギー" + where, s.Energy, energy, 0.005);
            Row("H-1", "圧力" + where, s.Pressure, pressure, 0.05, false);
            Row("H-2", "⟨v⁴⟩/⟨v²⟩²" + where, s.Shape * 5 / 3, 5.0 / 3, 0.01);
            Row("H-3", "全エネルギーの変化 ÷ 初めの値" + where, s.EnergyDrift, 0, 1e-4, false);
            Row("H-4", "拡散係数" + where, s.Diffusion, diffusion, 0.05);
            Row("H-5", "動径分布関数から求めたエネルギー" + where, s.FromDistribution, s.Energy, 0.005);
        }
        var (cold, warm) = (LiquidScenarios.Measure(device, 0.82, 0.8, steps: steps), LiquidScenarios.Measure(device, 0.82, 0.9, steps: steps));
        var slope = 1.5 + (warm.Energy - cold.Energy) / (warm.Temperature - cold.Temperature);
        Row("H-6", "比熱（ゆらぎ。比べる値は温度の差から）", (cold.HeatCapacity + warm.HeatCapacity) / 2, slope, 0.05);
        Console.WriteLine("\n波動関数\n");
        Console.WriteLine("| # | 確かめたこと | 結果 | 比べる値 | 差 | 合格とする差 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- |");
        var free = WaveScenarios.FreePacket(device);
        Row("H-10", "自由な波束の広がり ÷ 理論", free.Width, 1, 0.001);
        var coherent = WaveScenarios.CoherentState(device);
        Row("H-10", "コヒーレント状態の軌道のずれ ÷ 振れ幅", coherent.Path, 0, 0.001, false);
        foreach (var (height, thick) in ((double, double)[])[(2.5, 0.75), (1.5, 1.5), (3, 0.25)])
        {
            var (passed, theory) = WaveScenarios.Tunneling(device, 2, height, thick);
            Row("H-11", $"壁を通り抜ける割合（波のエネルギー 2、壁の高さ {height}、厚さ {thick}）", passed, theory, 0.005, false);
        }
        var trap = WaveScenarios.ThomasFermi(device);
        Row("H-12", "閉じ込めた BEC の化学ポテンシャル ÷ Thomas–Fermi", trap.Chemical, 1, 0.01);
        Row("H-12", "閉じ込めた BEC の半径 ÷ Thomas–Fermi", trap.Radius, 1, 0.01);
    }
}
