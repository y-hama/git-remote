using UniPhys.Compute;
using UniPhys.Physics.Validation;

namespace UniPhys.Bench;

/// <summary>ミクロの合格基準（docs/plan/M3.md）を測る。</summary>
internal static class MicroVerification
{
    /// <summary>固体と液体が並んでつり合う温度を、力を打ち切る距離を変えて測り、すべてを足した時の値を見積もる（H-7）。CPU では1時間近くかかる。</summary>
    public static void Melt()
    {
        using var devices = new ComputeDevices();
        var device = devices.AcceleratorFor(DeviceRole.Physics);
        Console.WriteLine("| 打ち切り ÷ σ | つり合った温度 | 固体の割合 |\n| --- | --- | --- |");
        var points = new List<(double X, double Y)>();
        foreach (var (cutoff, across, start) in ((double, int, double)[])[(3, 5, 0.62), (4, 5, 0.58), (5, 7, 0.60)])
        {
            var last = LiquidScenarios.Melting(device, start, cutoff, across).TakeLast(4).ToArray();
            var temperature = last.Average(p => p.Temperature);
            Console.WriteLine($"| {cutoff} | {temperature:F4} | {last.Average(p => p.Solid):F2} |");
            // 打ち切った先の引力は、打ち切る距離の3乗に反比例する。
            points.Add((Math.Pow(cutoff, -3), temperature));
        }
        var (x, y) = (points.Average(p => p.X), points.Average(p => p.Y));
        var slope = points.Sum(p => (p.X - x) * (p.Y - y)) / points.Sum(p => (p.X - x) * (p.X - x));
        Console.WriteLine($"\n打ち切らない時の見積もり: {y - slope * x:F4}（公表値 約 0.69）");
    }

    public static void Run(int steps)
    {
        using var devices = new ComputeDevices();
        var device = devices.AcceleratorFor(DeviceRole.Physics);
        Console.WriteLine($"分子動力学（500 粒子、{steps} ステップ、{devices.DeviceFor(DeviceRole.Physics).Name}）\n");
        Console.WriteLine("| # | 確かめたこと | 結果 | 比べる値 | 差 | 合格とする差 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- |");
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
        Row("H-8", "岩塩の結晶の静電エネルギー（マーデルング定数）", IonScenarios.Madelung(device), IonScenarios.RockSaltConstant, 1e-4);
        foreach (var (ratio, beads, time) in ((double, int, int)[])[(1, 16, 3000), (3, 32, 2000), (10, 64, 1500)])
        {
            var (kinetic, held, exact) = PathScenarios.Oscillators(device, ratio, beads, steps: time);
            Row("H-9", $"量子的な振動子の平均エネルギー ÷ ħω（ħω/kT = {ratio}、写し {beads} 個）", kinetic + held, exact, 0.01);
        }
        var (extra, expansion) = PathScenarios.QuantumLiquid(device);
        Row("H-17", "液体アルゴンの、量子的なゆらぎで増えた運動エネルギー", extra, expansion, 0.05);
        Waves();
    }

    /// <summary>波動関数の合格基準（H-10〜H-16）だけを測る。</summary>
    public static void Waves()
    {
        using var devices = new ComputeDevices();
        var device = devices.AcceleratorFor(DeviceRole.Physics);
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
        foreach (var (spin, strength, count) in ((double, double, int)[])[(0.85, 1000, 128), (0.9, 1000, 128), (0.9, 4000, 256)])
        {
            var (vortices, feynman, _, _) = WaveScenarios.Vortices(device, spin, strength, count);
            Row("H-13", $"回る BEC の量子渦の数（回る速さはばねの振動の {spin} 倍、相互作用 {strength}）", vortices, feynman, 0.1);
        }
        Row("H-14", "2成分が分かれ始める g₁₂ ÷ √(g₁₁g₂₂)", Threshold(0.95, 1.05, r => WaveScenarios.Unmixing(device, r) > 10), 1, 0.025);
        Row("H-14", "2つの井戸の片側から移れなくなる Λ", Threshold(1.9, 2.1, r => WaveScenarios.SelfTrapping(device, r) > 0), 2, 0.025);
        var warmth = WaveScenarios.Equipartition(device);
        Row("H-15", "温度のある波の粒子の数 ÷ 厳密な値", warmth.Norm, 1, 0.025);
        Row("H-15", "温度のある波の運動エネルギー ÷ 厳密な値", warmth.Kinetic, 1, 0.025);
        foreach (var chemical in (double[])[-0.5, 0.5, 1.5])
        {
            var (density, fraction, theory) = WaveScenarios.Condensation(device, chemical);
            Row("H-16", $"1つの状態にそろう割合（密度 {density:F2}）", fraction, theory, 0.05, false);
        }

        // 成り立つ側と成り立たない側の境目を、二分法で挟む。
        double Threshold(double low, double high, Func<double, bool> holds)
        {
            for (var i = 0; i < 4; i++)
            {
                var middle = (low + high) / 2;
                (low, high) = holds(middle) ? (low, middle) : (middle, high);
            }
            return (low + high) / 2;
        }
    }

    private static void Row(string id, string what, double value, double expected, double limit, bool relative = true)
    {
        var difference = relative ? value / expected - 1 : value - expected;
        Console.WriteLine($"| {id} | {what} | {value:G5} | {expected:G5} | {(relative ? $"{difference:P2}" : $"{difference:G3}")} | {(relative ? $"{limit:P2}" : $"{limit:G3}")} |");
    }
}
