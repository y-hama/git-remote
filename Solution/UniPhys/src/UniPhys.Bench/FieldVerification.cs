using UniPhys.Compute;
using UniPhys.Physics.Validation;

namespace UniPhys.Bench;

/// <summary>電磁気の合格基準（docs/plan/M5.md）を測る。</summary>
internal static class FieldVerification
{
    public static void Run()
    {
        using var devices = new ComputeDevices();
        var device = devices.AcceleratorFor(DeviceRole.Physics);
        Console.WriteLine("| # | 確かめたこと | 結果 | 比べる値 | 差 | 合格とする差 |");
        Console.WriteLine("| --- | --- | --- | --- | --- | --- |");
        Row("K-1", "金属の箱の中で響く振動数 ÷ 厳密解", FieldScenarios.Cavity(device), 1, 0.005);
        var (power, pattern) = FieldScenarios.Dipole(device);
        Row("K-2", "双極子が放射する電力 ÷ ラーモアの公式", power, 1, 0.02);
        Row("K-3", "放射の強さの、sin²θ からのずれの最大", pattern, 0, 0.02, false);
        var (energy, charge, heat) = FieldScenarios.Balance(device);
        Row("K-4", $"エネルギーの収支のずれ ÷ した仕事（仕事の {heat:P0} が熱になるシーン）", energy, 0, 1e-4, false);
        Row("K-5", "ガウスの法則のずれ ÷ 電荷", charge, 0, 1e-4, false);
        Row("K-6", "端から戻る波の振幅", FieldScenarios.Echo(device), 0, 1e-3, false);
        foreach (var fineness in (int[])[10, 20, 40])
        {
            var (reflected, passed) = FieldScenarios.Slab(device, fineness);
            Row("K-7", $"誘電体の板で反射する割合のずれの最大（板の中の最も短い波長に {fineness} 格子）", reflected, 0, 0.01, false);
            Row("K-7", $"誘電体の板を透過する割合のずれの最大（同）", passed, 0, 0.01, false);
        }
        Row("K-8", "導体に染み込む深さ ÷ 厳密解", FieldScenarios.SkinDepth(device), 1, 0.02);
        Row("K-9", "16 格子離れた2つの電荷が引き合う力 ÷ クーロンの法則（Maxwell 方程式）", FieldScenarios.Coulomb(device), 1, 0.01);
        Row("K-10", "一定の電流を流した正方形の輪の中心の磁場 ÷ ビオ–サバールの法則（Maxwell 方程式）", FieldScenarios.SquareLoop(device), 1, 0.01);
        Row("K-10", "輪の軸の上の磁場のずれの最大（準静的極限）", FieldScenarios.LoopAxis(), 0, 0.01, false);
        Row("K-11", "磁石が輪を通り抜ける時の電圧のずれ ÷ 最大の電圧", FieldScenarios.Faraday(), 0, 0.01, false);
        Row("—", "銅の輪を落ちる磁石の、エネルギーの収支のずれ ÷ 熱", FieldScenarios.FallingMagnet().Energy, 0, 1e-3, false);
        foreach (var speed in (double[])[0.001, 0.9])
        {
            var (radius, period) = FieldScenarios.Cyclotron(speed);
            Row("K-12", $"磁場の中で回る半径 ÷ 厳密解（光速の {speed} 倍）", radius, 1, 0.001);
            Row("K-12", "回る周期 ÷ 厳密解（同）", period, 1, 0.001);
        }
    }

    private static void Row(string id, string what, double value, double expected, double limit, bool relative = true)
    {
        var difference = relative ? value / expected - 1 : value - expected;
        Console.WriteLine($"| {id} | {what} | {value:G5} | {expected:G5} | {(relative ? $"{difference:P2}" : $"{difference:G3}")} | {(relative ? $"{limit:P2}" : $"{limit:G3}")} |");
    }
}
