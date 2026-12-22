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
        MicroVerification.Row("K-1", "金属の箱の中で響く振動数 ÷ 厳密解", FieldScenarios.Cavity(device), 1, 0.005);
        var (power, pattern) = FieldScenarios.Dipole(device);
        MicroVerification.Row("K-2", "双極子が放射する電力 ÷ ラーモアの公式", power, 1, 0.02);
        MicroVerification.Row("K-3", "放射の強さの、sin²θ からのずれの最大", pattern, 0, 0.02, false);
        var (energy, charge, heat) = FieldScenarios.Balance(device);
        MicroVerification.Row("K-4", $"エネルギーの収支のずれ ÷ した仕事（仕事の {heat:P0} が熱になる場面）", energy, 0, 1e-4, false);
        MicroVerification.Row("K-5", "ガウスの法則のずれ ÷ 電荷", charge, 0, 1e-4, false);
        MicroVerification.Row("K-6", "端から戻る波の振幅", FieldScenarios.Echo(device), 0, 1e-3, false);
        foreach (var fineness in (int[])[10, 20, 40])
        {
            var (reflected, passed) = FieldScenarios.Slab(device, fineness);
            MicroVerification.Row("K-7", $"誘電体の板で反射する割合のずれの最大（板の中の最も短い波長に {fineness} 格子）", reflected, 0, 0.01, false);
            MicroVerification.Row("K-7", $"誘電体の板を透過する割合のずれの最大（同）", passed, 0, 0.01, false);
        }
        MicroVerification.Row("K-8", "導体に染み込む深さ ÷ 厳密解", FieldScenarios.SkinDepth(device), 1, 0.02);
    }
}
