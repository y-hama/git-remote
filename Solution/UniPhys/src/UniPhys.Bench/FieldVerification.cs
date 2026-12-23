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
        MicroVerification.Row("K-9", "16 格子離れた2つの電荷が引き合う力 ÷ クーロンの法則（Maxwell 方程式）", FieldScenarios.Coulomb(device), 1, 0.01);
        MicroVerification.Row("K-10", "一定の電流を流した正方形の輪の中心の磁場 ÷ ビオ–サバールの法則（Maxwell 方程式）", FieldScenarios.SquareLoop(device), 1, 0.01);
        MicroVerification.Row("K-10", "輪の軸の上の磁場のずれの最大（準静的極限）", FieldScenarios.LoopAxis(), 0, 0.01, false);
        MicroVerification.Row("K-11", "磁石が輪を通り抜ける時の電圧のずれ ÷ 最大の電圧", FieldScenarios.Faraday(), 0, 0.01, false);
        MicroVerification.Row("—", "銅の輪を落ちる磁石の、エネルギーの収支のずれ ÷ 熱", FieldScenarios.FallingMagnet().Energy, 0, 1e-3, false);
        foreach (var speed in (double[])[0.001, 0.9])
        {
            var (radius, period) = FieldScenarios.Cyclotron(speed);
            MicroVerification.Row("K-12", $"磁場の中で回る半径 ÷ 厳密解（光速の {speed} 倍）", radius, 1, 0.001);
            MicroVerification.Row("K-12", "回る周期 ÷ 厳密解（同）", period, 1, 0.001);
        }
        foreach (var cells in (int[])[16, 32, 64])
            MicroVerification.Row("K-13", $"磁力線を伝わる波の速さ ÷ 厳密解（波長あたり {cells} 格子）", PlasmaScenarios.Alfven(device, cells).Speed, 1, 0.01);
        foreach (var cells in (int[])[64, 128])
            MicroVerification.Row("K-14", $"Orszag–Tang 渦の圧力の、{cells}² 格子と {2 * cells}² 格子の差の平均（公表値との比較は保留）", PlasmaScenarios.Refinement(device, cells), 0, 0.05, false);
        MicroVerification.Row("K-15", "磁場のある衝撃波管の、一様な所の値のずれの最大", PlasmaScenarios.ShockTube(device), 0, 0.01, false);
        foreach (var cells in (int[])[32, 64])
            MicroVerification.Row("K-21", $"すれ違う流れの境目で、最も速く育つ波の育つ速さ × a ÷ U（波長あたり {cells} 格子）", PlasmaScenarios.Growth(device, cells), 0.1897, 0.05);
        MicroVerification.Row("K-22", "磁力線を伝わる波が流れの 1.1 倍の速さの時の、同じ値（0 より小さければ、揺れは弱まる）", Math.Max(0, PlasmaScenarios.Held(device, 64)), 0, 0.05 * 0.1897, false);
        foreach (var cells in (int[])[200, 400, 800])
            MicroVerification.Row("L-8", $"光速の 0.71 倍で噴き出す衝撃波管の、一様な所の値のずれの最大（{cells} 格子）", RelativisticScenarios.ShockTube(device, cells).Worst, 0, 0.01, false);
        foreach (var (shear, ahead) in (ReadOnlySpan<(bool, bool)>)[(true, true), (true, false), (false, true), (false, false)])
        {
            var (speed, exact, _) = RelativisticScenarios.ElasticWave(device, 0.8, shear, ahead);
            MicroVerification.Row("L-9", $"光速の 0.8 倍で動く固体の{(shear ? "横" : "縦")}波の速さ ÷ 速度の合成則（{(ahead ? "前" : "後ろ")}向き）", speed / exact, 1, 0.01);
        }
        var (gamma, expected, _) = RelativisticScenarios.Spaceship(device);
        MicroVerification.Row("L-10", "ベルの宇宙船をつなぐ物質のローレンツ因子 ÷ 厳密解", gamma / expected, 1, 0.01);
        MicroVerification.Row("M-1", "水星の近日点が100年に回る角 [秒角]", GravityScenarios.Mercury(), 42.98, 0.001);
        MicroVerification.Row("M-2", "連星の近点の移動 ÷ 理論値", GravityScenarios.BinaryPrecession(), 1, 0.01);
        MicroVerification.Row("M-3", "太陽の縁をかすめる光が曲がる角 [秒角]", GravityScenarios.SunDeflection(), 1.7512, 0.01);
        MicroVerification.Row("M-4", "太陽の近くを通る電波の遅れ ÷ 理論値", GravityScenarios.Shapiro(), 1, 0.01);
        MicroVerification.Row("M-5", "GPS 衛星の時計が1日に進む時間 [μs]", GravityScenarios.Navigation(), 38.5, 0.01);
        var (geodetic, dragging) = GravityScenarios.GravityProbe();
        MicroVerification.Row("M-6", "人工衛星のジャイロの測地歳差 [ミリ秒角/年]", geodetic, 6604, 0.01);
        MicroVerification.Row("M-6", "人工衛星のジャイロの、慣性系の引きずり [ミリ秒角/年]", dragging, 40.8, 0.01);
        var (sent, loss) = GravityScenarios.Waves();
        MicroVerification.Row("M-7", "重力波が運び去るエネルギー ÷ 理論値", sent, 1, 0.01);
        MicroVerification.Row("M-7", "軌道が失うエネルギー ÷ 重力波のエネルギー", loss, 1, 0.01);
        MicroVerification.Row("M-8", "連星の間隔が縮む速さ ÷ 理論値", GravityScenarios.Inspiral(), 1, 0.01);
    }
}
