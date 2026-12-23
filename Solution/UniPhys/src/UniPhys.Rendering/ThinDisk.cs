namespace UniPhys.Rendering;

/// <summary>
/// ブラックホールのまわりの、薄くて光を通さない降着円盤（Novikov–Thorne、Page–Thorne の解）。
/// ガスはほぼ円軌道を回り、落ちながら失うエネルギーを、その場で黒体の光として出す。長さは質量を1とする。
/// </summary>
/// <param name="spin">質量あたりの角運動量 ÷ 質量。円盤と同じ向きに回る時を正とする。</param>
public sealed class ThinDisk(double spin)
{
    /// <summary>最も内側の安定な円軌道の半径。円盤はここで終わる。</summary>
    public double Inner { get; } = InnermostStable(spin);

    public static double InnermostStable(double a)
    {
        var z1 = 1 + Math.Cbrt(1 - a * a) * (Math.Cbrt(1 + a) + Math.Cbrt(1 - a));
        var z2 = Math.Sqrt(3 * a * a + z1 * z1);
        return 3 + z2 - Math.Sign(a) * Math.Sqrt((3 - z1) * (3 + z1 + 2 * z2));
    }

    /// <summary>円軌道の、質量あたりのエネルギー。</summary>
    public static double Energy(double a, double r) => (1 - 2 / r + a / Math.Pow(r, 1.5)) / Math.Sqrt(1 - 3 / r + 2 * a / Math.Pow(r, 1.5));

    /// <summary>円盤の片面が、面積と時間あたりに出すエネルギー。1秒に落ちる質量を1とする。</summary>
    public double Flux(double r)
    {
        if (r <= Inner)
            return 0;
        var (x, x0, a) = (Math.Sqrt(r), Math.Sqrt(Inner), spin);
        var third = Math.Acos(a) / 3;
        double[] roots = [2 * Math.Cos(third - Math.PI / 3), 2 * Math.Cos(third + Math.PI / 3), -2 * Math.Cos(third)];
        var sum = x - x0 - 1.5 * a * Math.Log(x / x0);
        for (var i = 0; i < 3; i++)
        {
            var (p, q, s) = (roots[i], roots[(i + 1) % 3], roots[(i + 2) % 3]);
            // 回転が無い時は、根の1つが 0 になり、その項は消える。
            if (Math.Abs(p) > 1e-9)
                sum -= 3 * (p - a) * (p - a) / (p * (p - q) * (p - s)) * Math.Log((x - p) / (x0 - p));
        }
        return 3 / (8 * Math.PI * r) * sum / (x * x * (x * x * x - 3 * x + 2 * a));
    }

    /// <summary>円盤の温度 ÷ 最も熱い所の温度を、内側から outer まで対数の間隔で count 個。</summary>
    public double[] Temperatures(double outer, int count)
    {
        var peak = Enumerable.Range(1, 4000).Max(i => Flux(Inner * Math.Pow(20, i / 4000.0)));
        return [.. Enumerable.Range(0, count).Select(i => Math.Pow(Flux(Inner * Math.Pow(outer / Inner, (double)i / (count - 1))) / peak, 0.25))];
    }
}
