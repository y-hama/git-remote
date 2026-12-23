namespace UniPhys.Core;

/// <summary>一様に膨張する宇宙。大きさの倍率 a は、今を1とする。式は Friedmann 方程式。</summary>
/// <param name="hubble">今の膨張の速さ（ハッブル定数） [1/s]。</param>
/// <param name="matter">物質の割合 Ωm。原子と暗黒物質の和。</param>
/// <param name="dark">暗黒エネルギーの割合 ΩΛ。</param>
/// <param name="radiation">光の割合 Ωr。</param>
public sealed class Cosmology(double hubble, double matter, double dark, double radiation = 0)
{
    /// <summary>100万パーセク [m]。</summary>
    public const double Megaparsec = 3.0856775814913673e22;

    public double Matter => matter;
    public double Dark => dark;
    /// <summary>曲がりの割合。0 なら空間は平ら。</summary>
    public double Curvature => 1 - matter - dark - radiation;
    /// <summary>今の、物質の平均の密度 [kg/m³]。</summary>
    public double Density => matter * 3 * hubble * hubble / (8 * Math.PI * StarField.Gravity);

    /// <summary>倍率 a の時の、膨張の速さ ȧ/a [1/s]。</summary>
    public double Rate(double a) => hubble * Math.Sqrt(Math.Max(0, Square(a)));

    private double Square(double a) => (radiation / a + matter) / (a * a * a) + Curvature / (a * a) + dark;

    /// <summary>始まり（a = 0）から倍率 a になるまでの時間 [s]。</summary>
    public double Age(double a)
    {
        // a = u² と置くと、始まりの近くでも滑らかになる。
        const int parts = 400;
        double f(double u) => u == 0 ? 0 : 2 / (u * Rate(u * u));
        return Simpson(f, Math.Sqrt(a), parts);
    }

    /// <summary>始まりから time 秒後の倍率。</summary>
    public double Scale(double time)
    {
        var a = Math.Pow(1.5 * hubble * Math.Sqrt(Math.Max(matter, 1e-3)) * time, 2.0 / 3);
        for (var i = 0; i < 60; i++)
        {
            var step = (time - Age(a)) * a * Rate(a);
            a = Math.Clamp(a + step, a / 2, a * 2);
            if (Math.Abs(step) < 1e-13 * a)
                break;
        }
        return a;
    }

    /// <summary>小さなむらが育つ割合。今を1とする。光の割合は 0 とみなす。</summary>
    public double Growth(double a) => Grown(a) / Grown(1);

    /// <summary>むらの育つ速さ d ln D / d ln a。</summary>
    public double GrowthRate(double a) => Math.Log(Grown(a * 1.001) / Grown(a / 1.001)) / (2 * Math.Log(1.001));

    private double Grown(double a) => Rate(a) / hubble * Simpson(u => u == 0 ? 0 : 2 * u / Math.Pow(u * u * Rate(u * u) / hubble, 3), Math.Sqrt(a), 400);

    /// <summary>倍率 a の時に出て今届いた光が、旅してきた道の、今の長さ [m]。空間が平らな時の値。</summary>
    public double Distance(double a)
    {
        const double light = 299_792_458;
        return Simpson(u => 2 * light / (u * u * u * Rate(u * u)), 1, 2000, Math.Sqrt(a));
    }

    private static double Simpson(Func<double, double> f, double end, int parts, double start = 0)
    {
        var (h, sum) = ((end - start) / parts, f(start) + f(end));
        for (var i = 1; i < parts; i++)
            sum += f(start + i * h) * (i % 2 == 1 ? 4 : 2);
        return sum * h / 3;
    }
}
