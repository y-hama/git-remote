using System.Globalization;

namespace UniPhys.Frontend.Services;

/// <summary>数値の表示の形。</summary>
public static class Numbers
{
    /// <summary>有効な桁がおよそ6桁になるように、小数は4桁まで表す。それで足りない大きさの時は、指数で表す。</summary>
    public static string Text(double value) =>
        value.ToString(value != 0 && Math.Abs(value) is < 0.01 or >= 1e6 ? "0.###E+0" : Digits(value), CultureInfo.InvariantCulture);

    private static string Digits(double value) => Math.Abs(value) switch { < 100 => "0.####", < 1000 => "0.###", < 10_000 => "0.##", _ => "0.#" };

    /// <summary>時刻。長くなったら日や年で表す。</summary>
    public static string Clock(double seconds, string days, string years) =>
        seconds is > 0 and < 1e-3 ? Short(seconds)
        : seconds < 1e5 ? $"{seconds.ToString("0.000", CultureInfo.InvariantCulture)} s"
        : seconds < 1000 * 86400 ? $"{(seconds / 86400).ToString("0.00", CultureInfo.InvariantCulture)} {days}"
        : seconds > 1e5 * 31_557_600 ? $"{(seconds / 31_557_600).ToString("N0", CultureInfo.InvariantCulture)} {years}"
        : $"{(seconds / 31_557_600).ToString("0.000", CultureInfo.InvariantCulture)} {years}";

    /// <summary>1秒より短い時間。</summary>
    public static string Short(double seconds)
    {
        var (unit, size) = Math.Abs(seconds) switch { >= 1e-3 or 0 => ("ms", 1e-3), >= 1e-6 => ("µs", 1e-6), >= 1e-9 => ("ns", 1e-9), >= 1e-12 => ("ps", 1e-12), _ => ("fs", 1e-15) };
        return $"{(seconds / size).ToString("0.###", CultureInfo.InvariantCulture)} {unit}";
    }

    /// <summary>ベクトルの成分。速度では、どの成分も小さい時に、動き始めが見えるように指数で表す。0 のはずの成分に残る丸め誤差は、0 と表す。</summary>
    /// <param name="largest">同じ速度の、最も大きい成分の大きさ。省くと、小さい値を 0 と表す。</param>
    public static string Component(double value, double largest = 1) =>
        largest is >= 1e-12 and < 0.01 ? (Math.Abs(value) < 1e-6 * largest ? "0" : value.ToString("0.##E+0", CultureInfo.InvariantCulture))
        : value.ToString(Math.Abs(value) >= 1e6 ? "0.##E+0" : Digits(value), CultureInfo.InvariantCulture) is var text && text == "-0" ? "0" : text;
}
