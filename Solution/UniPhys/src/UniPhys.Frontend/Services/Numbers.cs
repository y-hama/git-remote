using System.Globalization;

namespace UniPhys.Frontend.Services;

/// <summary>数値の表示の形。</summary>
public static class Numbers
{
    /// <summary>有効な桁がおよそ6桁になるように、小数は4桁まで表す。それで足りない大きさの時は、指数で表す。</summary>
    public static string Text(double value) =>
        value.ToString(value != 0 && Math.Abs(value) is < 0.01 or >= 1e6 ? "0.###E+0" : Digits(value), CultureInfo.InvariantCulture);

    private static string Digits(double value) => Math.Abs(value) switch { < 100 => "0.####", < 1000 => "0.###", < 10_000 => "0.##", _ => "0.#" };

    /// <summary>入力欄の値。数だけでなく、四則と括弧の式（「1.5+0.2」「90/4」）も受け付ける。</summary>
    public static bool TryParse(string text, out double value)
    {
        if (double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value))
            return true;
        var at = 0;
        var source = text.Replace(" ", "");
        return Sum(source, ref at, out value) && at == source.Length && double.IsFinite(value);
    }

    private static bool Sum(string s, ref int at, out double value)
    {
        if (!Product(s, ref at, out value))
            return false;
        while (at < s.Length && s[at] is '+' or '-')
        {
            var minus = s[at++] == '-';
            if (!Product(s, ref at, out var next))
                return false;
            value += minus ? -next : next;
        }
        return true;
    }

    private static bool Product(string s, ref int at, out double value)
    {
        if (!Factor(s, ref at, out value, 0))
            return false;
        while (at < s.Length && s[at] is '*' or '/')
        {
            var divide = s[at++] == '/';
            if (!Factor(s, ref at, out var next, 0))
                return false;
            value = divide ? value / next : value * next;
        }
        return true;
    }

    private static bool Factor(string s, ref int at, out double value, int depth)
    {
        value = 0;
        if (at >= s.Length || depth > 32)
            return false;
        if (s[at] is '+' or '-')
        {
            var minus = s[at++] == '-';
            if (!Factor(s, ref at, out value, depth + 1))
                return false;
            value = minus ? -value : value;
            return true;
        }
        if (s[at] == '(')
        {
            at++;
            return Sum(s, ref at, out value) && at < s.Length && s[at++] == ')';
        }
        var start = at;
        while (at < s.Length && (char.IsAsciiDigit(s[at]) || s[at] == '.'))
            at++;
        if (at < s.Length && s[at] is 'e' or 'E')
        {
            at++;
            if (at < s.Length && s[at] is '+' or '-')
                at++;
            while (at < s.Length && char.IsAsciiDigit(s[at]))
                at++;
        }
        return double.TryParse(s.AsSpan(start, at - start), NumberStyles.Float, CultureInfo.InvariantCulture, out value);
    }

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
