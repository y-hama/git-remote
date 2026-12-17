using System.Globalization;
namespace Env3D.UI.Services;

public static class Format
{
    public static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    public static string N(double v) => v.ToString("R", Inv);
    public static string Fixed(double v, int d) => v.ToString("F" + d, Inv);

    /// <summary>JS の toPrecision 相当 (有効桁数)。</summary>
    public static string Precision(double v, int digits)
    {
        if (v == 0) return "0";
        var e = (int)Math.Floor(Math.Log10(Math.Abs(v)));
        if (e < -6 || e >= digits) return Exp(v, digits - 1);
        return Math.Round(v, Math.Max(0, digits - 1 - e)).ToString("F" + Math.Max(0, digits - 1 - e), Inv);
    }

    /// <summary>JS の toExponential 相当。</summary>
    public static string Exp(double v, int d)
    {
        var s = v.ToString((d > 0 ? "0." + new string('0', d) : "0") + "e+0", Inv);
        return s;
    }

    public static string Duration(double sec)
    {
        if (!double.IsFinite(sec) || sec < 0) return "—";
        if (sec < 1) return I18n.T("duration.underSecond");
        var s = (int)Math.Round(sec);
        if (s < 60) return I18n.T("duration.seconds", ("s", s));
        if (s < 3600) return I18n.T("duration.minutes", ("m", s / 60), ("s", s % 60));
        return I18n.T("duration.hours", ("h", s / 3600), ("m", s % 3600 / 60));
    }
}
