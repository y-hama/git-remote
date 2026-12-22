using System.Globalization;

namespace UniPhys.Frontend.Services;

/// <summary>数値の表示の形。</summary>
public static class Numbers
{
    /// <summary>小数4桁まで。それでは有効な桁が残らない大きさの時は、指数で表す。</summary>
    public static string Text(double value) =>
        value.ToString(value != 0 && Math.Abs(value) is < 0.01 or >= 1e6 ? "0.###E+0" : "0.####", CultureInfo.InvariantCulture);

    /// <summary>ベクトルの成分。0 のはずの成分に残る丸め誤差は、0 と表す。</summary>
    public static string Component(double value) => value.ToString("0.####", CultureInfo.InvariantCulture) is var text && text == "-0" ? "0" : text;
}
