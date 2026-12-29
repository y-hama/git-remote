namespace UniPhys.Physics.Common;

/// <summary>
/// 熱の出入り無しに押し縮める、または広げる理想気体。定圧比熱が温度で変わってもよい。
/// </summary>
/// <remarks>
/// 定積比熱 cv(T) = cp(T) − R。断熱の式は ∫ cv(T)/T dT = R ln(体積の比) で、表の区間ごとに式で積分できる。
/// cp が一定なら、圧力 × 体積^γ が一定という式と同じになる。表の範囲の外は、端の値を使う。
/// </remarks>
public sealed class GasAdiabat
{
    private readonly double[] at, heat;
    private readonly double gas, start;

    /// <param name="capacity">定圧比熱 [J/(kg·K)] の温度の表。</param>
    /// <param name="gasConstant">1 kg あたりの気体定数 R [J/(kg·K)]。</param>
    /// <param name="temperature">初めの温度 [K]。</param>
    public GasAdiabat(HeatCurve capacity, double gasConstant, double temperature)
    {
        var rows = capacity.Rows.ToArray();
        (at, heat) = (Array.ConvertAll(rows, r => r.Temperature), Array.ConvertAll(rows, r => r.Value - gasConstant));
        if (heat.Any(v => !(v > 0)) || !(temperature > 0))
            throw new ArgumentException("定圧比熱は気体定数より大きく、温度は正にしてください", nameof(capacity));
        (gas, start) = (gasConstant, temperature);
    }

    /// <summary>空気の1 kg あたりの気体定数 [J/(kg·K)]（モル質量 28.9647 g/mol）。</summary>
    public const double Air = 287.047;

    /// <summary>定積比熱 [J/(kg·K)]。</summary>
    public double Constant(double temperature)
    {
        var i = Array.BinarySearch(at, temperature);
        if (i >= 0)
            return heat[i];
        i = ~i;
        return i == 0 ? heat[0] : i == at.Length ? heat[^1] : heat[i - 1] + (heat[i] - heat[i - 1]) * (temperature - at[i - 1]) / (at[i] - at[i - 1]);
    }

    /// <summary>比熱比 γ = cp ÷ cv。</summary>
    public double Ratio(double temperature) => 1 + gas / Constant(temperature);

    /// <summary>体積が初めの 1/squeeze 倍になった時の温度 [K]。</summary>
    public double Temperature(double squeeze)
    {
        var target = gas * Math.Log(squeeze);
        // ∫ cv/T dT は温度とともに増えるので、ln T についてのニュートン法で解ける。傾きは cv。
        var x = Math.Log(start) + target / Constant(start);
        for (var i = 0; i < 50; i++)
        {
            var move = (target - Integral(start, Math.Exp(x), overT: true)) / Constant(Math.Exp(x));
            x += move;
            if (Math.Abs(move) < 1e-13)
                break;
        }
        return Math.Exp(x);
    }

    /// <summary><see cref="Temperature"/> の逆。temperature になる体積の比。</summary>
    public double Squeeze(double temperature) => Math.Exp(Integral(start, temperature, overT: true) / gas);

    /// <summary><see cref="Gain"/> の逆。内部エネルギーが gain 増えた温度 [K]。</summary>
    public double AtGain(double gain)
    {
        var temperature = start + gain / Constant(start);
        for (var i = 0; i < 50; i++)
        {
            var move = (gain - Gain(temperature)) / Constant(temperature);
            temperature += move;
            if (Math.Abs(move) < 1e-10)
                break;
        }
        return temperature;
    }

    /// <summary>初めの温度から temperature までに増える、1 kg あたりの内部エネルギー [J/kg]。</summary>
    public double Gain(double temperature) => Integral(start, temperature, overT: false);

    /// <summary>∫ cv dT、overT なら ∫ cv/T dT。cv は表の点の間で温度の1次式。</summary>
    private double Integral(double from, double to, bool overT)
    {
        if (to < from)
            return -Integral(to, from, overT);
        var (sum, low) = (0.0, from);
        void Add(double high)
        {
            var (a, b) = (Constant(low), Constant(high));
            if (high > low)
            {
                var slope = (b - a) / (high - low);
                sum += overT ? (a - slope * low) * Math.Log(high / low) + slope * (high - low) : (a + b) / 2 * (high - low);
            }
            low = high;
        }
        foreach (var point in at)
            if (point > from && point < to)
                Add(point);
        Add(to);
        return sum;
    }
}
