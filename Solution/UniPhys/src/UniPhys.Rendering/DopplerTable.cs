using ILGPU;
using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>
/// 動く物体の色。光源の光を 6504 K の黒体とみなし、物体の表面の反射の割合を、赤・緑・青の3つの帯で表す。
/// 黒体の光は、ドップラー効果を受けても、温度の変わった黒体の光になる（I/ν³ が観測者によらないため）。
/// </summary>
public static class DopplerTable
{
    /// <summary>光源とみなす黒体の温度 [K]。sRGB の白と同じ色。</summary>
    public const double White = 6504;
    /// <summary>表の1辺の数と、振動数の倍率の範囲（2を底とする対数で ±Range）。</summary>
    public const int Size = 193;
    public const float Range = 6;
    /// <summary>表の1か所の値の数。赤緑青から赤緑青への 3×3 の行列と、その前に掛ける明るさの対数。</summary>
    public const int Stride = 10;

    private static readonly double[,] fromXyz = { { 3.2404542, -1.5371385, -0.4985314 }, { -0.9692660, 1.8760108, 0.0415560 }, { 0.0556434, -0.2040259, 1.0572252 } };

    /// <summary>行は光源から目までの振動数の倍率、列は物体から目までの倍率。</summary>
    public static float[] Values => values.Value;

    private static readonly Lazy<float[]> values = new(Build);

    /// <summary>温度 kelvin の黒体の、波長 nm [nm] での放射輝度。大きさは任意。</summary>
    public static double Planck(double nm, double kelvin) => 1e15 / Math.Pow(nm, 5) / double.ExpM1(1.438776877e7 / (nm * kelvin));

    /// <summary>目の感度（CIE 1931）の、Wyman ほか（2013）による近似式。</summary>
    private static (double X, double Y, double Z) Eye(double nm)
    {
        static double Bell(double at, double center, double below, double above) => Math.Exp(-Math.Pow((at - center) / (at < center ? below : above), 2) / 2);
        return (1.056 * Bell(nm, 599.8, 37.9, 31.0) + 0.362 * Bell(nm, 442.0, 16.0, 26.7) - 0.065 * Bell(nm, 501.1, 20.4, 26.2),
            0.821 * Bell(nm, 568.8, 46.9, 40.5) + 0.286 * Bell(nm, 530.9, 16.3, 31.1),
            1.217 * Bell(nm, 437.0, 11.8, 36.0) + 0.681 * Bell(nm, 459.0, 26.0, 13.8));
    }

    /// <summary>色ごとの帯。足すと 1 になる。目に見えない波長では、端の色の値がそのまま続くとする。</summary>
    private static (double R, double G, double B) Bands(double nm)
    {
        static double Rise(double at, double from, double to) => Math.Clamp((at - from) / (to - from), 0, 1) is var t ? t * t * (3 - 2 * t) : 0;
        var (red, blue) = (Rise(nm, 560, 610), 1 - Rise(nm, 470, 520));
        return (red, 1 - red - blue, blue);
    }

    /// <summary>反射する色を、目に入る色へ直す行列。</summary>
    /// <param name="all">光源から目までの、振動数の倍率。</param>
    /// <param name="last">物体から目までの、振動数の倍率。</param>
    private static double[,] Seen(double all, double last)
    {
        var xyz = new double[3, 3];
        for (var nm = 360.5; nm < 830; nm++)
        {
            var light = Planck(nm, White * all);
            var (x, y, z) = Eye(nm);
            var (r, g, b) = Bands(nm * last);
            for (var c = 0; c < 3; c++)
            {
                var band = light * (c == 0 ? r : c == 1 ? g : b);
                (xyz[0, c], xyz[1, c], xyz[2, c]) = (xyz[0, c] + band * x, xyz[1, c] + band * y, xyz[2, c] + band * z);
            }
        }
        return Times(fromXyz, xyz);
    }

    private static double[,] Times(double[,] a, double[,] b)
    {
        var c = new double[3, 3];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                c[i, j] = a[i, 0] * b[0, j] + a[i, 1] * b[1, j] + a[i, 2] * b[2, j];
        return c;
    }

    private static double[,] Inverse(double[,] m)
    {
        var inverse = new double[3, 3];
        double Minor(int i, int j) => m[(i + 1) % 3, (j + 1) % 3] * m[(i + 2) % 3, (j + 2) % 3] - m[(i + 1) % 3, (j + 2) % 3] * m[(i + 2) % 3, (j + 1) % 3];
        var determinant = m[0, 0] * Minor(0, 0) + m[0, 1] * Minor(0, 1) + m[0, 2] * Minor(0, 2);
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                inverse[j, i] = Minor(i, j) / determinant;
        return inverse;
    }

    private static float[] Build()
    {
        // 6504 K の黒体は、画面の白とわずかに色が違う。止まっている白い面が、ちょうど白になるようにそろえる。
        var first = Seen(1, 1);
        double[] white = [first[0, 0] + first[0, 1] + first[0, 2], first[1, 0] + first[1, 1] + first[1, 2], first[2, 0] + first[2, 1] + first[2, 2]];
        double[,] Even(double[,] m)
        {
            for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++)
                    m[i, j] /= white[i];
            return m;
        }

        // 止まっている物体では、どの色もそのまま出るようにそろえる。
        var still = Inverse(Even(first));
        var table = new float[Size * Size * Stride];
        Parallel.For(0, Size * Size, k =>
        {
            double Factor(int i) => Math.Pow(2, ((double)i / (Size - 1) * 2 - 1) * Range);
            var seen = Times(Even(Seen(Factor(k / Size), Factor(k % Size))), still);
            // 明るさは温度で何桁も変わるので、対数で補間する。
            var bright = 0.0;
            for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++)
                    bright += Math.Abs(seen[i, j]);
            bright = Math.Max(bright / 3, 1e-30);
            for (var i = 0; i < 9; i++)
                table[k * Stride + i] = (float)(seen[i / 3, i % 3] / bright);
            table[k * Stride + 9] = (float)Math.Log(bright);
        });
        return table;
    }

    /// <summary>白い光の振動数が factor 倍になった時の、赤・緑・青のうち最も強い値。止まっている白を1とする。</summary>
    public static double Brightest(double factor)
    {
        var at = Math.Clamp((Math.Log2(factor) / Range + 1) / 2, 0, 1) * (Size - 1);
        double Node(int i)
        {
            var k = i * (Size + 1) * Stride;
            return Math.Log(Enumerable.Range(0, 3).Max(c => Values[k + 3 * c] + Values[k + 3 * c + 1] + Values[k + 3 * c + 2])) + Values[k + 9];
        }
        var cell = Math.Min((int)at, Size - 2);
        return Math.Exp(Node(cell) * (cell + 1 - at) + Node(cell + 1) * (at - cell));
    }

    /// <summary>振動数の倍率に応じて、反射する色を、目に入る色へ直す。</summary>
    /// <param name="all">光源から目までの倍率。</param>
    /// <param name="last">物体から目までの倍率。</param>
    public static Float3 Tinted(int first, float all, float last, Float3 color, ArrayView<float> table)
    {
        var (x, i) = Place(all);
        var (y, j) = Place(last);
        var (m0, m1, m2, bright) = (new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f), 0f);
        for (var k = 0; k < 4; k++)
        {
            var (a, b) = (k & 1, k >> 1);
            var weight = (a == 0 ? 1f - x : x) * (b == 0 ? 1f - y : y);
            var at = first + ((i + a) * Size + j + b) * Stride;
            m0 += new Float3(table[at], table[at + 1], table[at + 2]) * weight;
            m1 += new Float3(table[at + 3], table[at + 4], table[at + 5]) * weight;
            m2 += new Float3(table[at + 6], table[at + 7], table[at + 8]) * weight;
            bright += table[at + 9] * weight;
        }
        var size = XMath.Exp(bright);
        // 画面に出せない鮮やかな色は、出せる範囲に収める。
        return new(XMath.Max(Float3.Dot(m0, color) * size, 0f), XMath.Max(Float3.Dot(m1, color) * size, 0f), XMath.Max(Float3.Dot(m2, color) * size, 0f));

        static (float, int) Place(float factor)
        {
            var at = XMath.Clamp((XMath.Log(factor) * 1.442695f / Range + 1f) * 0.5f, 0f, 1f) * (Size - 1);
            var cell = XMath.Min((int)at, Size - 2);
            return (at - cell, cell);
        }
    }
}
