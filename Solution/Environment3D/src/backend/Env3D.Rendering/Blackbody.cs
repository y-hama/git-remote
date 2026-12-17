using Env3D.Core.Mathematics;

namespace Env3D.Rendering;

/// <summary>
/// 黒体放射の色 (設計 04 §10)。プランクの法則を CIE 1931 2° の等色関数 (380〜780nm、5nm 間隔) で積分して XYZ を求め、
/// リニア sRGB (D65) に変換する。温度ごとの表 (対数で等間隔) を引いて補間する。
/// 赤方偏移 (S10): 比 g で観測すると温度 g·T の黒体とまったく同じスペクトルになるので、Xyz(g·T) をそのまま使える。
/// </summary>
public static class Blackbody
{
    private const double H = 6.62607015e-34, C = 2.99792458e8, K = 1.380649e-23;
    public const double MinT = 100, MaxT = 1e6;
    private const int TableSize = 2048;

    internal static readonly (double Nm, double X, double Y, double Z)[] Cmf = LoadCmf();
    private static readonly Vec3d[] TableXyz = BuildTable();

    private static (double, double, double, double)[] LoadCmf()
    {
        using var s = typeof(Blackbody).Assembly.GetManifestResourceStream("cie1931_2deg_5nm.csv")
            ?? throw new InvalidOperationException("cie1931_2deg_5nm.csv が組み込まれていません");
        using var r = new StreamReader(s);
        var list = new List<(double, double, double, double)>();
        while (r.ReadLine() is { } line)
        {
            if (line.StartsWith('#') || line.Length == 0) continue;
            var p = line.Split(',');
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            list.Add((double.Parse(p[0], inv), double.Parse(p[1], inv), double.Parse(p[2], inv), double.Parse(p[3], inv)));
        }
        return [.. list];
    }

    /// <summary>分光放射輝度 B_λ(T) [W/(m²·sr·m)]。</summary>
    public static double Planck(double lambdaM, double t) =>
        2 * H * C * C / Math.Pow(lambdaM, 5) / double.ExpM1(H * C / (lambdaM * K * t));

    /// <summary>等色関数で積分した XYZ (表を使わない計算)。Y は 683 lm/W を掛ける前の値 [W/(m²·sr)] の重み付き積分。</summary>
    public static Vec3d XyzExact(double t)
    {
        double x = 0, y = 0, z = 0;
        foreach (var (nm, cx, cy, cz) in Cmf)
        {
            double b = Planck(nm * 1e-9, t) * 5e-9;
            x += b * cx; y += b * cy; z += b * cz;
        }
        return new Vec3d(x, y, z);
    }

    private static Vec3d[] BuildTable()
    {
        var t = new Vec3d[TableSize];
        for (int i = 0; i < TableSize; i++) t[i] = XyzExact(TempAt(i));
        return t;
    }

    private static double TempAt(int i) => MinT * Math.Pow(MaxT / MinT, (double)i / (TableSize - 1));

    /// <summary>表から引いた XYZ (対数の温度で線形補間、色度は Y で割って補間する)。</summary>
    public static Vec3d Xyz(double t)
    {
        t = Math.Clamp(t, MinT, MaxT);
        double f = Math.Log(t / MinT) / Math.Log(MaxT / MinT) * (TableSize - 1);
        int i = Math.Min(TableSize - 2, (int)f);
        double a = f - i;
        // 色度 (x/Y, z/Y) を補間し、Y は厳密に計算 (明るさは温度で急に変わるため)
        var p = TableXyz[i]; var q = TableXyz[i + 1];
        double y = XyzExact(t).Y;
        if (p.Y <= 0 || q.Y <= 0) return XyzExact(t);
        double xr = p.X / p.Y * (1 - a) + q.X / q.Y * a, zr = p.Z / p.Y * (1 - a) + q.Z / q.Y * a;
        return new Vec3d(xr * y, y, zr * y);
    }

    /// <summary>色度 (x, y)。</summary>
    public static (double X, double Y) Chromaticity(double t)
    {
        var v = Xyz(t);
        double s = v.X + v.Y + v.Z;
        return (v.X / s, v.Y / s);
    }

    /// <summary>XYZ → リニア sRGB (D65、IEC 61966-2-1)。</summary>
    public static Vec3d XyzToLinearSrgb(Vec3d v) => new(
        3.2404542 * v.X - 1.5371385 * v.Y - 0.4985314 * v.Z,
        -0.9692660 * v.X + 1.8760108 * v.Y + 0.0415560 * v.Z,
        0.0556434 * v.X - 0.2040259 * v.Y + 1.0572252 * v.Z);

    /// <summary>
    /// 温度 T の黒体の色 (リニア sRGB、輝度 Y = 1 に正規化)。sRGB の範囲外 (低温の赤など) は負の成分を 0 にしてから輝度を合わせる。
    /// 光源の色温度に使う。
    /// </summary>
    public static Vec3d Rgb(double t)
    {
        var xyz = Xyz(t);
        var rgb = XyzToLinearSrgb(xyz / xyz.Y);
        rgb = new Vec3d(Math.Max(0, rgb.X), Math.Max(0, rgb.Y), Math.Max(0, rgb.Z));
        double lum = 0.2126 * rgb.X + 0.7152 * rgb.Y + 0.0722 * rgb.Z;
        return lum > 0 ? rgb / lum : new Vec3d(1, 1, 1);
    }
}
