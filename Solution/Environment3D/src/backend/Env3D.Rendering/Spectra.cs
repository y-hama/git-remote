using System.Globalization;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Rendering;

/// <summary>スペクトルの形 (設計 04 §10.1)。Kind: 0 RGB (滑らかな反射スペクトル × D65) / 1 黒体 / 2 輝線 / 3 表。</summary>
public sealed record SpectrumSpec(int Kind, Vec3d Color, double TemperatureK, double LineNm, double LineWidthNm, (double Nm, double V)[] Table)
{
    public static SpectrumSpec White { get; } = new(0, new Vec3d(1, 1, 1), 0, 0, 0, []);

    public static SpectrumSpec From(ISpectrumSource s) => s.Spectrum switch
    {
        "blackbody" => new(1, s.Color, Math.Max(1, s.TemperatureK), 0, 0, []),
        "line" => new(2, s.Color, 0, s.LineNm, Math.Max(0.01, s.LineWidthNm), []),
        "table" => new(3, s.Color, 0, 0, 0, Spectra.ParseTable(s.SpectrumTable)),
        _ => new(0, s.Color, 0, 0, 0, []),
    };
}

/// <summary>カーネル用に詰めたスペクトル (Spectra.Describe の結果)。値 = Scale × 形 (λ)、λ は nm。</summary>
public readonly record struct SpecDesc(int Kind, double A, double B, double C, int Mode, double Scale, int TabOff, int TabN);

/// <summary>
/// 波長ごとの計算の土台 (設計 04 §10)。CIE 1931 2° の等色関数と D65 (5nm 間隔、380〜780nm)。
/// XYZ の Y は ∫ L(λ) ȳ(λ) dλ (λ は nm) で、色は「D65 が (1,1,1) になる」よう白を合わせたリニア sRGB に変換する。
/// RGB の指定は Jakob &amp; Hanika (2019) のシグモイド多項式 s(λ) = σ(A x² + B x + C) (x = (λ−580)/200) で 0〜1 の滑らかなスペクトルにする。
/// </summary>
public static class Spectra
{
    public const double Lambda0 = 380, Lambda1 = 780, Step = 5;
    public const int N = 81;
    /// <summary>カーネルに渡す表の配置 (要素の番号)。</summary>
    public const int OffX = 0, OffY = 81, OffZ = 162, OffD65 = 243, OffPdf = 324, OffCdf = 404, OffBasis = 485, OffMatrix = 728, OffUser = 737;
    private const double C2 = 1.4387769e7;   // 第 2 放射定数 (nm·K)

    private static readonly double[] X = new double[N], Y = new double[N], Z = new double[N], D65n = new double[N];
    /// <summary>XYZ → リニア sRGB (白を D65 に合わせたもの)。行優先。</summary>
    public static readonly double[] XyzToRgb = new double[9];
    private static readonly double[] Basis = new double[3 * N];
    private static readonly double[] Pdf = new double[N - 1], Cdf = new double[N];

    static Spectra()
    {
        var cmf = Blackbody.Cmf;
        if (cmf.Length != N || cmf[0].Nm != Lambda0) throw new InvalidOperationException("等色関数の表の形が違います");
        for (int i = 0; i < N; i++) (X[i], Y[i], Z[i]) = (cmf[i].X, cmf[i].Y, cmf[i].Z);
        var d65 = LoadD65();
        double yd = 0;
        for (int i = 0; i < N; i++) yd += d65[i] * Y[i] * Step;
        for (int i = 0; i < N; i++) D65n[i] = d65[i] / yd;
        // 白合わせ: 標準の行列で D65 を変換した値で各行を割る
        double[] m = [3.2404542, -1.5371385, -0.4985314, -0.9692660, 1.8760108, 0.0415560, 0.0556434, -0.2040259, 1.0572252];
        var w = Mul(m, Integrate(i => D65n[i]));
        for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) XyzToRgb[r * 3 + c] = m[r * 3 + c] / w[r];
        BuildBasis();
        BuildSampling();
    }

    private static double[] LoadD65()
    {
        using var s = typeof(Spectra).Assembly.GetManifestResourceStream("cie_d65_5nm.csv")
            ?? throw new InvalidOperationException("cie_d65_5nm.csv が組み込まれていません");
        using var r = new StreamReader(s);
        var v = new List<double>();
        while (r.ReadLine() is { } line)
        {
            if (line.StartsWith('#') || line.Length == 0) continue;
            v.Add(double.Parse(line.Split(',')[1], CultureInfo.InvariantCulture));
        }
        if (v.Count != N) throw new InvalidDataException("D65 の表の長さが違います");
        return [.. v];
    }

    private static double[] Mul(double[] m, (double X, double Y, double Z) v) =>
        [m[0] * v.X + m[1] * v.Y + m[2] * v.Z, m[3] * v.X + m[4] * v.Y + m[5] * v.Z, m[6] * v.X + m[7] * v.Y + m[8] * v.Z];

    /// <summary>5nm の表の上のスペクトル (各点の値) を等色関数で積分した XYZ。</summary>
    private static (double X, double Y, double Z) Integrate(Func<int, double> f)
    {
        double x = 0, y = 0, z = 0;
        for (int i = 0; i < N; i++) { double v = f(i) * Step; x += v * X[i]; y += v * Y[i]; z += v * Z[i]; }
        return (x, y, z);
    }

    /// <summary>XYZ → リニア sRGB (白を D65 に合わせたもの)。</summary>
    public static Vec3d ToRgb(Vec3d xyz)
    {
        var r = Mul(XyzToRgb, (xyz.X, xyz.Y, xyz.Z));
        return new Vec3d(r[0], r[1], r[2]);
    }

    /// <summary>5nm の表を線形補間 (範囲外 0)。</summary>
    private static double Lerp(double[] t, int off, double nm)
    {
        double f = (nm - Lambda0) / Step;
        if (!(f >= 0 && f <= N - 1)) return 0;
        int i = Math.Min(N - 2, (int)f);
        double a = f - i;
        return t[off + i] * (1 - a) + t[off + i + 1] * a;
    }

    public static double Cie(int channel, double nm) => Lerp(channel == 0 ? X : channel == 1 ? Y : Z, 0, nm);
    public static double D65(double nm) => Lerp(D65n, 0, nm);

    // ---------------- RGB → スペクトル ----------------

    public static double Sigmoid(double z) => 0.5 + z / (2 * Math.Sqrt(1 + z * z));

    /// <summary>反射スペクトル s(λ)。Mode 1 は一定値 C。</summary>
    public static double Refl(double a, double b, double c, int mode, double nm)
    {
        if (mode == 1) return c;
        double x = (nm - 580) / 200;
        return Sigmoid(a * x * x + b * x + c);
    }

    /// <summary>D65 で照らした反射スペクトルのリニア sRGB。</summary>
    public static Vec3d ReflRgb(double a, double b, double c, int mode)
    {
        var xyz = Integrate(i => D65n[i] * Refl(a, b, c, mode, Lambda0 + i * Step));
        return ToRgb(new Vec3d(xyz.X, xyz.Y, xyz.Z));
    }

    private static readonly Dictionary<Vec3d, (double, double, double, int)> FitCache = [];

    /// <summary>
    /// 0〜1 の RGB を再現する反射スペクトルの係数 (ガウス・ニュートン法)。灰色は一定値 (Mode 1) で厳密。
    /// 範囲外の値は 0〜1 に切り詰める。
    /// </summary>
    public static (double A, double B, double C, int Mode) FitReflectance(Vec3d rgb)
    {
        var c = new Vec3d(Math.Clamp(rgb.X, 0, 1), Math.Clamp(rgb.Y, 0, 1), Math.Clamp(rgb.Z, 0, 1));
        if (Math.Abs(c.X - c.Y) < 1e-9 && Math.Abs(c.Y - c.Z) < 1e-9) return (0, 0, c.Y, 1);
        lock (FitCache)
            if (FitCache.TryGetValue(c, out var hit)) return hit;
        // 端の値 (0, 1) は無限大の係数が要るので少し内側を狙う
        var t = new Vec3d(Math.Clamp(c.X, 1e-4, 1 - 1e-4), Math.Clamp(c.Y, 1e-4, 1 - 1e-4), Math.Clamp(c.Z, 1e-4, 1 - 1e-4));
        double lum = Math.Clamp(0.2126 * t.X + 0.7152 * t.Y + 0.0722 * t.Z, 1e-4, 1 - 1e-4);
        double[] p = [0, 0, (2 * lum - 1) / (2 * Math.Sqrt(lum * (1 - lum)))];   // σ⁻¹(lum)
        Vec3d Res(double[] q) => ReflRgb(q[0], q[1], q[2], 0) - t;
        for (int it = 0; it < 60; it++)
        {
            var r0 = Res(p);
            if (Math.Max(Math.Abs(r0.X), Math.Max(Math.Abs(r0.Y), Math.Abs(r0.Z))) < 1e-7) break;
            var J = new double[9];
            for (int k = 0; k < 3; k++)
            {
                double h = 1e-5 * (1 + Math.Abs(p[k]));
                var q = (double[])p.Clone(); q[k] += h;
                var d = (Res(q) - r0) / h;
                J[k] = d.X; J[3 + k] = d.Y; J[6 + k] = d.Z;
            }
            var step = Solve3(J, [-r0.X, -r0.Y, -r0.Z]);
            if (step is null) break;
            // 減衰付きで進める (行き過ぎで発散しないよう、残差が減るまで半分にする)
            double lam = 1, n0 = r0.Length;
            for (int h = 0; h < 30; h++)
            {
                double[] q = [p[0] + lam * step[0], p[1] + lam * step[1], p[2] + lam * step[2]];
                if (Res(q).Length < n0) { p = q; break; }
                lam *= 0.5;
            }
        }
        var res = (p[0], p[1], p[2], 0);
        lock (FitCache) FitCache[c] = res;
        return res;
    }

    private static double[]? Solve3(double[] m, double[] b)
    {
        double det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6]);
        if (Math.Abs(det) < 1e-300) return null;
        double[] r = new double[3];
        for (int k = 0; k < 3; k++)
        {
            var mk = (double[])m.Clone();
            for (int i = 0; i < 3; i++) mk[i * 3 + k] = b[i];
            r[k] = (mk[0] * (mk[4] * mk[8] - mk[5] * mk[7]) - mk[1] * (mk[3] * mk[8] - mk[5] * mk[6]) + mk[2] * (mk[3] * mk[7] - mk[4] * mk[6])) / det;
        }
        return r;
    }

    // ---------------- 光のスペクトル ----------------

    public static (double Nm, double V)[] ParseTable(string? text)
    {
        if (string.IsNullOrWhiteSpace(text)) return [];
        var list = new List<(double, double)>();
        foreach (var item in text.Split([',', ';', '\n'], StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
        {
            var kv = item.Split([':', ' ', '\t'], StringSplitOptions.RemoveEmptyEntries);
            if (kv.Length != 2 || !double.TryParse(kv[0], NumberStyles.Float, CultureInfo.InvariantCulture, out double nm)
                || !double.TryParse(kv[1], NumberStyles.Float, CultureInfo.InvariantCulture, out double v) || !(nm > 0) || !(v >= 0) || !double.IsFinite(v))
                throw new FormatException($"スペクトルの表の項目「{item}」が読めません (波長nm:値)");
            list.Add((nm, v));
        }
        list.Sort((a, b) => a.Item1.CompareTo(b.Item1));
        return [.. list];
    }

    private static double TableAt((double Nm, double V)[] t, double nm)
    {
        if (t.Length == 0 || nm < t[0].Nm || nm > t[^1].Nm) return 0;
        for (int i = 1; i < t.Length; i++)
            if (nm <= t[i].Nm)
            {
                double w = t[i].Nm - t[i - 1].Nm;
                return w > 0 ? t[i - 1].V + (t[i].V - t[i - 1].V) * (nm - t[i - 1].Nm) / w : t[i].V;
            }
        return t[^1].V;
    }

    private static double TableIntegral((double Nm, double V)[] t)
    {
        double s = 0;
        for (int i = 1; i < t.Length; i++) s += 0.5 * (t[i].V + t[i - 1].V) * (t[i].Nm - t[i - 1].Nm);
        return s;
    }

    /// <summary>
    /// カーネル用に詰める。強さ (intensity) を Scale に含める。表は tables に足し、その位置を返す。
    /// RGB: 値 = intensity · m · D65(λ) · s(λ) (m は色の最大の成分。色 × 強さ が画面の値)。
    /// 黒体・輝線・表: 全波長で積分すると intensity になる。
    /// </summary>
    public static SpecDesc Describe(SpectrumSpec s, double intensity, List<float>? tables)
    {
        switch (s.Kind)
        {
            case 1:
                // ∫ λ⁻⁵ / (exp(c2/(λT)) − 1) dλ = (T/c2)⁴ π⁴/15
                return new SpecDesc(1, s.TemperatureK, 0, 0, 0, intensity * 15 / Math.Pow(Math.PI, 4) * Math.Pow(C2 / s.TemperatureK, 4), 0, 0);
            case 2:
            {
                double sigma = s.LineWidthNm / (2 * Math.Sqrt(2 * Math.Log(2)));
                return new SpecDesc(2, s.LineNm, sigma, 0, 0, intensity / (sigma * Math.Sqrt(2 * Math.PI)), 0, 0);
            }
            case 3:
            {
                double area = TableIntegral(s.Table);
                if (tables is null || s.Table.Length < 2 || !(area > 0)) return new SpecDesc(3, 0, 0, 0, 0, 0, 0, 0);
                int off = tables.Count;
                foreach (var (nm, v) in s.Table) { tables.Add((float)nm); tables.Add((float)v); }
                return new SpecDesc(3, 0, 0, 0, 0, intensity / area, off, s.Table.Length);
            }
            default:
            {
                double m = Math.Max(s.Color.X, Math.Max(s.Color.Y, s.Color.Z));
                if (!(m > 0)) return new SpecDesc(0, 0, 0, 0, 1, 0, 0, 0);
                var (a, b, c, mode) = FitReflectance(s.Color / m);
                return new SpecDesc(0, a, b, c, mode, intensity * m, 0, 0);
            }
        }
    }

    /// <summary>詰めたスペクトルの値 (ホスト側。表は与えた tables から引く)。</summary>
    public static double Eval(SpecDesc d, double nm, IReadOnlyList<float>? tables = null) => d.Kind switch
    {
        0 => d.Scale * D65(nm) * Refl(d.A, d.B, d.C, d.Mode, nm),
        1 => nm > 0 ? d.Scale / (Math.Pow(nm, 5) * double.ExpM1(C2 / (nm * d.A))) : 0,
        2 => d.Scale * Math.Exp(-(nm - d.A) * (nm - d.A) / (2 * d.B * d.B)),
        _ => tables is null || d.TabN < 2 ? 0 : d.Scale * TableAt(Enumerable.Range(0, d.TabN).Select(i => ((double)tables[d.TabOff + 2 * i], (double)tables[d.TabOff + 2 * i + 1])).ToArray(), nm),
    };

    /// <summary>スペクトル (強さ 1) の画面の色 (リニア sRGB)。細い輝線でも正しいよう細かく積分する。RGB の指定はその色。</summary>
    public static Vec3d Rgb(SpectrumSpec s) => s.Kind == 0 ? s.Color : ToRgb(Xyz(s));

    /// <summary>
    /// スペクトル (強さ 1) を観測した XYZ。g は赤方偏移の比 (観測周波数 / 放出周波数、S10)。
    /// 観測される分光放射輝度は L_o(λ) = g⁵ L_e(g λ) (I_ν/ν³ が不変であることの波長での表し方)。
    /// </summary>
    public static Vec3d Xyz(SpectrumSpec s, double g = 1)
    {
        var tables = new List<float>();
        var d = Describe(s, 1, tables);
        double h = s.Kind == 2 ? Math.Min(0.5, s.LineWidthNm / (10 * g)) : 0.5;
        double g5 = Math.Pow(g, 5), x = 0, y = 0, z = 0;
        for (double nm = Lambda0; nm <= Lambda1 + 1e-9; nm += h)
        {
            double v = g5 * Eval(d, g * nm, tables) * h;
            x += v * Cie(0, nm); y += v * Cie(1, nm); z += v * Cie(2, nm);
        }
        return new Vec3d(x, y, z);
    }

    // ---------------- 模様の色 (画像・星空) ----------------

    /// <summary>
    /// 模様の RGB を波長ごとの値にする 3 本の基底 (D65 × ガウスの組み合わせ)。基底 K の色はちょうど K 番目の原色になる。
    /// 彩度の高い色では一部の波長で負になるので、使う側で 0 に切り詰める (近似として登録)。
    /// </summary>
    private static void BuildBasis()
    {
        double[] mu = [450, 545, 610], sg = [25, 30, 25];
        double Gs(int j, double nm) => Math.Exp(-(nm - mu[j]) * (nm - mu[j]) / (2 * sg[j] * sg[j]));
        var G = new double[9];   // G[i, j] = 基底 j の色の成分 i
        for (int j = 0; j < 3; j++)
        {
            var xyz = Integrate(i => D65n[i] * Gs(j, Lambda0 + i * Step));
            var rgb = ToRgb(new Vec3d(xyz.X, xyz.Y, xyz.Z));
            G[j] = rgb.X; G[3 + j] = rgb.Y; G[6 + j] = rgb.Z;
        }
        for (int k = 0; k < 3; k++)
        {
            var coef = Solve3(G, [k == 0 ? 1 : 0, k == 1 ? 1 : 0, k == 2 ? 1 : 0])!;
            for (int i = 0; i < N; i++)
            {
                double nm = Lambda0 + i * Step;
                Basis[k * N + i] = D65n[i] * (coef[0] * Gs(0, nm) + coef[1] * Gs(1, nm) + coef[2] * Gs(2, nm));
            }
        }
    }

    /// <summary>模様の RGB を波長 nm での値にする (負は 0)。</summary>
    public static double PatternAt(Vec3d rgb, double nm) =>
        Math.Max(0, rgb.X * Lerp(Basis, 0, nm) + rgb.Y * Lerp(Basis, N, nm) + rgb.Z * Lerp(Basis, 2 * N, nm));

    // ---------------- 波長の標本化 ----------------

    /// <summary>
    /// 波長の選び方: 5nm の区間ごとに一定の確率密度 (x̄+ȳ+z̄ に比例 + 少しの下駄) で選ぶ。カーネルは累積の表を二分探索する。
    /// </summary>
    private static void BuildSampling()
    {
        double max = 0;
        var w = new double[N - 1];
        for (int k = 0; k < N - 1; k++)
        {
            w[k] = 0.5 * (X[k] + Y[k] + Z[k] + X[k + 1] + Y[k + 1] + Z[k + 1]);
            max = Math.Max(max, w[k]);
        }
        double sum = 0;
        for (int k = 0; k < N - 1; k++) { w[k] += 0.02 * max; sum += w[k] * Step; }
        Cdf[0] = 0;
        for (int k = 0; k < N - 1; k++) { Pdf[k] = w[k] / sum; Cdf[k + 1] = Cdf[k] + Pdf[k] * Step; }
        Cdf[N - 1] = 1;
    }

    /// <summary>カーネルに渡す表 (等色関数・D65・波長の確率・模様の基底・色の行列)。</summary>
    public static float[] DeviceTables(IReadOnlyList<float>? user = null)
    {
        var t = new float[OffUser + (user?.Count ?? 0)];
        for (int i = 0; i < N; i++)
        {
            t[OffX + i] = (float)X[i]; t[OffY + i] = (float)Y[i]; t[OffZ + i] = (float)Z[i]; t[OffD65 + i] = (float)D65n[i];
            t[OffCdf + i] = (float)Cdf[i];
        }
        for (int k = 0; k < N - 1; k++) t[OffPdf + k] = (float)Pdf[k];
        for (int i = 0; i < 3 * N; i++) t[OffBasis + i] = (float)Basis[i];
        for (int i = 0; i < 9; i++) t[OffMatrix + i] = (float)XyzToRgb[i];
        if (user is not null) for (int i = 0; i < user.Count; i++) t[OffUser + i] = user[i];
        return t;
    }

    /// <summary>倍精度版 (高解像度出力用)。</summary>
    public static double[] DeviceTablesD(IReadOnlyList<float>? user = null)
    {
        var f = DeviceTables(user);
        var d = new double[f.Length];
        for (int i = 0; i < N; i++)
        {
            d[OffX + i] = X[i]; d[OffY + i] = Y[i]; d[OffZ + i] = Z[i]; d[OffD65 + i] = D65n[i]; d[OffCdf + i] = Cdf[i];
        }
        for (int k = 0; k < N - 1; k++) d[OffPdf + k] = Pdf[k];
        for (int i = 0; i < 3 * N; i++) d[OffBasis + i] = Basis[i];
        for (int i = 0; i < 9; i++) d[OffMatrix + i] = XyzToRgb[i];
        for (int i = OffUser; i < f.Length; i++) d[i] = f[i];
        return d;
    }
}
