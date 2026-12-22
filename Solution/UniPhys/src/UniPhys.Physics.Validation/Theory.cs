namespace UniPhys.Physics.Validation;

/// <summary>照合に使う解析解。</summary>
public static class Theory
{
    /// <summary>
    /// 両端が自由な梁の、最も低い固有角振動数（Timoshenko 梁）。厚さの方向と長さの方向だけに変形する（平面ひずみ）。
    /// </summary>
    public static double FreeBeamFrequency(ElasticMaterial material, double length, double thickness)
    {
        var modulus = material.Young / (1 - material.Poisson * material.Poisson);
        var radius2 = thickness * thickness / 12;
        const double shearFactor = 5.0 / 6;
        // 中央に対して対称な形 A cosh αx + B cos βx で、端の曲げモーメントとせん断力が 0 になる条件。
        double Condition(double w)
        {
            var (a, b) = (w * w * material.Density / modulus, w * w * material.Density / (shearFactor * material.Shear));
            var p = (a + b) / 2;
            var q = Math.Sqrt(p * p - a * b + a / radius2);
            var (alpha, beta, half) = (Math.Sqrt(q - p), Math.Sqrt(q + p), length / 2);
            return (alpha * alpha + b) * Math.Cosh(alpha * half) * Math.Sin(beta * half) / beta
                 + (beta * beta - b) * Math.Cos(beta * half) * Math.Sinh(alpha * half) / alpha;
        }
        // 細い梁（Euler–Bernoulli）の値より必ず低い。
        var slender = FreeBeamWaveNumber * FreeBeamWaveNumber / (length * length) * Math.Sqrt(modulus * radius2 / material.Density);
        var (low, high) = (slender * 0.7, slender * 1.02);
        for (var i = 0; i < 60; i++)
        {
            var middle = (low + high) / 2;
            if (Condition(low) * Condition(middle) <= 0) high = middle;
            else low = middle;
        }
        return low;
    }

    /// <summary>両端が自由な細い梁の、最も低い振動の波数 × 長さ。cosh x · cos x = 1 の解。</summary>
    public const double FreeBeamWaveNumber = 4.730040745;

    /// <summary>3×3 の対称行列の、最も小さい固有値と大きい固有値。</summary>
    public static (double Low, double High) ExtremeEigenvalues(double xx, double yy, double zz, double xy, double yz, double zx)
    {
        var mean = (xx + yy + zz) / 3;
        var (a, b, c) = (xx - mean, yy - mean, zz - mean);
        var p = Math.Sqrt((a * a + b * b + c * c + 2 * (xy * xy + yz * yz + zx * zx)) / 6);
        if (p == 0)
            return (mean, mean);
        var half = (a * (b * c - yz * yz) - xy * (xy * c - yz * zx) + zx * (xy * yz - b * zx)) / (2 * p * p * p);
        var angle = Math.Acos(Math.Clamp(half, -1, 1)) / 3;
        return (mean + 2 * p * Math.Cos(angle + 2 * Math.PI / 3), mean + 2 * p * Math.Cos(angle));
    }

    /// <summary>同じ大きさ・材質の2つの球が触れている時間（ヘルツの理論）。</summary>
    public static double HertzContactTime(ElasticMaterial material, double radius, double approach)
    {
        var mass = material.Density * 4 / 3 * Math.PI * Math.Pow(radius, 3) / 2;
        var modulus = material.Young / (2 * (1 - material.Poisson * material.Poisson));
        return 2.868266 * Math.Pow(mass * mass / (radius / 2 * modulus * modulus * approach), 0.2);
    }

    /// <summary>ヘルツの理論で、運動量の受け渡しが 10% から 90% まで進む時間の、触れている時間に対する割合。</summary>
    public const double HertzMiddleShare = 0.5205;
}
