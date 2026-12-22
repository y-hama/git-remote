using UniPhys.Core;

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

    /// <summary>立方体の格子の点に並ぶ球が、ゆっくりした流れから受ける抵抗 ÷ ストークスの式 6πμRU（U は球の中も含めた平均の流れの速さ）。</summary>
    /// <remarks>Hasimoto (1959) の級数を、Sangani と Acrivos (1982) が続けたもの。share が 0.2 まで 1% 以内で正しい。</remarks>
    /// <param name="share">球が占める体積の割合。</param>
    public static double SphereArrayDrag(double share)
    {
        var c = Math.Cbrt(share);
        return 1 / (1 - 1.7601 * c + share - 1.5593 * share * share + 3.9799 * Math.Pow(c, 8) - 3.0734 * Math.Pow(c, 10));
    }

    /// <summary>
    /// 静止した流体が一様な力で動き出す、2枚の壁の間の流れの速さ。落ち着いた後の中央の速さを1とする。
    /// </summary>
    /// <param name="y">中央からの距離 ÷ 壁の間の距離の半分。</param>
    /// <param name="time">動粘性率 × 時刻 ÷（壁の間の距離の半分）²。</param>
    public static double StartingChannelFlow(double y, double time)
    {
        var speed = 1 - y * y;
        for (var n = 0; n < 50; n++)
        {
            var k = (n + 0.5) * Math.PI;
            speed -= 4 * (n % 2 == 0 ? 1 : -1) / (k * k * k) * Math.Cos(k * y) * Math.Exp(-k * k * time);
        }
        return speed;
    }

    /// <summary>
    /// 力を受けずに回る一様な直方体の、時刻 time の向き。物体とともに回る座標での、オイラーの運動方程式を十分に細かく解く。
    /// </summary>
    /// <param name="halfSides">辺の長さの半分。</param>
    /// <param name="orientation">初めの向き。</param>
    /// <param name="spin">初めの角速度（ワールド座標）。</param>
    public static QuaternionD FreeRotation(Vector3D halfSides, QuaternionD orientation, Vector3D spin, double time)
    {
        var (a, b, c) = (halfSides.X * halfSides.X, halfSides.Y * halfSides.Y, halfSides.Z * halfSides.Z);
        // 主慣性モーメントは、共通の係数（質量 ÷ 3）を除けば辺の2乗の和。
        var (ix, iy, iz) = (b + c, c + a, a + b);
        var w = orientation.Conjugate().Rotate(spin);
        var q = orientation;
        Vector3D Change(Vector3D v) => new((iy - iz) / ix * v.Y * v.Z, (iz - ix) / iy * v.Z * v.X, (ix - iy) / iz * v.X * v.Y);
        const int steps = 100_000;
        var dt = time / steps;
        for (var i = 0; i < steps; i++)
        {
            var k1 = Change(w);
            var k2 = Change(w + k1 * (dt / 2));
            var k3 = Change(w + k2 * (dt / 2));
            var k4 = Change(w + k3 * dt);
            var middle = w + k2 * (dt / 2);
            q = (q * QuaternionD.FromAxisAngle(middle, middle.Length * dt)).Normalized();
            w += (k1 + 2 * k2 + 2 * k3 + k4) * (dt / 6);
        }
        return q;
    }

    public static double[,] Transpose(double[,] m)
    {
        var r = new double[3, 3];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            r[i, j] = m[j, i];
        return r;
    }

    public static double[,] Multiply(double[,] a, double[,] b)
    {
        var r = new double[3, 3];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        for (var k = 0; k < 3; k++)
            r[i, j] += a[i, k] * b[k, j];
        return r;
    }

    public static double[,] Inverse(double[,] m)
    {
        double Minor(int r, int c) =>
            m[(r + 1) % 3, (c + 1) % 3] * m[(r + 2) % 3, (c + 2) % 3] - m[(r + 1) % 3, (c + 2) % 3] * m[(r + 2) % 3, (c + 1) % 3];
        var determinant = m[0, 0] * Minor(0, 0) + m[0, 1] * Minor(0, 1) + m[0, 2] * Minor(0, 2);
        var r = new double[3, 3];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            r[i, j] = Minor(j, i) / determinant;
        return r;
    }
}
