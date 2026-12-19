namespace Env3D.Physics.Relativity.Spacetime;

/// <summary>
/// 値と 3 つの空間座標についての偏微分を一緒に運ぶ数 (前進型の自動微分)。計量の解析式をこの型で評価すると、
/// 記号微分した式と同じく丸めの誤差の範囲で正確な偏微分が得られる (差分の打ち切り誤差がない)。
/// </summary>
public readonly struct Dual3(double v, double dx, double dy, double dz)
{
    public readonly double V = v, Dx = dx, Dy = dy, Dz = dz;

    public static Dual3 Constant(double v) => new(v, 0, 0, 0);
    public static implicit operator Dual3(double v) => new(v, 0, 0, 0);

    public static Dual3 operator +(Dual3 a, Dual3 b) => new(a.V + b.V, a.Dx + b.Dx, a.Dy + b.Dy, a.Dz + b.Dz);
    public static Dual3 operator -(Dual3 a, Dual3 b) => new(a.V - b.V, a.Dx - b.Dx, a.Dy - b.Dy, a.Dz - b.Dz);
    public static Dual3 operator -(Dual3 a) => new(-a.V, -a.Dx, -a.Dy, -a.Dz);
    public static Dual3 operator *(Dual3 a, Dual3 b) => new(a.V * b.V, a.Dx * b.V + a.V * b.Dx, a.Dy * b.V + a.V * b.Dy, a.Dz * b.V + a.V * b.Dz);
    public static Dual3 operator *(double s, Dual3 a) => new(s * a.V, s * a.Dx, s * a.Dy, s * a.Dz);
    public static Dual3 operator /(Dual3 a, Dual3 b)
    {
        double inv = 1 / b.V, q = a.V * inv;
        return new(q, (a.Dx - q * b.Dx) * inv, (a.Dy - q * b.Dy) * inv, (a.Dz - q * b.Dz) * inv);
    }

    public static Dual3 Sqrt(Dual3 a)
    {
        double s = Math.Sqrt(a.V), h = 0.5 / s;
        return new(s, h * a.Dx, h * a.Dy, h * a.Dz);
    }

    /// <summary>座標 k (0: x, 1: y, 2: z) についての偏微分。</summary>
    public double D(int k) => k switch { 0 => Dx, 1 => Dy, _ => Dz };
}
