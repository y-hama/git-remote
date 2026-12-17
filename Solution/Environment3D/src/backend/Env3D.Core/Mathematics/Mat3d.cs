namespace Env3D.Core.Mathematics;

/// <summary>3×3 行列 (倍精度)。行優先 (M[行, 列])。慣性テンソルなどに使う。</summary>
public readonly record struct Mat3d(
    double M00, double M01, double M02,
    double M10, double M11, double M12,
    double M20, double M21, double M22)
{
    public static readonly Mat3d Identity = new(1, 0, 0, 0, 1, 0, 0, 0, 1);
    public static readonly Mat3d Zero = default;

    public static Mat3d Diagonal(double a, double b, double c) => new(a, 0, 0, 0, b, 0, 0, 0, c);

    public static Mat3d FromQuaternion(Quatd q)
    {
        double xx = q.X * q.X, yy = q.Y * q.Y, zz = q.Z * q.Z;
        double xy = q.X * q.Y, xz = q.X * q.Z, yz = q.Y * q.Z, wx = q.W * q.X, wy = q.W * q.Y, wz = q.W * q.Z;
        return new(1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy),
                   2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx),
                   2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy));
    }

    public static Vec3d operator *(Mat3d m, Vec3d v) => new(
        m.M00 * v.X + m.M01 * v.Y + m.M02 * v.Z,
        m.M10 * v.X + m.M11 * v.Y + m.M12 * v.Z,
        m.M20 * v.X + m.M21 * v.Y + m.M22 * v.Z);

    public static Mat3d operator *(Mat3d a, Mat3d b) => new(
        a.M00 * b.M00 + a.M01 * b.M10 + a.M02 * b.M20, a.M00 * b.M01 + a.M01 * b.M11 + a.M02 * b.M21, a.M00 * b.M02 + a.M01 * b.M12 + a.M02 * b.M22,
        a.M10 * b.M00 + a.M11 * b.M10 + a.M12 * b.M20, a.M10 * b.M01 + a.M11 * b.M11 + a.M12 * b.M21, a.M10 * b.M02 + a.M11 * b.M12 + a.M12 * b.M22,
        a.M20 * b.M00 + a.M21 * b.M10 + a.M22 * b.M20, a.M20 * b.M01 + a.M21 * b.M11 + a.M22 * b.M21, a.M20 * b.M02 + a.M21 * b.M12 + a.M22 * b.M22);

    public static Mat3d operator +(Mat3d a, Mat3d b) => new(
        a.M00 + b.M00, a.M01 + b.M01, a.M02 + b.M02, a.M10 + b.M10, a.M11 + b.M11, a.M12 + b.M12, a.M20 + b.M20, a.M21 + b.M21, a.M22 + b.M22);

    public static Mat3d operator *(Mat3d a, double s) => new(
        a.M00 * s, a.M01 * s, a.M02 * s, a.M10 * s, a.M11 * s, a.M12 * s, a.M20 * s, a.M21 * s, a.M22 * s);

    public Mat3d Transpose => new(M00, M10, M20, M01, M11, M21, M02, M12, M22);

    public double Determinant =>
        M00 * (M11 * M22 - M12 * M21) - M01 * (M10 * M22 - M12 * M20) + M02 * (M10 * M21 - M11 * M20);

    public Mat3d Inverse()
    {
        double d = Determinant;
        if (d == 0) throw new InvalidOperationException("特異行列");
        double i = 1 / d;
        return new(
            (M11 * M22 - M12 * M21) * i, (M02 * M21 - M01 * M22) * i, (M01 * M12 - M02 * M11) * i,
            (M12 * M20 - M10 * M22) * i, (M00 * M22 - M02 * M20) * i, (M02 * M10 - M00 * M12) * i,
            (M10 * M21 - M11 * M20) * i, (M01 * M20 - M00 * M21) * i, (M00 * M11 - M01 * M10) * i);
    }
}
