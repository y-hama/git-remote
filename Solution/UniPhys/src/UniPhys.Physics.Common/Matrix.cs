using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>対称な 3×3 の行列。</summary>
public readonly record struct Matrix(double XX, double YY, double ZZ, double XY, double YZ, double ZX)
{
    public static Matrix operator +(Matrix a, Matrix b) => new(a.XX + b.XX, a.YY + b.YY, a.ZZ + b.ZZ, a.XY + b.XY, a.YZ + b.YZ, a.ZX + b.ZX);

    public static Vector3D operator *(Matrix m, Vector3D v) =>
        new(m.XX * v.X + m.XY * v.Y + m.ZX * v.Z, m.XY * v.X + m.YY * v.Y + m.YZ * v.Z, m.ZX * v.X + m.YZ * v.Y + m.ZZ * v.Z);

    public static Matrix operator *(Matrix m, double s) => new(m.XX * s, m.YY * s, m.ZZ * s, m.XY * s, m.YZ * s, m.ZX * s);

    /// <summary>s·v vᵀ。</summary>
    public static Matrix Square(Vector3D v, double s) => new(s * v.X * v.X, s * v.Y * v.Y, s * v.Z * v.Z, s * v.X * v.Y, s * v.Y * v.Z, s * v.Z * v.X);

    /// <summary>r にある質量の慣性。own は、質量が自分の重心のまわりに持つ慣性。</summary>
    public static Matrix Inertia(Vector3D r, double mass, double own) => new(
        mass * (r.Y * r.Y + r.Z * r.Z) + own, mass * (r.Z * r.Z + r.X * r.X) + own, mass * (r.X * r.X + r.Y * r.Y) + own,
        -mass * r.X * r.Y, -mass * r.Y * r.Z, -mass * r.Z * r.X);

    public Matrix Inverse()
    {
        var (a, b, c) = (YY * ZZ - YZ * YZ, YZ * ZX - XY * ZZ, XY * YZ - YY * ZX);
        var s = 1 / (XX * a + XY * b + ZX * c);
        return new(a * s, (XX * ZZ - ZX * ZX) * s, (XX * YY - XY * XY) * s, b * s, (XY * ZX - XX * YZ) * s, c * s);
    }
}
