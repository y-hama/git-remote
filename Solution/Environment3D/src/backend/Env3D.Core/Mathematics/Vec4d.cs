namespace Env3D.Core.Mathematics;

/// <summary>4 元ベクトル (倍精度)。成分の並びは (t, x, y, z)。相対論用。</summary>
public readonly record struct Vec4d(double T, double X, double Y, double Z)
{
    public static readonly Vec4d Zero = new(0, 0, 0, 0);
    public static Vec4d operator +(Vec4d a, Vec4d b) => new(a.T + b.T, a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec4d operator -(Vec4d a, Vec4d b) => new(a.T - b.T, a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec4d operator *(Vec4d a, double s) => new(a.T * s, a.X * s, a.Y * s, a.Z * s);
    public static Vec4d operator *(double s, Vec4d a) => a * s;
    public double this[int i] => i switch { 0 => T, 1 => X, 2 => Y, 3 => Z, _ => throw new ArgumentOutOfRangeException(nameof(i)) };
    public Vec3d Spatial => new(X, Y, Z);
    public static Vec4d FromArray(ReadOnlySpan<double> a) => new(a[0], a[1], a[2], a[3]);
}
