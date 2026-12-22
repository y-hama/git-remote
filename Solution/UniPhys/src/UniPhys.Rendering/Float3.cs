using ILGPU.Algorithms;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>カーネルで使う FP32 のベクトル。</summary>
public readonly struct Float3(float x, float y, float z)
{
    public readonly float X = x, Y = y, Z = z;

    public static Float3 operator +(Float3 a, Float3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Float3 operator -(Float3 a, Float3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Float3 operator *(Float3 a, float s) => new(a.X * s, a.Y * s, a.Z * s);
    /// <summary>成分ごとの積。</summary>
    public Float3 Times(Float3 b) => new(X * b.X, Y * b.Y, Z * b.Z);
    public static float Dot(Float3 a, Float3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    public static Float3 Cross(Float3 a, Float3 b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    public float Length() => XMath.Sqrt(Dot(this, this));
    public float LengthSquared() => Dot(this, this);
    public Float3 Normalized() => this * (1f / Length());

    public static Float3 From(Vector3D v) => new((float)v.X, (float)v.Y, (float)v.Z);
}
