using System.Numerics;

namespace MulDimen.Rendering;

/// <summary>カーネルの中で使う3次元のベクトル。System.Numerics.Vector3 の計算は、ILGPU が GPU 用に変換できない。</summary>
public struct Float3(float x, float y, float z)
{
    public float X = x, Y = y, Z = z;

    public static implicit operator Float3(Vector3 v) => new(v.X, v.Y, v.Z);
    public static Float3 operator +(Float3 a, Float3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Float3 operator -(Float3 a, Float3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Float3 operator *(Float3 a, Float3 b) => new(a.X * b.X, a.Y * b.Y, a.Z * b.Z);
    public static Float3 operator *(Float3 a, float s) => new(a.X * s, a.Y * s, a.Z * s);
    public static float Dot(Float3 a, Float3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
}
