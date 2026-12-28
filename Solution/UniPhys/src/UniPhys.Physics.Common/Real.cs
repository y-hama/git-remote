using System.Numerics;
using System.Runtime.CompilerServices;
using ILGPU.Algorithms;

namespace UniPhys.Physics;

/// <summary>
/// カーネルで使う実数。同じカーネルを FP32 と FP64 で動かすため、四則演算は INumber&lt;T&gt; に、
/// ILGPU が型引数のまま扱えない変換と関数はここに任せる。
/// </summary>
public interface IReal<T>
{
    static abstract T From(double value);
    static abstract T From(int value);
    static abstract T From(long value);
    /// <summary>FP64 を使えない GPU でも動くように、FP64 を経ずに変える。</summary>
    static abstract T FromFloat(float value);
    static abstract float ToFloat(T value);
    static abstract double ToDouble(T value);
    static abstract int ToInt(T value);
    static abstract long ToLong(T value);
    static abstract T Sqrt(T value);
    static abstract T Exp(T value);
    /// <summary>自然対数。</summary>
    static abstract T Log(T value);
    static abstract T Sin(T value);
    static abstract T Cos(T value);
    static abstract T Atan2(T y, T x);
    /// <summary>1 と、次に大きい数との差。</summary>
    static abstract T Epsilon { get; }
}

public readonly struct Fp32 : IReal<float>
{
    public static float From(double value) => (float)value;
    public static float From(int value) => value;
    public static float From(long value) => value;
    public static float FromFloat(float value) => value;
    public static float ToFloat(float value) => value;
    public static double ToDouble(float value) => value;
    public static int ToInt(float value) => (int)value;
    public static long ToLong(float value) => (long)value;
    public static float Sqrt(float value) => XMath.Sqrt(value);
    public static float Exp(float value) => XMath.Exp(value);
    public static float Log(float value) => XMath.Log(value);
    public static float Sin(float value) => XMath.Sin(value);
    public static float Cos(float value) => XMath.Cos(value);
    public static float Atan2(float y, float x) => XMath.Atan2(y, x);
    public static float Epsilon => 1.1920929e-7f;
}

public readonly struct Fp64 : IReal<double>
{
    public static double From(double value) => value;
    public static double From(int value) => value;
    public static double From(long value) => value;
    public static double FromFloat(float value) => value;
    public static float ToFloat(double value) => (float)value;
    public static double ToDouble(double value) => value;
    public static int ToInt(double value) => (int)value;
    public static long ToLong(double value) => (long)value;
    public static double Sqrt(double value) => XMath.Sqrt(value);
    public static double Exp(double value) => XMath.Exp(value);
    public static double Log(double value) => XMath.Log(value);
    public static double Sin(double value) => XMath.Sin(value);
    public static double Cos(double value) => XMath.Cos(value);
    public static double Atan2(double y, double x) => XMath.Atan2(y, x);
    public static double Epsilon => 2.220446049250313e-16;
}

public struct Vec3<T>(T x, T y, T z) where T : unmanaged, INumber<T>
{
    public T X = x, Y = y, Z = z;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vec3<T> operator +(Vec3<T> a, Vec3<T> b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vec3<T> operator -(Vec3<T> a, Vec3<T> b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vec3<T> operator *(Vec3<T> a, T s) => new(a.X * s, a.Y * s, a.Z * s);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static T Dot(Vec3<T> a, Vec3<T> b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vec3<T> Cross(Vec3<T> a, Vec3<T> b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
}

/// <summary>回転を表す四元数。</summary>
public struct Quat<T>(T x, T y, T z, T w) where T : unmanaged, INumber<T>
{
    public T X = x, Y = y, Z = z, W = w;

    /// <summary>b の回転の後に a の回転を行う合成。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Quat<T> operator *(Quat<T> a, Quat<T> b) => new(
        a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
        a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
        a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
        a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Quat<T> operator +(Quat<T> a, Quat<T> b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.W + b.W);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Quat<T> operator *(Quat<T> a, T s) => new(a.X * s, a.Y * s, a.Z * s, a.W * s);
    public readonly T Square => X * X + Y * Y + Z * Z + W * W;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Quat<T> Conjugate() => new(-X, -Y, -Z, W);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Vec3<T> Rotate(Vec3<T> v)
    {
        var u = new Vec3<T>(X, Y, Z);
        var t = Vec3<T>.Cross(u, v);
        t += t;
        return v + t * W + Vec3<T>.Cross(u, t);
    }
}

/// <summary>3×3 の行列。Mij は i 行 j 列。</summary>
public struct Mat3<T> where T : unmanaged, INumber<T>
{
    public T M00, M01, M02, M10, M11, M12, M20, M21, M22;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Mat3<T> Outer(Vec3<T> a, Vec3<T> b) => new()
    {
        M00 = a.X * b.X, M01 = a.X * b.Y, M02 = a.X * b.Z,
        M10 = a.Y * b.X, M11 = a.Y * b.Y, M12 = a.Y * b.Z,
        M20 = a.Z * b.X, M21 = a.Z * b.Y, M22 = a.Z * b.Z,
    };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Mat3<T> operator +(Mat3<T> a, Mat3<T> b) => new()
    {
        M00 = a.M00 + b.M00, M01 = a.M01 + b.M01, M02 = a.M02 + b.M02,
        M10 = a.M10 + b.M10, M11 = a.M11 + b.M11, M12 = a.M12 + b.M12,
        M20 = a.M20 + b.M20, M21 = a.M21 + b.M21, M22 = a.M22 + b.M22,
    };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Mat3<T> operator *(Mat3<T> a, T s) => new()
    {
        M00 = a.M00 * s, M01 = a.M01 * s, M02 = a.M02 * s,
        M10 = a.M10 * s, M11 = a.M11 * s, M12 = a.M12 * s,
        M20 = a.M20 * s, M21 = a.M21 * s, M22 = a.M22 * s,
    };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Mat3<T> operator *(Mat3<T> a, Mat3<T> b) => new()
    {
        M00 = a.M00 * b.M00 + a.M01 * b.M10 + a.M02 * b.M20, M01 = a.M00 * b.M01 + a.M01 * b.M11 + a.M02 * b.M21, M02 = a.M00 * b.M02 + a.M01 * b.M12 + a.M02 * b.M22,
        M10 = a.M10 * b.M00 + a.M11 * b.M10 + a.M12 * b.M20, M11 = a.M10 * b.M01 + a.M11 * b.M11 + a.M12 * b.M21, M12 = a.M10 * b.M02 + a.M11 * b.M12 + a.M12 * b.M22,
        M20 = a.M20 * b.M00 + a.M21 * b.M10 + a.M22 * b.M20, M21 = a.M20 * b.M01 + a.M21 * b.M11 + a.M22 * b.M21, M22 = a.M20 * b.M02 + a.M21 * b.M12 + a.M22 * b.M22,
    };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vec3<T> operator *(Mat3<T> a, Vec3<T> v) =>
        new(a.M00 * v.X + a.M01 * v.Y + a.M02 * v.Z, a.M10 * v.X + a.M11 * v.Y + a.M12 * v.Z, a.M20 * v.X + a.M21 * v.Y + a.M22 * v.Z);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Mat3<T> Transposed() => new()
    {
        M00 = M00, M01 = M10, M02 = M20,
        M10 = M01, M11 = M11, M12 = M21,
        M20 = M02, M21 = M12, M22 = M22,
    };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly T Trace() => M00 + M11 + M22;

    /// <summary>det(I + この行列) − 1。小さな変形で桁落ちしないよう、展開して求める。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly T DeterminantMinusOne() =>
        Trace()
        + (M00 * M11 - M01 * M10) + (M00 * M22 - M02 * M20) + (M11 * M22 - M12 * M21)
        + M00 * (M11 * M22 - M12 * M21) - M01 * (M10 * M22 - M12 * M20) + M02 * (M10 * M21 - M11 * M20);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly Mat3<T> PlusDiagonal(T s)
    {
        var r = this;
        r.M00 += s;
        r.M11 += s;
        r.M22 += s;
        return r;
    }
}
