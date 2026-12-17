using System.Runtime.CompilerServices;

namespace Env3D.Compute;

/// <summary>
/// 倍精度エミュレーション (double-float)。単精度 2 つ (Hi, Lo) で値 Hi + Lo を表す。有効数字約 14 桁 (設計 01 §6.3)。
/// 誤差なし変換 (TwoSum と、Dekker の分割による TwoProd) で実装し、FMA 命令に依存しない。
/// GPU カーネル内でも使えるよう、静的メソッドと値型のみで構成する。
/// </summary>
public readonly struct DF64
{
    public readonly float Hi;
    public readonly float Lo;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public DF64(float hi, float lo) { Hi = hi; Lo = lo; }

    public static DF64 FromDouble(double d)
    {
        float hi = (float)d;
        return new DF64(hi, (float)(d - hi));
    }

    public double ToDouble() => (double)Hi + Lo;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static DF64 QuickTwoSum(float a, float b)
    {
        float s = a + b;
        return new DF64(s, b - (s - a));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static DF64 TwoSum(float a, float b)
    {
        float s = a + b;
        float v = s - a;
        return new DF64(s, (a - (s - v)) + (b - v));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Split(float a, out float hi, out float lo)
    {
        float t = 4097.0f * a;          // 2^12 + 1 (単精度の仮数 24 bit を 12 bit ずつに分ける)
        hi = t - (t - a);
        lo = a - hi;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static DF64 TwoProd(float a, float b)
    {
        float p = a * b;
        Split(a, out float ah, out float al);
        Split(b, out float bh, out float bl);
        float err = ((ah * bh - p) + ah * bl + al * bh) + al * bl;
        return new DF64(p, err);
    }

    public static DF64 operator +(DF64 a, DF64 b)
    {
        var s = TwoSum(a.Hi, b.Hi);
        var t = TwoSum(a.Lo, b.Lo);
        var u = QuickTwoSum(s.Hi, s.Lo + t.Hi);
        return QuickTwoSum(u.Hi, u.Lo + t.Lo);
    }

    public static DF64 operator -(DF64 a) => new(-a.Hi, -a.Lo);
    public static DF64 operator -(DF64 a, DF64 b) => a + (-b);

    public static DF64 operator *(DF64 a, DF64 b)
    {
        var p = TwoProd(a.Hi, b.Hi);
        float lo = p.Lo + (a.Hi * b.Lo + a.Lo * b.Hi);
        return QuickTwoSum(p.Hi, lo);
    }

    public static DF64 operator /(DF64 a, DF64 b)
    {
        float q1 = a.Hi / b.Hi;
        var r = a - b * new DF64(q1, 0);
        float q2 = r.Hi / b.Hi;
        r -= b * new DF64(q2, 0);
        float q3 = r.Hi / b.Hi;
        var q = QuickTwoSum(q1, q2);
        return q + new DF64(q3, 0);
    }

    public static DF64 Sqrt(DF64 a)
    {
        if (a.Hi <= 0) return new DF64(0, 0);
        float x = 1.0f / MathF.Sqrt(a.Hi);
        float ax = a.Hi * x;
        var axd = new DF64(ax, 0);
        var diff = a - axd * axd;
        return axd + new DF64(diff.Hi * (x * 0.5f), 0);
    }
}
