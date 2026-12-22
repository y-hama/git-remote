using System.Numerics;
using UniPhys.Physics;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 1辺が1の立方体を平面で切った時の体積（Scardovelli と Zaleski の式）。
/// 平面は a·x + b·y + c·z = cut で表し、係数は0以上とする。
/// </summary>
internal static class Plane
{
    /// <summary>a·x + b·y + c·z ≤ cut の側の体積。</summary>
    public static T Volume<T, TReal>(T a, T b, T c, T cut) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var sum = a + b + c;
        if (cut <= T.Zero)
            return T.Zero;
        if (cut >= sum)
            return T.One;
        // 係数の和を1にそろえ、小さい順に並べ、体積が半分以下の側を求める。
        var (m1, m2, m3) = (a / sum, b / sum, c / sum);
        if (m1 > m2) (m1, m2) = (m2, m1);
        if (m2 > m3) (m2, m3) = (m3, m2);
        if (m1 > m2) (m1, m2) = (m2, m1);
        // 小さすぎる係数は、桁落ちを避けるため 0 とみなす。
        var tiny = TReal.From(1e-3);
        if (m1 < tiny) m1 = T.Zero;
        if (m2 < tiny) m2 = T.Zero;
        var total = m1 + m2 + m3;
        var at = cut / sum * total;
        var low = T.Min(at, total - at);
        var (two, three, six) = (TReal.From(2), TReal.From(3), TReal.From(6));
        var m12 = m1 + m2;
        T v;
        if (low < m1)
            v = low * low * low / (six * m1 * m2 * m3);
        else if (low < m2)
            v = low * (low - m1) / (two * m2 * m3) + m1 * m1 / (six * m2 * m3);
        else if (low >= m12 && m12 <= m3)
            v = (two * low - m12) / (two * m3);
        else
        {
            v = low * low * (three * m12 - low) + m1 * m1 * (m1 - three * low) + m2 * m2 * (m2 - three * low);
            if (low > m3)
                v += (low - m3) * (low - m3) * (low - m3) * -T.One;
            v /= six * m1 * m2 * m3;
        }
        return at <= total - at ? v : T.One - v;
    }

    /// <summary>体積が volume になる平面の位置。</summary>
    public static T Cut<T, TReal>(T a, T b, T c, T volume) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var (low, high) = (T.Zero, a + b + c);
        var half = TReal.From(0.5);
        for (var i = 0; i < 24; i++)
        {
            var middle = (low + high) * half;
            if (Volume<T, TReal>(a, b, c, middle) < volume)
                low = middle;
            else
                high = middle;
        }
        return (low + high) * half;
    }

    /// <summary>係数が a の軸に垂直な面から、内側へ厚さ thickness の範囲で、物体が占める割合。</summary>
    /// <param name="outer">面が、物体の外側に向いた側にあるか。</param>
    public static T Slab<T, TReal>(T a, T b, T c, T cut, T thickness, bool outer) where T : unmanaged, INumber<T> where TReal : struct, IReal<T> =>
        Volume<T, TReal>(a * thickness, b, c, outer ? cut - a * (T.One - thickness) : cut);
}
