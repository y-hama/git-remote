using System.Numerics;
using UniPhys.Compute;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 弾性体の材料の法則。解き方（<see cref="GprSolver{T, TReal}"/>）は、応力と、変形の緩和をここから求める。
/// 応力は、体積の変化に抗う圧力と、残り（ずれ）に分ける。ゴムのようにほとんど縮まない材料では、圧力の波が何倍も速く、
/// 時間の刻みを決めるため、圧力の分だけを別の解き方にできるようにしておく。
/// </summary>
/// <remarks>材料の法則を足す時（降伏、損傷）は、ここに足す。a は、変形していない状態への写像の勾配 A − I。</remarks>
internal static class ElasticLaw
{
    /// <summary>Neo-Hookean 弾性体の応力 σ = (μ (F Fᵀ − I) + λ/2 (J² − 1) I) / J。F = A⁻¹、J = det F。</summary>
    public static Mat3<T> Stress<T, TReal>(Mat3<T> a, GprMaterial<T> material) where T : unmanaged, INumber<T> where TReal : struct, IReal<T> =>
        Shear<T, TReal>(a, material).PlusDiagonal(-Pressure<T, TReal>(a, material));

    /// <summary>応力のうち、ずれの分 μ (F Fᵀ − I) / J。</summary>
    public static Mat3<T> Shear<T, TReal>(Mat3<T> a, GprMaterial<T> material) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        // 小さな変形で桁落ちしないよう、F − I = −F (A − I) と、J の代わりに det A − 1 から求める。
        var ratio = T.One + a.DeterminantMinusOne();
        var stretch = Inverse(a, ratio) * a * -T.One;
        var strain = stretch + stretch.Transposed() + stretch * stretch.Transposed();
        return strain * (material.Density * material.ShearSpeed2 * ratio);
    }

    /// <summary>応力のうち、体積の変化に抗う圧力 −λ/2 (J² − 1) / J。縮むと正。</summary>
    public static T Pressure<T, TReal>(Mat3<T> a, GprMaterial<T> material) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        // J = 1 / det A。
        var volume = a.DeterminantMinusOne();
        var lambda = material.Bulk - material.Density * material.ShearSpeed2 * TReal.From(2.0 / 3);
        return lambda * TReal.From(0.5) * volume * (TReal.From(2) + volume) / (T.One + volume);
    }

    /// <summary>1ステップの変形を加えた後の A − I を、材料が戻す。弾性体は戻さない（降伏する材料は、ここで降伏の曲面へ戻す）。</summary>
    public static Mat3<T> Relax<T, TReal>(Mat3<T> a, GprMaterial<T> material) where T : unmanaged, INumber<T> where TReal : struct, IReal<T> => a;

    /// <summary>I + a の逆行列。</summary>
    private static Mat3<T> Inverse<T>(Mat3<T> a, T determinant) where T : unmanaged, INumber<T>
    {
        T x = T.One + a.M00, y = T.One + a.M11, z = T.One + a.M22;
        return new Mat3<T>
        {
            M00 = y * z - a.M12 * a.M21, M01 = a.M02 * a.M21 - a.M01 * z, M02 = a.M01 * a.M12 - a.M02 * y,
            M10 = a.M12 * a.M20 - a.M10 * z, M11 = x * z - a.M02 * a.M20, M12 = a.M02 * a.M10 - x * a.M12,
            M20 = a.M10 * a.M21 - y * a.M20, M21 = a.M01 * a.M20 - x * a.M21, M22 = x * y - a.M01 * a.M10,
        } * (T.One / determinant);
    }
}
