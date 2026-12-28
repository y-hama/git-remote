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

    /// <summary>傷んだ材料の応力。ずれと引っ張りは (1 − 傷み) 倍になり、押される時の圧力はそのまま伝える。</summary>
    public static Mat3<T> Stress<T, TReal>(Mat3<T> a, GprMaterial<T> material, T damage) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        if (damage <= T.Zero)
            return Stress<T, TReal>(a, material);
        var keep = T.One - damage;
        var pressure = Pressure<T, TReal>(a, material);
        return (Shear<T, TReal>(a, material) * keep).PlusDiagonal(pressure > T.Zero ? -pressure : -pressure * keep);
    }

    /// <summary>ひずみの最大値 crack と塑性ひずみから決まる傷み。0 から 1。</summary>
    public static T Damage<T>(T crack, T plastic, GprMaterial<T> material) where T : unmanaged, INumber<T>
    {
        if (material.Onset <= T.Zero)
            return T.Zero;
        var damage = T.Zero;
        // 引っ張りで割れる: 応力がひずみの増加とともに直線で 0 になる。
        if (crack > material.Onset && material.Final > material.Onset)
            damage = T.Min(T.One, material.Final * (crack - material.Onset) / (crack * (material.Final - material.Onset)));
        if (material.Ductile > T.Zero && plastic > material.Ductile)
            damage = T.Max(damage, T.Min(T.One, (plastic - material.Ductile) / material.Span));
        return damage;
    }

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

    /// <summary>降伏の戻し写像の結果。</summary>
    /// <param name="Distortion">戻した後の A − I。</param>
    /// <param name="Flow">増えた相当塑性ひずみ。</param>
    /// <param name="Released">失われた弾性エネルギー（質量あたり）。</param>
    /// <param name="Cracked">ひびの進み（引っ張りのひずみの最大値）の増え分。</param>
    public readonly record struct Relaxed<T>(Mat3<T> Distortion, T Flow, T Released, T Cracked) where T : unmanaged, INumber<T>;

    /// <summary>
    /// 1ステップの変形を加えた後の A − I を、材料が戻す。降伏する材料は、ミーゼス応力が降伏応力を超えた分を、
    /// 体積を変えずに（塑性の流れは体積を保つ）降伏の曲面へ戻す。弾性体は戻さない。
    /// </summary>
    /// <remarks>
    /// 弾性の伸び λ の対数の偏差を同じ割合で縮める（放射リターン）。応力は弾性の式と同じ neo-Hookean で測るので、戻した後の応力はちょうど降伏応力になる。
    /// 流れの向きを対数の偏差の向きとするのは、弾性ひずみが小さい（金属で約 0.1%）時の近似で、相対誤差は弾性ひずみの大きさ程度。
    /// 回転には依らない（AᵀA だけを使う）ので、大きく回っていても同じになる。
    /// </remarks>
    public static Relaxed<T> Relax<T, TReal>(Mat3<T> a, T plastic, T crack, GprMaterial<T> material) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var yielded = Yield<T, TReal>(a, plastic, material);
        return material.Onset > T.Zero ? Break<T, TReal>(yielded, plastic, crack, material) : yielded;
    }

    /// <summary>降伏の曲面へ戻す。</summary>
    private static Relaxed<T> Yield<T, TReal>(Mat3<T> a, T plastic, GprMaterial<T> material) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var unchanged = new Relaxed<T>(a, T.Zero, T.Zero, T.Zero);
        if (material.Yield <= T.Zero)
            return unchanged;
        // 降伏していない格子は、応力を見るだけで分かる。
        var shear = Shear<T, TReal>(a, material);
        var mean = shear.Trace() * TReal.From(1.0 / 3);
        var deviator = shear.PlusDiagonal(-mean);
        var square = deviator.M00 * deviator.M00 + deviator.M11 * deviator.M11 + deviator.M22 * deviator.M22
            + (deviator.M01 * deviator.M01 + deviator.M02 * deviator.M02 + deviator.M12 * deviator.M12) * TReal.From(2);
        var trial = TReal.Sqrt(square * TReal.From(1.5));
        var yield = Strength(plastic, material);
        if (trial <= yield)
            return unchanged;

        // AᵀA = I + g。g の固有値 γ から、弾性の伸びの対数 ln λ = −ln(1 + γ)/2。
        var g = a + a.Transposed() + a.Transposed() * a;
        var (values, vectors) = Eigen<T, TReal>(g);
        var minusHalf = TReal.From(-0.5);
        var log = new Vec3<T>(Log1p<T, TReal>(values.X), Log1p<T, TReal>(values.Y), Log1p<T, TReal>(values.Z)) * minusHalf;
        var third = TReal.From(1.0 / 3);
        var center = (log.X + log.Y + log.Z) * third;
        var d = new Vec3<T>(log.X - center, log.Y - center, log.Z - center);
        // 偏差を全部戻した時に増える相当塑性ひずみ。
        var whole = TReal.Sqrt(Vec3<T>.Dot(d, d) * TReal.From(2.0 / 3));
        if (whole <= T.Zero)
            return unchanged;
        var two = TReal.From(2);
        var mu = material.Density * material.ShearSpeed2 * (T.One + a.DeterminantMinusOne());
        // 偏差を s 倍にした時の応力が、硬化した降伏応力と等しくなる s を、ニュートン法で求める。
        var s = yield / trial;
        for (var k = 0; k < 6; k++)
        {
            var e = Stretched<T, TReal>(center, d, s);
            var m = (e.X + e.Y + e.Z) * third;
            var dev = new Vec3<T>(e.X - m, e.Y - m, e.Z - m);
            var size = TReal.Sqrt(Vec3<T>.Dot(dev, dev) * TReal.From(1.5));
            if (size <= T.Zero)
                break;
            var now = plastic + (T.One - s) * whole;
            var strength = Strength(now, material);
            var slope = mu * TReal.From(1.5) / size * two
                * (dev.X * d.X * (T.One + e.X) + dev.Y * d.Y * (T.One + e.Y) + dev.Z * d.Z * (T.One + e.Z));
            if (material.Limit <= T.Zero || strength < material.Limit)
                slope += material.Hardening * whole;
            if (slope <= T.Zero)
                break;
            s = T.Max(T.Zero, T.Min(T.One, s - (mu * size - strength) / slope));
        }

        // A = R U の U だけを置き換える。U と置き換えた U は固有ベクトルが同じなので、右から掛けるだけでよい。
        var back = T.One - s;
        var change = Compose(vectors, new Vec3<T>(Expm1<T, TReal>(d.X * back), Expm1<T, TReal>(d.Y * back), Expm1<T, TReal>(d.Z * back)));
        var result = a + change + a * change;
        // 体積は変わらないので、失われた弾性エネルギーは μ/2 (tr B の減り)。
        var (before, after) = (Stretched<T, TReal>(center, d, T.One), Stretched<T, TReal>(center, d, s));
        var released = (before.X - after.X + (before.Y - after.Y) + (before.Z - after.Z)) * material.ShearSpeed2 * TReal.From(0.5);
        return new(result, back * whole, T.Max(T.Zero, released), T.Zero);
    }

    /// <summary>
    /// ひびを進める。傷みが増えると、その分の弾性エネルギー（ずれと、引っ張りの体積の分）が失われる。
    /// 切れた材料は引っ張られると応力の無い状態（変形していない密度）に戻り、質量が足りない所は空所になる。
    /// </summary>
    private static Relaxed<T> Break<T, TReal>(Relaxed<T> state, T plastic, T crack, GprMaterial<T> material) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var a = state.Distortion;
        var volume = a.DeterminantMinusOne();
        var j = T.One / (T.One + volume);
        var mu = material.Density * material.ShearSpeed2;
        var g = a + a.Transposed() + a.Transposed() * a;
        var square = g.M00 * g.M00 + g.M11 * g.M11 + g.M22 * g.M22 + (g.M01 * g.M01 + g.M02 * g.M02 + g.M12 * g.M12) * TReal.From(2);
        var pressure = Pressure<T, TReal>(a, material);
        var cracked = crack;
        // 主応力の上限が強さに届かない格子は、固有値を求めない。
        var reach = TReal.Sqrt(square) * mu * TReal.From(1.5) / j - pressure;
        if (reach > material.Young * T.Max(crack, material.Onset))
        {
            var (values, _) = Eigen<T, TReal>(g);
            var least = T.Min(values.X, T.Min(values.Y, values.Z));
            var principal = mu * (-least / (T.One + least)) / j - pressure;
            cracked = T.Max(crack, principal / material.Young);
        }
        var before = Damage(crack, plastic, material);
        var after = Damage(cracked, plastic + state.Flow, material);
        var released = state.Released * (T.One - after);
        if (after > before)
        {
            // μ/2 (tr B − 3 − 2 ln J) + 引っ張りの時の λ/4 (J² − 1 − 2 ln J)。密度で割って質量あたりにする。
            var (values, _) = Eigen<T, TReal>(g);
            var half = TReal.From(0.5);
            var lnJ = -Log1p<T, TReal>(volume);
            var trace = -values.X / (T.One + values.X) - values.Y / (T.One + values.Y) - values.Z / (T.One + values.Z);
            var stored = mu * half * (trace - lnJ - lnJ);
            if (j > T.One)
            {
                var lambda = material.Bulk - mu * TReal.From(2.0 / 3);
                var squared = (j - T.One) * (j + T.One);
                stored += lambda * TReal.From(0.25) * (squared - lnJ - lnJ);
            }
            released += (after - before) * T.Max(T.Zero, stored) / material.Density;
        }
        if (after >= TReal.From(0.999) && j > T.One)
            a = default;
        return new(a, state.Flow, released, cracked - crack);
    }

    /// <summary>相当塑性ひずみが plastic の時の降伏応力。</summary>
    private static T Strength<T>(T plastic, GprMaterial<T> material) where T : unmanaged, INumber<T>
    {
        var strength = material.Yield + material.Hardening * plastic;
        return material.Limit > T.Zero ? T.Min(strength, material.Limit) : strength;
    }

    /// <summary>λ² − 1。ln λ = center + d·s。</summary>
    private static Vec3<T> Stretched<T, TReal>(T center, Vec3<T> d, T s) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var two = TReal.From(2);
        return new(Expm1<T, TReal>((center + d.X * s) * two), Expm1<T, TReal>((center + d.Y * s) * two), Expm1<T, TReal>((center + d.Z * s) * two));
    }

    /// <summary>ln(1 + x)。x が小さくても桁落ちしない。</summary>
    private static T Log1p<T, TReal>(T x) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var u = T.One + x;
        return u == T.One ? x : TReal.Log(u) * (x / (u - T.One));
    }

    /// <summary>eˣ − 1。x が小さくても桁落ちしない。</summary>
    private static T Expm1<T, TReal>(T x) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var u = TReal.Exp(x);
        if (u == T.One)
            return x;
        var v = u - T.One;
        return v == -T.One ? v : v * (x / TReal.Log(u));
    }

    /// <summary>V diag(values) Vᵀ。</summary>
    private static Mat3<T> Compose<T>(Mat3<T> v, Vec3<T> values) where T : unmanaged, INumber<T>
    {
        var scaled = new Mat3<T>
        {
            M00 = v.M00 * values.X, M01 = v.M01 * values.Y, M02 = v.M02 * values.Z,
            M10 = v.M10 * values.X, M11 = v.M11 * values.Y, M12 = v.M12 * values.Z,
            M20 = v.M20 * values.X, M21 = v.M21 * values.Y, M22 = v.M22 * values.Z,
        };
        return scaled * v.Transposed();
    }

    /// <summary>対称な行列の固有値と固有ベクトル（列）。巡回ヤコビ法。</summary>
    private static (Vec3<T> Values, Mat3<T> Vectors) Eigen<T, TReal>(Mat3<T> m) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        T xx = m.M00, yy = m.M11, zz = m.M22, xy = m.M01, xz = m.M02, yz = m.M12;
        var v = new Mat3<T> { M00 = T.One, M11 = T.One, M22 = T.One };
        // 3×3 は、数回の巡回で丸めの大きさまで対角になる。
        for (var sweep = 0; sweep < 5; sweep++)
        {
            var (c, s, t) = Rotation<T, TReal>(xx, yy, xy);
            (xx, yy, xy) = (xx - t * xy, yy + t * xy, T.Zero);
            (xz, yz) = (c * xz - s * yz, s * xz + c * yz);
            (v.M00, v.M01) = (c * v.M00 - s * v.M01, s * v.M00 + c * v.M01);
            (v.M10, v.M11) = (c * v.M10 - s * v.M11, s * v.M10 + c * v.M11);
            (v.M20, v.M21) = (c * v.M20 - s * v.M21, s * v.M20 + c * v.M21);

            (c, s, t) = Rotation<T, TReal>(xx, zz, xz);
            (xx, zz, xz) = (xx - t * xz, zz + t * xz, T.Zero);
            (xy, yz) = (c * xy - s * yz, s * xy + c * yz);
            (v.M00, v.M02) = (c * v.M00 - s * v.M02, s * v.M00 + c * v.M02);
            (v.M10, v.M12) = (c * v.M10 - s * v.M12, s * v.M10 + c * v.M12);
            (v.M20, v.M22) = (c * v.M20 - s * v.M22, s * v.M20 + c * v.M22);

            (c, s, t) = Rotation<T, TReal>(yy, zz, yz);
            (yy, zz, yz) = (yy - t * yz, zz + t * yz, T.Zero);
            (xy, xz) = (c * xy - s * xz, s * xy + c * xz);
            (v.M01, v.M02) = (c * v.M01 - s * v.M02, s * v.M01 + c * v.M02);
            (v.M11, v.M12) = (c * v.M11 - s * v.M12, s * v.M11 + c * v.M12);
            (v.M21, v.M22) = (c * v.M21 - s * v.M22, s * v.M21 + c * v.M22);
        }
        return (new(xx, yy, zz), v);
    }

    /// <summary>[[pp, pq], [pq, qq]] を対角にする回転の cos、sin、tan。</summary>
    private static (T Cos, T Sin, T Tan) Rotation<T, TReal>(T pp, T qq, T pq) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        if (pq == T.Zero)
            return (T.One, T.Zero, T.Zero);
        var theta = (qq - pp) / (pq + pq);
        var t = T.One / (T.Abs(theta) + TReal.Sqrt(theta * theta + T.One));
        if (theta < T.Zero)
            t = -t;
        var c = T.One / TReal.Sqrt(t * t + T.One);
        return (c, t * c, t);
    }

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
