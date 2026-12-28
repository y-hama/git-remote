using System.Numerics;
using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>ある場所の媒質。密度 [kg/m³]、粘性率 [Pa·s]、流れの速度 [m/s]。</summary>
public struct Surroundings<T> where T : unmanaged, INumber<T>
{
    public T Density, Viscosity;
    public Vec3<T> Flow;
}

/// <summary>カーネルに渡す媒質。<see cref="Medium"/> を数だけにしたもの。</summary>
public struct MediumData<T> where T : unmanaged, INumber<T>
{
    /// <summary><see cref="MediumKind"/>。</summary>
    public int Kind;
    public T Temperature, Pressure, Density, Viscosity, Roughness;
    public Vec3<T> Flow;
    /// <summary>格子で流体を計算している直方体。この中では、式の力を働かせない（二重にかけない）。無ければ、大きさが 0。</summary>
    public Vec3<T> Low, High;
}

/// <summary>
/// 物体の形のうち、媒質の力に要るもの。Kind は <see cref="SolidKind"/>、Size は ObstacleForm と同じ。
/// </summary>
public struct WettedShape<T> where T : unmanaged, INumber<T>
{
    public int Kind;
    public Vec3<T> Size;
    /// <summary>体積 [m³] と表面積 [m²]。</summary>
    public T Volume, Area;
}

/// <summary>表面を分けた小片。位置と外向きの面積ベクトルは、物体の重心を原点とする世界の向き。Drag は、この向きに進む時の抗力の係数。</summary>
public interface IPanels<T> where T : unmanaged, INumber<T>
{
    int Count { get; }
    void Get(int index, out Vec3<T> arm, out Vec3<T> area, out T drag);
}

/// <summary>
/// 媒質が物体に働かせる力。画面と学習、CPU と GPU で、同じ式を使う。浮力は含まない（体積と密度だけで決まるので、呼ぶ側が足す）。
/// </summary>
/// <remarks>
/// どれも測定にもとづく近似で、流体の方程式を解いてはいない。
/// 球の抗力は Clift &amp; Gauvin (1970) と Morrison (2013) の式（Re ≤ 1e6、滑らかな球）。
/// ほかの形は、遅い流れの分を Hölzer &amp; Sommerfeld (2008) の式の粘性の項、速い流れの分を面の小片ごとの力で求める。
/// 小片の力は、½ρ × 係数 × |u| × (u・面積) を、流れに向かう面だけに働かせる。係数は、Hoerner の風洞の測定値に、まっすぐ当たる時に合うように決める。
/// 球の曲がる力（マグヌス力）は、遅い流れは Rubinow &amp; Keller (1961)、速い流れは回転する球技の球の測定値（Sawicki ほか (2003)）。
/// 回転への抵抗は、Stokes の式と Dennis ほか (1980) の式。
/// </remarks>
public static class Aerodynamics<T, TReal> where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private static T N(double v) => TReal.From(v);
    private static T Length(Vec3<T> v) => TReal.Sqrt(Vec3<T>.Dot(v, v));
    private static T Pow(T x, T y) => TReal.Exp(y * TReal.Log(x));

    /// <summary>高さ z の媒質。大気は、対流圏の国際標準大気（高さ 11 km まで）と、Sutherland の粘性の式。</summary>
    public static Surroundings<T> At(MediumData<T> m, T z)
    {
        var found = new Surroundings<T> { Density = m.Density, Viscosity = m.Viscosity, Flow = m.Flow };
        if (m.Kind == (int)MediumKind.Vacuum)
            return default;
        if (m.Kind == (int)MediumKind.Air)
        {
            var height = T.Min(T.Max(z, N(-500)), N(11000));
            var temperature = m.Temperature - N(0.0065) * height;
            // g M / (R × 気温の減り方)。
            var pressure = m.Pressure * Pow(temperature / m.Temperature, N(5.25588));
            found.Density = pressure / (N(287.05287) * temperature);
            var ratio = temperature / N(273.15);
            found.Viscosity = N(1.716e-5) * ratio * TReal.Sqrt(ratio) * (N(273.15 + 110.4) / (temperature + N(110.4)));
        }
        if (m.Roughness > T.Zero)
        {
            var share = z > m.Roughness ? TReal.Log(z / m.Roughness) / TReal.Log(N(Medium.ReferenceHeight) / m.Roughness) : T.Zero;
            found.Flow = m.Flow * share;
        }
        return found;
    }

    /// <summary>
    /// 滑らかな球の抗力係数。Re 1×10⁵ までは Clift &amp; Gauvin (1970)、2×10⁵ からは Morrison (2013) で、間はつなぐ。
    /// Re = 3×10⁵ 付近で急に下がる（抗力の危機）。
    /// </summary>
    public static T SphereDrag(T re)
    {
        var low = N(24) / re * (T.One + N(0.15) * Pow(re, N(0.687))) + N(0.42) / (T.One + N(4.25e4) * Pow(re, N(-1.16)));
        if (re <= N(1e5))
            return low;
        var a = re / N(5);
        var b = Pow(re / N(2.63e5), N(-7.94));
        var c = re / N(1e6);
        var high = N(24) / re + N(2.6) * a / (T.One + Pow(a, N(1.52))) + N(0.411) * b / (T.One + Pow(re / N(2.63e5), N(-8))) + N(0.25) * c / (T.One + c);
        var share = T.Min(TReal.Log(re / N(1e5)) / N(0.6931471805599453), T.One);
        return low + (high - low) * share;
    }

    /// <summary>回る球の揚力係数。spin は、表面の速さ ÷ 進む速さ。</summary>
    public static T SphereLift(T spin, T re)
    {
        // 速い流れ。測定は Re 1e5 前後の球技の球で、滑らかな球では向きが逆になる領域があるが、表さない。
        var fast = spin < N(0.1) ? N(1.5) * spin : T.Min(N(0.09) + N(0.6) * spin, N(0.45));
        var slow = N(2) * spin;
        var share = T.Min(T.Max(TReal.Log(T.Max(re, N(1))) / N(6.907755278982137), T.Zero), T.One);
        return slow + (fast - slow) * share;
    }

    /// <summary>回る球が受ける、回転を止めるモーメントの係数（½ρω²r⁵ で割ったもの）。</summary>
    public static T SpinDrag(T re) => T.Max(N(16 * Math.PI) / re, N(6.45) / TReal.Sqrt(re) + N(32.1) / re);

    /// <summary>円柱の側面に、横から当たる時の抗力係数。長さ ÷ 直径の短い円柱は、端を回り込むので小さい（Hoerner）。</summary>
    public static T CylinderDrag(T slender, T re)
    {
        var drag = slender < N(1) ? N(0.63)
            : slender < N(5) ? N(0.63) + (slender - N(1)) * N(0.11 / 4)
            : slender < N(10) ? N(0.74) + (slender - N(5)) * N(0.08 / 5)
            : slender < N(40) ? N(0.82) + (slender - N(10)) * N(0.16 / 30)
            : N(1.2);
        // 滑らかな円柱の抗力の危機。Re 2e5 から 5e5 で、0.25 倍に下がる。
        var crisis = T.Min(T.Max(TReal.Log(T.Max(re, N(1)) / N(2e5)) / N(0.9162907318741551), T.Zero), T.One);
        return drag * (T.One - N(0.75) * crisis);
    }

    /// <summary>平らな底に、まっすぐ当たる時の抗力係数。slender は、流れの向きの長さ ÷ 幅。0 は板（Hoerner）。</summary>
    public static T FaceDrag(T slender) =>
        slender < N(1) ? N(1.17) - slender * N(0.12)
        : slender < N(2) ? N(1.05) - (slender - N(1)) * N(0.15)
        : slender < N(4) ? N(0.9) - (slender - N(2)) * N(0.025)
        : N(0.85);

    /// <summary>円柱の端に、軸の向きに当たる時の抗力係数。slender は、長さ ÷ 直径。0 は円板（Hoerner）。</summary>
    public static T EndDrag(T slender) =>
        slender < N(0.5) ? N(1.17) - slender * N(0.04)
        : slender < N(1) ? N(1.15) - (slender - N(0.5)) * N(0.5)
        : slender < N(2) ? N(0.9) - (slender - N(1)) * N(0.05)
        : slender < N(4) ? N(0.85) + (slender - N(2)) * N(0.01)
        : T.Min(N(0.87) + (slender - N(4)) * N(0.03), N(0.99));

    /// <summary>円錐の、とがった方から当たる時の抗力係数。sine は、半分の頂角の正弦（Hoerner）。</summary>
    public static T ConeDrag(T sine) => T.Min(N(0.2) + N(1.0) * sine, N(1.17));

    /// <summary>小片の抗力の係数。normal は、物体の形の座標での、外向きの単位法線。re は円柱の抗力の危機を見るためのもの。</summary>
    public static T PanelDrag(WettedShape<T> shape, Vec3<T> normal, T re)
    {
        var size = shape.Size;
        if (shape.Kind == (int)SolidKind.Box)
        {
            var (x, y, z) = (T.Abs(normal.X), T.Abs(normal.Y), T.Abs(normal.Z));
            var (along, a, b) = x > y && x > z ? (size.X, size.Y, size.Z) : y > z ? (size.Y, size.Z, size.X) : (size.Z, size.X, size.Y);
            return FaceDrag(along / TReal.Sqrt(a * b));
        }
        var radius = size.X;
        // 側面の小片を、横から当たる向きに足すと、投影した面積の π/4 倍になる。それを打ち消す。
        var round = N(4 / Math.PI);
        if (shape.Kind == (int)SolidKind.Cylinder)
            return T.Abs(normal.Z) > N(0.5) ? EndDrag(size.Y / radius) : CylinderDrag(size.Y / radius, re) * round;
        if (shape.Kind == (int)SolidKind.Cone)
        {
            if (normal.Z < N(-0.5))
                return N(1.17);
            // 側面の法線の、軸の向きの成分が、半分の頂角の正弦。
            var sine = T.Max(normal.Z, N(0.05));
            return ConeDrag(sine) / sine;
        }
        // 輪の管は、長い円柱とみなす。
        return N(1.2) * round;
    }

    /// <summary>
    /// 物体1つが媒質から受ける力と、重心のまわりのモーメント。velocity は、重心の、媒質に対する速度。
    /// panels は、球では使わない。
    /// </summary>
    public static void Act<TPanels>(WettedShape<T> shape, Surroundings<T> around, Vec3<T> velocity, Vec3<T> angular, TPanels panels, out Vec3<T> force, out Vec3<T> moment)
        where TPanels : struct, IPanels<T>
    {
        force = default;
        moment = default;
        var (rho, mu) = (around.Density, around.Viscosity);
        if (rho <= T.Zero)
            return;
        var speed = Length(velocity);
        var spin = Length(angular);
        var pi = N(Math.PI);
        // 体積が同じ球の半径。
        var equal = Pow(shape.Volume * N(3 / (4 * Math.PI)), N(1.0 / 3));
        var disc = pi * equal * equal;
        var re = T.Max(rho * speed * equal * N(2) / mu, N(1e-6));
        if (shape.Kind == (int)SolidKind.Sphere)
        {
            var radius = shape.Size.X;
            force = velocity * -(N(0.5) * rho * speed * disc * SphereDrag(re));
            var across = Vec3<T>.Cross(angular, velocity);
            var size = Length(across);
            if (size > T.Zero && speed > T.Zero)
            {
                // 回転の軸のうち、流れに直角な成分だけが曲げる。
                var ratio = radius * size / (speed * speed);
                force += across * (N(0.5) * rho * speed * speed * disc * SphereLift(ratio, re) / size);
            }
        }
        else
        {
            var projected = T.Zero;
            var way = speed > T.Zero ? velocity * (T.One / speed) : default;
            for (var i = 0; i < panels.Count; i++)
            {
                panels.Get(i, out var arm, out var area, out var drag);
                var front = Vec3<T>.Dot(way, area);
                if (front > T.Zero)
                    projected += front;
                var moving = velocity + Vec3<T>.Cross(angular, arm);
                var into = Vec3<T>.Dot(moving, area);
                if (into <= T.Zero)
                    continue;
                var size = Length(area);
                var push = area * (-(N(0.5) * rho * drag * Length(moving) * into) / T.Max(size, N(1e-30)));
                force += push;
                moment += Vec3<T>.Cross(arm, push);
            }
            if (speed > T.Zero)
            {
                // Hölzer & Sommerfeld の式の粘性の項。球形度と、流れに直角な向きの球形度で、形の違いを入れる。
                var round = T.Min(N(4) * disc / shape.Area, T.One);
                var crosswise = disc / T.Max(projected, N(1e-30));
                var slow = N(8) / (re * TReal.Sqrt(crosswise)) + N(16) / (re * TReal.Sqrt(round)) + N(3) / (TReal.Sqrt(re) * Pow(round, N(0.75)));
                force += velocity * -(N(0.5) * rho * speed * disc * slow);
            }
        }
        if (spin > T.Zero)
        {
            var reach = shape.Kind == (int)SolidKind.Sphere ? shape.Size.X : equal;
            var turning = T.Max(rho * spin * reach * reach / mu, N(1e-6));
            var fifth = reach * reach * reach * reach * reach;
            moment += angular * -(N(0.5) * rho * spin * fifth * SpinDrag(turning));
        }
    }

    /// <summary>
    /// 抵抗の力にかける割合。ratio は、抵抗 × 刻み ÷（質量 × 速さ）。0.5 までは 1（刻みの前後の力の平均で、2次の精度）。
    /// それより抵抗が強い（軽い物を水に入れた）時だけ小さくし、行き過ぎて揺れないようにする。
    /// </summary>
    public static T Average(T ratio) => ratio <= N(0.5) ? T.One : (T.One - TReal.Exp(N(0.5) - ratio)) / (ratio - N(0.5));
}
