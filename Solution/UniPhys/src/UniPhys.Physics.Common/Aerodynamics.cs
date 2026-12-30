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
    /// <summary>形の座標の x、y、z の軸の、今の世界での向き。薄い板の力に使う。</summary>
    public Vec3<T> AxisX, AxisY, AxisZ;
}

/// <summary>表面を分けた小片。位置と外向きの面積ベクトルは、物体の重心を原点とする世界の向き。Drag は、この向きに進む時の抗力の係数。</summary>
public interface IPanels<T> where T : unmanaged, INumber<T>
{
    int Count { get; }
    void Get(int index, out Vec3<T> arm, out Vec3<T> area);
    /// <summary>流れに向いた小片だけで要るので、位置と面積とは別に求める。</summary>
    T Drag(int index);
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
        if (IsPlate(shape))
        {
            Plate(shape, around, velocity, angular, out force, out moment);
            return;
        }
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
                panels.Get(i, out var arm, out var area);
                var front = Vec3<T>.Dot(way, area);
                if (front > T.Zero)
                    projected += front;
                var moving = velocity + Vec3<T>.Cross(angular, arm);
                var into = Vec3<T>.Dot(moving, area);
                if (into <= T.Zero)
                    continue;
                var size = Length(area);
                var drag = panels.Drag(i);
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

    /// <summary>薄い板とみなす直方体: 一番薄い辺が、次に短い辺の 1/4 未満。</summary>
    public static bool IsPlate(WettedShape<T> shape)
    {
        if (shape.Kind != (int)SolidKind.Box)
            return false;
        var (x, y, z) = (shape.Size.X, shape.Size.Y, shape.Size.Z);
        var thin = T.Min(x, T.Min(y, z));
        var middle = x + y + z - thin - T.Max(x, T.Max(y, z));
        return thin < N(0.25) * middle;
    }

    /// <summary>板の薄い軸が x、y、z のどれか（0、1、2）。</summary>
    private static int ThinAxis(Vec3<T> size) => size.X <= size.Y && size.X <= size.Z ? 0 : size.Y <= size.Z ? 1 : 2;

    /// <summary>有限の幅の板の、循環による揚力の割合。slender は、翼幅 ÷ 翼弦。無限に長い板で 1（揚力線の考え方）。</summary>
    private static T Span(T slender) => slender / (slender + N(0.6));

    /// <summary>有限の幅の翼の、回転による循環の割合（Helmbold の式の、無限に長い翼に対する割合）。slender は、翼幅 ÷ 翼弦。</summary>
    private static T Finite(T slender) => slender / (N(2) + TReal.Sqrt(N(4) + slender * slender));

    /// <summary>
    /// 薄い板の、準定常の力とモーメント。落ちる板の研究の式（Andersen, Pesavento &amp; Wang (2005)）を、3次元の板へ広げる。
    /// 係数は同じ研究の力の測定と模型の値の範囲（CT = 1.2、CR = 1.4、抗力 0.1～2.0）。回転への抵抗 μ1 = 0.05、μ2 = 0.02 は、
    /// 水中の3つの板と空気中のカード1枚の測定に合うように決めた。
    /// 有限の幅は、揚力の割合（回転の分は Helmbold の式）、揚力にともなう誘導抗力（揚力線理論）、まっすぐ当たる時の抗力の測定値（Hoerner）で入れる。付加質量は <see cref="Carried"/>。
    /// </summary>
    private static void Plate(WettedShape<T> shape, Surroundings<T> around, Vec3<T> velocity, Vec3<T> angular, out Vec3<T> force, out Vec3<T> moment)
    {
        var (rho, mu) = (around.Density, around.Viscosity);
        var size = shape.Size;
        var thin = ThinAxis(size);
        var (normal, first, second) = thin == 0 ? (shape.AxisX, shape.AxisY, shape.AxisZ) : thin == 1 ? (shape.AxisY, shape.AxisZ, shape.AxisX) : (shape.AxisZ, shape.AxisX, shape.AxisY);
        var (b, a1, a2) = thin == 0 ? (size.X, size.Y, size.Z) : thin == 1 ? (size.Y, size.Z, size.X) : (size.Z, size.X, size.Y);
        var area = N(4) * a1 * a2;
        var speed = Length(velocity);
        force = default;
        moment = default;
        var (u1, u2, w) = (Vec3<T>.Dot(velocity, first), Vec3<T>.Dot(velocity, second), Vec3<T>.Dot(velocity, normal));
        var across = TReal.Sqrt(u1 * u1 + u2 * u2);
        var whole = T.Max(a1, a2) / T.Min(a1, a2);
        // 循環による揚力の合計と、流れに直角な向きの翼幅²（誘導抗力に使う）。
        var lifted = default(Vec3<T>);
        var breadth = area;
        if (speed > T.Zero)
        {
            // まっすぐ当たる時の抗力: 正方形 1.17、長い板は Hoerner の値（幅が無限で 2.0）。
            var face = whole < N(5) ? N(1.17) + (whole - N(1)) * N(0.03 / 4)
                : whole < N(10) ? N(1.2) + (whole - N(5)) * N(0.1 / 5)
                : whole < N(20) ? N(1.3) + (whole - N(10)) * N(0.2 / 10)
                : N(2.0) - N(0.5 * 20) / whole;
            // 縁の方向の抗力。落ちる板の測定値 0.1 前後（0.08～0.28）は Re 10³ 程度の値なので、速い流れでは下げる（推定）。
            var chord = across > T.Zero ? (a1 * u1 * u1 + a2 * u2 * u2) / (across * across) : TReal.Sqrt(a1 * a2);
            var re = rho * speed * chord * N(2) / mu;
            var edge = re <= N(5e3) ? N(0.1) : T.Max(N(0.1) * TReal.Sqrt(N(5e3) / re), N(0.02));
            var drag = (edge * across * across + face * w * w) / (speed * speed);
            force += velocity * -(N(0.5) * rho * speed * area * drag);
            if (across > T.Zero)
            {
                var way = (first * u1 + second * u2) * (T.One / across);
                var lift = rho * area * N(1.2) * Span(a1 * a2 / (chord * chord)) * across * w / speed;
                lifted = (way * w - normal * across) * lift;
                breadth = area * (a1 * a2 / (chord * chord));
            }
            // 遅い流れの粘性の抵抗（Hölzer & Sommerfeld の式の、Stokes の領域の項）。
            var equal = Pow(shape.Volume * N(3 / (4 * Math.PI)), N(1.0 / 3));
            var disc = N(Math.PI) * equal * equal;
            var slow = T.Max(rho * speed * equal * N(2) / mu, N(1e-6));
            var projected = (T.Abs(w) * area + N(4) * b * (T.Abs(u1) * a2 + T.Abs(u2) * a1)) / speed;
            var round = T.Min(N(4) * disc / shape.Area, T.One);
            var viscous = N(8) / (slow * TReal.Sqrt(disc / T.Max(projected, N(1e-30)))) + N(16) / (slow * TReal.Sqrt(round));
            force += velocity * -(N(0.5) * rho * speed * disc * viscous);
        }
        // 面内の軸のまわりの回転: 回転の揚力と、抵抗。軸が first なら翼弦は a2、翼幅は a1。
        for (var i = 0; i < 2; i++)
        {
            var axis = i == 0 ? first : second;
            var (chord, half) = i == 0 ? (a2, a1) : (a1, a2);
            var turn = Vec3<T>.Dot(angular, axis);
            var share = Finite(half / chord);
            lifted += Vec3<T>.Cross(axis, velocity) * (rho * N(1.4) * area * chord * turn * share);
            var resisted = N(Math.PI) * rho * chord * chord * chord * (N(0.05) * speed + N(0.02) * chord * T.Abs(turn)) * turn * N(2) * half;
            moment += axis * -(resisted * share);
        }
        if (speed > T.Zero)
        {
            // 有限の幅の翼は、端から渦を引くので、揚力 L に対して抗力 L² / (π × 動圧 × 翼幅²) が増える（揚力線理論の誘導抗力）。
            var aside = lifted - velocity * (Vec3<T>.Dot(lifted, velocity) / (speed * speed));
            var induced = Vec3<T>.Dot(aside, aside) / (N(0.5 * Math.PI) * rho * speed * speed * breadth);
            force += lifted - velocity * (induced / speed);
        }
        var around3 = Vec3<T>.Dot(angular, normal);
        if (T.Abs(around3) > T.Zero)
        {
            var reach = TReal.Sqrt(a1 * a2);
            var turning = T.Max(rho * T.Abs(around3) * reach * reach / mu, N(1e-6));
            moment += normal * -(N(0.5) * rho * T.Abs(around3) * reach * reach * reach * reach * reach * SpinDrag(turning) * around3);
        }
    }

    /// <summary>世界の向きから、形の座標へ。</summary>
    private static Vec3<T> Into(WettedShape<T> shape, Vec3<T> p) => new(Vec3<T>.Dot(p, shape.AxisX), Vec3<T>.Dot(p, shape.AxisY), Vec3<T>.Dot(p, shape.AxisZ));

    private static Vec3<T> Out(WettedShape<T> shape, Vec3<T> p) => shape.AxisX * p.X + shape.AxisY * p.Y + shape.AxisZ * p.Z;

    private static Vec3<T> Each(Vec3<T> p, Vec3<T> q) => new(p.X * q.X, p.Y * q.Y, p.Z * q.Z);

    /// <summary>平らな長方形の板の付加質量の、無限に長い板に対する割合。slender は、長い辺 ÷ 短い辺。</summary>
    private static T Flat(T slender)
    {
        var x = T.One / slender;
        return x > N(2.0 / 3) ? N(0.69) - (x - N(2.0 / 3)) * N(0.111 * 3)
            : x > N(0.5) ? N(0.757) - (x - N(0.5)) * N(0.067 * 6)
            : x > N(1.0 / 3) ? N(0.83) - (x - N(1.0 / 3)) * N(0.073 * 6)
            : N(1) - x * N(0.17 * 3);
    }

    /// <summary>
    /// 薄い板が、周りの媒質を一緒に動かす分（付加質量）を力とモーメントに入れる（Kirchhoff の式）。
    /// 風を受ける中心のずれ（板の中央より前で支えられる）は、ここの v × (Ma v) のモーメントから生まれる。
    /// force は重力以外の力。返す force と moment を、質量と慣性だけを持つ剛体の計算に渡すと、付加質量のある動きになる。
    /// 何かに触れている物と、関節でつないだ物には使わない。
    /// </summary>
    public static void Carried(WettedShape<T> shape, T rho, T mass, Vec3<T> gravity, Vec3<T> velocity, Vec3<T> angular, ref Vec3<T> force, ref Vec3<T> moment)
    {
        if (rho <= T.Zero || mass <= T.Zero || !IsPlate(shape))
            return;
        var size = shape.Size;
        var thin = ThinAxis(size);
        var pi = N(Math.PI);
        var b = thin == 0 ? size.X : thin == 1 ? size.Y : size.Z;
        var (a1, a2) = thin == 0 ? (size.Y, size.Z) : thin == 1 ? (size.Z, size.X) : (size.X, size.Y);
        var (short_, long_) = (T.Min(a1, a2), T.Max(a1, a2));
        var share = Flat(long_ / short_);
        var normal = share * rho * N(2) * pi * short_ * short_ * long_;
        var one = rho * pi * b * b * N(2) * a2;
        var two = rho * pi * b * b * N(2) * a1;
        // 面内の軸のまわりの付加慣性。軸が first なら翼弦は a2、翼幅は a1。
        var d1 = a2 * a2 - b * b;
        var d2 = a1 * a1 - b * b;
        var spin1 = share * rho * pi * d1 * d1 * a1 * N(0.25);
        var spin2 = share * rho * pi * d2 * d2 * a2 * N(0.25);
        var added = thin == 0 ? new Vec3<T>(normal, one, two) : thin == 1 ? new Vec3<T>(two, normal, one) : new Vec3<T>(one, two, normal);
        var turned = thin == 0 ? new Vec3<T>(T.Zero, spin1, spin2) : thin == 1 ? new Vec3<T>(spin2, T.Zero, spin1) : new Vec3<T>(spin1, spin2, T.Zero);
        var third = mass * N(1.0 / 3);
        var inertia = new Vec3<T>(size.Y * size.Y + size.Z * size.Z, size.Z * size.Z + size.X * size.X, size.X * size.X + size.Y * size.Y) * third;
        var v = Into(shape, velocity);
        var w = Into(shape, angular);
        var pushed = Into(shape, force + gravity * mass) - Vec3<T>.Cross(w, Each(added, v)) + Each(added, Vec3<T>.Cross(w, v));
        var accelerate = new Vec3<T>(pushed.X / (mass + added.X), pushed.Y / (mass + added.Y), pushed.Z / (mass + added.Z));
        force = Out(shape, accelerate) * mass - gravity * mass;
        var all = inertia + turned;
        var torque = Into(shape, moment) - Vec3<T>.Cross(v, Each(added, v)) - Vec3<T>.Cross(w, Each(all, w));
        var faster = new Vec3<T>(torque.X / all.X, torque.Y / all.Y, torque.Z / all.Z);
        moment = Out(shape, Each(inertia, faster) + Vec3<T>.Cross(w, Each(inertia, w)));
    }

    private readonly struct Bare : IPanels<T>
    {
        public int Count => 0;
        public void Get(int index, out Vec3<T> arm, out Vec3<T> area) => (arm, area) = (default, default);
        public T Drag(int index) => default;
    }

    /// <summary>
    /// 何にも支えられていない薄い板が、刻み h の間に受ける力（浮力と付加質量を含む）。刻みの半分だけ進めた状態で求める（中点法、2次の精度）。
    /// 刻みの始めの状態で求めると、板を回す付加質量のモーメントのために揺れがだんだん大きくなる。
    /// </summary>
    public static void Ahead(WettedShape<T> shape, Surroundings<T> around, T mass, Vec3<T> gravity, Vec3<T> velocity, Vec3<T> angular, T h, out Vec3<T> force, out Vec3<T> moment)
    {
        Free(shape, around, mass, gravity, velocity, angular, out force, out moment);
        var half = h * N(0.5);
        var size = shape.Size;
        var inertia = new Vec3<T>(size.Y * size.Y + size.Z * size.Z, size.Z * size.Z + size.X * size.X, size.X * size.X + size.Y * size.Y) * (mass * N(1.0 / 3));
        var w = new Vec3<T>(Vec3<T>.Dot(angular, shape.AxisX), Vec3<T>.Dot(angular, shape.AxisY), Vec3<T>.Dot(angular, shape.AxisZ));
        var torque = new Vec3<T>(Vec3<T>.Dot(moment, shape.AxisX), Vec3<T>.Dot(moment, shape.AxisY), Vec3<T>.Dot(moment, shape.AxisZ))
            - Vec3<T>.Cross(w, new Vec3<T>(inertia.X * w.X, inertia.Y * w.Y, inertia.Z * w.Z));
        var faster = shape.AxisX * (torque.X / inertia.X) + shape.AxisY * (torque.Y / inertia.Y) + shape.AxisZ * (torque.Z / inertia.Z);
        var turn = angular * half;
        var middle = shape;
        middle.AxisX = Turned(shape.AxisX, turn);
        middle.AxisY = Turned(shape.AxisY, turn);
        middle.AxisZ = Turned(shape.AxisZ, turn);
        Free(middle, around, mass, gravity, velocity + (force * (T.One / mass) + gravity) * half, angular + faster * half, out force, out moment);
    }

    private static Vec3<T> Turned(Vec3<T> axis, Vec3<T> turn)
    {
        var moved = axis + Vec3<T>.Cross(turn, axis);
        return moved * (T.One / Length(moved));
    }

    private static void Free(WettedShape<T> shape, Surroundings<T> around, T mass, Vec3<T> gravity, Vec3<T> velocity, Vec3<T> angular, out Vec3<T> force, out Vec3<T> moment)
    {
        Act(shape, around, velocity, angular, new Bare(), out force, out moment);
        force += gravity * (-around.Density * shape.Volume);
        Carried(shape, around.Density, mass, gravity, velocity, angular, ref force, ref moment);
    }

    /// <summary>
    /// 抵抗の力にかける割合。ratio は、抵抗 × 刻み ÷（質量 × 速さ）。0.5 までは 1（刻みの前後の力の平均で、2次の精度）。
    /// それより抵抗が強い（軽い物を水に入れた）時だけ小さくし、行き過ぎて揺れないようにする。
    /// </summary>
    public static T Average(T ratio) => ratio <= N(0.5) ? T.One : (T.One - TReal.Exp(N(0.5) - ratio)) / (ratio - N(0.5));
}
