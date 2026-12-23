namespace UniPhys.Core;

/// <summary>
/// 回転するブラックホールのまわりの時空（Kerr 時空）。中心を原点、回転軸を Z 軸とし、長さは GM/c²、時間は GM/c³ を1とする。
/// 位置と時刻は、遠くで止まっている人の座標（Boyer–Lindquist 座標を x + iy = √(r²+a²) sinθ e^{iφ}、z = r cosθ としたもの）で表す。
/// 計量は、地平面でも特別な扱いの要らない、落ち込む向きの Kerr–Schild 座標（g = η + f l l）で計算する。
/// </summary>
/// <param name="Spin">角運動量 ÷ 質量の2乗。</param>
public readonly record struct KerrSpace(double Spin)
{
    /// <summary>地平面の外と内の半径。</summary>
    public double Horizon => 1 + Math.Sqrt(1 - Spin * Spin);
    private double Inner => 1 - Math.Sqrt(1 - Spin * Spin);
    /// <summary>地平面と、そこへ落ちた物が回る角速度。</summary>
    public double Turning => Spin / (2 * Horizon);

    /// <summary>Boyer–Lindquist 座標の r。どちらの座標の位置からも、同じ式で求まる。</summary>
    public double Radius(Vector3D x)
    {
        var a2 = Spin * Spin;
        var b = Vector3D.Dot(x, x) - a2;
        var root = Math.Sqrt(b * b + 4 * a2 * x.Z * x.Z);
        return Math.Sqrt(b >= 0 ? (b + root) / 2 : 2 * a2 * x.Z * x.Z / (root - b));
    }

    /// <summary>r の勾配。</summary>
    public Vector3D Slope(Vector3D x, double r)
    {
        var w = 1 / (r * r + Spin * Spin);
        var d = 1 / (r * ((x.X * x.X + x.Y * x.Y) * w * w + x.Z * x.Z / (r * r * r * r)));
        return new(x.X * w * d, x.Y * w * d, x.Z / (r * r) * d);
    }

    /// <summary>計量の f と l（時間の成分は1）。</summary>
    public (double Depth, Vector3D Along) Pull(Vector3D x, double r)
    {
        var (a, w) = (Spin, 1 / (r * r + Spin * Spin));
        return (2 * r * r * r / (r * r * r * r + a * a * x.Z * x.Z), new((r * x.X + a * x.Y) * w, (r * x.Y - a * x.X) * w, x.Z / r));
    }

    /// <summary>r² − 2r + a²。地平面で 0 になる。</summary>
    private double Gap(double r) => (r - Horizon) * (r - Inner);

    /// <summary>r での、Kerr–Schild 座標の角度から遠くの人の角度を引いたもの。</summary>
    public double Twist(double r) => Spin == 0 ? 0 : Math.Atan2(Spin, r) + Spin / (Horizon - Inner) * Math.Log((r - Horizon) / (r - Inner));

    /// <summary>r が 1 増える間の、Twist の増え方。</summary>
    private double TwistRate(double r) => Spin * (1 / Gap(r) - 1 / (r * r + Spin * Spin));

    private static Vector3D Turned(Vector3D v, double angle)
    {
        var (s, c) = Math.SinCos(angle);
        return new(v.X * c - v.Y * s, v.X * s + v.Y * c, v.Z);
    }

    public Vector3D ToRegular(Vector3D world) => Turned(world, Twist(Radius(world)));
    public Vector3D ToWorld(Vector3D regular) => Turned(regular, -Twist(Radius(regular)));

    /// <summary>遠くの人の座標で、位置 x からのわずかなずれ（time, move）を、Kerr–Schild 座標のずれに直す。</summary>
    public (double Time, Vector3D Move) ToRegular(Vector3D world, double time, Vector3D move)
    {
        var r = Radius(world);
        var change = Vector3D.Dot(Slope(world, r), move);
        var spun = move + Vector3D.Cross(Vector3D.UnitZ, world) * (TwistRate(r) * change);
        return (time + 2 * r / Gap(r) * change, Turned(spun, Twist(r)));
    }

    /// <summary>Kerr–Schild 座標の位置 regular からのずれを、遠くの人の座標のずれに直す。</summary>
    public (double Time, Vector3D Move) FromRegular(Vector3D regular, double time, Vector3D move)
    {
        var r = Radius(regular);
        var change = Vector3D.Dot(Slope(regular, r), move);
        return (time - 2 * r / Gap(r) * change, Turned(move - Vector3D.Cross(Vector3D.UnitZ, regular) * (TwistRate(r) * change), -Twist(r)));
    }

    /// <summary>Kerr–Schild 座標の2つのずれの内積。</summary>
    private double Product(Vector3D regular, (double T, Vector3D X) u, (double T, Vector3D X) v)
    {
        var (f, l) = Pull(regular, Radius(regular));
        return -u.T * v.T + Vector3D.Dot(u.X, v.X) + f * (u.T + Vector3D.Dot(l, u.X)) * (v.T + Vector3D.Dot(l, v.X));
    }

    /// <summary>遠くの人の座標で速度 velocity で動く物体の、時計1秒あたりの、遠くの人の時刻の進み。光より速ければ null。</summary>
    public double? Rate(Vector3D world, Vector3D velocity)
    {
        if (!(Radius(world) > Horizon))
            return null;
        var u = ToRegular(world, 1, velocity);
        var norm = -Product(ToRegular(world), u, u);
        return norm > 0 ? 1 / Math.Sqrt(norm) : null;
    }

    /// <summary>
    /// 位置 x の近くの空間の測り方。その場の、空間に対して回らない観測者（同時刻の面に垂直に進む人）から見る。
    /// 時間 dt の間に dx だけずれた2点を、その人は時間 Lapse·dt、位置 Stretch·(dx + Shift·dt) だけ離れていると測る。
    /// </summary>
    public (double Lapse, Vector3D Shift, Vector3D X, Vector3D Y, Vector3D Z) Local(Vector3D world)
    {
        var at = ToRegular(world);
        var space = this;
        (double, Vector3D) To(double t, Vector3D v) => space.ToRegular(world, t, v);
        // 半径の向き、軸のまわりの向き、残りの向きでは、計量に混ざりが無い。
        var r = Radius(world);
        var outward = Slope(world, r).Normalized();
        var around = Vector3D.Cross(Vector3D.UnitZ, world);
        around = around.Length > 1e-9 * r ? around.Normalized() : Vector3D.Cross(Math.Abs(outward.X) < 0.5 ? Vector3D.UnitX : Vector3D.UnitY, outward).Normalized();
        var side = Vector3D.Cross(outward, around);
        var (one, two, three) = (To(0, outward), To(0, around), To(0, side));
        var still = To(1, Vector3D.Zero);
        var spin = Product(at, still, two) / Product(at, two, two);
        var lapse = Math.Sqrt(Math.Max(0, spin * spin * Product(at, two, two) - Product(at, still, still)));
        var (p, q, s) = (Math.Sqrt(Product(at, one, one)), Math.Sqrt(Product(at, two, two)), Math.Sqrt(Product(at, three, three)));
        // 対称な行列なので、行と列のどちらで読んでもよい。
        Vector3D Row(Vector3D e) => outward * (p * Vector3D.Dot(outward, e)) + around * (q * Vector3D.Dot(around, e)) + side * (s * Vector3D.Dot(side, e));
        return (lapse, around * spin, Row(Vector3D.UnitX), Row(Vector3D.UnitY), Row(Vector3D.UnitZ));
    }

    /// <summary>+Z から見て左回りの円軌道のうち、最も内側の安定なものの半径。</summary>
    public double InnermostStable
    {
        get
        {
            var z1 = 1 + Math.Cbrt(1 - Spin * Spin) * (Math.Cbrt(1 + Spin) + Math.Cbrt(1 - Spin));
            var z2 = Math.Sqrt(3 * Spin * Spin + z1 * z1);
            return 3 + z2 - Math.Sign(Spin) * Math.Sqrt((3 - z1) * (3 + z1 + 2 * z2));
        }
    }

    /// <summary>赤道面の円軌道の角速度。向きは回転と同じ（sign = 1）か逆（−1）。</summary>
    public double Orbit(double r, int sign) => sign / (r * Math.Sqrt(r) + sign * Spin);
}
