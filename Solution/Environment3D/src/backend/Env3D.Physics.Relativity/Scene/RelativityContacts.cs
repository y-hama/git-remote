using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;

namespace Env3D.Physics.Relativity.Scene;

/// <summary>
/// ブラックホールのそばの物体の衝突 (設計 10 §2.2)。形の距離関数 (物体のモジュールと同じ ShapeSdf) で接触を探し、
/// 接触点の局所慣性系 (2 物体の重心の 4 元速度を時間軸、座標の軸をグラム・シュミットで直交にした空間軸) で、
/// 反発係数とクーロン摩擦のニュートンの撃力を与えて 4 元速度に戻す。固定物は静止した観測者の 4 元速度で、質量は無限大。
/// </summary>
public static class RelativityContacts
{
    /// <summary>撃力を与えた後に重なりを直す割合。</summary>
    public const double PositionCorrection = 0.8;

    /// <summary>固定物の、ブラックホールの座標 (幾何学単位) の位置。</summary>
    private static Vec3d StaticPosition(RelativityState s, StaticCollider c) => s.Frame.Conjugate.Rotate(c.Position - s.Center) / s.LengthUnit;

    private static double StaticSize(StaticCollider c) => c.Shape.Kind switch
    {
        "sphere" => c.Shape.Radius,
        "box" => c.Shape.HalfExtents.Length,
        "cylinder" => Math.Sqrt(c.Shape.Radius * c.Shape.Radius + c.Shape.HalfHeight * c.Shape.HalfHeight),
        "capsule" => c.Shape.Radius + c.Shape.HalfHeight,
        "mesh" when c.Mesh is not null => c.Mesh.Vertices.Max(v => v.Length),
        _ => double.PositiveInfinity,   // 平面
    };

    private static Vec3d CoordinateVelocity(RelativityState s, int i)
    {
        var u = s.FourVelocity(i);
        return new Vec3d(u[1], u[2], u[3]) / u[0];
    }

    /// <summary>
    /// 刻みの上限 (幾何学単位の座標時刻): 近づく組の相対的な移動が「隙間の半分 + 小さい方の大きさの 1/5」を越えないように (すり抜けを防ぐ)。
    /// </summary>
    public static double StepLimit(RelativityState s)
    {
        double h = double.PositiveInfinity, l = s.LengthUnit;
        for (int i = 0; i < s.Count; i++)
        {
            if (s.Captured[i]) continue;
            var xi = s.GeometricPosition(i); var vi = CoordinateVelocity(s, i);
            for (int j = i + 1; j < s.Count; j++)
            {
                if (s.Captured[j]) continue;
                double v = (vi - CoordinateVelocity(s, j)).Length * l;
                if (v <= 0) continue;
                double gap = (xi - s.GeometricPosition(j)).Length * l - s.Size[i] - s.Size[j];
                h = Math.Min(h, (0.5 * Math.Max(gap, 0) + 0.2 * Math.Min(s.Size[i], s.Size[j])) / v);
            }
            double vs = (vi + s.BlackHoleVelocity).Length * l;
            if (vs <= 0) continue;
            foreach (var c in s.Statics)
            {
                double gap;
                if (c.Shape.Kind == "plane")
                {
                    var p = s.Frame.Rotate(xi * l) + s.Center;
                    var local = c.Rotation.Conjugate.Rotate(p - c.Position);
                    gap = ShapeSdf.Distance(c.Shape, local, out _) - s.Size[i];
                }
                else gap = (xi - StaticPosition(s, c)).Length * l - s.Size[i] - StaticSize(c);
                h = Math.Min(h, (0.5 * Math.Max(gap, 0) + 0.2 * s.Size[i]) / vs);
            }
        }
        return h;
    }

    /// <summary>接触 (ブラックホールの座標の軸で m): A の点 P が B に深さ depth だけ入り、法線 n は B から A へ。</summary>
    private readonly record struct Hit(Vec3d P, Vec3d N, double Depth);

    /// <summary>形の姿勢 (ブラックホールの座標の軸、原点はブラックホール、m)。</summary>
    private static (Vec3d P, Quatd Q) ShapePose(RelativityState s, int i)
    {
        var q = s.Frame.Conjugate * (s.Rotation[i] * s.PrincipalFrame[i].Conjugate);
        q = q.Normalized();
        return (s.GeometricPosition(i) * s.LengthUnit - q.Rotate(s.Com[i]), q);
    }

    private static (Vec3d P, Quatd Q) StaticPose(RelativityState s, StaticCollider c) =>
        (s.Frame.Conjugate.Rotate(c.Position - s.Center), (s.Frame.Conjugate * c.Rotation).Normalized());

    /// <summary>A の特徴点を B の距離関数で調べ、最も深い接触。</summary>
    private static Hit? Probe(ShapeComponent sa, Geometry.Mesh.MeshAsset? ma, (Vec3d P, Quatd Q) pa, ShapeComponent sb, (Vec3d P, Quatd Q) pb)
    {
        if (!ShapeSdf.HasSdf(sb)) return null;
        Hit? best = null;
        foreach (var (fp, fr) in ShapeSdf.Features(sa, ma))
        {
            var p = pa.P + pa.Q.Rotate(fp);
            double d = ShapeSdf.Distance(sb, pb.Q.Conjugate.Rotate(p - pb.P), out var nl) - fr;
            if (d >= 0) continue;
            var n = pb.Q.Rotate(nl);
            if (best is null || -d > best.Value.Depth) best = new Hit(p - fr * n, n, -d);
        }
        return best;
    }

    private static Hit? Narrow(ShapeComponent sa, Geometry.Mesh.MeshAsset? ma, (Vec3d P, Quatd Q) pa, double ra, Vec3d ca,
        ShapeComponent sb, Geometry.Mesh.MeshAsset? mb, (Vec3d P, Quatd Q) pb, double rb, Vec3d cb)
    {
        var h1 = Probe(sa, ma, pa, sb, pb);
        var h2 = Probe(sb, mb, pb, sa, pa);
        Hit? h = h1;
        if (h2 is { } b && (h is null || b.Depth > h.Value.Depth)) h = new Hit(b.P, -b.N, b.Depth);
        if (h is null && !ShapeSdf.HasSdf(sa) && !ShapeSdf.HasSdf(sb))
        {
            // どちらも距離関数がない (メッシュどうし): 外接球
            var d = ca - cb; double l = d.Length;
            if (l < ra + rb && l > 0) h = new Hit(cb + d / l * rb, d / l, ra + rb - l);
        }
        return h;
    }

    /// <summary>刻みの終わりの接触をすべて調べて撃力を与える (最大 4 回くり返す)。状態を変えたら true。</summary>
    public static bool Resolve(RelativityState s)
    {
        if (s.Count == 0 || (s.Count < 2 && s.Statics.Count == 0)) return false;
        double l = s.LengthUnit;
        var y = s.Ode!.Y.ToArray();
        bool changed = false;
        for (int pass = 0; pass < 4; pass++)
        {
            bool any = false;
            for (int i = 0; i < s.Count; i++)
            {
                if (s.Captured[i]) continue;
                var ci = Pos(y, i) * l;
                for (int j = i + 1; j < s.Count; j++)
                {
                    if (s.Captured[j]) continue;
                    var cj = Pos(y, j) * l;
                    if ((ci - cj).Length > s.Size[i] + s.Size[j]) continue;
                    var hit = Narrow(s.Shapes[i], s.Meshes[i], ShapePoseFrom(s, y, i), s.Size[i], ci, s.Shapes[j], s.Meshes[j], ShapePoseFrom(s, y, j), s.Size[j], cj);
                    if (hit is { } h && Apply(s, y, i, j, null, h)) any = true;
                }
                foreach (var c in s.Statics)
                {
                    var pc = StaticPose(s, c);
                    if (c.Shape.Kind != "plane" && (ci - pc.P).Length > s.Size[i] + StaticSize(c)) continue;
                    var hit = Narrow(s.Shapes[i], s.Meshes[i], ShapePoseFrom(s, y, i), s.Size[i], ci, c.Shape, c.Mesh, pc, StaticSize(c), pc.P);
                    if (hit is { } h && Apply(s, y, i, -1, c, h)) any = true;
                }
            }
            if (!any) break;
            changed = true;
        }
        if (changed) s.Ode.Reset(s.Ode.T, y);
        return changed;
    }

    private static Vec3d Pos(double[] y, int i) => new(y[RelativityState.Stride * i], y[RelativityState.Stride * i + 1], y[RelativityState.Stride * i + 2]);

    private static (Vec3d P, Quatd Q) ShapePoseFrom(RelativityState s, double[] y, int i)
    {
        var q = (s.Frame.Conjugate * (s.Rotation[i] * s.PrincipalFrame[i].Conjugate)).Normalized();
        return (Pos(y, i) * s.LengthUnit - q.Rotate(s.Com[i]), q);
    }

    private static double Dot(ReadOnlySpan<double> g, ReadOnlySpan<double> a, ReadOnlySpan<double> b)
    {
        double s = 0;
        for (int m = 0; m < 4; m++) for (int n = 0; n < 4; n++) s += g[4 * m + n] * a[m] * b[n];
        return s;
    }

    /// <summary>主軸系の逆慣性をブラックホールの座標の軸で掛ける。</summary>
    private static Vec3d InvInertia(RelativityState s, int i, Vec3d v)
    {
        var q = (s.Frame.Conjugate * s.Rotation[i]).Normalized();
        var b = q.Conjugate.Rotate(v);
        var inv = s.Inertia[i];
        return q.Rotate(new Vec3d(inv.X > 0 ? b.X / inv.X : 0, inv.Y > 0 ? b.Y / inv.Y : 0, inv.Z > 0 ? b.Z / inv.Z : 0));
    }

    private static Vec3d Omega(RelativityState s, int i) => s.Frame.Conjugate.Rotate(s.WorldAngularVelocity(i));

    private static void SetOmega(RelativityState s, int i, Vec3d omegaBh)
    {
        var w = s.Frame.Rotate(omegaBh);
        var b = s.Rotation[i].Conjugate.Rotate(w);
        s.AngularMomentum[i] = new Vec3d(s.Inertia[i].X * b.X, s.Inertia[i].Y * b.Y, s.Inertia[i].Z * b.Z);
    }

    /// <summary>
    /// 1 つの接触に撃力を与える (近づいているときだけ)。b &lt; 0 は固定物 c。重なりは法線の向きに直す。
    /// </summary>
    private static bool Apply(RelativityState s, double[] y, int a, int b, StaticCollider? c, Hit h)
    {
        const int S = RelativityState.Stride;
        var st = s.Spacetime!;
        double l = s.LengthUnit, cl = s.C;
        var g = new double[16];   // 衝突はまれなので配列で (局所関数から使う)
        st.Metric(h.P / l, g);
        Span<double> ua = stackalloc double[4]; Span<double> ub = stackalloc double[4];
        for (int m = 0; m < 4; m++) ua[m] = y[S * a + 3 + m];
        double ma = s.Mass[a], mb = double.PositiveInfinity;
        if (b >= 0) { for (int m = 0; m < 4; m++) ub[m] = y[S * b + 3 + m]; mb = s.Mass[b]; }
        else
        {
            if (!(g[0] < 0)) return false;   // エルゴ領域の中の固定物 (作るときに除いている)
            ub.Clear(); ub[0] = 1 / Math.Sqrt(-g[0]);
        }
        // 局所慣性系: e0 = 重心の 4 元速度、空間軸は座標の軸を直交化
        var e = new double[16];
        var e0 = e.AsSpan(0, 4);
        if (double.IsPositiveInfinity(mb)) ub.CopyTo(e0);
        else for (int m = 0; m < 4; m++) e0[m] = ma * ua[m] + mb * ub[m];
        double n0 = Math.Sqrt(-Dot(g, e0, e0));
        for (int m = 0; m < 4; m++) e0[m] /= n0;
        for (int k = 1; k < 4; k++)
        {
            var ek = e.AsSpan(4 * k, 4);
            ek.Clear(); ek[k] = 1;
            double p0 = Dot(g, ek, e0);
            for (int m = 0; m < 4; m++) ek[m] += p0 * e0[m];
            for (int q = 1; q < k; q++)
            {
                var eq = e.AsSpan(4 * q, 4);
                double pq = Dot(g, ek, eq);
                for (int m = 0; m < 4; m++) ek[m] -= pq * eq[m];
            }
            double nk = Math.Sqrt(Dot(g, ek, ek));
            for (int m = 0; m < 4; m++) ek[m] /= nk;
        }
        Vec3d Local(ReadOnlySpan<double> u)
        {
            double gam = -Dot(g, u, e.AsSpan(0, 4));
            return new Vec3d(Dot(g, u, e.AsSpan(4, 4)), Dot(g, u, e.AsSpan(8, 4)), Dot(g, u, e.AsSpan(12, 4))) / gam;
        }
        Vec3d LocalSpatial(Vec3d v)
        {
            Span<double> w = [0, v.X, v.Y, v.Z];
            return new Vec3d(Dot(g, w, e.AsSpan(4, 4)), Dot(g, w, e.AsSpan(8, 4)), Dot(g, w, e.AsSpan(12, 4)));
        }
        var va = Local(ua); var vb = double.IsPositiveInfinity(mb) ? Vec3d.Zero : Local(ub);
        var n = LocalSpatial(h.N).Normalized();
        var ra = LocalSpatial((h.P - Pos(y, a) * l) / l) * l;                       // m
        var rb = b >= 0 ? LocalSpatial((h.P - Pos(y, b) * l) / l) * l : Vec3d.Zero;
        // 角速度は座標の軸のまま (局所慣性系の空間軸との差は時空の曲がりの程度、近似)
        var wa = Omega(s, a); var wb = b >= 0 ? Omega(s, b) : Vec3d.Zero;
        var vpa = va * cl + Vec3d.Cross(wa, ra);
        var vpb = vb * cl + Vec3d.Cross(wb, rb);
        var vrel = vpa - vpb;
        double vn = Vec3d.Dot(vrel, n);
        bool moved = false;
        // 重なりを直す (法線の向き、質量の逆数で分ける)
        double ia = 1 / ma, ib = double.IsPositiveInfinity(mb) ? 0 : 1 / mb;
        if (h.Depth > 1e-9 * s.Size[a])
        {
            double corr = PositionCorrection * h.Depth / l / (ia + ib);
            for (int k = 0; k < 3; k++) y[S * a + k] += corr * ia * (k == 0 ? h.N.X : k == 1 ? h.N.Y : h.N.Z);
            if (b >= 0) for (int k = 0; k < 3; k++) y[S * b + k] -= corr * ib * (k == 0 ? h.N.X : k == 1 ? h.N.Y : h.N.Z);
            moved = true;
        }
        if (vn >= 0) return moved;
        double eBefore = BodyEnergy(s, y, a) + (b >= 0 ? BodyEnergy(s, y, b) : 0);
        var mat = b >= 0 ? s.Materials[b] : c!.Material;
        double rest = Math.Min(s.Materials[a].Restitution, mat.Restitution);
        double muS = Math.Sqrt(s.Materials[a].StaticFriction * mat.StaticFriction), muK = Math.Sqrt(s.Materials[a].DynamicFriction * mat.DynamicFriction);
        double K(Vec3d dir) => ia + ib + Vec3d.Dot(Vec3d.Cross(InvInertia(s, a, Vec3d.Cross(ra, dir)), ra), dir)
            + (b >= 0 ? Vec3d.Dot(Vec3d.Cross(InvInertia(s, b, Vec3d.Cross(rb, dir)), rb), dir) : 0);
        double jn = -(1 + rest) * vn / K(n);
        var vt = vrel - vn * n;
        var j = jn * n;
        if (vt.Length > 1e-12 * Math.Abs(vn))
        {
            var t = vt / vt.Length;
            double jt = vt.Length / K(t);
            if (jt > muS * jn) jt = muK * jn;
            j -= jt * t;
        }
        // 速度を変えて 4 元速度に戻す
        va += j * ia / cl; wa += InvInertia(s, a, Vec3d.Cross(ra, j));
        SetFour(y, S * a + 3, e, va);
        SetOmega(s, a, wa);
        if (b >= 0)
        {
            vb -= j * ib / cl; wb -= InvInertia(s, b, Vec3d.Cross(rb, j));
            SetFour(y, S * b + 3, e, vb);
            SetOmega(s, b, wb);
        }
        double eAfter = BodyEnergy(s, y, a) + (b >= 0 ? BodyEnergy(s, y, b) : 0);
        s.Dissipated += eBefore - eAfter;
        s.Collisions++;
        s.LastCollisionSpeed = vrel.Length / cl;
        return true;
    }

    /// <summary>物体の m E + 自転のエネルギー (kg、÷c²。E は物体の重心の位置で)。</summary>
    private static double BodyEnergy(RelativityState s, double[] y, int i)
    {
        const int S = RelativityState.Stride;
        Span<double> low = stackalloc double[4];
        s.Spacetime!.Lower(Pos(y, i), y.AsSpan(S * i + 3, 4), low);
        return -s.Mass[i] * low[0] + s.RotationalEnergy(i);
    }

    /// <summary>局所慣性系の 3 次元速度 v (c 単位) から座標の 4 元速度 u = γ (e0 + v^a e_a)。</summary>
    private static void SetFour(double[] y, int o, ReadOnlySpan<double> e, Vec3d v)
    {
        double gam = 1 / Math.Sqrt(1 - v.LengthSquared);
        for (int m = 0; m < 4; m++) y[o + m] = gam * (e[m] + v.X * e[4 + m] + v.Y * e[8 + m] + v.Z * e[12 + m]);
    }
}
