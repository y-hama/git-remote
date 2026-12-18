using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Geometry.Shapes;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 熱放射 (設計 08 §5、S08-T04)。表面から ε σ T⁴ A を放ち、物体の間と環境 (物体のない方向、温度 T_env の黒体) とやり取りする。
/// 形態係数 F_ij (剛体 i の表面から出た放射のうち物体 j に届く割合) は、表面の一様な点から余弦分布の向きに光線を飛ばして見積もる
/// (モンテカルロ。光線の当たり判定は形状の交差、S03/S04 と共用)。重いので UpdateInterval ステップに 1 回だけ更新する。
/// 灰色体の正味のやり取りを、多重反射を省いて q_ij = σ ε_i ε_j A_i F_ij (T_i⁴ − T_j⁴) とする (近似として登録)。
/// 熱伝導の陰解法に入れるため、q = g (T_i − T_j)、g = σ ε_i ε_j A_i F_ij (T_i² + T_j²)(T_i + T_j) と書き、g はステップの初めの温度で決める。
/// 変形体は頂点の受け持ち面積から環境だけへ放射する (物体どうしの放射・遮りは剛体と固定物だけ)。
/// </summary>
public sealed class BodyRadiation
{
    /// <summary>σ の既定値。計算ではシーン設定の値 (BodiesState.SigmaSB) を使う。</summary>
    public const double Sigma = Core.Units.Constants.SigmaSB;
    /// <summary>形態係数を見積もる光線の数 (物体ごと。物体が多いときは 1 回の更新の合計が MaxRaysPerUpdate を超えないよう減らす、下限 MinRaysPerBody)。</summary>
    public const int RaysPerBody = 1024, MaxRaysPerUpdate = 65536, MinRaysPerBody = 64;

    public static int Rays(int bodies) => Math.Clamp(MaxRaysPerUpdate / Math.Max(1, bodies), MinRaysPerBody, RaysPerBody);
    /// <summary>形態係数を更新する間隔 (ステップ)。</summary>
    public const int UpdateInterval = 10;

    /// <summary>剛体 i から 剛体 j (0..n−1)・固定物 (n..n+ns−1) への形態係数 (行 i、長さ n + ns)。</summary>
    public double[][] F = [];
    /// <summary>剛体 i から環境 (何にも当たらない向き) への形態係数。</summary>
    public double[] FEnv = [];
    private long _calls;
    private bool _valid;

    /// <summary>スナップショットに書く値: 呼び出しの回数、形態係数があるか、FEnv、F (行ごと)。</summary>
    public double[] Save()
    {
        var a = new List<double> { _calls, _valid ? 1 : 0 };
        if (_valid) { a.AddRange(FEnv); foreach (var row in F) a.AddRange(row); }
        return [.. a];
    }

    /// <summary>Save の値から戻す (剛体 n 個、固定物 ns 個)。</summary>
    internal void Load(ReadOnlySpan<double> a, int n, int ns)
    {
        _calls = (long)a[0];
        _valid = a[1] != 0 && a.Length == 2 + n + n * (n + ns);
        if (!_valid) return;
        FEnv = a.Slice(2, n).ToArray();
        F = new double[n][];
        for (int i = 0; i < n; i++) F[i] = a.Slice(2 + n + i * (n + ns), n + ns).ToArray();
    }

    public BodyRadiation Clone() => new() { F = F, FEnv = FEnv, _calls = _calls, _valid = _valid };

    /// <summary>剛体の表面の一様な点と外向きの法線 (局所座標、拡大は形状に含まれる)。u は [0,1) の乱数 3 つ。</summary>
    public static (Vec3d P, Vec3d N) SamplePoint(ShapeComponent s, MeshAsset? mesh, double u0, double u1, double u2)
    {
        switch (s.Kind)
        {
            case "sphere":
            {
                var d = UnitVector(u0, u1);
                return (s.Radius * d, d);
            }
            case "box":
            {
                var h = s.HalfExtents;
                double ax = h.Y * h.Z, ay = h.X * h.Z, az = h.X * h.Y, tot = ax + ay + az;
                double pick = u0 * tot, sign = u2 < 0.5 ? -1 : 1, a = 2 * u1 - 1;
                if (pick < ax) { double f = pick / ax * 2 - 1; return (new Vec3d(sign * h.X, a * h.Y, (f) * h.Z), new Vec3d(sign, 0, 0)); }
                pick -= ax;
                if (pick < ay) { double f = pick / ay * 2 - 1; return (new Vec3d(a * h.X, sign * h.Y, f * h.Z), new Vec3d(0, sign, 0)); }
                pick -= ay;
                { double f = pick / az * 2 - 1; return (new Vec3d(a * h.X, f * h.Y, sign * h.Z), new Vec3d(0, 0, sign)); }
            }
            case "cylinder":
            {
                double r = s.Radius, hh = s.HalfHeight, side = 2 * Math.PI * r * 2 * hh, cap = Math.PI * r * r;
                double pick = u0 * (side + 2 * cap);
                if (pick < side)
                {
                    double ph = 2 * Math.PI * u1;
                    var n = new Vec3d(Math.Cos(ph), 0, Math.Sin(ph));
                    return (r * n + new Vec3d(0, (2 * u2 - 1) * hh, 0), n);
                }
                double sign = pick < side + cap ? 1 : -1, rr = r * Math.Sqrt(u1), a2 = 2 * Math.PI * u2;
                return (new Vec3d(rr * Math.Cos(a2), sign * hh, rr * Math.Sin(a2)), new Vec3d(0, sign, 0));
            }
            case "capsule":
            {
                double r = s.Radius, hh = s.HalfHeight, side = 2 * Math.PI * r * 2 * hh, sph = 4 * Math.PI * r * r;
                if (u0 * (side + sph) < side)
                {
                    double ph = 2 * Math.PI * u1;
                    var n = new Vec3d(Math.Cos(ph), 0, Math.Sin(ph));
                    return (r * n + new Vec3d(0, (2 * u2 - 1) * hh, 0), n);
                }
                var d = UnitVector(u1, u2);
                return (r * d + new Vec3d(0, d.Y >= 0 ? hh : -hh, 0), d);
            }
            case "mesh" when mesh is not null:
            {
                // 三角形を面積で選び、その中で一様に
                int tris = mesh.Indices.Length / 3;
                double total = 0;
                for (int k = 0; k < tris; k++) total += TriArea(mesh, k);
                double pick = u0 * total;
                int t = 0;
                for (; t < tris - 1; t++) { double a = TriArea(mesh, t); if (pick < a) break; pick -= a; }
                var p0 = mesh.Vertices[mesh.Indices[3 * t]]; var p1 = mesh.Vertices[mesh.Indices[3 * t + 1]]; var p2 = mesh.Vertices[mesh.Indices[3 * t + 2]];
                double su = Math.Sqrt(u1);
                var p = (1 - su) * p0 + su * (1 - u2) * p1 + su * u2 * p2;
                return (p, Vec3d.Cross(p1 - p0, p2 - p0).Normalized());
            }
            default:
                return (Vec3d.Zero, new Vec3d(0, 1, 0));
        }
    }

    private static double TriArea(MeshAsset m, int t) =>
        0.5 * Vec3d.Cross(m.Vertices[m.Indices[3 * t + 1]] - m.Vertices[m.Indices[3 * t]], m.Vertices[m.Indices[3 * t + 2]] - m.Vertices[m.Indices[3 * t]]).Length;

    private static Vec3d UnitVector(double u0, double u1)
    {
        double z = 2 * u0 - 1, s = Math.Sqrt(Math.Max(0, 1 - z * z)), ph = 2 * Math.PI * u1;
        return new Vec3d(s * Math.Cos(ph), s * Math.Sin(ph), z);
    }

    /// <summary>法線 n のまわりの余弦分布の向き。</summary>
    private static Vec3d Cosine(Vec3d n, double u0, double u1)
    {
        var t = Math.Abs(n.X) < 0.9 ? Vec3d.Cross(n, new Vec3d(1, 0, 0)).Normalized() : Vec3d.Cross(n, new Vec3d(0, 1, 0)).Normalized();
        var bt = Vec3d.Cross(n, t);
        double r = Math.Sqrt(u0), ph = 2 * Math.PI * u1;
        return (r * Math.Cos(ph)) * t + (r * Math.Sin(ph)) * bt + Math.Sqrt(Math.Max(0, 1 - u0)) * n;
    }

    private static IShape Shape(ShapeComponent s, MeshAsset? mesh) =>
        s.Kind == "mesh" && mesh is not null ? new TriangleMeshShape(mesh) : ShapeFactory.Create(s);

    /// <summary>形態係数を見積もり直す (光線は種と呼び出しの回数から決まる乱数: 決定的)。</summary>
    public void Update(BodiesState b, BodyThermal t, ulong seed)
    {
        int n = b.Count, ns = b.Statics.Count;
        var inst = new List<(int Index, ShapeInstance S)>();
        for (int i = 0; i < n; i++)
        {
            var (p, q) = b.Pose(i);
            inst.Add((i, new ShapeInstance(b.Ids[i], Shape(b.Shapes[i], b.Meshes[i]), new Transform(p, q, new Vec3d(1, 1, 1)))));
        }
        for (int k = 0; k < ns; k++)
        {
            var st = b.Statics[k];
            inst.Add((n + k, new ShapeInstance(st.Entity, Shape(st.Shape, st.Mesh), new Transform(st.Position, st.Rotation, new Vec3d(1, 1, 1)))));
        }
        // 有限の形状は BVH で、無限の形状 (平面) は総当たりで調べる
        var finite = inst.Where(x => !double.IsInfinity(x.S.WorldBounds.Min.X) && !double.IsInfinity(x.S.WorldBounds.Max.X)).ToList();
        var infinite = inst.Except(finite).ToList();
        var bvh = Env3D.Geometry.Bvh.Lbvh.Build([.. finite.Select(x => x.S.WorldBounds)]);
        int rays = Rays(n);
        var f = new double[n][]; var fe = new double[n];
        ulong key = (ulong)_calls;
        Parallel.For(0, n, i =>
        {
            var row = new double[n + ns];
            f[i] = row;
            if (!(t.RigidArea[i] > 0) || !(b.Materials[i].Emissivity > 0)) return;
            var (pos, rot) = b.Pose(i);
            double eps = 1e-9 * Math.Max(1e-6, b.Size(i));
            int env = 0;
            for (int r = 0; r < rays; r++)
            {
                ulong id = (ulong)r * 8;
                var (pl, nl) = SamplePoint(b.Shapes[i], b.Meshes[i], CounterRandom.Uniform(seed, key, (ulong)i, id), CounterRandom.Uniform(seed, key, (ulong)i, id + 1), CounterRandom.Uniform(seed, key, (ulong)i, id + 2));
                var nw = rot.Rotate(nl);
                var o = pos + rot.Rotate(pl) + eps * nw;
                var d = Cosine(nw, CounterRandom.Uniform(seed, key, (ulong)i, id + 3), CounterRandom.Uniform(seed, key, (ulong)i, id + 4));
                int best = -1; double bt = double.PositiveInfinity;
                var ray = new Ray(o, d);
                foreach (var (idx, s) in infinite)
                    if (s.Intersect(ray, 0, bt, out var hit)) { best = idx; bt = hit.T; }
                if (finite.Count > 0)
                    bvh.Traverse(ray, bt, (item, _) =>
                    {
                        var (idx, s) = finite[item];
                        if (s.Intersect(ray, 0, bt, out var h2) && (h2.T < bt || (h2.T == bt && idx < best))) { best = idx; bt = h2.T; }
                        return bt;
                    });
                if (best < 0) env++;
                else if (best != i) row[best] += 1;
            }
            for (int j = 0; j < row.Length; j++) row[j] /= rays;
            fe[i] = (double)env / rays;
        });
        F = f; FEnv = fe;
    }

    /// <summary>
    /// このステップの放射のつながりを加える (links: 未知数どうし、fixedLinks: 温度が決まった相手)。
    /// tEnv は環境の温度。剛体の形態係数は UpdateInterval ステップに 1 回だけ見積もり直す。
    /// </summary>
    internal void AddLinks(BodiesState b, BodyThermal t, double tEnv, ulong seed,
        List<(int I, int J, double G)> links, List<(int I, double G, double T)> fixedLinks)
    {
        int n = b.Count, ns = b.Statics.Count;
        if (n > 0 && (!_valid || _calls % UpdateInterval == 0)) { Update(b, t, seed); _valid = true; }
        _calls++;
        double sigma = b.SigmaSB;   // シーン設定の σ (S13-T07)
        double G(double e, double a, double t1, double t2) => sigma * e * a * (t1 * t1 + t2 * t2) * (t1 + t2);
        for (int i = 0; i < n; i++)
        {
            double ei = b.Materials[i].Emissivity, ai = t.RigidArea[i], ti = t.RigidT[i];
            if (!(ei > 0) || !(ai > 0)) continue;
            var row = F[i];
            for (int j = i + 1; j < n; j++)
            {
                double ej = b.Materials[j].Emissivity;
                // 相反関係 A_i F_ij = A_j F_ji を、両方の見積もりの平均で保つ (対称な係数)
                double af = 0.5 * (ai * row[j] + t.RigidArea[j] * F[j][i]);
                if (af > 0 && ej > 0) links.Add((i, j, G(ei * ej, af, ti, t.RigidT[j])));
            }
            for (int k = 0; k < ns; k++)
            {
                double ek = b.Statics[k].Material.Emissivity, ts = t.StaticT[k];
                if (row[n + k] > 0 && ek > 0) fixedLinks.Add((i, G(ei * ek, ai * row[n + k], ti, ts), ts));
            }
            if (FEnv[i] > 0) fixedLinks.Add((i, G(ei, ai * FEnv[i], ti, tEnv), tEnv));
        }
        // 変形体: 頂点の受け持ち面積から環境へ
        foreach (var body in b.Soft.Bodies)
        {
            double e = body.Material.Emissivity;
            if (!(e > 0)) continue;
            for (int k = body.NodeStart; k < body.NodeStart + body.NodeCount; k++)
                if (t.NodeArea[k] > 0) fixedLinks.Add((n + k, G(e, t.NodeArea[k], t.NodeT[k], tEnv), tEnv));
        }
    }

    /// <summary>放射が働くか (放射率が正の物体があるか)。</summary>
    public static bool Active(BodiesState b) =>
        b.Materials.Any(m => m.Emissivity > 0) || b.Soft.Bodies.Any(s => s.Material.Emissivity > 0);
}
