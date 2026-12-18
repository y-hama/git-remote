using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 物体の温度と熱伝導 (設計 08 §4、S08-T03)。
/// 剛体は物体全体で 1 つの温度 (集中定数モデル、熱容量 m c)。変形体は四面体メッシュの頂点ごとの温度 (1 次の四面体の有限要素法、
/// 熱容量は四面体ごとに ρ c V / 4 を頂点へ配る集中質量)。固定物は温度が変わらない熱の溜め (初期温度のまま)。
/// 熱の流れは、変形体の中の伝導 (K_ab = k V ∇N_a·∇N_b、基準形状で組み立てる)、接している 2 物体の間 (q = h_c A (T1 − T2))、
/// 熱浴の熱伝達 (q = h A (T_熱浴 − T)) の 3 つ。すべての温度をまとめた 1 つの連立方程式を後退オイラー法 (陰解法) で解く:
/// (C/Δt + K + G) T' = C/Δt T + G_外 T_外。係数は対称・正定値なので前処理付き共役勾配法で解く。力学の刻みのまま無条件に安定。
/// 物体の間のやり取りは対称なので、熱エネルギー Σ C T と、固定物・熱浴へ出た熱の合計は (解の許容誤差まで) 保存する。
/// </summary>
public sealed class BodyThermal
{
    /// <summary>剛体の温度 (K) と熱容量 m c (J/K)、表面積 (m²)。</summary>
    public double[] RigidT = [], RigidCap = [], RigidArea = [];
    /// <summary>固定物の温度 (K、一定)。</summary>
    public double[] StaticT = [];
    /// <summary>変形体の頂点の温度 (K) と熱容量 (J/K)、表面の受け持ち面積 (m²。表面の三角形の面積の 1/3 ずつ)。</summary>
    public double[] NodeT = [], NodeCap = [], NodeArea = [];
    /// <summary>変形体の伝導の行列 (CSR、頂点の通し番号。物体ごとのブロック対角)。</summary>
    public int[] RowPtr = [0], Col = [];
    public double[] Val = [];
    /// <summary>剛体・変形体の材質の接触熱伝達係数 (W/(m²·K))。</summary>
    public double[] RigidHc = [], StaticHc = [];
    /// <summary>固定物・熱浴へ出た熱 (J、通算)。熱エネルギー + これ が一定。</summary>
    public double HeatOut;
    /// <summary>液体から受け取った熱 (J、通算。S09-T05)。熱エネルギー + HeatOut − HeatIn が一定。</summary>
    public double HeatIn;
    /// <summary>直近のステップで剛体が外とやり取りした熱コンダクタンスの合計 (W/K)。ビオ数の判定に使う。</summary>
    public double[] RigidConductance = [];
    /// <summary>剛体の代表長さ V/A (m) と熱伝導率 (W/(m·K))。ビオ数の判定に使う。</summary>
    public double[] RigidLength = [], RigidK = [];
    /// <summary>熱放射 (S08-T04)。</summary>
    public BodyRadiation Radiation = new();
    /// <summary>放射で外 (環境・固定物) へ出た熱 (J、通算。HeatOut に含まれる)。</summary>
    public double Radiated;
    /// <summary>放射を扱うか (放射率が正の物体があるか)。</summary>
    public bool RadiationActive;
    private int _radFrom = int.MaxValue;
    /// <summary>直近のステップの共役勾配法の反復回数 (確認用)。</summary>
    public int LastIterations;

    public int Unknowns => RigidT.Length + NodeT.Length;

    /// <summary>熱エネルギー Σ C T (J)。固定物は含まない。</summary>
    public double Energy()
    {
        double e = 0;
        for (int i = 0; i < RigidT.Length; i++) e += RigidCap[i] * RigidT[i];
        for (int i = 0; i < NodeT.Length; i++) e += NodeCap[i] * NodeT[i];
        return e;
    }

    public static BodyThermal Build(BodiesState b)
    {
        var t = new BodyThermal();
        int n = b.Count;
        t.RigidT = new double[n]; t.RigidCap = new double[n]; t.RigidArea = new double[n]; t.RigidHc = new double[n];
        t.RigidConductance = new double[n]; t.RigidLength = new double[n]; t.RigidK = new double[n];
        for (int i = 0; i < n; i++)
        {
            var pm = b.Materials[i];
            t.RigidT[i] = pm.InitialTemperature;
            t.RigidCap[i] = b.Mass[i] * pm.SpecificHeat;
            t.RigidArea[i] = SurfaceArea(b.Shapes[i], b.Meshes[i]);
            t.RigidHc[i] = pm.ContactConductance;
            t.RigidK[i] = pm.ThermalConductivity;
            double v = b.Shapes[i].Kind == "mesh" && b.Meshes[i] is { } m ? MeshVolume(m) : MassProperties.Volume(b.Shapes[i]);
            t.RigidLength[i] = t.RigidArea[i] > 0 ? v / t.RigidArea[i] : 0;
        }
        t.StaticT = [.. b.Statics.Select(s => s.Material.InitialTemperature)];
        t.StaticHc = [.. b.Statics.Select(s => s.Material.ContactConductance)];
        BuildSoft(t, b.Soft);
        t.RadiationActive = BodyRadiation.Active(b);
        return t;
    }

    /// <summary>変形体の熱容量・表面の面積・伝導の行列を基準形状から組み立てる。</summary>
    private static void BuildSoft(BodyThermal t, SoftBodies soft)
    {
        int sn = soft.NodeCount;
        t.NodeT = new double[sn]; t.NodeCap = new double[sn]; t.NodeArea = new double[sn];
        var rows = new SortedDictionary<int, double>[sn];
        for (int i = 0; i < sn; i++) rows[i] = [];
        foreach (var body in soft.Bodies)
        {
            var pm = body.Material;
            double vol = 0;
            for (int k = body.TetStart; k < body.TetStart + body.TetCount; k++) vol += soft.RestVolume[k];
            double rhoC = (vol > 0 ? body.Mass / vol : pm.Density) * pm.SpecificHeat, kc = pm.ThermalConductivity;
            for (int i = body.NodeStart; i < body.NodeStart + body.NodeCount; i++) t.NodeT[i] = pm.InitialTemperature;
            for (int k = body.TetStart; k < body.TetStart + body.TetCount; k++)
            {
                double v = soft.RestVolume[k];
                var d = soft.DmInv[k];
                // 1 次の形状関数の勾配: N_1..3 は Dm⁻¹ の行、N_0 = −(和)
                Span<Vec3d> g = [default, new(d.M00, d.M01, d.M02), new(d.M10, d.M11, d.M12), new(d.M20, d.M21, d.M22)];
                g[0] = -(g[1] + g[2] + g[3]);
                for (int a = 0; a < 4; a++)
                {
                    int na = soft.Tets[4 * k + a];
                    t.NodeCap[na] += rhoC * v / 4;
                    for (int c = 0; c < 4; c++)
                    {
                        int nc = soft.Tets[4 * k + c];
                        double kab = kc * v * Vec3d.Dot(g[a], g[c]);
                        rows[na][nc] = rows[na].GetValueOrDefault(nc) + kab;
                    }
                }
            }
            var s = body.Surface;
            for (int k = 0; k + 2 < s.Length; k += 3)
            {
                double area = 0.5 * Vec3d.Cross(soft.X[s[k + 1]] - soft.X[s[k]], soft.X[s[k + 2]] - soft.X[s[k]]).Length;
                for (int e = 0; e < 3; e++) t.NodeArea[s[k + e]] += area / 3;
            }
        }
        t.RowPtr = new int[sn + 1];
        var col = new List<int>(); var val = new List<double>();
        for (int i = 0; i < sn; i++)
        {
            foreach (var (c, v) in rows[i]) { col.Add(c); val.Add(v); }
            t.RowPtr[i + 1] = col.Count;
        }
        t.Col = [.. col]; t.Val = [.. val];
    }

    private static double SurfaceArea(ShapeComponent s, Env3D.Geometry.Mesh.MeshAsset? mesh)
    {
        if (s.Kind == "mesh" && mesh is not null)
        {
            double a = 0;
            for (int k = 0; k + 2 < mesh.Indices.Length; k += 3)
            {
                var p0 = mesh.Vertices[mesh.Indices[k]]; var p1 = mesh.Vertices[mesh.Indices[k + 1]]; var p2 = mesh.Vertices[mesh.Indices[k + 2]];
                a += 0.5 * Vec3d.Cross(p1 - p0, p2 - p0).Length;
            }
            return a;
        }
        double r = MassProperties.Area(s);
        return double.IsFinite(r) ? r : 0;
    }

    private static double MeshVolume(Env3D.Geometry.Mesh.MeshAsset mesh)
    {
        double v = 0;
        for (int k = 0; k + 2 < mesh.Indices.Length; k += 3)
            v += Vec3d.Dot(mesh.Vertices[mesh.Indices[k]], Vec3d.Cross(mesh.Vertices[mesh.Indices[k + 1]], mesh.Vertices[mesh.Indices[k + 2]])) / 6;
        return Math.Abs(v);
    }

    public BodyThermal Clone()
    {
        var c = (BodyThermal)MemberwiseClone();
        c.RigidT = [.. RigidT]; c.NodeT = [.. NodeT]; c.RigidConductance = [.. RigidConductance]; c.Radiation = Radiation.Clone();
        return c;
    }

    /// <summary>2 つの接触熱伝達係数を直列に合成する (1/h = 1/h1 + 1/h2)。</summary>
    public static double Series(double h1, double h2) => h1 > 0 && h2 > 0 ? h1 * h2 / (h1 + h2) : 0;

    // ---- 1 ステップの熱のやり取り ----

    /// <summary>未知数どうしのつながり (コンダクタンス g、W/K)。</summary>
    private readonly List<(int I, int J, double G)> _links = [];
    /// <summary>未知数と温度が決まった相手 (固定物・熱浴) のつながり。</summary>
    private readonly List<(int I, double G, double T)> _fixed = [];
    private double[] _diag = [], _x = [], _r = [], _z = [], _p = [], _q = [], _rhs = [];

    /// <summary>
    /// 直近のサブステップの接触と熱浴から熱のつながりを集め、温度を dt だけ進める。
    /// rigid: 剛体の接触 (同じ組の接触点をまとめ、接触面の面積を見積もる)。soft: 変形体の頂点と剛体・固定物 (相手の番号)。
    /// softSoft: 変形体の頂点と相手の三角形の頂点 (重心座標の重み)。
    /// </summary>
    internal void Step(BodiesState b, double dt, IThermalEnvironment? env,
        IReadOnlyList<Contact> rigid, IReadOnlyList<(int Node, int Other)> soft, IReadOnlyList<(int Node, int T0, int T1, int T2, Vec3d W)> softSoft, ulong seed = 1,
        double[]? rigidHeatIn = null)
    {
        int n = RigidT.Length, sn = NodeT.Length, N = n + sn;
        if (N == 0 || !(dt > 0)) return;
        _links.Clear(); _fixed.Clear();
        Array.Clear(RigidConductance);
        CollectRigid(b, rigid);
        foreach (var (node, other) in soft)
        {
            double g = Series(NodeHc(b, node), other >= 0 ? RigidHc[other] : StaticHc[-1 - other]) * NodeArea[node];
            if (!(g > 0)) continue;
            if (other >= 0) { _links.Add((n + node, other, g)); RigidConductance[other] += g; }
            else _fixed.Add((n + node, g, StaticT[-1 - other]));
        }
        foreach (var (node, t0, t1, t2, w) in softSoft)
        {
            // 両方の物体から頂点と面の組を調べるので、頂点の面積の半分ずつにする
            double g = 0.5 * Series(NodeHc(b, node), NodeHc(b, t0)) * NodeArea[node];
            if (!(g > 0)) continue;
            _links.Add((n + node, n + t0, g * w.X)); _links.Add((n + node, n + t1, g * w.Y)); _links.Add((n + node, n + t2, g * w.Z));
        }
        if (env is { HasConvection: true })
        {
            for (int i = 0; i < n; i++)
                if (env.Convection(b.Position[i], out double h, out double te) && RigidArea[i] > 0)
                {
                    _fixed.Add((i, h * RigidArea[i], te));
                    RigidConductance[i] += h * RigidArea[i];
                }
            for (int i = 0; i < sn; i++)
                if (NodeArea[i] > 0 && env.Convection(b.Soft.X[i], out double h, out double te)) _fixed.Add((n + i, h * NodeArea[i], te));
        }
        _radFrom = int.MaxValue;
        if (RadiationActive)
        {
            _radFrom = _fixed.Count;
            Radiation.AddLinks(b, this, env?.RadiationEnvironmentTemperature ?? 0, seed, _links, _fixed);
        }
        _heatIn = rigidHeatIn;
        if (_links.Count == 0 && _fixed.Count == 0 && sn == 0)
        {
            LastIterations = 0;
            // 液体からの熱だけ (変形体がないので剛体だけ): 連立方程式は対角なのでそのまま足す
            if (rigidHeatIn is not null)
                for (int i = 0; i < n; i++)
                    if (rigidHeatIn[i] != 0 && RigidCap[i] > 0) { RigidT[i] += rigidHeatIn[i] / RigidCap[i]; HeatIn += rigidHeatIn[i]; }
            _heatIn = null;
            return;
        }
        Solve(dt);
        _heatIn = null;
    }
    private double[]? _heatIn;

    private double NodeHc(BodiesState b, int node)
    {
        foreach (var body in b.Soft.Bodies)
            if (node >= body.NodeStart && node < body.NodeStart + body.NodeCount) return body.Material.ContactConductance;
        return 0;
    }

    /// <summary>
    /// 剛体の接触: 同じ組の接触点を、平均の法線に垂直な面へ写した凸包の面積を接触面の面積とする (箱の面どうしなら面の重なり)。
    /// 点・線で接する (凸包が小さい) ときは、小さい方の物体の大きさの 1/10 を半径とする円の面積とする (近似として登録)。
    /// </summary>
    private void CollectRigid(BodiesState b, IReadOnlyList<Contact> contacts)
    {
        if (contacts.Count == 0) return;
        int n = RigidT.Length;
        var groups = new SortedDictionary<(int, int), List<int>>();
        for (int k = 0; k < contacts.Count; k++)
        {
            var c = contacts[k];
            var key = c.X < c.Y ? (c.X, c.Y) : (c.Y, c.X);
            if (!groups.TryGetValue(key, out var list)) groups[key] = list = [];
            list.Add(k);
        }
        foreach (var ((a, c), list) in groups)
        {
            double hc = Series(a >= 0 ? RigidHc[a] : StaticHc[-1 - a], c >= 0 ? RigidHc[c] : StaticHc[-1 - c]);
            if (!(hc > 0)) continue;
            double area = ContactArea(b, contacts, list, a, c);
            double g = hc * area;
            if (a >= 0 && c >= 0) _links.Add((a, c, g));
            else if (a >= 0) _fixed.Add((a, g, StaticT[-1 - c]));
            else if (c >= 0) _fixed.Add((c, g, StaticT[-1 - a]));
            else continue;
            if (a >= 0) RigidConductance[a] += g;
            if (c >= 0) RigidConductance[c] += g;
        }
    }

    /// <summary>点・線の接触で使う半径の割合 (小さい方の物体の大きさに対して)。</summary>
    public const double PointContactRadius = 0.1;

    private static double ContactArea(BodiesState b, IReadOnlyList<Contact> contacts, List<int> list, int a, int c)
    {
        var nrm = Vec3d.Zero;
        var pts = new List<Vec3d>(list.Count);
        foreach (int k in list)
        {
            var ct = contacts[k];
            // 法線は X を +N へ押す向き。組の向き (a, c) にそろえて足す
            nrm += ct.X == a ? ct.N : -ct.N;
            pts.Add(ContactSolver.FromBody(b, ct.X, ct.LocalX));
        }
        double size = Math.Min(a >= 0 ? b.Size(a) : double.PositiveInfinity, c >= 0 ? b.Size(c) : double.PositiveInfinity);
        double nominal = Math.PI * Math.Pow(PointContactRadius * size, 2);
        double nl = nrm.Length;
        if (pts.Count < 3 || nl < 1e-300) return nominal;
        nrm *= 1 / nl;
        var u = Vec3d.Cross(nrm, Math.Abs(nrm.X) < 0.9 ? new Vec3d(1, 0, 0) : new Vec3d(0, 1, 0)).Normalized();
        var v = Vec3d.Cross(nrm, u);
        var p2 = pts.Select(p => (Vec3d.Dot(p, u), Vec3d.Dot(p, v))).ToList();
        return Math.Max(nominal, HullArea(p2));
    }

    /// <summary>平面上の点の凸包の面積 (アンドリューの単調鎖)。</summary>
    internal static double HullArea(List<(double X, double Y)> p)
    {
        if (p.Count < 3) return 0;
        p.Sort((s, t) => s.X != t.X ? s.X.CompareTo(t.X) : s.Y.CompareTo(t.Y));
        var h = new (double X, double Y)[2 * p.Count];
        int k = 0;
        static double Cross((double X, double Y) o, (double X, double Y) a, (double X, double Y) b) => (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
        for (int i = 0; i < p.Count; i++) { while (k >= 2 && Cross(h[k - 2], h[k - 1], p[i]) <= 0) k--; h[k++] = p[i]; }
        for (int i = p.Count - 2, lo = k + 1; i >= 0; i--) { while (k >= lo && Cross(h[k - 2], h[k - 1], p[i]) <= 0) k--; h[k++] = p[i]; }
        double area = 0;
        for (int i = 0; i + 1 < k; i++) area += h[i].X * h[i + 1].Y - h[i + 1].X * h[i].Y;
        return Math.Abs(area) / 2;
    }

    /// <summary>連立方程式の相対許容誤差 (右辺の大きさに対して)。</summary>
    public const double Tolerance = 1e-12;

    /// <summary>(C/Δt + K + G) T' = C/Δt T + G_外 T_外 を前処理付き共役勾配法で解く。</summary>
    private void Solve(double dt)
    {
        int n = RigidT.Length, N = Unknowns;
        if (_x.Length != N) { _diag = new double[N]; _x = new double[N]; _r = new double[N]; _z = new double[N]; _p = new double[N]; _q = new double[N]; _rhs = new double[N]; }
        for (int i = 0; i < n; i++) { _x[i] = RigidT[i]; _diag[i] = RigidCap[i] / dt; }
        for (int i = 0; i < NodeT.Length; i++)
        {
            _x[n + i] = NodeT[i]; _diag[n + i] = NodeCap[i] / dt;
            for (int k = RowPtr[i]; k < RowPtr[i + 1]; k++) if (Col[k] == i) _diag[n + i] += Val[k];
        }
        for (int i = 0; i < N; i++) _rhs[i] = (i < n ? RigidCap[i] : NodeCap[i - n]) / dt * _x[i];
        if (_heatIn is not null)   // 液体から受け取る熱 (このステップの間に一様に入る源。剛体、続いて変形体の頂点 (S09-T10))
            for (int i = 0; i < Math.Min(N, _heatIn.Length); i++)
                if (_heatIn[i] != 0 && (i < n ? RigidCap[i] : NodeCap[i - n]) > 0) { _rhs[i] += _heatIn[i] / dt; HeatIn += _heatIn[i]; }
        foreach (var (i, j, g) in _links) { _diag[i] += g; _diag[j] += g; }
        foreach (var (i, g, te) in _fixed) { _diag[i] += g; _rhs[i] += g * te; }
        Apply(_x, _q, dt);
        double bnorm = 0, rz = 0;
        for (int i = 0; i < N; i++)
        {
            _r[i] = _rhs[i] - _q[i];
            _z[i] = _diag[i] > 0 ? _r[i] / _diag[i] : 0;
            _p[i] = _z[i];
            rz += _r[i] * _z[i];
            bnorm += _rhs[i] * _rhs[i];
        }
        double tol2 = Tolerance * Tolerance * bnorm;
        int it = 0;
        while (it < 10 * N + 100)
        {
            double rr = 0;
            for (int i = 0; i < N; i++) rr += _r[i] * _r[i];
            if (rr <= tol2) break;
            Apply(_p, _q, dt);
            double pq = 0;
            for (int i = 0; i < N; i++) pq += _p[i] * _q[i];
            if (!(pq > 0)) break;
            double alpha = rz / pq, rzNew = 0;
            for (int i = 0; i < N; i++)
            {
                _x[i] += alpha * _p[i];
                _r[i] -= alpha * _q[i];
                _z[i] = _diag[i] > 0 ? _r[i] / _diag[i] : 0;
                rzNew += _r[i] * _z[i];
            }
            double beta = rzNew / rz;
            rz = rzNew;
            for (int i = 0; i < N; i++) _p[i] = _z[i] + beta * _p[i];
            it++;
        }
        LastIterations = it;
        // 外へ出た熱: Δt Σ g (T' − T_外)
        for (int k = 0; k < _fixed.Count; k++)
        {
            var (i, g, te) = _fixed[k];
            double q = dt * g * (_x[i] - te);
            HeatOut += q;
            if (k >= _radFrom) Radiated += q;
        }
        for (int i = 0; i < n; i++) RigidT[i] = _x[i];
        for (int i = 0; i < NodeT.Length; i++) NodeT[i] = _x[n + i];
    }

    /// <summary>y = (C/Δt + K + G) x。</summary>
    private void Apply(double[] x, double[] y, double dt)
    {
        int n = RigidT.Length, sn = NodeT.Length;
        for (int i = 0; i < n; i++) y[i] = RigidCap[i] / dt * x[i];
        Parallel.For(0, sn, sn < 4096 ? new ParallelOptions { MaxDegreeOfParallelism = 1 } : new ParallelOptions(), i =>
        {
            double s = NodeCap[i] / dt * x[n + i];
            for (int k = RowPtr[i]; k < RowPtr[i + 1]; k++) s += Val[k] * x[n + Col[k]];
            y[n + i] = s;
        });
        foreach (var (i, j, g) in _links) { double f = g * (x[i] - x[j]); y[i] += f; y[j] -= f; }
        foreach (var (i, g, _) in _fixed) y[i] += g * x[i];
    }

    // ---- 熱膨張 (08 §6、S08-T05) ----

    /// <summary>熱膨張する変形体があるか (線膨張係数が正)。</summary>
    public static bool Expands(BodiesState b) => b.Soft.Bodies.Any(x => x.Material.ThermalExpansion > 0);

    /// <summary>
    /// 変形体の四面体ごとの静止形状の倍率 s = 1 + α (T − T_初期) を今の温度 (四面体の 4 頂点の平均) から決め直す。
    /// 静止形状が変わると同じ位置でも弾性エネルギーが変わるので、その差 (J) を返す (外からの仕事として数える)。
    /// countEnergy = false ならエネルギーを数えない (スナップショットから戻すとき)。
    /// </summary>
    public double UpdateExpansion(BodiesState b, bool countEnergy = true)
    {
        var soft = b.Soft;
        if (!Expands(b) || NodeT.Length != soft.NodeCount) return 0;
        if (soft.RestScale.Length != soft.TetCount) { soft.RestScale = new double[soft.TetCount]; Array.Fill(soft.RestScale, 1.0); }
        double e0 = countEnergy ? soft.ElasticEnergy() : 0;
        foreach (var body in soft.Bodies)
        {
            double alpha = body.Material.ThermalExpansion, tRef = body.Material.InitialTemperature;
            if (!(alpha > 0)) continue;
            for (int t = body.TetStart; t < body.TetStart + body.TetCount; t++)
            {
                double tm = 0.25 * (NodeT[soft.Tets[4 * t]] + NodeT[soft.Tets[4 * t + 1]] + NodeT[soft.Tets[4 * t + 2]] + NodeT[soft.Tets[4 * t + 3]]);
                soft.RestScale[t] = Math.Max(1e-3, 1 + alpha * (tm - tRef));
            }
        }
        return countEnergy ? soft.ElasticEnergy() - e0 : 0;
    }

    // ---- 試験・外部からの操作 ----

    /// <summary>変形体の頂点を温度 te の相手につなぐ (コンダクタンス g、1 ステップだけ)。試験で端を加熱するのに使う。</summary>
    public void StepWithNodeReservoir(double dt, IReadOnlyList<int> nodes, double g, double te)
    {
        _links.Clear(); _fixed.Clear();
        int n = RigidT.Length;
        foreach (int i in nodes) _fixed.Add((n + i, g, te));
        Solve(dt);
    }
}
