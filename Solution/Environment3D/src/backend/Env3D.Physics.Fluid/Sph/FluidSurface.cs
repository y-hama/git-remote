using Env3D.Core.Mathematics;

namespace Env3D.Physics.Fluid.Sph;

/// <summary>
/// 液体の表面 (設計 09 §7、S09-T06)。粒子から格子の上に「液体の割合」φ を作り、φ = 1/2 の等値面を三角形のメッシュにする。
/// <list type="bullet">
/// <item>φ(x) = Σ_i V_i det(G_i) W(|G_i (x − x̄_i)|) — 異方性核関数 (Yu &amp; Turk 2013)。粒子の近傍の並び (重み付きの共分散) から、
/// 表面の近くでは表面に沿って広く・法線の向きに薄い楕円体の核関数にする (体積は変えない)。内部では等方的な Wendland C2 (半径 H = 2 × 間隔)。
/// 等方的な核関数では、半無限の一様な液体の端でちょうど φ = 1/2 になる (核関数が対称なため) ので、等値面 1/2 は液体の体積の境界に来る。
/// 異方性は表面の粒子の凸凹 (粒子の大きさの球の並び) を均す。</item>
/// <item>粒子の中心は少しだけ近傍の平均へ寄せる (λ、Yu &amp; Turk の平滑化)。表面が内側へ縮むので既定は小さく (0.2)。</item>
/// <item>等値面は格子 (一辺 CellRatio × 間隔) の立方体を 6 つの四面体に分けて取り出す (Marching Tetrahedra: 表がいらず、隣の立方体と割れ目なくつながる)。
/// 辺の上の点は線形補間。頂点は辺ごとに 1 つにまとめる。三角形は φ が小さい側 (外) を表にする。</item>
/// <item>決定的: 格子点ごとに並列で、近くの粒子を番号の順に足す。</item>
/// </list>
/// 描画 (S04) には形状のメッシュとして渡し、材質 (水: 透過・屈折率 1.333) で屈折・反射を描く。体積のレイマーチングの代わりにメッシュにした理由は §14 の作業記録。
/// </summary>
public static class FluidSurface
{
    public sealed record Options(double Spacing)
    {
        /// <summary>核関数の半径 / 粒子の間隔。</summary>
        public double KernelRatio { get; init; } = 2;
        /// <summary>格子の一辺 / 粒子の間隔。</summary>
        public double CellRatio { get; init; } = 0.5;
        /// <summary>中心の平滑化の強さ λ (0 で粒子の位置のまま)。</summary>
        public double Smoothing { get; init; } = 0.2;
        /// <summary>楕円体の軸の比の上限 (Yu &amp; Turk の k_r)。</summary>
        public double MaxAnisotropy { get; init; } = 4;
        /// <summary>近傍 (半径 H、液体の内部で約 33 個、平らな面で約 20 個、角で約 10 個) がこれより少ない粒子 (飛沫・細い筋) は等方的に縮める (Yu &amp; Turk の N_ε)。</summary>
        public int MinNeighbors { get; init; } = 10;
        /// <summary>
        /// 近傍が少ない粒子の核関数の縮め方 (Yu &amp; Turk の k_n)。体積を保ったまま半径を IsolatedScale 倍にする。
        /// 縮めないと、孤立した 1 粒子の φ の最大は 0.42 で 1/2 に届かず、飛沫が消える (0.55 倍で半径 0.54 × 間隔の球になる)。
        /// </summary>
        public double IsolatedScale { get; init; } = 0.55;
        public bool Anisotropic { get; init; } = true;
        public double IsoLevel { get; init; } = 0.5;
        /// <summary>
        /// メッシュの平滑化 (Taubin 1995 の λ|μ、体積をほぼ保つ) の回数。格子で取り出した三角形は面の向きが格子の大きさで細かくぶれる
        /// (格子に並べた粒子の球で、面の向きと半径の向きの差の 95% 点が 32° → 平滑化 10 回で 22°)。描画器は頂点の法線を持たない (三角形ごとの平らな面) ので、形を均して向きのぶれを抑える。
        /// </summary>
        public int SmoothIterations { get; init; } = 10;
    }

    /// <summary>粒子 (間隔 spacing の液体) の表面のメッシュ (頂点、3 つずつの三角形)。</summary>
    public static (Vec3d[] Vertices, int[] Indices) Extract(ReadOnlySpan<Vec3d> positions, Options o)
    {
        int n = positions.Length;
        if (n == 0) return ([], []);
        var x = positions.ToArray();
        double d = o.Spacing, h = o.KernelRatio * d, vol = d * d * d;
        var kernel = new WendlandC2(h);
        // 1. 近傍 (半径 h) と、中心・楕円体
        var grid = new NeighborGrid();
        grid.Build(x, h);
        var center = new Vec3d[n];
        var metric = new Mat3d[n];      // 距離を測る行列 (det = 1): d_i(x) = |metric_i (x − x̄_i)|
        var reach = new double[n];      // 核関数が届く最大の距離 (h × 一番長い軸)
        var weight = new double[n];     // det(metric) (核関数の積分を 1 に保つ)
        Parallel.For(0, n, i =>
        {
            double sw = 0; var mean = Vec3d.Zero;
            var nb = grid.Of(i);
            foreach (int j in nb)
            {
                double r = (x[i] - x[j]).Length / h;
                double w = 1 - r * r * r;
                sw += w; mean += w * x[j];
            }
            mean /= sw;
            center[i] = (1 - o.Smoothing) * x[i] + o.Smoothing * mean;
            metric[i] = Mat3d.Identity; reach[i] = h; weight[i] = 1;
            if (nb.Length < o.MinNeighbors)
            {
                // 飛沫: 等方的に小さく (体積は保つ)
                double k = o.IsolatedScale;
                metric[i] = Mat3d.Diagonal(1 / k, 1 / k, 1 / k); reach[i] = h * k; weight[i] = 1 / (k * k * k);
                return;
            }
            if (!o.Anisotropic) return;
            double c00 = 0, c01 = 0, c02 = 0, c11 = 0, c12 = 0, c22 = 0;
            foreach (int j in nb)
            {
                double r = (x[i] - x[j]).Length / h;
                double w = 1 - r * r * r;
                var e = x[j] - mean;
                c00 += w * e.X * e.X; c01 += w * e.X * e.Y; c02 += w * e.X * e.Z;
                c11 += w * e.Y * e.Y; c12 += w * e.Y * e.Z; c22 += w * e.Z * e.Z;
            }
            var (vals, axes) = SymmetricEigen(c00 / sw, c01 / sw, c02 / sw, c11 / sw, c12 / sw, c22 / sw);
            // 軸の長さ ∝ √σ (共分散は長さの 2 乗)。一番長い軸の 1/k_r より短くしない。体積 (積) は 1 にする
            double s0 = Math.Sqrt(Math.Max(vals.X, 0)), s1 = Math.Sqrt(Math.Max(vals.Y, 0)), s2 = Math.Sqrt(Math.Max(vals.Z, 0));
            double smax = Math.Max(s0, Math.Max(s1, s2));
            if (!(smax > 0)) return;
            double lim = smax / o.MaxAnisotropy;
            s0 = Math.Max(s0, lim); s1 = Math.Max(s1, lim); s2 = Math.Max(s2, lim);
            double g = Math.Cbrt(s0 * s1 * s2);
            s0 /= g; s1 /= g; s2 /= g;
            // metric = diag(1/s) Rᵀ (R の列が軸)
            var rt = axes.Transpose;
            metric[i] = Mat3d.Diagonal(1 / s0, 1 / s1, 1 / s2) * rt;
            reach[i] = h * Math.Max(s0, Math.Max(s1, s2));
        });

        // 2. 格子 (外側に核関数の届く距離だけ余白)
        double c = o.CellRatio * d, rmax = reach.Max();
        var min = center[0]; var max = center[0];
        foreach (var p in center) { min = new Vec3d(Math.Min(min.X, p.X), Math.Min(min.Y, p.Y), Math.Min(min.Z, p.Z)); max = new Vec3d(Math.Max(max.X, p.X), Math.Max(max.Y, p.Y), Math.Max(max.Z, p.Z)); }
        var origin = new Vec3d(Math.Floor((min.X - rmax) / c) - 1, Math.Floor((min.Y - rmax) / c) - 1, Math.Floor((min.Z - rmax) / c) - 1) * c;
        int nx = (int)Math.Ceiling((max.X + rmax - origin.X) / c) + 2, ny = (int)Math.Ceiling((max.Y + rmax - origin.Y) / c) + 2, nz = (int)Math.Ceiling((max.Z + rmax - origin.Z) / c) + 2;
        var phi = new double[(long)nx * ny * nz];

        // 粒子を一辺 rmax のセルに分ける (番号の順)
        var buckets = new Dictionary<(int, int, int), List<int>>();
        for (int i = 0; i < n; i++)
        {
            var k = ((int)Math.Floor((center[i].X - origin.X) / rmax), (int)Math.Floor((center[i].Y - origin.Y) / rmax), (int)Math.Floor((center[i].Z - origin.Z) / rmax));
            if (!buckets.TryGetValue(k, out var l)) buckets[k] = l = [];
            l.Add(i);
        }
        Parallel.For(0, nz, kz =>
        {
            for (int ky = 0; ky < ny; ky++)
                for (int kx = 0; kx < nx; kx++)
                {
                    var p = origin + new Vec3d(kx * c, ky * c, kz * c);
                    int bx = (int)Math.Floor((p.X - origin.X) / rmax), by = (int)Math.Floor((p.Y - origin.Y) / rmax), bz = (int)Math.Floor((p.Z - origin.Z) / rmax);
                    double sum = 0;
                    for (int dz = -1; dz <= 1; dz++)
                        for (int dy = -1; dy <= 1; dy++)
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                if (!buckets.TryGetValue((bx + dx, by + dy, bz + dz), out var l)) continue;
                                foreach (int i in l)
                                {
                                    var e = p - center[i];
                                    if (e.LengthSquared >= reach[i] * reach[i]) continue;
                                    sum += vol * weight[i] * kernel.W((metric[i] * e).Length);
                                }
                            }
                    phi[((long)kz * ny + ky) * nx + kx] = sum;
                }
        });
        var (verts, idx) = Polygonize(phi, nx, ny, nz, origin, c, o.IsoLevel);
        Smooth(verts, idx, o.SmoothIterations);
        return (verts, idx);
    }

    /// <summary>Taubin の λ|μ 平滑化 (λ = 0.5、μ = −0.53。縮みを打ち消す)。隣の頂点 (辺でつながる) の平均へ寄せる。決定的。</summary>
    public static void Smooth(Vec3d[] v, int[] idx, int iterations)
    {
        if (iterations <= 0 || v.Length == 0) return;
        var adj = new List<int>[v.Length];
        for (int i = 0; i < v.Length; i++) adj[i] = [];
        for (int k = 0; k + 2 < idx.Length; k += 3)
            for (int e = 0; e < 3; e++)
            {
                int a = idx[k + e], b = idx[k + (e + 1) % 3];
                if (!adj[a].Contains(b)) adj[a].Add(b);
                if (!adj[b].Contains(a)) adj[b].Add(a);
            }
        var tmp = new Vec3d[v.Length];
        for (int it = 0; it < 2 * iterations; it++)
        {
            double f = it % 2 == 0 ? 0.5 : -0.53;
            Parallel.For(0, v.Length, i =>
            {
                var l = adj[i];
                if (l.Count == 0) { tmp[i] = v[i]; return; }
                var m = Vec3d.Zero;
                foreach (int j in l) m += v[j];
                tmp[i] = v[i] + f * (m / l.Count - v[i]);
            });
            Array.Copy(tmp, v, v.Length);
        }
    }

    // 立方体の 8 頂点 (ビット 0: x、1: y、2: z) と、主対角線 0-7 を共有する 6 つの四面体
    private static readonly int[][] Tets =
    [
        [0, 1, 3, 7], [0, 3, 2, 7], [0, 2, 6, 7], [0, 6, 4, 7], [0, 4, 5, 7], [0, 5, 1, 7],
    ];

    /// <summary>格子の値 phi の等値面 (Marching Tetrahedra)。三角形の表は値が iso より小さい側を向く。</summary>
    public static (Vec3d[] Vertices, int[] Indices) Polygonize(double[] phi, int nx, int ny, int nz, Vec3d origin, double c, double iso)
    {
        long Node(int i, int j, int k) => ((long)k * ny + j) * nx + i;
        var verts = new List<Vec3d>();
        var edgeVertex = new Dictionary<(long, long), int>();
        var idx = new List<int>();
        var cubeNode = new long[8]; var cubePos = new Vec3d[8]; var cubeVal = new double[8];
        for (int k = 0; k + 1 < nz; k++)
            for (int j = 0; j + 1 < ny; j++)
                for (int i = 0; i + 1 < nx; i++)
                {
                    bool any = false, all = true;
                    for (int v = 0; v < 8; v++)
                    {
                        int a = i + (v & 1), b = j + ((v >> 1) & 1), cc = k + ((v >> 2) & 1);
                        cubeNode[v] = Node(a, b, cc);
                        cubeVal[v] = phi[cubeNode[v]];
                        cubePos[v] = origin + new Vec3d(a * c, b * c, cc * c);
                        bool inside = cubeVal[v] >= iso;
                        any |= inside; all &= inside;
                    }
                    if (!any || all) continue;
                    foreach (var t in Tets) Tet(t);
                }
        return ([.. verts], [.. idx]);

        int EdgeVertex(int a, int b)
        {
            long na = cubeNode[a], nb = cubeNode[b];
            double fa = cubeVal[a], fb = cubeVal[b];
            double s = (iso - fa) / (fb - fa);
            var key = na < nb ? (na, nb) : (nb, na);
            if (edgeVertex.TryGetValue(key, out int id)) return id;
            verts.Add(cubePos[a] + s * (cubePos[b] - cubePos[a]));
            edgeVertex[key] = verts.Count - 1;
            return verts.Count - 1;
        }

        void Tet(int[] t)
        {
            Span<int> ins = stackalloc int[4]; Span<int> outs = stackalloc int[4];
            int ni = 0, no = 0;
            foreach (int v in t) { if (cubeVal[v] >= iso) ins[ni++] = v; else outs[no++] = v; }
            if (ni == 0 || ni == 4) return;
            var inside = Vec3d.Zero;
            for (int q = 0; q < ni; q++) inside += cubePos[ins[q]];
            inside /= ni;
            if (ni == 1 || ni == 3)
            {
                // 1 つだけ違う頂点の周りの三角形
                int lone = ni == 1 ? ins[0] : outs[0];
                Span<int> others = stackalloc int[3];
                int m = 0;
                foreach (int v in t) if (v != lone) others[m++] = v;
                Emit(EdgeVertex(lone, others[0]), EdgeVertex(lone, others[1]), EdgeVertex(lone, others[2]), inside);
            }
            else
            {
                // 2 対 2: 四角形を 2 つの三角形に
                int a0 = EdgeVertex(ins[0], outs[0]), a1 = EdgeVertex(ins[0], outs[1]), b1 = EdgeVertex(ins[1], outs[1]), b0 = EdgeVertex(ins[1], outs[0]);
                Emit(a0, a1, b1, inside);
                Emit(a0, b1, b0, inside);
            }
        }

        void Emit(int a, int b, int cIdx, Vec3d inside)
        {
            if (a == b || b == cIdx || a == cIdx) return;
            var pa = verts[a]; var pb = verts[b]; var pc = verts[cIdx];
            var nrm = Vec3d.Cross(pb - pa, pc - pa);
            if (nrm.LengthSquared == 0) return;
            if (Vec3d.Dot(nrm, (pa + pb + pc) / 3 - inside) < 0) (b, cIdx) = (cIdx, b);
            idx.Add(a); idx.Add(b); idx.Add(cIdx);
        }
    }

    /// <summary>メッシュで囲まれた体積 (発散定理)。</summary>
    public static double Volume(Vec3d[] v, int[] idx)
    {
        double s = 0;
        for (int k = 0; k + 2 < idx.Length; k += 3) s += Vec3d.Dot(v[idx[k]], Vec3d.Cross(v[idx[k + 1]], v[idx[k + 2]]));
        return s / 6;
    }

    /// <summary>3×3 対称行列の固有値と固有ベクトル (列、ヤコビ法)。</summary>
    private static (Vec3d Values, Mat3d Axes) SymmetricEigen(double a00, double a01, double a02, double a11, double a12, double a22)
    {
        double[,] m = { { a00, a01, a02 }, { a01, a11, a12 }, { a02, a12, a22 } };
        double[,] v = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        for (int sweep = 0; sweep < 50; sweep++)
        {
            double off = Math.Abs(m[0, 1]) + Math.Abs(m[0, 2]) + Math.Abs(m[1, 2]);
            double scale = Math.Abs(m[0, 0]) + Math.Abs(m[1, 1]) + Math.Abs(m[2, 2]);
            if (off <= 1e-15 * scale || scale == 0) break;
            for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    if (m[p, q] == 0) continue;
                    double theta = (m[q, q] - m[p, p]) / (2 * m[p, q]);
                    double t = Math.Sign(theta == 0 ? 1 : theta) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                    double cs = 1 / Math.Sqrt(t * t + 1), sn = t * cs;
                    for (int k = 0; k < 3; k++) { double mkp = m[k, p], mkq = m[k, q]; m[k, p] = cs * mkp - sn * mkq; m[k, q] = sn * mkp + cs * mkq; }
                    for (int k = 0; k < 3; k++) { double mpk = m[p, k], mqk = m[q, k]; m[p, k] = cs * mpk - sn * mqk; m[q, k] = sn * mpk + cs * mqk; }
                    for (int k = 0; k < 3; k++) { double vkp = v[k, p], vkq = v[k, q]; v[k, p] = cs * vkp - sn * vkq; v[k, q] = sn * vkp + cs * vkq; }
                }
        }
        return (new Vec3d(m[0, 0], m[1, 1], m[2, 2]), new Mat3d(v[0, 0], v[0, 1], v[0, 2], v[1, 0], v[1, 1], v[1, 2], v[2, 0], v[2, 1], v[2, 2]));
    }
}
