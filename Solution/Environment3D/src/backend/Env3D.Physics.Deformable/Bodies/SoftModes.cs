using Env3D.Core.Mathematics;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 液体との連成に使う変形体の 2 次の変形の空間 (S09-T10)。基準形状の座標 R (重心から、大きさで割る) の多項式
/// φ = 1, x, y, z, x², y², z², xy, yz, zx を成分ごとに持つ 30 個の頂点の動き u_i = Σ φ_k(R_i) c_k (剛体の動き・一様な伸び縮みとずれ・曲げを含む)。
/// 液体へは頂点の位置・速度を質量の重みでこの空間へ当てはめた値 (ũ = Φ G⁻¹ Φᵀ M u、G = Φᵀ M Φ) を渡し、
/// 液体からの力積は同じ空間へ射影して受け取る (J' = M Φ G⁻¹ Φᵀ J)。すると Σ J·ṽ = Σ J'·v で、液体が数える仕事と物体が受ける仕事がちょうど合い、
/// 力積の和 (運動量) も保つ。頂点 1 つの細かさの動きを液体とやり取りしないのは、受け渡し型 (1 ステップ遅れ) で軽い頂点に重い液体の力が
/// かかると付加質量の不安定 (液体の付加質量が頂点の質量より大きいと、遅れた力で振動が育つ) が起きるため。頂点が 20 未満なら 1 次まで。
/// 固定した頂点 (質量が無限) は空間に入れず、位置・速度はそのまま渡し、力積は受け取らない。
/// 物体が硬く、変形の振動 (縦波が物体を渡る ω ≈ 2 c_p / L、c_p = √((λ + 2μ)/ρ)) が連成の刻み (シーンの基準の刻み) で解けない (ω Δt > 1) ときは
/// 剛体の動き (重心の並進と、極分解で求めた回転) だけをやり取りする: 遅れた力で解けない振動を駆動するとエネルギーが増えるため。
/// このとき液体の圧力による変形 (ひずみ ~ p/E) は液体へ返さない (近似)。
/// </summary>
internal sealed class SoftModes
{
    private int _nb, _start, _count;
    private double[] _phi = [];   // 頂点ごとに _nb 個
    private double[,] _chol = new double[0, 0];
    private bool _ok;
    /// <summary>剛体の動きだけをやり取りするか。</summary>
    public bool Rigid { get; private set; }
    private Vec3d _restCom;

    public static SoftModes Build(SoftBodies soft, SoftBodies.Body body, double couplingDt)
    {
        var m = new SoftModes { _start = body.NodeStart, _count = body.NodeCount };
        int s0 = body.NodeStart, nn = body.NodeCount;
        double mass = 0; Vec3d c = Vec3d.Zero; int free = 0;
        for (int j = 0; j < nn; j++) { double im = soft.InvMass[s0 + j]; if (im > 0) { mass += 1 / im; c += soft.Rest[s0 + j] / im; free++; } }
        if (!(mass > 0)) return m;
        c /= mass;
        m._restCom = c;
        // 変形の振動が連成の刻みで解けるか
        var lo = soft.Rest[s0]; var hi = lo;
        for (int j = 0; j < nn; j++)
        {
            var r = soft.Rest[s0 + j];
            lo = new Vec3d(Math.Min(lo.X, r.X), Math.Min(lo.Y, r.Y), Math.Min(lo.Z, r.Z)); hi = new Vec3d(Math.Max(hi.X, r.X), Math.Max(hi.Y, r.Y), Math.Max(hi.Z, r.Z));
        }
        double len = Math.Min(Math.Min(hi.X - lo.X, hi.Y - lo.Y), hi.Z - lo.Z), vol = 0;
        for (int t = body.TetStart; t < body.TetStart + body.TetCount; t++) vol += soft.RestVolume[t];
        var (mu, la) = SoftBodies.Lame(body.Material.YoungModulus, body.Material.PoissonRatio);
        double cp = Math.Sqrt((la + 2 * mu) / (body.Mass / vol));
        if (len > 0 && 2 * cp / len * couplingDt > 1) { m.Rigid = true; m._ok = true; return m; }
        double size = 0;
        for (int j = 0; j < nn; j++) size = Math.Max(size, (soft.Rest[s0 + j] - c).Length);
        if (!(size > 0)) size = 1;
        for (int degree = free >= 20 ? 2 : 1; degree >= 0; degree--)
        {
            int nb = degree == 2 ? 10 : degree == 1 ? 4 : 1;
            var phi = new double[nn * nb];
            var g = new double[nb, nb];
            Span<double> p = stackalloc double[10];
            for (int j = 0; j < nn; j++)
            {
                Basis((soft.Rest[s0 + j] - c) / size, p);
                for (int a = 0; a < nb; a++) phi[j * nb + a] = p[a];
                double im = soft.InvMass[s0 + j];
                if (!(im > 0)) continue;
                for (int a = 0; a < nb; a++) for (int b = 0; b < nb; b++) g[a, b] += p[a] * p[b] / im;
            }
            if (!Cholesky(g, nb)) continue;   // 頂点の並びが退化していれば次数を下げる
            m._nb = nb; m._phi = phi; m._chol = g; m._ok = true;
            return m;
        }
        return m;
    }

    private static void Basis(Vec3d r, Span<double> phi)
    {
        phi[0] = 1; phi[1] = r.X; phi[2] = r.Y; phi[3] = r.Z;
        phi[4] = r.X * r.X; phi[5] = r.Y * r.Y; phi[6] = r.Z * r.Z; phi[7] = r.X * r.Y; phi[8] = r.Y * r.Z; phi[9] = r.Z * r.X;
    }

    /// <summary>頂点の位置・速度を空間へ当てはめて resX・resV へ (物体の通し番号。固定した頂点はそのまま)。</summary>
    public void Fit(SoftBodies soft, Vec3d[] resX, Vec3d[] resV)
    {
        int s0 = _start, nn = _count;
        if (!_ok) { Array.Copy(soft.X, s0, resX, s0, nn); Array.Copy(soft.V, s0, resV, s0, nn); return; }
        if (Rigid) { FitRigid(soft, resX, resV); return; }
        FitPoly(soft, soft.X, resX);
        FitPoly(soft, soft.V, resV);
    }

    private void FitPoly(SoftBodies soft, Vec3d[] u, Vec3d[] res)
    {
        int s0 = _start, nn = _count;
        Span<double> b = stackalloc double[30];
        b.Clear();
        for (int j = 0; j < nn; j++)
        {
            double im = soft.InvMass[s0 + j];
            if (!(im > 0)) continue;
            var v = u[s0 + j] / im;
            for (int a = 0; a < _nb; a++) { double f = _phi[j * _nb + a]; b[3 * a] += f * v.X; b[3 * a + 1] += f * v.Y; b[3 * a + 2] += f * v.Z; }
        }
        Solve(b);
        for (int j = 0; j < nn; j++)
        {
            if (!(soft.InvMass[s0 + j] > 0)) { res[s0 + j] = u[s0 + j]; continue; }
            res[s0 + j] = Eval(j, b);
        }
    }

    /// <summary>重心・全運動量・重心の周りの慣性テンソル (今の位置で、固定した頂点を除く)。</summary>
    private (double M, Vec3d C, Vec3d P, Mat3d I) Moments(SoftBodies soft)
    {
        int s0 = _start, nn = _count;
        double m = 0; Vec3d c = Vec3d.Zero, p = Vec3d.Zero;
        for (int j = 0; j < nn; j++) { double im = soft.InvMass[s0 + j]; if (im > 0) { m += 1 / im; c += soft.X[s0 + j] / im; p += soft.V[s0 + j] / im; } }
        c /= m;
        double i00 = 0, i01 = 0, i02 = 0, i11 = 0, i12 = 0, i22 = 0;
        for (int j = 0; j < nn; j++)
        {
            double im = soft.InvMass[s0 + j];
            if (!(im > 0)) continue;
            double mi = 1 / im; var r = soft.X[s0 + j] - c;
            i00 += mi * (r.Y * r.Y + r.Z * r.Z); i11 += mi * (r.X * r.X + r.Z * r.Z); i22 += mi * (r.X * r.X + r.Y * r.Y);
            i01 -= mi * r.X * r.Y; i02 -= mi * r.X * r.Z; i12 -= mi * r.Y * r.Z;
        }
        return (m, c, p, new Mat3d(i00, i01, i02, i01, i11, i12, i02, i12, i22));
    }

    /// <summary>
    /// 剛体の動きへの当てはめ: 位置は重心 + R (基準形状 − 基準の重心)、R は A = Σ m (x − c)(X − C)ᵀ の極分解の回転。
    /// 速度は重心の速度 + ω × (x̃ − c)、ω = I⁻¹ L (L は重心の周りの角運動量)。
    /// </summary>
    private void FitRigid(SoftBodies soft, Vec3d[] resX, Vec3d[] resV)
    {
        int s0 = _start, nn = _count;
        var (m, c, p, inertia) = Moments(soft);
        var vc = p / m;
        Mat3d a = default; Vec3d l = Vec3d.Zero;
        for (int j = 0; j < nn; j++)
        {
            double im = soft.InvMass[s0 + j];
            if (!(im > 0)) continue;
            double mi = 1 / im; var r = soft.X[s0 + j] - c; var q = soft.Rest[s0 + j] - _restCom;
            a += new Mat3d(r.X * q.X, r.X * q.Y, r.X * q.Z, r.Y * q.X, r.Y * q.Y, r.Y * q.Z, r.Z * q.X, r.Z * q.Y, r.Z * q.Z) * mi;
            l += mi * Vec3d.Cross(r, soft.V[s0 + j] - vc);
        }
        var rot = PolarRotation(a);
        var w = inertia.Determinant > 0 ? inertia.Inverse() * l : Vec3d.Zero;
        for (int j = 0; j < nn; j++)
        {
            if (!(soft.InvMass[s0 + j] > 0)) { resX[s0 + j] = soft.X[s0 + j]; resV[s0 + j] = soft.V[s0 + j]; continue; }
            var r = rot * (soft.Rest[s0 + j] - _restCom);
            resX[s0 + j] = c + r;
            resV[s0 + j] = vc + Vec3d.Cross(w, r);
        }
    }

    /// <summary>極分解 A = R S の回転 R (R ← (R + R⁻ᵀ)/2 の反復)。</summary>
    private static Mat3d PolarRotation(Mat3d a)
    {
        var r = a;
        for (int it = 0; it < 50; it++)
        {
            if (!(Math.Abs(r.Determinant) > 1e-300)) return Mat3d.Identity;
            var n = (r + r.Inverse().Transpose) * 0.5;
            double d = Math.Max(Math.Max(Math.Max(Math.Abs(n.M00 - r.M00), Math.Abs(n.M01 - r.M01)), Math.Max(Math.Abs(n.M02 - r.M02), Math.Abs(n.M10 - r.M10))),
                Math.Max(Math.Max(Math.Abs(n.M11 - r.M11), Math.Abs(n.M12 - r.M12)), Math.Max(Math.Max(Math.Abs(n.M20 - r.M20), Math.Abs(n.M21 - r.M21)), Math.Abs(n.M22 - r.M22))));
            r = n;
            if (d < 1e-14) break;
        }
        return r;
    }

    /// <summary>液体からの頂点ごとの力積 (a: 頂点 4 つずつ、Jx, Jy, Jz, 熱) を空間へ射影する。固定した頂点は 0。</summary>
    public Vec3d[] ProjectImpulses(SoftBodies soft, double[] a)
    {
        int s0 = _start, nn = _count;
        var res = new Vec3d[nn];
        if (!_ok) { for (int j = 0; j < nn; j++) res[j] = new Vec3d(a[4 * j], a[4 * j + 1], a[4 * j + 2]); return res; }
        if (Rigid)
        {
            // 剛体の動きへの射影: J'_i = m_i (J/M + α × (x_i − c))、α = I⁻¹ Σ (x_i − c) × J_i
            var (m, c, _, inertia) = Moments(soft);
            Vec3d jt = Vec3d.Zero, lt = Vec3d.Zero;
            for (int j = 0; j < nn; j++)
            {
                if (!(soft.InvMass[s0 + j] > 0)) continue;
                var jj = new Vec3d(a[4 * j], a[4 * j + 1], a[4 * j + 2]);
                jt += jj; lt += Vec3d.Cross(soft.X[s0 + j] - c, jj);
            }
            var al = inertia.Determinant > 0 ? inertia.Inverse() * lt : Vec3d.Zero;
            for (int j = 0; j < nn; j++)
            {
                double im = soft.InvMass[s0 + j];
                res[j] = im > 0 ? (jt / m + Vec3d.Cross(al, soft.X[s0 + j] - c)) / im : Vec3d.Zero;
            }
            return res;
        }
        Span<double> b = stackalloc double[30];
        b.Clear();
        for (int j = 0; j < nn; j++)
        {
            if (!(soft.InvMass[s0 + j] > 0)) continue;
            for (int k = 0; k < _nb; k++) { double f = _phi[j * _nb + k]; b[3 * k] += f * a[4 * j]; b[3 * k + 1] += f * a[4 * j + 1]; b[3 * k + 2] += f * a[4 * j + 2]; }
        }
        Solve(b);
        for (int j = 0; j < nn; j++)
        {
            double im = soft.InvMass[s0 + j];
            res[j] = im > 0 ? Eval(j, b) / im : Vec3d.Zero;
        }
        return res;
    }

    private Vec3d Eval(int j, ReadOnlySpan<double> c)
    {
        double x = 0, y = 0, z = 0;
        for (int a = 0; a < _nb; a++) { double f = _phi[j * _nb + a]; x += f * c[3 * a]; y += f * c[3 * a + 1]; z += f * c[3 * a + 2]; }
        return new Vec3d(x, y, z);
    }

    /// <summary>G c = b を解く (b は成分 3 つずつ、答えを b に)。</summary>
    private void Solve(Span<double> b)
    {
        var l = _chol; int n = _nb;
        for (int col = 0; col < 3; col++)
        {
            for (int i = 0; i < n; i++) { double s = b[3 * i + col]; for (int k = 0; k < i; k++) s -= l[i, k] * b[3 * k + col]; b[3 * i + col] = s / l[i, i]; }
            for (int i = n - 1; i >= 0; i--) { double s = b[3 * i + col]; for (int k = i + 1; k < n; k++) s -= l[k, i] * b[3 * k + col]; b[3 * i + col] = s / l[i, i]; }
        }
    }

    /// <summary>対称正定値行列のコレスキー分解 (下三角を g に)。正定値でなければ false。</summary>
    private static bool Cholesky(double[,] g, int n)
    {
        double scale = 0;
        for (int i = 0; i < n; i++) scale = Math.Max(scale, g[i, i]);
        for (int j = 0; j < n; j++)
        {
            double d = g[j, j];
            for (int k = 0; k < j; k++) d -= g[j, k] * g[j, k];
            if (!(d > 1e-12 * scale)) return false;
            d = Math.Sqrt(d); g[j, j] = d;
            for (int i = j + 1; i < n; i++)
            {
                double s = g[i, j];
                for (int k = 0; k < j; k++) s -= g[i, k] * g[j, k];
                g[i, j] = s / d;
            }
        }
        return true;
    }
}
