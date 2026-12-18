using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 変形体 (設計 05 §2, §3.2)。四面体メッシュの頂点 (粒子) と四面体。質量は四面体ごとに ρV/4 を頂点へ配る (集中質量)。
/// 弾性は Neo-Hookean の XPBD 拘束 (Macklin &amp; Müller 2021): 偏差 C_D = ‖F‖_F (α = 1/(μV))、体積 C_H = det F − γ (α = 1/(λ'V)、λ' = λ + μ、γ = 1 + μ/λ')。
/// λ' = λ + μ は小さな変形で線形弾性 (μ ε:ε + λ/2 (tr ε)²) に一致させるため。2 つの拘束は 2×2 の連立で同時に解く (別々に解くと基準形状で釣り合わず、止まっている物体が動く)。
/// コンプライアンスは物性値 (ヤング率・ポアソン比) から求めるので、刻みやサブステップの数を変えても剛性は変わらない (V05-7)。
/// </summary>
public sealed class SoftBodies
{
    public Vec3d[] X = [], V = [];
    /// <summary>基準形状の頂点の位置 (初めの配置の世界座標。S09-T10: 液体の境界粒子を四面体に結びつける)。</summary>
    public Vec3d[] Rest = [];
    public double[] InvMass = [];
    public int[] Tets = [];
    /// <summary>基準形状の Dm⁻¹ (列 = 辺 x1−x0, x2−x0, x3−x0 の逆行列)。</summary>
    public Mat3d[] DmInv = [];
    public double[] RestVolume = [];
    /// <summary>四面体ごとの偏差・体積のコンプライアンス (1/(μV), 1/(λV)) と γ。</summary>
    public double[] AlphaD = [], AlphaH = [], Gamma = [];
    /// <summary>
    /// 熱膨張 (08 §6、S08-T05): 四面体ごとの静止形状の倍率 s = 1 + α (T − T_初期)。静止形状を s 倍 (体積は s³ 倍) にする:
    /// 弾性の変形勾配は F_e = F / s、静止体積は V s³。空なら膨張なし (すべて 1)。
    /// </summary>
    public double[] RestScale = [];
    public Body[] Bodies = [];

    /// <summary>1 つの変形体: 頂点と四面体の範囲、表面 (頂点番号は X の通し番号)、減衰 (1/s)。</summary>
    public sealed record Body(EntityId Entity, int NodeStart, int NodeCount, int TetStart, int TetCount, int[] Surface, double Damping,
        PhysicalMaterialComponent Material, double Mass);

    public int NodeCount => X.Length;
    public int TetCount => Tets.Length / 4;

    /// <summary>ラメ定数 (ν は 0.49 で頭打ち: 体積の拘束が無限に硬くならないように)。</summary>
    public static (double Mu, double Lambda) Lame(double e, double nu)
    {
        nu = Math.Clamp(nu, -0.99, 0.49);
        return (e / (2 * (1 + nu)), e * nu / ((1 + nu) * (1 - 2 * nu)));
    }

    public static SoftBodies Build(IEnumerable<(EntityId Id, TetMesh Mesh, Transform Pose, PhysicalMaterialComponent Pm, BodyComponent Body)> items)
    {
        var x = new List<Vec3d>(); var v = new List<Vec3d>(); var mass = new List<double>();
        var tets = new List<int>(); var dm = new List<Mat3d>(); var vol = new List<double>();
        var ad = new List<double>(); var ah = new List<double>(); var gm = new List<double>();
        var bodies = new List<Body>();
        foreach (var (id, mesh, pose, pm, body) in items)
        {
            int n0 = x.Count, t0 = tets.Count / 4;
            var (mu, la) = Lame(pm.YoungModulus, pm.PoissonRatio);
            double rho = pm.Mass is double m0 ? m0 / mesh.Volume() : pm.Density;
            foreach (var p in mesh.Nodes)
            {
                var w = pose.Position + pose.Rotation.Rotate(p);
                x.Add(w);
                v.Add(body.Velocity + Vec3d.Cross(body.AngularVelocity, w - pose.Position));
                mass.Add(0);
            }
            double total = 0;
            for (int t = 0; t < mesh.TetCount; t++)
            {
                int a = mesh.Tets[4 * t] + n0, b = mesh.Tets[4 * t + 1] + n0, c = mesh.Tets[4 * t + 2] + n0, d = mesh.Tets[4 * t + 3] + n0;
                tets.AddRange([a, b, c, d]);
                var e1 = x[b] - x[a]; var e2 = x[c] - x[a]; var e3 = x[d] - x[a];
                var dmat = new Mat3d(e1.X, e2.X, e3.X, e1.Y, e2.Y, e3.Y, e1.Z, e2.Z, e3.Z);
                double vt = dmat.Determinant / 6;
                dm.Add(dmat.Inverse()); vol.Add(vt);
                double lh = la + mu;
                ad.Add(1 / (mu * vt)); ah.Add(1 / (lh * vt)); gm.Add(1 + mu / lh);
                double mq = rho * vt / 4;
                mass[a] += mq; mass[b] += mq; mass[c] += mq; mass[d] += mq;
                total += 4 * mq;
            }
            bodies.Add(new Body(id, n0, mesh.Nodes.Length, t0, mesh.TetCount, [.. mesh.Surface.Select(i => i + n0)], body.Damping, pm, total));
        }
        return new SoftBodies
        {
            X = [.. x], V = [.. v], Rest = [.. x], InvMass = [.. mass.Select(m => m > 0 ? 1 / m : 0)], Tets = [.. tets], DmInv = [.. dm], RestVolume = [.. vol],
            AlphaD = [.. ad], AlphaH = [.. ah], Gamma = [.. gm], Bodies = [.. bodies],
        };
    }

    public SoftBodies Clone() => new()
    {
        X = [.. X], V = [.. V], Rest = Rest, InvMass = InvMass, Tets = Tets, DmInv = DmInv, RestVolume = RestVolume,
        AlphaD = AlphaD, AlphaH = AlphaH, Gamma = Gamma, Bodies = Bodies, RestScale = [.. RestScale],
    };

    private double Scale(int t) => RestScale.Length == 0 ? 1 : RestScale[t];

    /// <summary>変形勾配 F = Ds Dm⁻¹。</summary>
    public Mat3d F(int t)
    {
        int a = Tets[4 * t], b = Tets[4 * t + 1], c = Tets[4 * t + 2], d = Tets[4 * t + 3];
        var e1 = X[b] - X[a]; var e2 = X[c] - X[a]; var e3 = X[d] - X[a];
        var f = new Mat3d(e1.X, e2.X, e3.X, e1.Y, e2.Y, e3.Y, e1.Z, e2.Z, e3.Z) * DmInv[t];
        double s = Scale(t);
        return s == 1 ? f : f * (1 / s);
    }

    /// <summary>弾性エネルギー (Neo-Hookean の XPBD 形: μ/2 (‖F‖² − 3) + λ/2 (det F − γ)² − 定数)。監視に使う。</summary>
    public double ElasticEnergy()
    {
        double e = 0;
        for (int t = 0; t < TetCount; t++)
        {
            var f = F(t);
            double fro2 = f.M00 * f.M00 + f.M01 * f.M01 + f.M02 * f.M02 + f.M10 * f.M10 + f.M11 * f.M11 + f.M12 * f.M12 + f.M20 * f.M20 + f.M21 * f.M21 + f.M22 * f.M22;
            double mu = 1 / (AlphaD[t] * RestVolume[t]);
            double h = f.Determinant - Gamma[t];
            double la = 1 / (AlphaH[t] * RestVolume[t]);
            double h0 = 1 - Gamma[t];
            double sc = Scale(t);
            e += RestVolume[t] * sc * sc * sc * (0.5 * mu * (fro2 - 3) + 0.5 * la * (h * h - h0 * h0));
        }
        return e;
    }

    /// <summary>
    /// 四面体のフォン・ミーゼス応力 (Pa)。エネルギー Ψ = μ/2 (tr FᵀF − 3) + λ'/2 (J − γ)² のコーシー応力は
    /// σ = (μ/J) F Fᵀ + λ'(J − γ) I。体積の項は等方なので、偏差は s = (μ/J) dev(F Fᵀ)、σ_vM = √(3/2 s:s)。静止形状で 0。
    /// </summary>
    public double VonMises(int t)
    {
        var f = F(t);
        double j = f.Determinant;
        if (!(j > 1e-12)) return 0;
        var b = f * f.Transpose;
        double tr3 = (b.M00 + b.M11 + b.M22) / 3;
        double mu = 1 / (AlphaD[t] * RestVolume[t]);
        double s00 = b.M00 - tr3, s11 = b.M11 - tr3, s22 = b.M22 - tr3;
        double ss = s00 * s00 + s11 * s11 + s22 * s22 + 2 * (b.M01 * b.M01 + b.M02 * b.M02 + b.M12 * b.M12);
        return mu / j * Math.Sqrt(1.5 * ss);
    }

    /// <summary>頂点ごとのフォン・ミーゼス応力 (その頂点を含む四面体の体積で重み付けした平均)。</summary>
    public double[] NodeVonMises()
    {
        var sum = new double[NodeCount]; var w = new double[NodeCount];
        for (int t = 0; t < TetCount; t++)
        {
            double v = VonMises(t), vol = RestVolume[t];
            for (int k = 0; k < 4; k++) { int n = Tets[4 * t + k]; sum[n] += v * vol; w[n] += vol; }
        }
        for (int i = 0; i < sum.Length; i++) sum[i] = w[i] > 0 ? sum[i] / w[i] : 0;
        return sum;
    }

    /// <summary>
    /// 1 サブステップの刻みの上限: 縦波 (√((λ+2μ)/ρ)) が四面体の最短の辺の 1/4 を渡る時間。
    /// XPBD を 1 回の反復で使うとき、これより長いと拘束が射影のように硬く振る舞い、剛性が刻みに依存してしまう (V05-7)。
    /// </summary>
    public double MaxSubstep()
    {
        double hmax = double.PositiveInfinity;
        foreach (var body in Bodies)
        {
            var (mu, la) = Lame(body.Material.YoungModulus, body.Material.PoissonRatio);
            double rho = body.Mass / Enumerable.Range(body.TetStart, body.TetCount).Sum(t => RestVolume[t]);
            double cs = Math.Sqrt((la + 2 * mu) / rho);
            double edge = double.PositiveInfinity;
            for (int t = body.TetStart; t < body.TetStart + body.TetCount; t++)
                for (int i = 0; i < 4; i++)
                    for (int j = i + 1; j < 4; j++)
                        edge = Math.Min(edge, (X[Tets[4 * t + i]] - X[Tets[4 * t + j]]).Length);
            if (cs > 0 && double.IsFinite(edge)) hmax = Math.Min(hmax, 0.25 * edge / cs);
        }
        return hmax;
    }

    /// <summary>四面体の弾性拘束を 1 回ずつ解く (サブステップ幅 h)。</summary>
    public void SolveElastic(double h)
    {
        double ih2 = 1 / (h * h);
        for (int t = 0; t < TetCount; t++)
        {
            double s = Scale(t), s3 = s * s * s;
            Solve(t, AlphaD[t] * ih2 / s3, AlphaH[t] * ih2 / s3);
        }
    }

    /// <summary>偏差と体積の拘束を 2×2 の連立で同時に解く。</summary>
    private void Solve(int t, double alphaD, double alphaH)
    {
        var f = F(t);
        double cd = Math.Sqrt(f.M00 * f.M00 + f.M01 * f.M01 + f.M02 * f.M02 + f.M10 * f.M10 + f.M11 * f.M11 + f.M12 * f.M12 + f.M20 * f.M20 + f.M21 * f.M21 + f.M22 * f.M22);
        if (cd < 1e-12) return;
        var f1 = new Vec3d(f.M00, f.M10, f.M20); var f2 = new Vec3d(f.M01, f.M11, f.M21); var f3 = new Vec3d(f.M02, f.M12, f.M22);
        var c1 = Vec3d.Cross(f2, f3); var c2 = Vec3d.Cross(f3, f1); var c3 = Vec3d.Cross(f1, f2);
        var dD = f * (1 / cd);
        var dH = new Mat3d(c1.X, c2.X, c3.X, c1.Y, c2.Y, c3.Y, c1.Z, c2.Z, c3.Z);
        double ch = f.Determinant - Gamma[t];
        var dmT = Scale(t) == 1 ? DmInv[t].Transpose : DmInv[t].Transpose * (1 / Scale(t));
        var gD = dD * dmT; var gH = dH * dmT;
        Span<Vec3d> d = stackalloc Vec3d[4];
        Span<Vec3d> hh = stackalloc Vec3d[4];
        d[1] = new(gD.M00, gD.M10, gD.M20); d[2] = new(gD.M01, gD.M11, gD.M21); d[3] = new(gD.M02, gD.M12, gD.M22); d[0] = -(d[1] + d[2] + d[3]);
        hh[1] = new(gH.M00, gH.M10, gH.M20); hh[2] = new(gH.M01, gH.M11, gH.M21); hh[3] = new(gH.M02, gH.M12, gH.M22); hh[0] = -(hh[1] + hh[2] + hh[3]);
        Span<int> idx = [Tets[4 * t], Tets[4 * t + 1], Tets[4 * t + 2], Tets[4 * t + 3]];
        double a11 = alphaD, a22 = alphaH, a12 = 0;
        for (int k = 0; k < 4; k++)
        {
            double w = InvMass[idx[k]];
            a11 += w * d[k].LengthSquared; a22 += w * hh[k].LengthSquared; a12 += w * Vec3d.Dot(d[k], hh[k]);
        }
        double det = a11 * a22 - a12 * a12;
        if (!(det > 0)) return;
        double lD = (-cd * a22 + ch * a12) / det;
        double lH = (-ch * a11 + cd * a12) / det;
        for (int k = 0; k < 4; k++)
        {
            double w = InvMass[idx[k]];
            if (w > 0) X[idx[k]] += (d[k] * lD + hh[k] * lH) * w;
        }
    }
}
