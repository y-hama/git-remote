using Env3D.Core.Mathematics;
using Env3D.Physics.Classical.Orbits;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 物体どうしの万有引力 (設計 06 §1.1)。剛体 (重心の質点)・変形体の頂点・質量のある固定物 (動かない重力源) を質点として集め、
/// 1 万個までは直接総和、それより多ければ Barnes-Hut で求める (GPU があれば木の辿りを GPU で行う)。一様重力 (シーン設定の g) は含まない。
/// </summary>
public static class Gravitation
{
    public const int DirectLimit = 10000;
    /// <summary>直接総和を GPU で行う最小の質点数 (S13-T04)。これより少なければ転送の手間のほうが大きいので CPU で行う。</summary>
    public const int GpuDirectMin = 2048;

    private static IAccelerationField Field(BodiesState b, int count)
    {
        double eps = b.Clouds.Softening;   // 粒子群があれば軟化長 (なければ 0 = 厳密な 1/r²)
        if (count <= DirectLimit)
        {
            // GPU があれば、ある程度多い直接総和は GPU で (和の順は CPU と同じ。GPU がない開発環境では CPU のまま)
            if (count >= GpuDirectMin && b.GravityAccelerator is { } dacc)
            {
                if (b.GpuDirect is null || b.GpuDirect.G != b.GravitationalConstant || b.GpuDirect.Softening != eps)
                {
                    b.GpuDirect?.Dispose();
                    b.GpuDirect = new GpuDirectGravity(dacc, b.GravitationalConstant, eps);
                }
                return b.GpuDirect;
            }
            return new DirectGravity(b.GravitationalConstant, eps);
        }
        if (b.GravityAccelerator is { } acc)
        {
            if (b.GpuGravity is null || b.GpuGravity.G != b.GravitationalConstant || b.GpuGravity.Softening != eps)
            {
                b.GpuGravity?.Dispose();
                b.GpuGravity = new GpuBarnesHut(acc, b.GravitationalConstant, softening: eps);
            }
            return b.GpuGravity;
        }
        return new BarnesHut(b.GravitationalConstant, softening: eps);
    }

    private static Particles Collect(BodiesState b)
    {
        int n = b.Count, sn = b.Soft.NodeCount, cn = b.Clouds.Count, st = b.StaticMass.Length;
        var x = new Vec3d[n + sn + cn + st]; var m = new double[n + sn + cn + st];
        for (int i = 0; i < n; i++) { x[i] = b.Position[i]; m[i] = b.Mass[i]; }
        for (int i = 0; i < sn; i++) { x[n + i] = b.Soft.X[i]; m[n + i] = b.Soft.InvMass[i] > 0 ? 1 / b.Soft.InvMass[i] : 0; }
        Array.Copy(b.Clouds.X, 0, x, n + sn, cn); Array.Copy(b.Clouds.M, 0, m, n + sn, cn);
        for (int i = 0; i < st; i++) { x[n + sn + cn + i] = b.StaticCom[i]; m[n + sn + cn + i] = b.StaticMass[i]; }
        return new Particles(x, new Vec3d[x.Length], m);
    }

    /// <summary>剛体・変形体の頂点が受ける万有引力の加速度 (万有引力が無効なら 0)。</summary>
    public static void Accelerations(BodiesState b, Vec3d[] rigid, Vec3d[] soft) => Accelerations(b, rigid, soft, new Vec3d[b.Clouds.Count]);

    /// <summary>剛体・変形体の頂点・粒子群の質点が受ける万有引力の加速度 (万有引力が無効なら 0)。</summary>
    public static void Accelerations(BodiesState b, Vec3d[] rigid, Vec3d[] soft, Vec3d[] cloud)
    {
        Array.Clear(rigid); Array.Clear(soft); Array.Clear(cloud);
        if (!b.MutualGravity) return;
        var p = Collect(b);
        var a = Cached(b, p);
        if (a is null)
        {
            a = new Vec3d[p.Count];
            Field(b, p.Count).Accelerations(p, a);
            b.GravityCache = (p.X, p.M, a, b.GravitationalConstant, b.Clouds.Softening);
        }
        Array.Copy(a, 0, rigid, 0, b.Count);
        Array.Copy(a, b.Count, soft, 0, b.Soft.NodeCount);
        Array.Copy(a, b.Count + b.Soft.NodeCount, cloud, 0, b.Clouds.Count);
    }

    /// <summary>
    /// 直前に求めた加速度が使えるなら返す (S13-T04)。質点の位置・質量がビット単位で同じときだけ使う。
    /// 保存系の速度ベルレでは、ステップの終わりに求めた値が次のステップの初めの値とちょうど同じになるため、計算を 1 回省ける。
    /// </summary>
    private static Vec3d[]? Cached(BodiesState b, Particles p)
    {
        if (b.GravityCache is not { } c || c.G != b.GravitationalConstant || c.Softening != b.Clouds.Softening) return null;
        if (c.X.Length != p.Count) return null;
        if (!System.Runtime.InteropServices.MemoryMarshal.AsBytes(c.X.AsSpan()).SequenceEqual(System.Runtime.InteropServices.MemoryMarshal.AsBytes(p.X.AsSpan()))) return null;
        if (!System.Runtime.InteropServices.MemoryMarshal.AsBytes(c.M.AsSpan()).SequenceEqual(System.Runtime.InteropServices.MemoryMarshal.AsBytes(p.M.AsSpan()))) return null;
        return c.A;
    }

    /// <summary>万有引力の位置エネルギー (固定物どうしの組は定数なので除く)。</summary>
    public static double Potential(BodiesState b)
    {
        if (!b.MutualGravity) return 0;
        var p = Collect(b);
        double u = Field(b, p.Count).Potential(p);
        // 固定物どうしの組 (動かないので定数) を引く
        int s0 = b.Count + b.Soft.NodeCount + b.Clouds.Count;
        for (int i = s0; i < p.Count; i++)
            for (int j = i + 1; j < p.Count; j++)
                u += b.GravitationalConstant * p.M[i] * p.M[j] / (p.X[i] - p.X[j]).Length;
        return u;
    }
}
