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

    private static IAccelerationField Field(BodiesState b, int count)
    {
        if (count <= DirectLimit) return new DirectGravity(b.GravitationalConstant);
        if (b.GravityAccelerator is { } acc)
        {
            if (b.GpuGravity is null || b.GpuGravity.G != b.GravitationalConstant)
            {
                b.GpuGravity?.Dispose();
                b.GpuGravity = new GpuBarnesHut(acc, b.GravitationalConstant);
            }
            return b.GpuGravity;
        }
        return new BarnesHut(b.GravitationalConstant);
    }

    private static Particles Collect(BodiesState b)
    {
        int n = b.Count, sn = b.Soft.NodeCount, st = b.StaticMass.Length;
        var x = new Vec3d[n + sn + st]; var m = new double[n + sn + st];
        for (int i = 0; i < n; i++) { x[i] = b.Position[i]; m[i] = b.Mass[i]; }
        for (int i = 0; i < sn; i++) { x[n + i] = b.Soft.X[i]; m[n + i] = b.Soft.InvMass[i] > 0 ? 1 / b.Soft.InvMass[i] : 0; }
        for (int i = 0; i < st; i++) { x[n + sn + i] = b.StaticCom[i]; m[n + sn + i] = b.StaticMass[i]; }
        return new Particles(x, new Vec3d[x.Length], m);
    }

    /// <summary>剛体・変形体の頂点が受ける万有引力の加速度 (万有引力が無効なら 0)。</summary>
    public static void Accelerations(BodiesState b, Vec3d[] rigid, Vec3d[] soft)
    {
        Array.Clear(rigid); Array.Clear(soft);
        if (!b.MutualGravity) return;
        var p = Collect(b);
        var a = new Vec3d[p.Count];
        Field(b, p.Count).Accelerations(p, a);
        Array.Copy(a, 0, rigid, 0, b.Count);
        Array.Copy(a, b.Count, soft, 0, b.Soft.NodeCount);
    }

    /// <summary>万有引力の位置エネルギー (固定物どうしの組は定数なので除く)。</summary>
    public static double Potential(BodiesState b)
    {
        if (!b.MutualGravity) return 0;
        var p = Collect(b);
        double u = Field(b, p.Count).Potential(p);
        // 固定物どうしの組 (動かないので定数) を引く
        int s0 = b.Count + b.Soft.NodeCount;
        for (int i = s0; i < p.Count; i++)
            for (int j = i + 1; j < p.Count; j++)
                u += b.GravitationalConstant * p.M[i] * p.M[j] / (p.X[i] - p.X[j]).Length;
        return u;
    }
}
