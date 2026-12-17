using Env3D.Core.Mathematics;

namespace Env3D.Physics.Classical.Orbits;

/// <summary>質点の集まり (位置・速度・質量、倍精度、SoA)。A は直前に求めた加速度 (AValid のときだけ正しい)。</summary>
public sealed class Particles
{
    public Vec3d[] X, V, A;
    public double[] M;
    /// <summary>A が今の X での加速度か。X を外から変えたら false にする。</summary>
    public bool AValid;

    public Particles(Vec3d[] x, Vec3d[] v, double[] m)
    {
        if (x.Length != v.Length || x.Length != m.Length) throw new ArgumentException("位置・速度・質量の数が違います");
        X = x; V = v; M = m; A = new Vec3d[x.Length];
    }

    public int Count => X.Length;

    public double KineticEnergy()
    {
        double e = 0;
        for (int i = 0; i < Count; i++) e += 0.5 * M[i] * V[i].LengthSquared;
        return e;
    }

    public Vec3d Momentum()
    {
        var p = Vec3d.Zero;
        for (int i = 0; i < Count; i++) p += M[i] * V[i];
        return p;
    }

    public Vec3d AngularMomentum()
    {
        var l = Vec3d.Zero;
        for (int i = 0; i < Count; i++) l += M[i] * Vec3d.Cross(X[i], V[i]);
        return l;
    }

    public Vec3d CenterOfMass()
    {
        var c = Vec3d.Zero; double mt = 0;
        for (int i = 0; i < Count; i++) { c += M[i] * X[i]; mt += M[i]; }
        return mt > 0 ? c / mt : Vec3d.Zero;
    }
}

/// <summary>位置だけで決まる加速度 (保存力)。Potential は位置エネルギーの合計 (J)。</summary>
public interface IAccelerationField
{
    void Accelerations(Particles p, Vec3d[] a);
    double Potential(Particles p);
}
