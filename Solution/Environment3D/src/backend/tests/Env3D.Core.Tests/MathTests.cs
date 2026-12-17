using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Units;

namespace Env3D.Core.Tests;

public class MathTests
{
    private static void Near(double expected, double actual, double tol = 1e-12) => Assert.InRange(actual, expected - tol, expected + tol);
    private static void Near(Vec3d e, Vec3d a, double tol = 1e-12) { Near(e.X, a.X, tol); Near(e.Y, a.Y, tol); Near(e.Z, a.Z, tol); }

    [Fact]
    public void Vec3d_Basics()
    {
        var a = new Vec3d(1, 2, 3); var b = new Vec3d(4, 5, 6);
        Assert.Equal(32, Vec3d.Dot(a, b));
        Assert.Equal(new Vec3d(-3, 6, -3), Vec3d.Cross(a, b));
        Near(1, new Vec3d(3, 4, 12).Normalized().Length);
        Assert.Equal(Vec3d.UnitZ, Vec3d.Cross(Vec3d.UnitX, Vec3d.UnitY)); // 右手系
    }

    [Fact]
    public void Quaternion_RotateMatchesMatrix()
    {
        var q = Quatd.FromAxisAngle(new Vec3d(1, 2, 3), 0.7);
        var v = new Vec3d(-2, 0.5, 4);
        Near(q.Rotate(v), q.ToMatrix() * v);
        Near(Vec3d.UnitY, Quatd.FromAxisAngle(Vec3d.UnitZ, Math.PI / 2).Rotate(Vec3d.UnitX));
        Near(v, (q.Conjugate * q).Rotate(v));
    }

    [Fact]
    public void Quaternion_IntegrateConstantOmega()
    {
        var omega = new Vec3d(0, 0, 2.0);
        var q = Quatd.Identity;
        for (int i = 0; i < 1000; i++) q = q.Integrate(omega, 1e-3);
        Near(Quatd.FromAxisAngle(Vec3d.UnitZ, 2.0).Rotate(Vec3d.UnitX), q.Rotate(Vec3d.UnitX), 1e-12);
    }

    [Fact]
    public void Mat3d_Inverse()
    {
        var m = new Mat3d(2, 1, 0, 1, 3, 1, 0, 1, 4);
        var p = m * m.Inverse();
        Near(1, p.M00); Near(0, p.M01); Near(1, p.M11); Near(0, p.M21); Near(1, p.M22);
    }

    [Fact]
    public void Mat4d_MinkowskiNorm()
    {
        var u = new Vec4d(2, 1, 1, 1);
        Assert.Equal(-1, Mat4d.Minkowski().Contract(u, u));
    }

    [Fact]
    public void CameraRelative_KeepsPrecisionFarFromOrigin()
    {
        var cam = new Vec3d(1e7, 0, 0);
        var p = new Vec3d(1e7 + 0.001, 0, 0);
        Assert.Equal(0.001f, Vec3f.CameraRelative(p, cam).X, 6);
    }

    [Fact]
    public void Aabb_Union()
    {
        var a = Aabb.Empty.Union(new Vec3d(1, 2, 3)).Union(new Vec3d(-1, 0, 5));
        Assert.Equal(new Vec3d(-1, 0, 3), a.Min); Assert.Equal(new Vec3d(1, 2, 5), a.Max);
        Assert.True(Aabb.Empty.IsEmpty);
    }
}

public class UnitTests
{
    [Fact]
    public void SI_IsIdentity() => Assert.Equal(5.0, UnitSystem.SI.ToSI(5.0, Dimension.Energy));

    [Fact]
    public void Geometric_GAndCAreOne()
    {
        var u = UnitSystem.Geometric(Constants.SolarMass);
        Assert.InRange(u.GravitationalConstant, 1 - 1e-12, 1 + 1e-12);
        Assert.InRange(u.SpeedOfLight, 1 - 1e-12, 1 + 1e-12);
        // 太陽質量の GM/c^2 ≈ 1476.6 m
        Assert.InRange(u.LengthScale, 1476.0, 1477.5);
    }

    [Fact]
    public void Conversion_RoundTrip()
    {
        var u = new UnitSystem(UnitSystemKind.SI, 1e3, 60, 5);
        double si = u.ToSI(2.5, Dimension.Force);
        Assert.InRange(u.FromSI(si, Dimension.Force), 2.5 - 1e-14, 2.5 + 1e-14);
        Assert.Equal(2.5 * 1e3 * 5 / (60.0 * 60.0), si, 12);
    }

    [Fact]
    public void EntityIdAllocator_Monotonic()
    {
        var a = new EntityIdAllocator();
        a.Observe(new EntityId(10));
        Assert.Equal(new EntityId(11), a.Allocate());
        Assert.True(new StepIndex(3) < new StepIndex(4));
    }
}
