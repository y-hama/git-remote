using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Geometry.Mesh;
using Env3D.Geometry.Shapes;

namespace Env3D.Validation.Tests.Geometry;

/// <summary>
/// V03-1: 各形状について、解析的に分かる光線との交点・法線と一致 (相対誤差 1e-12、倍精度)。
/// 方法: 表面上の点 p と外向き法線 n を選び、n と鈍角をなす向き d で、p から距離 t0 だけ手前の点から光線を飛ばす。
/// 凸な形状では、始点は p の接平面の外側にあるので、最初の交点は必ず p (t = t0) になる。
/// 許容誤差: t は相対 1e-12。ただし座標そのものが 機械イプシロン × |座標| の丸めを含むので、
/// 相対誤差の分母は max(t0, |始点|, |p|) とする (大きな球の表面近くから撃つ場合など)。法線は交点の位置から求めるので、始点が遠い (|o| ≫ 形状の大きさ) ほど
/// 交点の絶対誤差 (≈ 機械イプシロン × |o|) が効く。そのため法線は 1e-12 × max(1, |o| / 形状の大きさ) とする。
/// </summary>
public class ShapeIntersectionTests
{
    private const double Tol = 1e-12;
    private readonly Random _rng = new(20261216);

    private double U(double a, double b) => a + (b - a) * _rng.NextDouble();

    private Vec3d RandomUnit()
    {
        while (true)
        {
            var v = new Vec3d(U(-1, 1), U(-1, 1), U(-1, 1));
            double l = v.Length;
            if (l > 0.1 && l <= 1) return v / l;
        }
    }

    /// <summary>n と鈍角 (cos ≤ -0.05) の向き。接線方向すれすれは数値的に悪条件なので除く。</summary>
    private Vec3d IncomingDirection(Vec3d n)
    {
        while (true)
        {
            var d = RandomUnit();
            if (Vec3d.Dot(d, n) < -0.05) return d * U(0.5, 3);   // 正規化していない向きも試す
        }
    }

    private void Check(IShape shape, Vec3d p, Vec3d n, int trials = 1)
    {
        var lb = shape.LocalBounds;
        double size = double.IsFinite(lb.Size.X) ? Math.Max(lb.Size.X, Math.Max(lb.Size.Y, lb.Size.Z)) / 2 : 1;
        for (int k = 0; k < trials; k++)
        {
            var d = IncomingDirection(n);
            double t0 = U(0.01, 100);
            var ray = new Ray(p - d * t0, d);
            Assert.True(shape.Intersect(ray, 1e-9, double.PositiveInfinity, out var hit), $"{shape.Kind}: 当たらない p={p}");
            double tScale = Math.Max(t0, Math.Max(ray.Origin.Length, p.Length));
            Assert.True(Math.Abs(hit.T - t0) <= Tol * tScale, $"{shape.Kind}: t={hit.T:R} 期待 {t0:R} (相対 {Math.Abs(hit.T - t0) / t0:E2})");
            double nTol = Tol * Math.Max(1, ray.Origin.Length / size);
            Assert.True((hit.Normal - n).Length <= nTol, $"{shape.Kind}: 法線 {hit.Normal} 期待 {n} (差 {(hit.Normal - n).Length:E2}, 許容 {nTol:E2})");
        }
    }

    [Fact]
    public void Sphere()
    {
        foreach (var r in new[] { 1e-3, 0.5, 7.0, 1e4 })
        {
            var s = new SphereShape(r);
            for (int i = 0; i < 300; i++) { var n = RandomUnit(); Check(s, n * r, n); }
        }
    }

    [Fact]
    public void Box()
    {
        var h = new Vec3d(0.3, 1.2, 2.5);
        var s = new BoxShape(h);
        for (int i = 0; i < 600; i++)
        {
            int axis = _rng.Next(3); double sign = _rng.Next(2) == 0 ? -1 : 1;
            // 面の内側 (辺から 2% 以上離す)
            var p = new Vec3d(U(-0.98, 0.98) * h.X, U(-0.98, 0.98) * h.Y, U(-0.98, 0.98) * h.Z);
            p = axis switch { 0 => p with { X = sign * h.X }, 1 => p with { Y = sign * h.Y }, _ => p with { Z = sign * h.Z } };
            var n = axis switch { 0 => new Vec3d(sign, 0, 0), 1 => new Vec3d(0, sign, 0), _ => new Vec3d(0, 0, sign) };
            Check(s, p, n);
        }
    }

    [Fact]
    public void Cylinder()
    {
        double r = 0.7, hh = 1.3;
        var s = new CylinderShape(r, hh);
        for (int i = 0; i < 600; i++)
        {
            if (_rng.Next(2) == 0)
            {
                double a = U(0, 2 * Math.PI);
                var n = new Vec3d(Math.Cos(a), 0, Math.Sin(a));
                Check(s, n * r + new Vec3d(0, U(-0.98, 0.98) * hh, 0), n);
            }
            else
            {
                double sign = _rng.Next(2) == 0 ? -1 : 1, a = U(0, 2 * Math.PI), rr = r * Math.Sqrt(U(0, 0.96));
                Check(s, new Vec3d(rr * Math.Cos(a), sign * hh, rr * Math.Sin(a)), new Vec3d(0, sign, 0));
            }
        }
    }

    [Fact]
    public void Capsule()
    {
        double r = 0.4, hh = 0.9;
        var s = new CapsuleShape(r, hh);
        for (int i = 0; i < 600; i++)
        {
            if (_rng.Next(2) == 0)
            {
                double a = U(0, 2 * Math.PI);
                var n = new Vec3d(Math.Cos(a), 0, Math.Sin(a));
                Check(s, n * r + new Vec3d(0, U(-0.98, 0.98) * hh, 0), n);
            }
            else
            {
                double sign = _rng.Next(2) == 0 ? -1 : 1;
                var n = RandomUnit();
                if (n.Y * sign < 0.02) n = n with { Y = -n.Y };
                if (n.Y * sign < 0.02) continue;
                Check(s, new Vec3d(0, sign * hh, 0) + n * r, n);
            }
        }
    }

    [Fact]
    public void Plane()
    {
        var s = new PlaneShape();
        for (int i = 0; i < 200; i++)
        {
            var p = new Vec3d(U(-1e6, 1e6), 0, U(-1e6, 1e6));
            Check(s, p, new Vec3d(0, 1, 0));
        }
        // 裏から当たっても法線は +Y、平行な光線は当たらない
        Assert.True(s.Intersect(new Ray(new Vec3d(0, -2, 0), new Vec3d(0, 1, 0)), 0, 10, out var h));
        Assert.Equal(2, h.T);
        Assert.Equal(new Vec3d(0, 1, 0), h.Normal);
        Assert.False(s.Intersect(new Ray(new Vec3d(0, 1, 0), new Vec3d(1, 0, 0)), 0, 10, out _));
    }

    [Fact]
    public void Mesh_CubeMatchesBox()
    {
        var mesh = MeshAsset.ParseObj(new StringReader(CubeObj));
        var m = new TriangleMeshShape(mesh);
        var b = new BoxShape(new Vec3d(1, 1, 1));
        for (int i = 0; i < 300; i++)
        {
            var o = RandomUnit() * U(3, 10);
            var target = new Vec3d(U(-0.9, 0.9), U(-0.9, 0.9), U(-0.9, 0.9));
            var ray = new Ray(o, target - o);
            Assert.True(b.Intersect(ray, 1e-9, double.PositiveInfinity, out var hb));
            Assert.True(m.Intersect(ray, 1e-9, double.PositiveInfinity, out var hm));
            Assert.True(Math.Abs(hb.T - hm.T) <= Tol * hb.T);
            Assert.True((hb.Normal - hm.Normal).Length <= 1e-12);
        }
    }

    [Fact]
    public void MissesAndRange()
    {
        var s = new SphereShape(1);
        Assert.False(s.Intersect(new Ray(new Vec3d(0, 2, -5), new Vec3d(0, 0, 1)), 0, 100, out _));
        Assert.False(s.Intersect(new Ray(new Vec3d(0, 0, -5), new Vec3d(0, 0, 1)), 0, 3.9, out _));   // tMax より遠い
        Assert.True(s.Intersect(new Ray(new Vec3d(0, 0, 0), new Vec3d(0, 0, 1)), 0, 100, out var inside));  // 内側から
        Assert.Equal(1, inside.T, 15);
        Assert.False(new BoxShape(new Vec3d(1, 1, 1)).Intersect(new Ray(new Vec3d(2, 0, -5), new Vec3d(0, 0, 1)), 0, 100, out _));
    }

    [Fact]
    public void Instance_TransformAndScale()
    {
        // 回転・平行移動・不均一拡大した箱 = 拡大を焼き込んだ箱を回転・平行移動したもの
        var q = Quatd.FromAxisAngle(new Vec3d(1, 2, 3).Normalized(), 0.8);
        var pos = new Vec3d(10, -3, 2);
        var scaled = new ShapeInstance(new EntityId(1), new BoxShape(new Vec3d(1, 1, 1)), new Transform(pos, q, new Vec3d(0.5, 2, 3)));
        var baked = new ShapeInstance(new EntityId(2), new BoxShape(new Vec3d(0.5, 2, 3)), new Transform(pos, q, new Vec3d(1, 1, 1)));
        for (int i = 0; i < 300; i++)
        {
            var o = pos + RandomUnit() * U(8, 20);
            var target = pos + RandomUnit() * U(0, 0.4);
            var ray = new Ray(o, target - o);
            Assert.True(scaled.Intersect(ray, 1e-9, double.PositiveInfinity, out var a));
            Assert.True(baked.Intersect(ray, 1e-9, double.PositiveInfinity, out var b));
            Assert.True(Math.Abs(a.T - b.T) <= 1e-12 * b.T);
            Assert.True((a.Normal - b.Normal).Length <= 1e-12);
        }
    }

    [Fact]
    public void RayQuery_ClosestAndTieBreak()
    {
        var far = new ShapeInstance(new EntityId(1), new SphereShape(1), new Transform(new Vec3d(0, 0, -10), Quatd.Identity, new Vec3d(1, 1, 1)));
        var near = new ShapeInstance(new EntityId(5), new SphereShape(1), new Transform(new Vec3d(0, 0, -5), Quatd.Identity, new Vec3d(1, 1, 1)));
        var twin = new ShapeInstance(new EntityId(3), new SphereShape(1), new Transform(new Vec3d(0, 0, -5), Quatd.Identity, new Vec3d(1, 1, 1)));
        var r = RayQuery.Closest([far, near, twin], new Ray(Vec3d.Zero, new Vec3d(0, 0, -1)));
        Assert.NotNull(r);
        Assert.Equal(3, r!.Value.Instance.Entity.Value);   // 同じ距離なら ID の小さい方
        Assert.Equal(4, r.Value.Hit.T, 12);
        Assert.Null(RayQuery.Closest([far], new Ray(Vec3d.Zero, new Vec3d(0, 1, 0))));
    }

    internal const string CubeObj = """
        # 1 辺 2 の立方体 (四角形の面、法線・UV 付きの書式も混ぜる)
        v -1 -1 -1
        v  1 -1 -1
        v  1  1 -1
        v -1  1 -1
        v -1 -1  1
        v  1 -1  1
        v  1  1  1
        v -1  1  1
        vn 0 0 1
        vt 0 0
        f 5/1/1 6/1/1 7/1/1 8/1/1
        f 2 1 4 3
        f 1 5 8 4
        f 6 2 3 7
        f 8//1 7//1 3//1 4//1
        f -8 -7 -3 -4
        """;
}
