using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;
using Env3D.Physics.Deformable.Bodies;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S05-T01: 形状ごとの質量・慣性が解析値 (と数値積分) に一致する。</summary>
public sealed class MassInertiaTests
{
    private static ShapeComponent Shape(string kind, double r = 0.5, double hh = 0.75, Vec3d? he = null) =>
        new() { Kind = kind, Radius = r, HalfHeight = hh, HalfExtents = he ?? new Vec3d(0.4, 0.6, 0.9) };

    private static bool Inside(ShapeComponent s, Vec3d p) => s.Kind switch
    {
        "sphere" => p.Length <= s.Radius,
        "box" => Math.Abs(p.X) <= s.HalfExtents.X && Math.Abs(p.Y) <= s.HalfExtents.Y && Math.Abs(p.Z) <= s.HalfExtents.Z,
        "cylinder" => Math.Abs(p.Y) <= s.HalfHeight && p.X * p.X + p.Z * p.Z <= s.Radius * s.Radius,
        "capsule" => (p - new Vec3d(0, Math.Clamp(p.Y, -s.HalfHeight, s.HalfHeight), 0)).Length <= s.Radius,
        _ => false,
    };

    /// <summary>格子の中点で数値積分した (質量, 慣性の対角)。</summary>
    private static (double M, Vec3d I) Numeric(ShapeComponent s, int n = 160)
    {
        double ext = Math.Max(s.Radius + s.HalfHeight, Math.Max(s.HalfExtents.X, Math.Max(s.HalfExtents.Y, s.HalfExtents.Z))) * 1.01;
        double h = 2 * ext / n, dv = h * h * h, m = 0, ix = 0, iy = 0, iz = 0;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
                for (int k = 0; k < n; k++)
                {
                    var p = new Vec3d(-ext + (i + 0.5) * h, -ext + (j + 0.5) * h, -ext + (k + 0.5) * h);
                    if (!Inside(s, p)) continue;
                    m += dv;
                    ix += dv * (p.Y * p.Y + p.Z * p.Z); iy += dv * (p.X * p.X + p.Z * p.Z); iz += dv * (p.X * p.X + p.Y * p.Y);
                }
        return (m, new Vec3d(ix, iy, iz));
    }

    [Theory]
    [InlineData("sphere")]
    [InlineData("box")]
    [InlineData("cylinder")]
    [InlineData("capsule")]
    public void SolidInertia_MatchesNumericIntegration(string kind)
    {
        var s = Shape(kind);
        var pm = new PhysicalMaterialComponent { Density = 2.5 };
        var (m, i) = Numeric(s);
        Assert.Equal(m * 2.5, MassProperties.Mass(s, pm), 2e-2 * m * 2.5);
        var a = MassProperties.Inertia(s, pm);
        Assert.Equal(i.X * 2.5, a.X, 3e-2 * i.X * 2.5);
        Assert.Equal(i.Y * 2.5, a.Y, 3e-2 * i.Y * 2.5);
        Assert.Equal(i.Z * 2.5, a.Z, 3e-2 * i.Z * 2.5);
    }

    [Fact]
    public void ClosedForms_ForSphere_ShellAndSurface()
    {
        double R = 0.5, t = 0.1, r = R - t;
        var solid = Shape("sphere", R);
        var pm = new PhysicalMaterialComponent { Mass = 3 };
        Assert.Equal(0.4 * 3 * R * R, MassProperties.Inertia(solid, pm).X, 1e-12);
        var shell = Shape("sphere", R); shell.Interior = "shell"; shell.ShellThickness = t;
        double expect = 0.4 * 3 * (Math.Pow(R, 5) - Math.Pow(r, 5)) / (Math.Pow(R, 3) - Math.Pow(r, 3));
        Assert.Equal(expect, MassProperties.Inertia(shell, pm).Y, 1e-12);
        var surf = Shape("sphere", R); surf.Interior = "surface";
        Assert.Equal(2.0 / 3 * 3 * R * R, MassProperties.Inertia(surf, pm).Z, 1e-12);
        // 箱の面だけ (6 枚の板): 解析値と外挿の差分が一致
        var box = Shape("box", he: new Vec3d(0.5, 0.5, 0.5)); box.Interior = "surface";
        double side = 1, plate = 3.0 / 6;   // 1 枚の質量
        // 軸に垂直な 2 枚: m(a²+a²)/12、平行な 4 枚: m a²/12 + m (a/2)²
        double ix = 2 * plate * (2 * side * side) / 12 + 4 * (plate * side * side / 12 + plate * 0.25);
        Assert.Equal(ix, MassProperties.Inertia(box, pm).X, 1e-6);
    }

    private static MeshAsset Cube(double a, Vec3d offset)
    {
        var v = new List<Vec3d>();
        for (int i = 0; i < 8; i++) v.Add(new Vec3d((i & 1) == 0 ? -a : a, (i & 2) == 0 ? -a : a, (i & 4) == 0 ? -a : a) + offset);
        int[] idx =
        [
            0, 2, 1, 1, 2, 3,  4, 5, 6, 5, 7, 6,   // -z, +z
            0, 1, 4, 1, 5, 4,  2, 6, 3, 3, 6, 7,   // -y, +y
            0, 4, 2, 2, 4, 6,  1, 3, 5, 3, 7, 5,   // -x, +x
        ];
        return new MeshAsset([.. v], idx);
    }

    [Fact]
    public void MeshInertia_MatchesBox_AndFindsCentroidAndAxes()
    {
        var mm = MeshMass.Compute(Cube(0.5, new Vec3d(1, 2, 3)));
        Assert.Equal(1.0, mm.Volume, 1e-12);
        Assert.True((mm.Centroid - new Vec3d(1, 2, 3)).Length < 1e-12);
        Assert.Equal(1.0 / 6, mm.Inertia.M00, 1e-12);
        Assert.Equal(0, mm.Inertia.M01, 1e-12);

        // 細長い箱を回したメッシュ: 主軸の固有値が箱の値になる
        var q = Quatd.FromAxisAngle(new Vec3d(1, 2, 0.5), 0.7);
        var box = Cube(0.5, Vec3d.Zero);
        var stretched = new MeshAsset([.. box.Vertices.Select(v => q.Rotate(new Vec3d(v.X * 0.2, v.Y * 1.0, v.Z * 0.6)))], box.Indices);
        var rm = RigidMass.Of(new ShapeComponent { Kind = "mesh" }, new PhysicalMaterialComponent { Density = 1 }, stretched);
        var exact = MassProperties.UnitSolidInertia(new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.1, 0.5, 0.3) });
        var got = new[] { rm.PrincipalInertia.X, rm.PrincipalInertia.Y, rm.PrincipalInertia.Z }.Order().ToArray();
        var want = new[] { exact.X, exact.Y, exact.Z }.Order().ToArray();
        for (int i = 0; i < 3; i++) Assert.Equal(want[i], got[i], 1e-12);
        // 主軸の向き: R diag(λ) Rᵀ が元の慣性行列に戻る
        var mmS = MeshMass.Compute(stretched);
        var r = Mat3d.FromQuaternion(rm.PrincipalFrame);
        var back = r * Mat3d.Diagonal(rm.PrincipalInertia.X, rm.PrincipalInertia.Y, rm.PrincipalInertia.Z) * r.Transpose;
        Assert.Equal(mmS.Inertia.M01, back.M01, 1e-12);
        Assert.Equal(mmS.Inertia.M12, back.M12, 1e-12);
        Assert.Equal(mmS.Inertia.M00, back.M00, 1e-12);
    }

    [Fact]
    public void Module_CompilesBodiesAndStatics_PosesMatchScene()
    {
        var scene = new SceneDocument();
        var ball = new EntityDocument { Id = new EntityId(1), Name = "球", Transform = new Transform(new Vec3d(0, 2, 0), Quatd.FromAxisAngle(new Vec3d(0, 0, 1), 0.3), new Vec3d(2, 2, 2)) };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.5 });
        ball.SetComponent(BodyComponent.Name, new BodyComponent { Velocity = new Vec3d(1, 0, 0) });
        var ground = new EntityDocument { Id = new EntityId(2), Name = "地面" };
        ground.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box" });
        ground.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true });
        var deco = new EntityDocument { Id = new EntityId(3), Name = "飾り" };
        deco.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box" });
        scene.Entities.AddRange([ball, ground, deco]);

        var st = BodiesState.Build(scene, null);
        Assert.Equal([new EntityId(1)], st.Ids);
        Assert.Single(st.Statics);
        Assert.Equal(1000 * 4.0 / 3 * Math.PI, st.Mass[0], 1e-9);   // 拡大 2 で半径 1
        var (p, q) = st.Pose(0);
        Assert.Equal(new Vec3d(0, 2, 0), p);
        Assert.Equal(0.3, 2 * Math.Acos(q.W), 1e-12);

        // スナップショットの往復
        var w = new MemWriter();
        st.Velocity[0] = new Vec3d(5, 6, 7);
        st.WriteSnapshot(w);
        var st2 = BodiesState.Build(scene, null);
        st2.ReadSnapshot(w);
        Assert.Equal(new Vec3d(5, 6, 7), st2.Velocity[0]);
    }

    private sealed class MemWriter : Env3D.Simulation.Modules.ISnapshotWriter, Env3D.Simulation.Modules.ISnapshotReader
    {
        private readonly Dictionary<string, double[]> _d = [];
        public void Write(string key, ReadOnlySpan<double> values) => _d[key] = values.ToArray();
        public void Write(string key, ReadOnlySpan<long> values) { }
        public double[] ReadDoubles(string key) => _d[key];
        public long[] ReadLongs(string key) => [];
    }
}
