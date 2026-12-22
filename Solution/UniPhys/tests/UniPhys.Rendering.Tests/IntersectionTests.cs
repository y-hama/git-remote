using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using ILGPU.Runtime.CPU;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>FP32 の交点を、FP64 の陰関数を細かくたどって求めた参照解と比べる。</summary>
public class IntersectionTests
{
    private const double Minor = 0.3;

    /// <summary>内側で負になる関数。</summary>
    private static double Inside(ShapeKind kind, Vector3D p)
    {
        var r = Math.Sqrt(p.X * p.X + p.Y * p.Y);
        return kind switch
        {
            ShapeKind.Sphere => p.Length - 1,
            ShapeKind.Box => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))) - 1,
            ShapeKind.Cylinder => Math.Max(r, Math.Abs(p.Z)) - 1,
            ShapeKind.Cone => Math.Max(r - (1 - p.Z) / 2, -1 - p.Z),
            _ => Math.Sqrt((r - 1) * (r - 1) + p.Z * p.Z) - Minor,
        };
    }

    [Theory]
    [InlineData(ShapeKind.Sphere)]
    [InlineData(ShapeKind.Box)]
    [InlineData(ShapeKind.Cylinder)]
    [InlineData(ShapeKind.Cone)]
    [InlineData(ShapeKind.Torus)]
    public void Hits_match_fp64_reference(ShapeKind kind)
    {
        var random = new Random(1);
        double Next() => random.NextDouble() * 2 - 1;
        var hits = 0;
        for (var n = 0; n < 600; n++)
        {
            // 3本に1本は、物体の中を含む近くから出す。
            var origin = new Vector3D(Next(), Next(), Next()) * (n % 3 == 0 ? 1 : 6);
            var d = (new Vector3D(Next(), Next(), Next()) - origin).Normalized();
            var shape = new ShapeData { Kind = kind, Minor = (float)Minor, R0 = new(1, 0, 0), R1 = new(0, 1, 0), R2 = new(0, 0, 1), T = Float3.From(origin) };
            var hit = Intersection.Intersect(shape, Float3.From(d), default, default);

            var end = origin.Length + 2;
            const int steps = 6000;
            double? expected = null;
            var closest = double.MaxValue;
            var f0 = Inside(kind, origin);
            if (Math.Abs(f0) < 1e-3)
                continue;
            for (var i = 1; i <= steps && expected is null; i++)
            {
                double lo = end * (i - 1) / steps, hi = end * i / steps;
                var f = Inside(kind, origin + d * hi);
                closest = Math.Min(closest, Math.Abs(f));
                if (f0 > 0 == f > 0)
                    continue;
                for (var k = 0; k < 40; k++)
                {
                    var mid = (lo + hi) / 2;
                    if (Inside(kind, origin + d * mid) > 0 == f0 > 0) lo = mid; else hi = mid;
                }
                expected = lo;
            }
            if (expected is { } t && hit.T != Intersection.Miss)
            {
                hits++;
                // 表面をかすめる光線では t の誤差が増えるため、交点と表面の距離でも認める。
                var onSurface = Math.Abs(Inside(kind, origin + d * hit.T)) < 1e-5 && hit.T < t + 0.02;
                Assert.True(Math.Abs(hit.T - t) < 2e-5 || onSurface, $"#{n}: {hit.T} != {t}");
            }
            else if (expected is not null || hit.T != Intersection.Miss)
                Assert.True(closest < 3e-3 || Math.Abs(Inside(kind, origin + d * hit.T)) < 1e-5, $"#{n}: {hit.T} / {expected}");
        }
        Assert.InRange(hits, 200, 600);
    }

    [Fact]
    public void Torus_is_hit_on_the_near_side_at_its_outer_edge()
    {
        // 外周では、境界の球と表面が接する。丸め誤差で内側から始まったと誤ると、裏側に当たってしまう。
        var random = new Random(1);
        for (var i = 0; i < 20000; i++)
        {
            var eye = new Float3(16f + random.NextSingle(), random.NextSingle() - 0.5f, random.NextSingle() - 0.5f);
            var angle = random.NextSingle() * 0.6f - 0.3f;
            var edge = new Float3(1.4f * MathF.Cos(angle), 1.4f * MathF.Sin(angle), 0.002f * (random.NextSingle() - 0.5f));
            var shape = new ShapeData { Kind = ShapeKind.Torus, Minor = 0.4f, R0 = new(1f, 0f, 0f), R1 = new(0f, 1f, 0f), R2 = new(0f, 0f, 1f), T = eye };
            var hit = Intersection.Intersect(shape, (edge - eye).Normalized(), default, default);
            Assert.InRange(hit.T, 0f, (edge - eye).Length() + 0.1f);
        }
    }

    [Fact]
    public void Bounding_sphere_never_rejects_a_ray_that_hits()
    {
        // 省略が誤ると物体が欠けるため、離れた物体、細長い物体、管の太いトーラス、影の光線を模した途中からの光線で確かめる。
        var random = new Random(1);
        double Next() => random.NextDouble() * 2 - 1;
        int hits = 0, rejected = 0;
        for (var n = 0; n < 60000; n++)
        {
            var kind = (ShapeKind)(n % 5);
            var minor = kind == ShapeKind.Torus ? 0.05 + 0.94 * random.NextDouble() : 0;
            var half = new Vector3D(Math.Pow(10, Next()), Math.Pow(10, Next()), Math.Pow(10, Next()));
            var center = new Vector3D(Next(), Next(), Next()) * Math.Pow(10, 3 * random.NextDouble());
            var start = n % 2 == 0 ? Vector3D.Zero : new Vector3D(Next(), Next(), Next()) * 5;
            var aim = new Vector3D(half.X * Next(), half.Y * Next(), half.Z * Next()) * 2.5;
            var direction = Float3.From((center + aim - start).Normalized());
            var shape = new ShapeData
            {
                Kind = kind, Minor = (float)minor,
                R0 = new((float)(1 / half.X), 0f, 0f), R1 = new(0f, (float)(1 / half.Y), 0f), R2 = new(0f, 0f, (float)(1 / half.Z)),
                Center = Float3.From(center), ReachSquared = (float)Math.Pow(half.Length * (1 + minor), 2),
            };
            var offset = start - center;
            shape.T = Float3.From(new(offset.X / half.X, offset.Y / half.Y, offset.Z / half.Z));
            var hit = Intersection.Intersect(shape, direction, default, default).T != Intersection.Miss;
            var missed = shape.IsMissedBy(Float3.From(start), direction);
            Assert.False(hit && missed, $"#{n}: {kind}");
            hits += hit ? 1 : 0;
            rejected += missed ? 1 : 0;
        }
        Assert.InRange(hits, 5000, 60000);
        Assert.InRange(rejected, 5000, 60000);
    }

    /// <summary>箱で空の領域を飛ばしても（R-1）、三角形をすべて調べた時と同じ所に当たる（G-15）。</summary>
    [Fact]
    public void Skipping_empty_space_never_changes_the_hit()
    {
        // 大小の凹凸がある球。凹みでは、1本の光線が何度も面を横切る。
        const int around = 48, down = 24;
        var points = new List<Vector3D>();
        var faces = new List<(int A, int B, int C)>();
        for (var j = 0; j <= down; j++)
            for (var i = 0; i < around; i++)
            {
                var (a, b) = (2 * Math.PI * i / around, Math.PI * j / down);
                points.Add(new Vector3D(Math.Sin(b) * Math.Cos(a), Math.Sin(b) * Math.Sin(a), Math.Cos(b)) * (1 + 0.4 * Math.Sin(5 * a) * Math.Sin(6 * b)));
                if (j == down)
                    continue;
                var (here, next) = (j * around + i, j * around + (i + 1) % around);
                faces.Add((here, here + around, next));
                faces.Add((next, here + around, next + around));
            }
        var tree = new MeshBvh(new([.. points], [.. faces]));
        Assert.Equal(Enumerable.Range(0, faces.Count), tree.Sources.Order());

        using var context = Context.Create(b => b.CPU().EnableAlgorithms());
        using var accelerator = context.CreateCPUAccelerator(0);
        using var triangles = accelerator.Allocate1D(tree.Triangles.ToArray());
        using var nodes = accelerator.Allocate1D(tree.Nodes.ToArray());
        using var whole = accelerator.Allocate1D([tree.Nodes[0] with { FirstTriangle = 0, TriangleCount = faces.Count, Skip = 1 }]);
        var random = new Random(1);
        double Next() => random.NextDouble() * 2 - 1;
        var hits = 0;
        for (var n = 0; n < 4000; n++)
        {
            var start = new Vector3D(Next(), Next(), Next()) * (n % 2 == 0 ? 0.8 : 5);
            var d = Float3.From((new Vector3D(Next(), Next(), Next()) * 0.8 - start).Normalized());
            var shape = new ShapeData { Kind = ShapeKind.Mesh, R0 = new(1, 0, 0), R1 = new(0, 1, 0), R2 = new(0, 0, 1), T = Float3.From(start), NodeCount = tree.Nodes.Count };
            var expected = Intersection.Intersect(shape with { NodeCount = 1 }, d, whole.View.AsContiguous(), triangles.View.AsContiguous()).T;
            float Look(float limit, bool any) => Intersection.Intersect(shape, d, nodes.View.AsContiguous(), triangles.View.AsContiguous(), limit, any).T;
            Assert.Equal(expected, Look(Intersection.Miss, false));
            if (expected == Intersection.Miss)
            {
                Assert.Equal(Intersection.Miss, Look(3, true));
                continue;
            }
            hits++;
            Assert.Equal(expected, Look(expected * 1.01f, false));
            Assert.True(Look(expected * 1.01f, true) <= expected * 1.01f);
            Assert.Equal(Intersection.Miss, Look(expected * 0.99f - 1e-4f, true));
        }
        Assert.InRange(hits, 2000, 4000);
    }
}
