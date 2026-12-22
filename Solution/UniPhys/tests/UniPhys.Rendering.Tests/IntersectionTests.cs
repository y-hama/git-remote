using ILGPU;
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
}
