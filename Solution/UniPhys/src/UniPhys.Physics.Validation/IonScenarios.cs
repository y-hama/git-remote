using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Micro;

namespace UniPhys.Physics.Validation;

/// <summary>電気を帯びた粒子の検証に使う場面。電荷の大きさと、隣の粒子との距離を 1 とする。</summary>
public static class IonScenarios
{
    /// <summary>岩塩の並びの、隣の粒子との距離を単位としたエネルギーの大きさ（マーデルング定数）の公表値。</summary>
    public const double RockSaltConstant = 1.747564594633;

    /// <summary>岩塩の並び。隣どうしで電荷の向きが違う。</summary>
    public static Particle[] RockSalt(int side) =>
        [.. from z in Enumerable.Range(0, side) from y in Enumerable.Range(0, side) from x in Enumerable.Range(0, side)
            select new Particle(new Vector3D(x + 0.25, y + 0.25, z + 0.25), default, (x + y + z) % 2)];

    /// <summary>電気の力だけを持つ、正と負の粒子。</summary>
    public static ParticleKind[] Bare => [new(1, 1, 0, 1), new(1, 1, 0, -1)];

    /// <summary>岩塩の結晶の、粒子の組1つあたりの電気のエネルギーの大きさ。</summary>
    public static double Madelung(Accelerator accelerator, int side = 8, double cutoff = 3)
    {
        using var solver = new ParticleSolver(accelerator, Bare, RockSalt(side), Vector3D.One * side, ParticleBoundary.Periodic, 0.001, cutoff);
        return -2 * solver.Totals().Potential / solver.Count;
    }

    /// <summary>Ewald の和を、格子を使わずに倍精度でそのまま足したエネルギーと力。電荷は種類 0 が 1、種類 1 が −1。</summary>
    public static (double Energy, Vector3D[] Forces) Exact(Particle[] particles, double length)
    {
        // 近くの分を隣の箱まで、遠くの分を波数 12 までで打ち切ると、どちらの残りも 10⁻¹⁰ より小さい。
        var split = 6 / length;
        var n = particles.Length;
        var q = Array.ConvertAll(particles, p => p.Kind == 0 ? 1.0 : -1);
        var forces = new Vector3D[n];
        var energy = -split / Math.Sqrt(Math.PI) * n;
        var images = (from x in Enumerable.Range(-1, 3) from y in Enumerable.Range(-1, 3) from z in Enumerable.Range(-1, 3) select new Vector3D(x, y, z) * length).ToArray();
        for (var i = 0; i < n; i++)
        for (var j = 0; j < n; j++)
            foreach (var image in images)
            {
                var d = particles[i].Position - particles[j].Position + image;
                var r = d.Length;
                if (r == 0)
                    continue;
                var rest = Complement(split * r) / r;
                energy += q[i] * q[j] * rest / 2;
                forces[i] += d * (q[i] * q[j] * (rest + 2 * split / Math.Sqrt(Math.PI) * Math.Exp(-split * split * r * r)) / (r * r));
            }
        const int most = 12;
        for (var a = -most; a <= most; a++)
        for (var b = -most; b <= most; b++)
        for (var c = -most; c <= most; c++)
        {
            if (a == 0 && b == 0 && c == 0)
                continue;
            var k = new Vector3D(a, b, c) * (2 * Math.PI / length);
            var k2 = Vector3D.Dot(k, k);
            var factor = 4 * Math.PI / (length * length * length) * Math.Exp(-k2 / (4 * split * split)) / k2;
            var (cos, sin) = (0.0, 0.0);
            for (var i = 0; i < n; i++)
            {
                var angle = Vector3D.Dot(k, particles[i].Position);
                (cos, sin) = (cos + q[i] * Math.Cos(angle), sin + q[i] * Math.Sin(angle));
            }
            energy += factor / 2 * (cos * cos + sin * sin);
            for (var i = 0; i < n; i++)
            {
                var angle = Vector3D.Dot(k, particles[i].Position);
                forces[i] += k * (factor * q[i] * (Math.Sin(angle) * cos - Math.Cos(angle) * sin));
            }
        }
        return (energy, forces);
    }

    /// <summary>1 − erf(x)。小さい x は級数、大きい x は連分数で求める。</summary>
    private static double Complement(double x)
    {
        if (x < 2)
        {
            var (term, sum) = (x, x);
            for (var i = 1; i < 60; i++)
            {
                term *= -x * x / i;
                sum += term / (2 * i + 1);
            }
            return 1 - 2 / Math.Sqrt(Math.PI) * sum;
        }
        var tail = 0.0;
        for (var i = 60; i > 0; i--)
            tail = i / 2.0 / (x + tail);
        return Math.Exp(-x * x) / Math.Sqrt(Math.PI) / (x + tail);
    }
}
