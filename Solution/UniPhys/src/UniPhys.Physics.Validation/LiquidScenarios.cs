using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Micro;

namespace UniPhys.Physics.Validation;

/// <summary>Lennard-Jones の物質を長く動かして求めた、平均の量。単位は ε = σ = m = k = 1。</summary>
/// <param name="Energy">1粒子あたりのポテンシャルエネルギー。打ち切った先の分を、一様な分布とみなして足したもの。</param>
/// <param name="Pressure">圧力。同じ補正を含む。</param>
/// <param name="EnergyDrift">全エネルギーの変化 ÷ 初めの値。</param>
/// <param name="Shape">⟨v⁴⟩/⟨v²⟩² ÷ (5/3)。マクスウェル–ボルツマン分布なら 1。</param>
/// <param name="Diffusion">拡散係数。</param>
/// <param name="HeatCapacity">1粒子あたりの定積比熱。運動エネルギーのゆらぎから求める。</param>
/// <param name="FromDistribution">動径分布関数を積分して求めた、1粒子あたりのポテンシャルエネルギー。</param>
public sealed record LiquidState(double Temperature, double Energy, double Pressure, double EnergyDrift, double Momentum, double Shape, double Diffusion, double HeatCapacity, double FromDistribution);

/// <summary>分子動力学の検証に使う場面。</summary>
public static class LiquidScenarios
{
    /// <summary>面心立方格子に並べた粒子。速度は、温度 temperature のマクスウェル–ボルツマン分布から選ぶ。</summary>
    public static Particle[] Crystal(int cells, double density, double temperature, int seed = 1)
    {
        var random = new Random(seed);
        double Gauss() => Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        var spacing = Math.Cbrt(4 / density);
        Vector3D[] corners = [new(0.25, 0.25, 0.25), new(0.75, 0.75, 0.25), new(0.75, 0.25, 0.75), new(0.25, 0.75, 0.75)];
        var all = (from x in Enumerable.Range(0, cells) from y in Enumerable.Range(0, cells) from z in Enumerable.Range(0, cells) from c in corners
                   select new Particle((new Vector3D(x, y, z) + c) * spacing, new Vector3D(Gauss(), Gauss(), Gauss()) * Math.Sqrt(temperature))).ToArray();
        var drift = all.Aggregate(Vector3D.Zero, (s, p) => s + p.Velocity) * (1.0 / all.Length);
        return [.. all.Select(p => p with { Velocity = p.Velocity - drift })];
    }

    public static double Temperature(ParticleTotals t, int count) => 2 * t.Kinetic / (3 * (count - 1));

    /// <summary>周期境界の箱を望む温度に整えてから、エネルギー一定で動かして平均をとる。</summary>
    /// <param name="cells">1辺に並べる面心立方格子の数。粒子の数は 4×cells³。</param>
    /// <param name="steps">平均をとるステップ数。1ステップは 0.005。</param>
    public static LiquidState Measure(Accelerator accelerator, double density, double temperature, int cells = 5, int steps = 10_000, int settling = 5_000)
    {
        const double dt = 0.005;
        const int every = 10;
        var particles = Crystal(cells, density, temperature);
        var n = particles.Length;
        var length = Math.Cbrt(n / density);
        using var solver = new ParticleSolver(accelerator, [new(1, 1, 1)], particles, Vector3D.One * length, ParticleBoundary.Periodic, dt);
        double Now() => Temperature(solver.Totals(), n);
        for (var i = 0; i < settling / 20; i++)
        {
            solver.Step(10);
            solver.ScaleVelocities(Math.Sqrt(temperature / Now()));
        }
        // 瞬間の温度はゆらぐので、平均の温度で合わせ直す。
        for (var i = 0; i < 4; i++)
        {
            solver.Step(settling / 16);
            var mean = Enumerable.Range(0, settling / 80).Average(_ => { solver.Step(5); return Now(); });
            solver.ScaleVelocities(Math.Sqrt(temperature / mean));
        }

        var rc = solver.Cutoff;
        var (far3, far9) = (Math.Pow(rc, -3), Math.Pow(rc, -9));
        var cut = 4 * (Math.Pow(rc, -12) - Math.Pow(rc, -6));
        var energyTail = 8.0 / 3 * Math.PI * density * (far9 / 3 - far3);
        var pressureTail = 16.0 / 3 * Math.PI * density * density * (2.0 / 3 * far9 - far3);

        var first = solver.Totals();
        double t1 = 0, t2 = 0, energy = 0, pressure = 0, v2 = 0, v4 = 0;
        var count = steps / every;
        var histogram = new double[600];
        var frames = new List<Vector3D[]>();
        for (var i = 0; i < count; i++)
        {
            solver.Step(every);
            var totals = solver.Totals();
            var t = Temperature(totals, n);
            (t1, t2) = (t1 + t, t2 + t * t);
            energy += (totals.Potential + totals.Pairs * cut) / n + energyTail;
            pressure += density * t + totals.Virial / (3 * solver.Volume) + pressureTail;
            if (i % 10 != 0)
                continue;
            var now = solver.Read();
            frames.Add([.. now.Select(p => p.Position)]);
            foreach (var p in now)
            {
                var v = Vector3D.Dot(p.Velocity, p.Velocity);
                (v2, v4) = (v2 + v, v4 + v * v);
            }
            if (i % 40 != 0)
                continue;
            for (var a = 0; a < n; a++)
            for (var b = a + 1; b < n; b++)
            {
                var d = now[a].Position - now[b].Position;
                double Wrap(double x) => x - length * Math.Round(x / length);
                var r = new Vector3D(Wrap(d.X), Wrap(d.Y), Wrap(d.Z)).Length;
                if (r < rc)
                    histogram[(int)(r / rc * histogram.Length)]++;
            }
        }
        (t1, t2, v2, v4) = (t1 / count, t2 / count, v2 / (n * frames.Count), v4 / (n * frames.Count));
        var last = solver.Totals();

        // 平均2乗変位 6Dt の傾き。飛び始めの、ぶつかる前の動きは除く。
        var gap = every * 10 * dt;
        double Spread(int lag) => Enumerable.Range(0, frames.Count - lag).Average(k => frames[k].Zip(frames[k + lag], (p, q) => Vector3D.Dot(p - q, p - q)).Average());
        var (near, far) = ((int)Math.Round(1 / gap), (int)Math.Round(Math.Min(5, steps * dt / 4) / gap));
        var diffusion = (Spread(far) - Spread(near)) / (6 * gap * (far - near));

        var samples = (frames.Count + 3) / 4;
        var integral = histogram.Select((c, i) =>
        {
            var r = (i + 0.5) / histogram.Length * rc;
            return c * 4 * (Math.Pow(r, -12) - Math.Pow(r, -6));
        }).Sum() / samples / n + energyTail;

        var freedom = 3.0 * (n - 1);
        var heat = 1.5 / (1 - freedom / 2 * (t2 / (t1 * t1) - 1));
        return new(t1, energy / count, pressure / count, (last.Energy - first.Energy) / Math.Abs(first.Energy), last.Momentum.Length / (n * Math.Sqrt(3 * t1)), v4 / (v2 * v2) * 0.6, diffusion, heat, integral);
    }

    /// <summary>
    /// 真空に置いた厚い板の片側を融かし、エネルギー一定で動かす。固体と液体が並んで残れば、温度はひとりでに融点に落ち着く。
    /// 表面の外は真空なので、圧力はほぼ 0 である。
    /// </summary>
    /// <param name="start">初めの温度。融点より高くても低くても、同じ値に近づく。</param>
    /// <param name="cutoff">力を打ち切る距離。表面があるため、打ち切った先の分を後から足せない。</param>
    /// <returns>時間を8つに分けた、区間ごとの平均の温度と、結晶のままの粒子の割合。</returns>
    public static IEnumerable<(double Temperature, double Solid)> Melting(Accelerator accelerator, double start, double cutoff = 3, int across = 5, int thick = 14, int steps = 24_000)
    {
        const double density = 0.963, dt = 0.004;
        const int every = 20, parts = 8;
        var spacing = Math.Cbrt(4 / density);
        var length = 2 * thick * spacing;
        // 結晶の1周期の並びを、縦に長い板に広げる。
        var unit = Crystal(1, density, 0);
        var random = new Random(3);
        double Gauss() => Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        var particles = (from x in Enumerable.Range(0, across) from y in Enumerable.Range(0, across) from z in Enumerable.Range(0, thick) from u in unit
                         select new Particle(u.Position + new Vector3D(x, y, z) * spacing + new Vector3D(0, 0, length / 4), new(Gauss(), Gauss(), Gauss()))).ToArray();
        var n = particles.Length;
        using var solver = new ParticleSolver(accelerator, [new(1, 1, 1)], particles, new(across * spacing, across * spacing, length), ParticleBoundary.Periodic, dt, cutoff);
        void Hold(int time, double lower, double upper)
        {
            for (var i = 0; i < time; i += every)
            {
                solver.Step(every);
                var now = solver.Read();
                bool Top(Particle p) => p.Position.Z > length / 2;
                double Factor(bool top, double target) => Math.Sqrt(3 * target / now.Where(p => Top(p) == top).Average(p => Vector3D.Dot(p.Velocity, p.Velocity)));
                var (a, b) = (Factor(false, lower), Factor(true, upper));
                var next = now.Select(p => p.Velocity * (Top(p) ? b : a)).ToArray();
                // 上下で違う割合をかけると板全体が動き出すので、その分を引く。
                var drift = next.Aggregate(Vector3D.Zero, (s, v) => s + v) * (1.0 / n);
                solver.SetVelocities([.. next.Select(v => v - drift)]);
            }
        }
        Hold(2_500, 0.5, 1.6);
        Hold(1_500, start, start);
        for (var part = 0; part < parts; part++)
        {
            var mean = Enumerable.Range(0, steps / parts / every).Average(_ => { solver.Step(every); return Temperature(solver.Totals(), n); });
            yield return (mean, Solid(solver.Read(), spacing));
        }

        // 周りの12個ほどの向きがそろっているか。結晶では、最も近い粒子と反対側にも必ず粒子がある（中心対称）。
        double Solid(Particle[] all, double cell)
        {
            var (count, reach, width) = (0, 1.2 * cell / Math.Sqrt(2), across * cell);
            foreach (var p in all)
            {
                var around = all.Select(q =>
                {
                    var d = q.Position - p.Position;
                    return new Vector3D(d.X - width * Math.Round(d.X / width), d.Y - width * Math.Round(d.Y / width), d.Z);
                }).Where(d => d.Length > 0 && d.Length < reach).ToArray();
                if (around.Length < 11)
                    continue;
                var paired = around.Count(d => around.Any(e => (d + e).Length < 0.35));
                if (paired >= 10)
                    count++;
            }
            return (double)count / n;
        }
    }
}
