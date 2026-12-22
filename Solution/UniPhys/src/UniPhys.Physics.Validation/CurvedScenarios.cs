using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>曲がった時空の中の気体の検証に使う場面。G = c = ブラックホールの質量 = 1 とする単位。</summary>
public static class CurvedScenarios
{
    /// <summary>4元速度の空間成分から、ソルバに渡す速度（空間の流れの分を除いたもの）を求める。</summary>
    public static Vector3D Relative(CurvedSpace space, double x, double y, Vector3D u)
    {
        var g = space.At(x, y);
        var inverse = CurvedSpace.Invert(g).Inverse;
        double[] v = [0, u.X, u.Y, u.Z];
        double b = 0, c = 1;
        for (var i = 1; i < 4; i++)
        {
            b += g[0, i] * v[i];
            for (var j = 1; j < 4; j++)
                c += g[i, j] * v[i] * v[j];
        }
        var root = Math.Sqrt(b * b - g[0, 0] * c);
        // 地平面の内側では g_tt > 0 になるので、割り算が 0 にならない形を使う。
        var t = b + root > 0 && g[0, 0] > -0.5 ? c / (root - b) : (b + root) / -g[0, 0];
        var shift = -t / inverse[0, 0];
        return new(u.X + shift * inverse[0, 1], u.Y + shift * inverse[0, 2], u.Z + shift * inverse[0, 3]);
    }

    /// <summary>自転しないブラックホールへ、球の形に落ち込む気体の定常な流れの厳密解（Michel 1972）。音速を超える所の半径を 8 とする。</summary>
    /// <returns>密度（音速を超える所で 1）、熱のエネルギーの密度、4元速度の半径の向きの成分。</returns>
    public static (double Density, double Energy, double Speed) Infall(double r, double heatRatio = 4.0 / 3)
    {
        const double sonic = 8;
        var n = 1 / (heatRatio - 1);
        var u2 = 1 / (2 * sonic);
        var v2 = u2 / (1 - 3 * u2);
        var middle = n * v2 / ((n + 1) * (1 - n * v2));
        var flow = Math.Pow(middle, n) * Math.Sqrt(u2) * sonic * sonic;
        double Total(double t) => Math.Pow(1 + (n + 1) * t, 2) * (1 - 2 / r + Math.Pow(flow / (r * r * Math.Pow(t, n)), 2));
        var kept = Math.Pow(1 + (n + 1) * middle, 2) * (1 - 2 / sonic + u2);
        // Total が最も小さくなる温度の、熱い側が音速より遅い流れ、冷たい側が速い流れ。
        var (low, high) = (1e-6, 10.0);
        for (var i = 0; i < 200; i++)
        {
            var (a, b) = (low * Math.Pow(high / low, 1.0 / 3), low * Math.Pow(high / low, 2.0 / 3));
            if (Total(a) < Total(b)) high = b;
            else low = a;
        }
        var (near, far) = (low, r > sonic ? 10.0 : 1e-6);
        for (var i = 0; i < 200; i++)
        {
            var t = Math.Sqrt(near * far);
            if (Total(t) < kept) near = t;
            else far = t;
        }
        var density = Math.Pow(near / middle, n);
        return (density, n * density * near, -flow / (r * r * Math.Pow(near, n)));
    }

    /// <summary>落ち込む気体の、時刻 end での密度の、厳密解からのずれの平均。半径の向きの磁場を加えても、流れは変わらない。</summary>
    /// <param name="field">音速を超える所での、磁場のエネルギー ÷ 質量のおよその値。</param>
    public static double InfallError(Accelerator accelerator, int cells = 64, double field = 0, double end = 50)
    {
        var space = CurvedSpace.Kerr(0);
        var grid = new CurvedGrid(cells, Math.Max(8, cells / 4), 1, new(Math.Log(1.9), 0, 0), new(Math.Log(20), Math.PI, 2 * Math.PI), (CurvedEdge.Fixed, CurvedEdge.Fixed), (CurvedEdge.Axis, CurvedEdge.Axis));
        CurvedPlasmaState Start(Vector3D at)
        {
            var r = Math.Exp(at.X);
            var (density, energy, speed) = Infall(r);
            // B^r は 1/r² に比例し、座標 ln r での成分は、さらに r で割る。
            return new(density, energy, Relative(space, at.X, at.Y, new(speed / r, 0, 0)), new(Math.Sqrt(field) * 64 / (r * r * r), 0, 0));
        }
        using var solver = new CurvedPlasmaSolver(accelerator, space, grid, Start);
        solver.Advance(end);
        var state = solver.Read();
        var sum = 0.0;
        for (var c = 0; c < state.Length; c++)
            sum += Math.Abs(state[c].Density / Infall(Math.Exp(grid.Center(c % grid.First, 0, 0).X)).Density - 1);
        return sum / state.Length;
    }

    /// <summary>平らな空間で、磁力線に沿って伝わる円を描いて揺れる波（Alfvén 波）が1波長進んだ後の、速さと振幅 ÷ 厳密解（Del Zanna ほか 2007）。</summary>
    public static (double Speed, double Amplitude) Alfven(Accelerator accelerator, int cells = 64, int axis = 0)
    {
        const double size = 0.5, density = 1, pressure = 1, ratio = 4.0 / 3;
        var heavy = density + ratio / (ratio - 1) * pressure + 1 + size * size;
        var turn = 2 * size / heavy;
        var exact = Math.Sqrt(1 / heavy / (0.5 * (1 + Math.Sqrt(1 - turn * turn))));
        Vector3D Turned(double along, double first, double second) => axis switch { 0 => new(along, first, second), 1 => new(second, along, first), _ => new(first, second, along) };
        var edge = (CurvedEdge.Periodic, CurvedEdge.Periodic);
        var grid = new CurvedGrid(axis == 0 ? cells : 4, axis == 1 ? cells : 4, axis == 2 ? cells : 1, Vector3D.Zero, Vector3D.One, edge, edge);
        double Along(Vector3D p) => axis switch { 0 => p.X, 1 => p.Y, _ => p.Z };
        CurvedPlasmaState Start(Vector3D p)
        {
            var (sin, cos) = Math.SinCos(2 * Math.PI * Along(p));
            var v = -exact * size;
            var gamma = 1 / Math.Sqrt(1 - v * v);
            return new(density, pressure / (ratio - 1), gamma * v * Turned(0, cos, sin), Turned(1, size * cos, size * sin));
        }
        using var solver = new CurvedPlasmaSolver(accelerator, CurvedSpace.Flat, grid, Start, ratio);
        solver.Advance(1 / exact);
        double a = 0, b = 0;
        foreach (var (c, s) in solver.Read().Index())
        {
            var at = grid.Center(c % grid.First, c / grid.First % grid.Second, c / (grid.First * grid.Second));
            var (sin, cos) = Math.SinCos(2 * Math.PI * Along(at));
            var field = axis switch { 0 => s.Magnetic.Y, 1 => s.Magnetic.Z, _ => s.Magnetic.X };
            (a, b) = (a + field * cos / grid.Count, b + field * sin / grid.Count);
        }
        return (1 + Math.Atan2(b, a) / (2 * Math.PI), 2 * Math.Sqrt(a * a + b * b) / size);
    }

    /// <summary>平らな空間の衝撃波管の、一様な所の値と厳密解との差の最大 ÷ 厳密解。</summary>
    public static double ShockTube(Accelerator accelerator, int cells = 800)
    {
        const double time = 0.5;
        var exact = RelativisticScenarios.Blast;
        CurvedPlasmaState Of(RelativisticState s) => new(s.Density, s.Pressure / (exact.HeatRatio - 1), Vector3D.Zero, Vector3D.Zero);
        using var solver = new CurvedPlasmaSolver(accelerator, CurvedSpace.Flat, new(cells, 4, 1, Vector3D.Zero, Vector3D.One, (CurvedEdge.Fixed, CurvedEdge.Fixed), (CurvedEdge.Periodic, CurvedEdge.Periodic)),
            p => p.X < 0.4 ? Of(exact.Left) : Of(exact.Right), exact.HeatRatio);
        solver.Advance(time);
        var (state, m) = (solver.Read(), exact.Middle);
        var worst = 0.0;
        foreach (var (at, density) in new[] { (m.Speed - 0.06, m.LeftDensity), (m.Speed + (m.ShockSpeed - m.Speed) * 0.7, m.RightDensity) })
        {
            var s = state[(int)((0.4 + time * at) * cells)];
            var speed = s.Velocity.X / Math.Sqrt(1 + s.Velocity.X * s.Velocity.X);
            worst = new[] { worst, Math.Abs(s.Density / density - 1), Math.Abs(speed / m.Speed - 1), Math.Abs(s.Energy * (exact.HeatRatio - 1) / m.Pressure - 1) }.Max();
        }
        return worst;
    }

    /// <summary>ブラックホールのまわりを回る、圧力で支えられた気体の輪の、つり合いの厳密解（Fishbone–Moncrief 1976）。</summary>
    /// <param name="Spin">ブラックホールの自転。</param>
    /// <param name="Inner">輪の内側の縁の半径。</param>
    /// <param name="Densest">密度が最も高い所の半径。</param>
    public sealed record Torus(double Spin = 0.9375, double Inner = 6, double Densest = 12, double HeatRatio = 4.0 / 3)
    {
        /// <summary>角運動量 u_φ u^t。輪の中で一定。</summary>
        private double Turning { get; } = Orbit(Spin, Densest);
        private static double Orbit(double a, double r) =>
            (a * a - 2 * a * Math.Sqrt(r) + r * r) * (-2 * a * r * (a * a - 2 * a * Math.Sqrt(r) + r * r) / Math.Sqrt(2 * a * Math.Sqrt(r) + (r - 3) * r)
                + (a + (r - 2) * Math.Sqrt(r)) * (r * r * r + a * a * (r + 2)) / Math.Sqrt(1 + 2 * a / Math.Pow(r, 1.5) - 3 / r))
            / (r * r * r * Math.Sqrt(2 * a * Math.Sqrt(r) + (r - 3) * r) * (a * a + (r - 2) * r));

        /// <summary>熱を含めた、質量あたりのエネルギーの対数。輪の外では 0 以下。</summary>
        private double Heat(double r, double polar)
        {
            double Part(double q, double sin2, double cos2)
            {
                var (a2, l) = (Spin * Spin, Turning);
                var (delta, sigma) = (q * q - 2 * q + a2, q * q + a2 * cos2);
                var all = (q * q + a2) * (q * q + a2) - delta * a2 * sin2;
                var root = Math.Sqrt(1 + 4 * l * l * sigma * sigma * delta / (all * all * sin2));
                return 0.5 * Math.Log((1 + root) / (sigma * delta / all)) - 0.5 * root - 2 * Spin * q * l / all;
            }
            var (sin, cos) = Math.SinCos(polar);
            return Part(r, sin * sin, cos * cos) - Part(Inner, 1, 0);
        }

        /// <summary>密度（最も高い所で 1）、熱のエネルギーの密度、角度の向きの4元速度（Boyer–Lindquist 座標）。輪の外では密度 0。</summary>
        public (double Density, double Energy, double Turn, double Time) At(double r, double polar)
        {
            var heat = r < Inner ? 0 : Heat(r, polar);
            if (heat <= 0)
                return (0, 0, 0, 1);
            var most = Math.Exp(Heat(Densest, Math.PI / 2)) - 1;
            var density = Math.Pow((Math.Exp(heat) - 1) / most, 1 / (HeatRatio - 1));
            var energy = (Math.Exp(heat) - 1) * density / HeatRatio;
            var (a2, s2) = (Spin * Spin, Math.Pow(Math.Sin(polar), 2));
            var (delta, sigma) = (r * r - 2 * r + a2, r * r + a2 * (1 - s2));
            var all = (r * r + a2) * (r * r + a2) - delta * a2 * s2;
            var shape = sigma * sigma * delta / (all * all * s2);
            var speed2 = (-1 + Math.Sqrt(1 + 4 * Turning * Turning * shape)) / 2;
            var gamma = Math.Sqrt(1 + speed2);
            var time = gamma * Math.Sqrt(all / (sigma * delta));
            return (density, energy, Math.Sqrt(speed2) * Math.Sqrt(sigma / (all * s2)) + 2 * Spin * r * time / all, time);
        }

        /// <summary>輪を解くソルバ。</summary>
        /// <param name="strength">磁場のエネルギー ÷ 熱のエネルギーのおよその値。0 なら磁場は無い。</param>
        public CurvedPlasmaSolver Solver(Accelerator accelerator, int radial, int polar, int around = 1, double strength = 0, double far = 50, double unevenness = 0)
        {
            var space = CurvedSpace.Kerr(Spin);
            var horizon = 1 + Math.Sqrt(1 - Spin * Spin);
            // 地平面の内側に、少なくとも3つの格子を置く。内側から外へは何も伝わらないので、端の扱いは結果に影響しない。
            var step = Math.Log(far / horizon) / (radial - 3.5);
            var grid = new CurvedGrid(radial, polar, around, new(Math.Log(far) - radial * step, 0, 0), new(Math.Log(far), Math.PI, 2 * Math.PI), (CurvedEdge.Outflow, CurvedEdge.Outflow), (CurvedEdge.Axis, CurvedEdge.Axis));
            double Floor(double x) => 1e-5 * Math.Exp(-1.5 * x);
            var dice = new Random(1);
            CurvedPlasmaState Start(Vector3D at)
            {
                var r = Math.Exp(at.X);
                var s = At(r, Math.Clamp(at.Y, 1e-6, Math.PI - 1e-6));
                if (s.Density <= Floor(at.X))
                    return new(Floor(at.X), Floor(at.X) / 100, Vector3D.Zero, Vector3D.Zero);
                // 半径の速さが 0 なので、角度の向きの4元速度は、どちらの座標でも同じ。
                return new(s.Density, s.Energy * (1 + unevenness * (dice.NextDouble() - 0.5)), Relative(space, at.X, at.Y, new(0, 0, s.Turn)), Vector3D.Zero);
            }
            // 磁力線を、密度の等しい面に沿わせる。
            var most = At(Densest, Math.PI / 2).Energy * (HeatRatio - 1);
            double Potential(double x, double y) => Math.Sqrt(2 * most * strength) * Densest * 2 * Math.Max(0, At(Math.Exp(x), Math.Clamp(y, 1e-6, Math.PI - 1e-6)).Density - 0.2);
            return new(accelerator, space, grid, Start, HeatRatio, strength > 0 ? Potential : null, Floor);
        }
    }
}
