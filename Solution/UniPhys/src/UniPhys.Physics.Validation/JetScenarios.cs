using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>回転するブラックホールを貫く磁場が、回転のエネルギーをジェットとして運び出す強さ。</summary>
public static class JetScenarios
{
    /// <summary>半径 5 GM/c² の球面を、磁場のエネルギーが気体の質量を超える所だけについて、外へ通り過ぎる電磁場のエネルギーの毎秒の量と、理論の値（Blandford–Znajek。Tchekhovskoy ほか 2010 の式）。</summary>
    public static (double Power, double Expected) Power(Accelerator accelerator, double spin, int radial, int polar, double time)
    {
        var torus = GasTorus.Around(spin);
        using var solver = torus.Solver(accelerator, radial, polar, strength: 0.1, far: 15 * torus.Inner, unevenness: 0.04, open: true);
        solver.Advance(time);
        var (state, space, horizon) = (solver.Read(), CurvedSpace.Kerr(spin), 1 + Math.Sqrt(1 - spin * spin));
        int At(double r) => Enumerable.Range(0, radial).First(i => Math.Exp(solver.Grid.Center(i, 0, 0).X) >= r);
        var (edge, shell) = (At(horizon), At(5));
        var (flux, power) = (0.0, 0.0);
        var ring = 2 * Math.PI * solver.Grid.Spacing.Y;
        for (var j = 0; j < polar; j++)
        {
            var place = solver.Grid.Center(edge, j, 0);
            // 片方の半球を貫く磁束。
            flux += Math.Abs(state[j * radial + edge].Magnetic.X) * CurvedSpace.Invert(space.At(place.X, place.Y)).Volume * ring / 2;
            place = solver.Grid.Center(shell, j, 0);
            var g = space.At(place.X, place.Y);
            var (field, outward) = Carried(state[j * radial + shell], g);
            if (field > state[j * radial + shell].Density)
                power += outward * CurvedSpace.Invert(g).Volume * ring;
        }
        // 地平面の回る速さ。
        var turn = spin / (2 * horizon);
        var square = turn * turn;
        // 磁場の単位を、式の CGS ガウス単位に合わせる（4π）。
        return (power, 0.044 * flux * flux * square * (1 + 1.38 * square - 9.2 * square * square));
    }

    /// <summary>気体と一緒に動く人が測る磁場の2乗と、電磁場のエネルギーの外向きの流れ −T^r_t。</summary>
    private static (double Field, double Outward) Carried(CurvedPlasmaState s, double[,] g)
    {
        var up = CurvedSpace.Invert(g).Inverse;
        double[] v = [0, s.Velocity.X, s.Velocity.Y, s.Velocity.Z], kept = [0, s.Magnetic.X, s.Magnetic.Y, s.Magnetic.Z], u = new double[4], b = new double[4];
        var (square, lapse2) = (1.0, -1 / up[0, 0]);
        for (var i = 1; i < 4; i++)
            for (var k = 1; k < 4; k++)
                square += g[i, k] * v[i] * v[k];
        u[0] = Math.Sqrt(square / lapse2);
        for (var i = 1; i < 4; i++)
            u[i] = v[i] - u[0] * lapse2 * up[0, i];
        for (var i = 1; i < 4; i++)
            for (var k = 0; k < 4; k++)
                b[0] += g[i, k] * kept[i] * u[k];
        for (var i = 1; i < 4; i++)
            b[i] = (kept[i] + b[0] * u[i]) / u[0];
        var (field, ut, bt) = (0.0, 0.0, 0.0);
        for (var i = 0; i < 4; i++)
        {
            (ut, bt) = (ut + g[0, i] * u[i], bt + g[0, i] * b[i]);
            for (var k = 0; k < 4; k++)
                field += g[i, k] * b[i] * b[k];
        }
        return (field, b[1] * bt - field * u[1] * ut);
    }
}
