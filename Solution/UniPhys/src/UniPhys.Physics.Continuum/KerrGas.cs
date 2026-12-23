using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>ブラックホールのまわりの、磁場を持つ気体の流れ。始めは、圧力で支えられて回る輪。軸のまわりに一様とみなす。</summary>
/// <remarks>気体の重さが時空を曲げる効果と、光を出して冷える効果は省くので、密度の単位は流れ方に影響しない。</remarks>
public sealed class KerrGas : IDisposable
{
    private const double light = 299_792_458;
    /// <summary>陽子の温度 ÷ 電子の温度。薄い気体では、陽子と電子がほとんどぶつからず、電子の方が冷たい。</summary>
    public const double Colder = 3;
    /// <summary>磁場のエネルギーが質量のこの割合を超える所の気体は、計算のために足した物なので、熱い気体としては電波を出さないとみなす。</summary>
    private const double empty = 1;
    private const double proton = 1.67262192e-27, electron = 9.1093837e-31, vacuum = 1.25663706e-6;

    private static readonly SurfaceLayout nothing = new([], [], 0);

    private readonly CurvedPlasmaSolver solver;
    private readonly double density, frequency, full, first, fast, least;
    /// <summary>輪の気体の、始めの質量の合計。</summary>
    private readonly double mass;
    private readonly Frame[] frames;
    private readonly int radial, polar;

    /// <summary>1つの格子の、計量と、4元速度を遠くの人の座標に直す行列の列。</summary>
    private sealed record Frame(double[,] Down, double Lapse, double[] Shift, (double Time, Vector3D Move)[] Columns);

    public KerrGas(Trait trait, KerrSpace space, Accelerator accelerator)
    {
        (radial, polar) = trait.Text("gasGrid") switch { "coarse" => (48, 32), "fine" => (192, 128), _ => (96, 64) };
        (density, frequency, full) = (trait.Real("gasDensity"), trait.Real("radio"), trait.Real("radioFull"));
        var torus = GasTorus.Around(space.Spin);
        var open = trait.Text("gasLines") == "open" && trait.Real("gasField") > 0;
        (fast, least) = (trait.Real("jetElectrons"), open ? GasTorus.Denser : 1);
        solver = torus.Solver(accelerator, radial, polar, strength: trait.Real("gasField"), far: (open ? 15 : 25.0 / 3) * torus.Inner, unevenness: 0.04, open: open);
        var curved = CurvedSpace.Kerr(space.Spin);
        first = solver.Grid.Center(0, 0, 0).X;
        frames = new Frame[radial * polar];
        Parallel.For(0, frames.Length, c =>
        {
            var at = solver.Grid.Center(c % radial, c / radial, 0);
            var r = Math.Exp(at.X);
            if (r <= space.Horizon * 1.01)
                return;
            var g = curved.At(at.X, at.Y);
            var up = CurvedSpace.Invert(g).Inverse;
            var lapse = 1 / Math.Sqrt(-up[0, 0]);
            var (sin, cos) = Math.SinCos(at.Y);
            var x = new Vector3D(r * sin, space.Spin * sin, r * cos);
            var world = space.ToWorld(x);
            var (s, k) = (world.Y / Math.Sqrt(world.X * world.X + world.Y * world.Y), world.X / Math.Sqrt(world.X * world.X + world.Y * world.Y));
            (double, Vector3D) Column(double time, Vector3D move)
            {
                var (t, v) = space.FromRegular(x, time, move);
                return (t, new(v.X * k + v.Y * s, v.Y * k - v.X * s, v.Z));
            }
            frames[c] = new(g, lapse, [lapse * lapse * up[0, 1], lapse * lapse * up[0, 2], lapse * lapse * up[0, 3]],
                [Column(1, Vector3D.Zero), Column(0, new Vector3D(sin, 0, cos) * r), Column(0, new(r * cos, space.Spin * cos, -r * sin)), Column(0, Vector3D.Cross(Vector3D.UnitZ, x))]);
        });
        mass = solver.Totals().Mass;
    }

    /// <summary>始めの状態。</summary>
    public static Surface Still(Trait trait, Accelerator accelerator)
    {
        using var gas = new KerrGas(trait, new(trait.Real("spin")), accelerator);
        return gas.Look();
    }

    /// <summary>落ち込んだ気体の質量 ÷ 始めの質量。</summary>
    public double Fallen { get; private set; }
    /// <summary>気体の質量 [ブラックホールの質量を1とする]。</summary>
    public double Weight(double unit, double hole) => mass * density * unit * unit * unit / hole;

    public void Advance(double time) => solver.Advance(time);

    public void Dispose() => solver.Dispose();

    public Surface Look()
    {
        var state = solver.Read();
        Fallen = 1 - (solver.Totals().Mass - solver.Added) / mass;
        var cells = new GasCell[state.Length];
        Parallel.For(0, cells.Length, c =>
        {
            if (frames[c] is not { } frame)
                return;
            var (s, g) = (state[c], frame.Down);
            double[] v = [0, s.Velocity.X, s.Velocity.Y, s.Velocity.Z], kept = [0, s.Magnetic.X, s.Magnetic.Y, s.Magnetic.Z], u = new double[4], b = new double[4];
            var square = 1.0;
            for (var i = 1; i < 4; i++)
                for (var j = 1; j < 4; j++)
                    square += g[i, j] * v[i] * v[j];
            u[0] = Math.Sqrt(square) / frame.Lapse;
            for (var i = 1; i < 4; i++)
                u[i] = v[i] - u[0] * frame.Shift[i - 1];
            // 気体と一緒に動く人が測る磁場。
            for (var i = 1; i < 4; i++)
                for (var j = 0; j < 4; j++)
                    b[0] += g[i, j] * kept[i] * u[j];
            for (var i = 1; i < 4; i++)
                b[i] = (kept[i] + b[0] * u[i]) / u[0];
            var field = 0.0;
            for (var i = 0; i < 4; i++)
                for (var j = 0; j < 4; j++)
                    field += g[i, j] * b[i] * b[j];
            var (time, flow) = (0.0, Vector3D.Zero);
            for (var i = 0; i < 4; i++)
                (time, flow) = (time + frame.Columns[i].Time * u[i], flow + frame.Columns[i].Move * u[i]);
            var heat = s.Energy / 3 / s.Density * (proton / electron) / (1 + Colder);
            // 密度の下限に近い所も、同じ理由で除く。
            // 磁場が外へ運ぶエネルギー −T^r_t を、その場の長さで測ったもの。
            var (turned, bent) = (0.0, 0.0);
            for (var i = 0; i < 4; i++)
                (turned, bent) = (turned + g[0, i] * u[i], bent + g[0, i] * b[i]);
            var carried = Math.Max(0, (b[1] * bent - field * u[1] * turned) * Math.Sqrt(g[1, 1]));
            var ruled = field > empty * s.Density;
            var added = ruled || s.Density < 10 * least * GasTorus.Floor(first + c % radial * solver.Grid.Spacing.X);
            var energy = Math.Max(0, field) * density * light * light;
            cells[c] = new(added ? 0 : s.Density * density / proton, heat, Math.Sqrt(energy * vacuum), time, flow, ruled ? fast * carried * density * light * light : 0);
        });
        return new(nothing, []) { Gas = new(radial, polar, first, solver.Grid.Spacing.X, cells, frequency, full) };
    }
}
