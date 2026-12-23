using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>粒で表した気体の星の、理論や公表値と比べる場面。</summary>
public static class GasStarScenarios
{
    private const double gamma = 5.0 / 3;

    /// <summary>止まった星を少し膨らませて放し、膨らみと縮みの周期を測る。質量、半径、重力定数を 1 とする単位。</summary>
    /// <returns>周期と、その間の全エネルギーの変化 ÷ 引力のエネルギー。</returns>
    public static (double Period, double Error) Breathe(int count)
    {
        const double mass = 1e-6;
        var (ball, time) = (GasBall.Of(gamma, count), 1 / Math.Sqrt(mass));
        var solver = new GasBallSolver([.. ball.Place(mass, 1, Vector3D.Zero, Vector3D.Zero, Vector3D.Zero, null).Select(g => g with { Flow = g.Position * (0.05 / time) })], gamma, ball.Softening);
        var (gas, pull) = solver.Totals();
        const double step = 0.05;
        double before = 0, last = 0, first = 0;
        for (var i = 1; ; i++)
        {
            solver.Advance(step * time);
            var size = Math.Sqrt(solver.Read().Average(g => Vector3D.Dot(g.State.Position, g.State.Position)));
            if (last > before && last > size)
            {
                var peak = (i - 1 + (before - size) / (2 * (before - 2 * last + size))) * step;
                if (first > 0)
                {
                    var (a, b) = solver.Totals();
                    return (peak - first, Math.Abs((a + b - gas - pull) / pull));
                }
                first = peak;
            }
            (before, last) = (last, size);
        }
    }

    /// <summary>星が、放物線に近い軌道でブラックホールのそばを通った時に、はがれる質量の割合。自転しないブラックホールの質量を 1 とする単位で解く。</summary>
    /// <param name="heavy">ブラックホールの質量 ÷ 星の質量。</param>
    /// <param name="depth">星が引き裂かれる距離（半径 × heavy の3乗根） ÷ 最も近づく距離。</param>
    /// <param name="size">星の半径 ÷ 重力半径。</param>
    public static double Torn(int count, double heavy, double depth, double size)
    {
        var (space, ball) = (new KerrSpace(0), GasBall.Of(gamma, count));
        var tide = size * Math.Cbrt(heavy);
        var (near, far) = (tide / depth, 4 * tide);
        // 止まった所から落ちてきた物体の、距離 far での4元速度。
        var turn = near * Math.Sqrt(2 / (near - 2));
        var fade = 1 - 2 / far;
        var inward = -Math.Sqrt(1 - fade * (1 + turn * turn / (far * far)));
        var clock = 1 / fade + 2 / far / fade * inward;
        var flow = new Vector3D((1 + 2 / far) * inward + 2 / far * clock, turn / far, 0);
        var solver = new GasBallSolver([.. ball.Place(1 / heavy, size, new(far, 0, 0), flow, Vector3D.Zero, space)], gamma, ball.Softening * size, space);
        var moment = Math.Sqrt(size * size * size * heavy);
        solver.Advance(Math.Sqrt(2) / 3 * Math.Pow(far, 1.5) + 40 * moment);
        return 1 - GasCore.Of([.. solver.Read().Select(g => g.State)], gamma, 0.1 * size).Mass * heavy;
    }

    /// <summary>公表されている、はがれる質量の割合（Guillochon–Ramirez-Ruiz 2013 の、γ = 5/3 の式。0.5 &lt; depth &lt; 0.9）。</summary>
    public static double Published(double depth) =>
        Math.Exp((3.1647 - 6.3777 * depth + 3.1797 * depth * depth) / (1 - 3.4137 * depth + 2.4616 * depth * depth));

    /// <summary>冷たい気体の球の、上半分と下半分が、速さ speed で向かい合ってぶつかる。面の両側にできる衝撃波の内側の密度と、その厳密解、全エネルギーの変化 ÷ 始めの運動エネルギー。</summary>
    /// <remarks>厳密解は、止まった壁に当たる冷たい気体の解（Blandford–McKee 1976）。球の端の影響がまだ届かない真ん中で、熱の付きすぎる接触面のすぐそばと、ぼけた衝撃波を除いて測る。</remarks>
    public static (double Density, double Exact, double Error) Crash(int count, double speed)
    {
        var side = Math.Cbrt(4 * (4 * Math.PI / 3) / count);
        var most = (int)(1 / side) + 1;
        var points = new List<Vector3D>();
        ReadOnlySpan<Vector3D> corners = [new(0.25, 0.25, 0.25), new(0.75, 0.75, 0.25), new(0.75, 0.25, 0.75), new(0.25, 0.75, 0.75)];
        for (var i = -most; i < most; i++)
            for (var j = -most; j < most; j++)
                for (var k = -most; k < most; k++)
                    foreach (var c in corners)
                        if ((new Vector3D(i, j, k) + c) * side is var p && p.Length < 1)
                            points.Add(p);
        var fast = 1 / Math.Sqrt(1 - speed * speed);
        var solver = new GasBallSolver([.. points.Select(p => new GasGrain(1.0 / points.Count, p, new(0, 0, -Math.Sign(p.Z) * speed * fast), 1e-8 * speed * speed))], gamma, 0);
        var start = solver.Totals().Gas;
        solver.Advance(0.5 / speed);
        var inner = solver.Read().Where(g => Math.Abs(g.State.Position.Z) is > 0.05 and < 0.13 && g.State.Position.Length < 0.3).Average(g => g.State.Density);
        return (inner, 3 / (4 * Math.PI) / fast * (gamma * fast + 1) / (gamma - 1), Math.Abs(solver.Totals().Gas / start - 1));
    }
}
