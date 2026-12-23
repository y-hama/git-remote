using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>自分の重力で縮もうとする星を、時空と一緒に解いて、理論と比べる。単位は G = c = 太陽の質量 = 1。</summary>
public static class NeutronStarScenarios
{
    /// <summary>時刻ごとの、中心の密度（始めの中心の密度が 1）。</summary>
    public static IReadOnlyList<(double Time, double Density)> Breathe(Accelerator accelerator, RelativisticStar star, int cells, double push, double end, double pause = 3)
    {
        using var solver = StarStart.Solve(accelerator, star, cells, push);
        List<(double, double)> signal = [];
        while (solver.Time < end - 1e-6)
        {
            signal.Add((solver.Time, solver.Read()(0, 0, 0).Gas!.Value.Density / star.Density));
            solver.Advance(solver.Time + pause);
        }
        return signal;
    }

    /// <summary>信号に最もよく合う、振動の角振動数。ゆっくりしたずれ（1次式）と、known の振動は、一緒に合わせて除く。</summary>
    public static double Pitch(IReadOnlyList<(double Time, double Value)> signal, double from, double to, params double[] known)
    {
        double Miss(double turn)
        {
            double[] turns = [.. known, turn];
            var size = 2 + 2 * turns.Length;
            var m = new double[size, size + 1];
            var whole = 0.0;
            foreach (var (time, value) in signal)
            {
                double[] row = [1, time / signal[^1].Time, .. turns.SelectMany(w => new[] { Math.Cos(w * time), Math.Sin(w * time) })];
                for (var i = 0; i < size; i++)
                {
                    for (var j = 0; j < size; j++)
                        m[i, j] += row[i] * row[j];
                    m[i, size] += row[i] * value;
                }
                whole += value * value;
            }
            // 掃き出しながら、合わせられた分を全体から引く。
            for (var i = 0; i < size; i++)
            {
                whole -= m[i, size] * m[i, size] / m[i, i];
                for (var k = i + 1; k < size; k++)
                    for (var j = size; j >= i; j--)
                        m[k, j] -= m[i, j] * m[k, i] / m[i, i];
            }
            return whole;
        }
        for (var turn = 0; turn < 4; turn++)
        {
            var step = (to - from) / 40;
            var best = Enumerable.Range(0, 41).Select(i => from + i * step).MinBy(Miss);
            (from, to) = (best - step, best + step);
        }
        return (from + to) / 2;
    }

    /// <summary>重すぎる星が、つぶれてできたブラックホールの質量。始めの星の質量で割る。</summary>
    public static (double Mass, double Time) Collapse(Accelerator accelerator, int cells, double end = 80)
    {
        var star = new RelativisticStar(8e-3);
        using var solver = StarStart.Solve(accelerator, star, cells, -0.02);
        var formed = double.NaN;
        while (true)
        {
            solver.Advance(solver.Time + 5);
            var whole = solver.Read()(0, 0, 0).Lapse < 0.2 ? Horizon.Find(solver.Snapshot(), Vector3D.Zero, Horizon.Sphere(0.8 * star.Mass)) : null;
            if (whole is not null && double.IsNaN(formed))
                formed = solver.Time;
            if (solver.Time >= end - 1e-6)
                return ((whole?.Mass ?? double.NaN) / star.Mass, formed);
        }
    }
}
