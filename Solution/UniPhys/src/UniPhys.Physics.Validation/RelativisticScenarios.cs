using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>光速に近い速さで動く物質の検証に使う場面。光速、密度、箱の長さを1とする単位。</summary>
public static class RelativisticScenarios
{
    private static readonly (FieldEdge, FieldEdge, FieldEdge) Ring = (FieldEdge.Periodic, FieldEdge.Periodic, FieldEdge.Periodic);

    /// <summary>熱のエネルギーが質量と同じくらい大きい気体が、冷たい気体へ噴き出す衝撃波管（Martí–Müller の問題1。右の圧力だけ、FP32 で扱える値にした）。</summary>
    public static RelativisticRiemannProblem Blast { get; } = new(5.0 / 3, new(10, Vector3D.Zero, 13.33), new(1, Vector3D.Zero, 0.01));

    private static Vector3D Turned(int axis, double along, double first) => axis switch { 0 => new(along, first, 0), 1 => new(0, along, first), _ => new(first, 0, along) };
    private static double Part(Vector3D v, int axis) => (axis % 3) switch { 0 => v.X, 1 => v.Y, _ => v.Z };
    private static FieldGrid Line(int axis, int cells, FieldEdge edge) => new(axis == 0 ? cells : 1, axis == 1 ? cells : 1, axis == 2 ? cells : 1, 1.0 / cells,
        (axis == 0 ? edge : FieldEdge.Periodic, axis == 1 ? edge : FieldEdge.Periodic, axis == 2 ? edge : FieldEdge.Periodic));

    /// <summary>衝撃波管の、一様な所（膨張波と接触面の間、接触面と衝撃波の間）の値と厳密解との差の最大 ÷ 厳密解と、衝撃波の位置から求めた速さ ÷ 厳密解。</summary>
    public static (double Worst, double ShockSpeed) ShockTube(Accelerator accelerator, int cells = 800, int axis = 0)
    {
        const double time = 0.5;
        var exact = Blast;
        using var solver = new RelativisticSolver(accelerator, Line(axis, cells, FieldEdge.Open), new(exact.HeatRatio), p => Part(p, axis) < 0.4 ? exact.Left : exact.Right);
        solver.Advance(time);
        var state = solver.Read();
        var m = exact.Middle;
        // 接触面と衝撃波の間は、格子の幅の約 40 倍ある。接触面のにじみを避け、衝撃波の側の 1/3 の所を見る。
        var worst = 0.0;
        foreach (var (at, density) in new[] { (m.Speed - 0.06, m.LeftDensity), (m.Speed + (m.ShockSpeed - m.Speed) * 0.7, m.RightDensity) })
        {
            var s = state[(int)((0.4 + time * at) * cells)];
            worst = new[] { worst, Math.Abs(s.Density / density - 1), Math.Abs(Part(s.Velocity, axis) / m.Speed - 1), Math.Abs(s.Pressure / m.Pressure - 1) }.Max();
        }
        var front = Array.FindLastIndex(state, s => s.Pressure > m.Pressure / 2);
        return (worst, ((front + 1.0) / cells - 0.4) / time / m.ShockSpeed);
    }

    /// <summary>速さ flow で動く固体の中を伝わる弾性波の、止まっている人から見た速さと、速度の合成則による値。</summary>
    /// <param name="shear">横波か。false なら縦波。</param>
    /// <param name="ahead">物質の動く向きへ伝わる波か。</param>
    public static (double Speed, double Exact, double Amplitude) ElasticWave(Accelerator accelerator, double flow, bool shear, bool ahead, int cells = 64, int axis = 0)
    {
        const double size = 1e-3;
        var matter = new RelativisticMatter(4.0 / 3, 1, 0.12, 0.3);
        var own = (shear ? matter.ShearSpeed : matter.LongitudinalSpeed) * (ahead ? 1 : -1);
        var gamma = 1 / Math.Sqrt(1 - flow * flow);
        // 物質とともに動く人から見た波の数。長さの収縮と、時刻の合わせ方の違いで、止まっている人から見た数と異なる。
        var wave = 2 * Math.PI / (gamma * (1 + own * flow));
        // 変形していない時の場所。変位は size/wave · sin(波の位相)。
        double Lag(double x) => size / wave * Math.Sin(2 * Math.PI * x);
        RelativisticState Start(Vector3D p)
        {
            var x = Part(p, axis);
            var moved = -own * size * Math.Cos(2 * Math.PI * x);
            var velocity = shear ? Turned(axis, flow, moved / gamma) : Turned(axis, (flow + moved) / (1 + flow * moved), 0);
            var packed = gamma * (shear ? 1 : 1 - size * (1 + own * flow) * Math.Cos(2 * Math.PI * x));
            var density = packed * Math.Sqrt(1 - Vector3D.Dot(velocity, velocity));
            return new(density, velocity, matter.Bulk * (density - 1));
        }
        using var solver = new RelativisticSolver(accelerator, Line(axis, cells, FieldEdge.Periodic), matter, Start,
            p => p + Turned(axis, (gamma - 1) * Part(p, axis) - (shear ? 0 : Lag(Part(p, axis))), shear ? -Lag(Part(p, axis)) : 0));
        var exact = (flow + own) / (1 + flow * own);
        var time = 1 / Math.Max(0.2, Math.Abs(exact));
        var (before, after) = (Phase(solver.Read()), default((double Angle, double Size)));
        solver.Advance(time);
        after = Phase(solver.Read());
        var turned = (after.Angle - before.Angle) / (2 * Math.PI);
        var whole = exact * time;
        return ((turned + Math.Round(whole - turned)) / time, exact, after.Size / before.Size);

        (double Angle, double Size) Phase(RelativisticState[] state)
        {
            double a = 0, b = 0;
            for (var i = 0; i < cells; i++)
            {
                var (sin, cos) = Math.SinCos(2 * Math.PI * (i + 0.5) / cells);
                var v = Part(state[i].Velocity, shear ? axis + 1 : axis);
                (a, b) = (a + v * cos, b + v * sin);
            }
            return (Math.Atan2(b, a), Math.Sqrt(a * a + b * b));
        }
    }

    /// <summary>
    /// ベルの宇宙船。物質のどの場所も、止まっている人から見て同時に同じ力で押す。止まっている人から見た長さは変わらないので、
    /// 物質とともに動く人から見ると、ローレンツ因子の倍率で引き延ばされ、張力が増える。
    /// </summary>
    /// <returns>ローレンツ因子と、解析力学から求めた値。張力を無視した時のローレンツ因子。</returns>
    public static (double Gamma, double Exact, double Loose) Spaceship(Accelerator accelerator, double time = 1.5)
    {
        var matter = new RelativisticMatter(4.0 / 3, 1, 0.12, 0.3);
        using var solver = new RelativisticSolver(accelerator, new(4, 1, 1, 0.25, Ring), matter, _ => new(1, Vector3D.Zero, 0)) { Thrust = new(1, 0, 0) };
        solver.Advance(time, 0.02);

        // 長さを保って動く物質のラグランジアンは −（ともに動く人から見たエネルギー密度）。運動量はその速度の微分で、力 × 時間に等しい。
        double Energy(double v)
        {
            var (density, along) = (Math.Sqrt(1 - v * v), 1 - v * v);
            var (r, k) = (matter.HeatRatio, matter.Bulk);
            // 熱の出入りが無いので、p + K/γ は密度の γ 乗に比例する。
            var pressure = k / r * (Math.Pow(density, r) - 1);
            var trace = along + 2;
            return density + (pressure + k) / (r - 1) - density * k / (r - 1) + density * matter.ShearSpeed * matter.ShearSpeed / 4 * (along * along + 2 - trace * trace / 3);
        }
        double Momentum(double v) => (Energy(v - 1e-5) - Energy(v + 1e-5)) / 2e-5;
        var (low, high) = (0.0, 0.9999);
        for (var i = 0; i < 100; i++)
        {
            var middle = (low + high) / 2;
            if (Momentum(middle) < time) low = middle;
            else high = middle;
        }
        return (solver.Read()[0].Gamma, 1 / Math.Sqrt(1 - low * low), Math.Sqrt(1 + time * time));
    }

    /// <summary>円柱の形の熱い気体が、まわりへ広がる。軸のまわりに一様とした計算と、同じ物を直線の座標の2次元で解いた計算を比べる。</summary>
    /// <returns>軸からの距離ごとの、軸対称の計算の密度と圧力と、直線の座標での平均とのずれ（最大の値に対する割合の平均）。</returns>
    public static (double Density, double Pressure) CylinderBlast(Accelerator accelerator, int cells = 100, double time = 0.4)
    {
        static RelativisticState Start(double r) => r < 0.4 ? new(4, Vector3D.Zero, 8) : new(1, Vector3D.Zero, 0.1);
        var open = (FieldEdge.Open, FieldEdge.Open, FieldEdge.Open);
        var h = 1.0 / cells;
        // 境目の格子は、面積で平均した値から始める。
        RelativisticState Mean(Func<double, double, double> away)
        {
            var inside = 0;
            for (var a = 0; a < 16; a++)
                for (var b = 0; b < 16; b++)
                    inside += away((a + 0.5) / 16 - 0.5, (b + 0.5) / 16 - 0.5) < 0.4 ? 1 : 0;
            var (x, y) = (Start(0), Start(1));
            return new(y.Density + (x.Density - y.Density) * inside / 256, Vector3D.Zero, y.Pressure + (x.Pressure - y.Pressure) * inside / 256);
        }
        using var round = new RelativisticSolver(accelerator, new(cells, 1, 1, h, open), new(5.0 / 3), p => Mean((a, _) => p.X + a * h), nozzle: new(0, 0));
        using var flat = new RelativisticSolver(accelerator, new(2 * cells, 2 * cells, 1, h, open), new(5.0 / 3), p => Mean((a, b) => Math.Sqrt(Math.Pow(p.X - 1 + a * h, 2) + Math.Pow(p.Y - 1 + b * h, 2))));
        round.Advance(time);
        flat.Advance(time);
        var (thin, wide) = (round.Read(), flat.Read());
        var sums = new (double Density, double Pressure, int Count)[cells];
        for (var i = 0; i < wide.Length; i++)
        {
            var r = Math.Sqrt(Math.Pow((i % (2 * cells) + 0.5) * h - 1, 2) + Math.Pow((i / (2 * cells) + 0.5) * h - 1, 2));
            if ((int)(r / h) is var k && k < cells)
                sums[k] = (sums[k].Density + wide[i].Density, sums[k].Pressure + wide[i].Pressure, sums[k].Count + 1);
        }
        return (Enumerable.Range(0, cells).Average(k => Math.Abs(thin[k].Density - sums[k].Density / sums[k].Count)) / thin.Max(s => s.Density),
            Enumerable.Range(0, cells).Average(k => Math.Abs(thin[k].Pressure - sums[k].Pressure / sums[k].Count)) / thin.Max(s => s.Pressure));
    }

    /// <summary>細い噴流が、止まった気体を押し分けて進む。先端の速さを、先端の両側で運動量がつり合うとした値（Martí ほか 1997）と比べる。</summary>
    /// <param name="gamma">噴流のローレンツ因子。</param>
    /// <param name="light">噴流の密度 ÷ まわりの密度。</param>
    /// <param name="mach">噴流の速さ ÷ 噴流の中の音の速さ。</param>
    /// <param name="cells">噴流の半径あたりの格子の数。</param>
    public static (double Speed, double Expected) JetHead(Accelerator accelerator, double gamma, double light, double mach, int cells = 8, double until = 12)
    {
        const double ratio = 5.0 / 3;
        var speed = Math.Sqrt(1 - 1 / (gamma * gamma));
        // 音の速さから圧力を求める。まわりの圧力も同じとする。
        var sound = Math.Pow(speed / mach, 2);
        var pressure = light * sound / (ratio * (1 - sound / (ratio - 1)));
        double Heavy(double density) => density + ratio / (ratio - 1) * pressure;
        var balance = Heavy(light) * gamma * gamma / Heavy(1);
        var expected = speed * Math.Sqrt(balance) / (1 + Math.Sqrt(balance));
        var grid = new FieldGrid(6 * cells, (int)(1.3 * until) * cells, 1, 1.0 / cells, (FieldEdge.Open, FieldEdge.Open, FieldEdge.Open));
        using var solver = new RelativisticSolver(accelerator, grid, new(ratio), p => p.X < 1 && p.Y < 2.0 / cells ? new(light, new(0, speed, 0), pressure) : new(1, Vector3D.Zero, pressure), nozzle: new(cells, 2));
        double Head()
        {
            var shares = solver.Shares();
            for (var k = grid.Y - 1; k > 0; k--)
                if (shares[grid.Index(0, k, 0)] > 0.5)
                    return (k + 1) * grid.Spacing;
            return 0;
        }
        var end = until / expected;
        solver.Advance(end / 3);
        var from = Head();
        solver.Advance(end);
        return ((Head() - from) / (end * 2 / 3), expected);
    }
}
