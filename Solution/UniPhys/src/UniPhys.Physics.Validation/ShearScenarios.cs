using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>回る円盤の小さな一部分で、弱い磁場が乱れを育てる速さ（磁気回転不安定性、MRI）。ブラックホールのまわりの気体と同じソルバで解く。</summary>
/// <remarks>
/// 円盤とともに回る座標では、遠心力と重力の差、コリオリの力が働く。その2つを、計量の時間の成分と、時間と空間の混ざった成分として与える（Hill の近似）。
/// ソルバには何も足さないので、曲がった時空の中で力が働く部分と、磁場の部分を同時に確かめられる。
/// 座標は、1 が中心から外への向き x、2 が円盤に垂直な向き z、3 が回る向き y。光速は 1。
/// </remarks>
public static class ShearScenarios
{
    /// <summary>磁場の波が伝わる速さ。光速より十分遅く、FP32 の桁に埋もれない大きさにする。</summary>
    private const double alfven = 0.005, sound = 0.02;

    /// <summary>理論の育つ速さ ÷ 回る角速度。wave は、波数 × 磁場の波の速さ ÷ 角速度（Balbus–Hawley 1991）。安定なら 0。</summary>
    public static double Rate(double wave)
    {
        var w = wave * wave;
        return Math.Sqrt(Math.Max(0, (-(2 * w + 1) + Math.Sqrt((2 * w + 1) * (2 * w + 1) - 4 * w * (w - 3))) / 2));
    }

    /// <summary>育つ速さの測定値 ÷ 角速度。</summary>
    /// <param name="cells">1波長の格子の数。</param>
    /// <param name="time">測る時間 × 角速度。</param>
    public static double Growth(Accelerator accelerator, double wave, int cells = 32, double time = 1.5)
    {
        const double ratio = 5.0 / 3, size = 0.02;
        // z の範囲を1波長とする。
        var k = 2 * Math.PI;
        var spin = k * alfven / wave;
        var space = new CurvedSpace((x, _) => new double[,] { { -(1 - 3 * spin * spin * x * x), 0, 0, 2 * spin * x }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 }, { 2 * spin * x, 0, 0, 1 } });
        // 端の乱れが、測る間に中央へ届かない幅にする。
        var half = (sound + alfven) * 1.5 * time / spin + 0.5;
        var wide = 2 * (int)Math.Ceiling(half * cells / 4);
        var grid = new CurvedGrid(wide, cells, 1, new(-half, 0, 0), new(half, 1, 1), (CurvedEdge.Fixed, CurvedEdge.Fixed), (CurvedEdge.Periodic, CurvedEdge.Periodic));
        var pressure = sound * sound / ratio;
        var heavy = 1 + ratio / (ratio - 1) * pressure;
        var field = alfven * Math.Sqrt(heavy);
        // 理論の形の乱れから始める。前と横へのずれの比は、運動方程式で決まる。
        var s = Rate(wave);
        var aside = s > 0 ? (s * s + wave * wave - 3) / (2 * s) : 0;
        var shift = size / k;
        CurvedPlasmaState Start(Vector3D p)
        {
            var (sin, cos) = Math.SinCos(k * p.Y);
            var x = shift * sin;
            var v = new Vector3D(s * spin * x, 0, -1.5 * spin * p.X + s * spin * aside * x + 1.5 * spin * x);
            // 回る座標での速さを、4元速度に直す。
            var g = space.At(p.X, p.Y);
            var up = 1 / Math.Sqrt(-(g[0, 0] + 2 * g[0, 3] * v.Z + Vector3D.Dot(v, v)));
            return new(1, pressure / (ratio - 1), CurvedScenarios.Relative(space, p.X, p.Y, v * up), new(field * size * cos, field, field * size * aside * cos));
        }
        using var solver = new CurvedPlasmaSolver(accelerator, space, grid, Start, ratio);
        double Size()
        {
            var (a, b) = (0.0, 0.0);
            var state = solver.Read();
            for (var j = 0; j < cells; j++)
                for (var i = wide / 2 - 1; i <= wide / 2; i++)
                {
                    var (sin, cos) = Math.SinCos(k * grid.Center(i, j, 0).Y);
                    (a, b) = (a + state[j * wide + i].Magnetic.X * cos, b + state[j * wide + i].Magnetic.X * sin);
                }
            return Math.Sqrt(a * a + b * b);
        }
        // 始まりのわずかな乱れが収まってから測る。
        solver.Advance(0.2 * time / spin);
        var (begin, first) = (solver.Time, Size());
        solver.Advance(0.8 * time / spin);
        return Math.Log(Size() / first) / ((solver.Time - begin) * spin);
    }
}
