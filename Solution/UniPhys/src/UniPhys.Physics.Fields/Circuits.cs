namespace UniPhys.Physics.Fields;

/// <summary>
/// 磁場を通してつながった回路の電流。変位電流を省いた Maxwell 方程式（準静的極限）で、
/// d(L I + φ)/dt = V − R I を解く。φ は、磁石のように電流が決まっているものが作る磁束。
/// </summary>
public sealed class Circuits(double[] resistance, double[] current)
{
    /// <summary>今の電流 [A]。</summary>
    public double[] Current { get; private set; } = [.. current];

    /// <summary>抵抗で熱になったエネルギーの合計 [J]。</summary>
    public double Heat { get; private set; }

    /// <summary>電源がした仕事の合計 [J]。</summary>
    public double Work { get; private set; }

    /// <summary>
    /// dt だけ進める。真ん中の時刻の電流で抵抗を数えるので、刻みが粗くても発散しない。
    /// 抵抗が 0 の回路では、貫く磁束が変わらない。返す値は、真ん中の時刻の電流。
    /// </summary>
    /// <param name="before">始めの配置のインダクタンスと、外からの磁束。</param>
    /// <param name="after">終わりの配置の値。</param>
    /// <param name="voltage">電源の電圧。</param>
    public double[] Step((double[,] Inductance, double[] Flux) before, (double[,] Inductance, double[] Flux) after, double dt, double[]? voltage = null)
    {
        var n = Current.Length;
        var (matrix, right) = (new double[n, n], new double[n]);
        for (var i = 0; i < n; i++)
        {
            right[i] = before.Flux[i] - after.Flux[i] + dt * ((voltage?[i] ?? 0) - resistance[i] * Current[i] / 2);
            for (var j = 0; j < n; j++)
            {
                matrix[i, j] = after.Inductance[i, j] + (i == j ? dt * resistance[i] / 2 : 0);
                right[i] += before.Inductance[i, j] * Current[j];
            }
        }
        var next = Solve(matrix, right);
        var middle = Current.Zip(next, (a, b) => (a + b) / 2).ToArray();
        for (var i = 0; i < n; i++)
        {
            Heat += dt * resistance[i] * middle[i] * middle[i];
            Work += dt * (voltage?[i] ?? 0) * middle[i];
        }
        Current = next;
        return middle;
    }

    /// <summary>電流が持つ磁場のエネルギー [J]。</summary>
    public double Energy(double[,] inductance)
    {
        var total = 0.0;
        for (var i = 0; i < Current.Length; i++)
            for (var j = 0; j < Current.Length; j++)
                total += inductance[i, j] * Current[i] * Current[j] / 2;
        return total;
    }

    /// <summary>対称で正の行列の連立方程式を、軸を選ばない消去で解く。</summary>
    private static double[] Solve(double[,] a, double[] b)
    {
        var n = b.Length;
        for (var k = 0; k < n; k++)
            for (var i = k + 1; i < n; i++)
            {
                var factor = a[i, k] / a[k, k];
                for (var j = k; j < n; j++)
                    a[i, j] -= factor * a[k, j];
                b[i] -= factor * b[k];
            }
        for (var i = n - 1; i >= 0; i--)
        {
            for (var j = i + 1; j < n; j++)
                b[i] -= a[i, j] * b[j];
            b[i] /= a[i, i];
        }
        return b;
    }
}
