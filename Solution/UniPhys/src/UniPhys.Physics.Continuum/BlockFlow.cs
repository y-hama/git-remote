using ILGPU.Runtime;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// <see cref="BlockGrid"/> の上の、壁に囲まれた非圧縮で粘性の無い流れ。速度と圧力の勾配は格子の中心に持つ。
/// 1ステップは、面の速度の半ステップ先の予測 → 面の速度から発散を除く（<see cref="BlockPoisson"/>）→ 運動量を風上の予測値で運ぶ（保存形）。
/// </summary>
/// <remarks>長さは最も細かい格子の幅を 1 とする。圧力以外の計算は、今は C# の直列のループ（GPU のカーネルにはしていない）。</remarks>
public sealed class BlockFlow : IDisposable
{
    private readonly BlockPoisson pressure;
    private readonly (int X, int Y, int Z, int Size)[] cells;
    private readonly BlockPoisson.Face[] faces;
    /// <summary>面の中心の位置。</summary>
    private readonly float[] at;
    private readonly float[][] q, gradient, slope, rate;
    private readonly float[] normal, before;
    private readonly float tolerance;

    public BlockGrid Grid { get; }
    /// <summary>直近のステップの、圧力の反復の回数。</summary>
    public int Iterations => pressure.Spent.Iterations;
    /// <summary>直近のステップの、大きさの違う格子の間のずらす分を解き直した回数。</summary>
    public int Corrections => pressure.Spent.Corrections;
    public double Residual => pressure.Residual;

    public BlockFlow(Accelerator accelerator, BlockGrid grid, Func<double, double, double, (double X, double Y, double Z)> velocity, float tolerance = 1e-3f)
    {
        (Grid, this.tolerance) = (grid, tolerance);
        pressure = new(accelerator, grid, openTop: false) { Warm = true };
        cells = [.. grid.Each()];
        faces = [.. pressure.Faces];
        at = new float[3 * faces.Length];
        for (var f = 0; f < faces.Length; f++)
        {
            var (low, high, axis, _) = faces[f];
            var small = cells[low].Size <= cells[high].Size ? low : high;
            for (var t = 0; t < 3; t++)
                at[3 * f + t] = Center(small, t) + (t == axis ? (small == low ? 0.5f : -0.5f) * cells[small].Size : 0);
        }
        float[][] New(int n) => [.. Enumerable.Range(0, n).Select(_ => new float[cells.Length])];
        (q, gradient, slope, rate) = (New(3), New(3), New(9), New(3));
        (normal, before) = (new float[faces.Length], new float[faces.Length]);
        for (var i = 0; i < cells.Length; i++)
        {
            var v = velocity(Center(i, 0), Center(i, 1), Center(i, 2));
            (q[0][i], q[1][i], q[2][i]) = ((float)v.X, (float)v.Y, (float)v.Z);
        }
    }

    private float Center(int i, int axis) => (axis == 0 ? cells[i].X : axis == 1 ? cells[i].Y : cells[i].Z) + cells[i].Size * 0.5f;

    /// <summary>両側の隣（細かければ面積の重みの平均）の値と位置の差で、勾配を求める。壁では、壁に垂直な成分を折り返す。</summary>
    private void Slopes()
    {
        var area = new float[6 * cells.Length];
        var place = new float[6 * cells.Length];
        var value = new float[18 * cells.Length];
        foreach (var (low, high, axis, a) in faces)
        {
            var (l, h) = (6 * low + 2 * axis + 1, 6 * high + 2 * axis);
            area[l] += a;
            area[h] += a;
            place[l] += a * Center(high, axis);
            place[h] += a * Center(low, axis);
            for (var c = 0; c < 3; c++)
            {
                value[3 * l + c] += a * q[c][high];
                value[3 * h + c] += a * q[c][low];
            }
        }
        Span<float> x = stackalloc float[2], v = stackalloc float[2];
        for (var i = 0; i < cells.Length; i++)
            for (var axis = 0; axis < 3; axis++)
                for (var c = 0; c < 3; c++)
                {
                    for (var way = 0; way < 2; way++)
                    {
                        var s = 6 * i + 2 * axis + way;
                        if (area[s] > 0)
                            (x[way], v[way]) = (place[s] / area[s], value[3 * s + c] / area[s]);
                        else
                            (x[way], v[way]) = (Center(i, axis) + (way * 2 - 1) * cells[i].Size, c == axis ? -q[c][i] : q[c][i]);
                    }
                    slope[3 * c + axis][i] = (v[1] - v[0]) / (x[1] - x[0]);
                }
    }

    /// <summary>格子 i の値を、面の中心へ半ステップ先まで予測する。</summary>
    private float Predict(int i, int c, int f, float dt, bool pushed)
    {
        var value = q[c][i];
        for (var t = 0; t < 3; t++)
            value += slope[3 * c + t][i] * (at[3 * f + t] - Center(i, t) - 0.5f * dt * q[t][i]);
        return pushed ? value - 0.5f * dt * gradient[c][i] : value;
    }

    public void Step(float dt)
    {
        Slopes();
        for (var f = 0; f < faces.Length; f++)
        {
            var (low, high, axis, _) = faces[f];
            normal[f] = before[f] = 0.5f * (Predict(low, axis, f, dt, false) + Predict(high, axis, f, dt, false));
        }
        pressure.Project(normal, tolerance);
        // 面で引いた量は、半ステップ分の圧力の勾配。格子の両側の面の平均を、中心の勾配にする。
        foreach (var g in gradient)
            Array.Clear(g);
        for (var f = 0; f < faces.Length; f++)
        {
            var (low, high, axis, area) = faces[f];
            var taken = area * (before[f] - normal[f]);
            gradient[axis][low] += taken;
            gradient[axis][high] += taken;
        }
        for (var i = 0; i < cells.Length; i++)
            for (var c = 0; c < 3; c++)
                gradient[c][i] /= cells[i].Size * cells[i].Size * dt;
        foreach (var r in rate)
            Array.Clear(r);
        for (var f = 0; f < faces.Length; f++)
        {
            var (low, high, _, area) = faces[f];
            var from = normal[f] > 0 ? low : high;
            for (var c = 0; c < 3; c++)
            {
                var flux = area * normal[f] * Predict(from, c, f, dt, true);
                rate[c][low] -= flux;
                rate[c][high] += flux;
            }
        }
        for (var i = 0; i < cells.Length; i++)
        {
            float s = cells[i].Size;
            for (var c = 0; c < 3; c++)
                q[c][i] += dt * (rate[c][i] / (s * s * s) - gradient[c][i]);
        }
    }

    /// <summary>最も細かい格子の並びの、軸 component の速度（粗い格子は一次の再構成）。</summary>
    public float[] Fine(int component)
    {
        Slopes();
        var (nx, ny, nz) = (Grid.X * BlockGrid.Side, Grid.Y * BlockGrid.Side, Grid.Z * BlockGrid.Side);
        var fine = new float[nx * ny * nz];
        for (var i = 0; i < cells.Length; i++)
        {
            var (cx, cy, cz, size) = cells[i];
            for (var z = 0; z < size; z++)
                for (var y = 0; y < size; y++)
                    for (var x = 0; x < size; x++)
                        fine[((cz + z) * ny + cy + y) * nx + cx + x] = q[component][i]
                            + slope[3 * component][i] * (x + 0.5f - size * 0.5f)
                            + slope[3 * component + 1][i] * (y + 0.5f - size * 0.5f)
                            + slope[3 * component + 2][i] * (z + 0.5f - size * 0.5f);
        }
        return fine;
    }

    public void Dispose() => pressure.Dispose();
}
