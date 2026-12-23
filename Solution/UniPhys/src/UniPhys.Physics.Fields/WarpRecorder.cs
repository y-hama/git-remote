using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>計算した時空から、光の道すじを決める量を取り出し、光が通り抜ける間だけためておく。</summary>
/// <remarks>
/// 光がブラックホールのそばを通り抜ける間にも、ブラックホールは動く。曲がりを正しく追うには、その間の時空がすべて要る。
/// 計算に使う座標は、遠くの時空の式の座標とずれていくので、つなぐ時は、座標によらない表面積で比べる。
/// </remarks>
public sealed class WarpRecorder
{
    /// <summary>重力で光が遅れる時間 [GM/c³]。中心のそばから格子の端までの、片道の分。</summary>
    private const double late = 5;

    private readonly SpacetimeGrid from;
    private readonly WarpedGrid grid;
    private readonly double reach, mass, turn;
    private readonly List<WarpedFrame> frames = [];

    /// <param name="reach">格子の値を使う半径。</param>
    /// <param name="turn">全体の角運動量。向きは z 軸。</param>
    public WarpRecorder(SpacetimeGrid from, double reach, double mass, double turn)
    {
        (this.from, this.reach, this.mass, this.turn) = (from, reach, mass, turn);
        var places = new float[2 * WarpedGrid.Steps];
        for (var i = 0; i < WarpedGrid.Steps; i++)
        {
            var place = reach * WarpedSpace.Margin * i / (WarpedGrid.Steps - 1);
            (places[i], places[WarpedGrid.Steps + i]) = ((float)from.IndexOf(place, 0), (float)from.IndexOf(place, 2));
        }
        // 最も外の位置を囲む点まで。
        int Half(int direction) => Math.Min((int)Math.Ceiling(from.IndexOf(reach * WarpedSpace.Margin, direction)) + 1, from.Cells / 2 - 1);
        var (x, z) = (Half(0), Half(2));
        int Before(bool fold, int half) => fold ? 2 : half;
        var (fx, fy, fz) = (Before(from.MirrorX, x), Before(from.MirrorY, x), Before(from.MirrorZ, z));
        grid = new(fx + x, fy + x, fz + z, fx, fy, fz, from.MirrorX, from.MirrorY, from.MirrorZ, places);
    }

    /// <param name="read">格子の番号の点の値。番号は、解いている側の端から数える。</param>
    public void Add(double time, Func<int, int, int, SpacetimePoint> read)
    {
        const int parts = WarpedFrame.Parts;
        // なめらかにつなぐ重みを決めるのに、まわり1点ずつが余分に要る。
        var (nx, ny, nz) = (grid.X + 2, grid.Y + 2, grid.Z + 2);
        var raw = new float[nx * ny * nz * parts];
        Parallel.For(0, nz, k =>
        {
            for (var j = 0; j < ny; j++)
                for (var i = 0; i < nx; i++)
                    Fill(raw.AsSpan(((k * ny + j) * nx + i) * parts, parts), i - 1 - grid.FirstX, j - 1 - grid.FirstY, k - 1 - grid.FirstZ, read);
        });
        var values = new float[grid.X * grid.Y * grid.Z * parts];
        Parallel.For(0, grid.Z, k =>
        {
            for (var j = 0; j < grid.Y; j++)
                for (var i = 0; i < grid.X; i++)
                {
                    var (to, at) = (((k * grid.Y + j) * grid.X + i) * parts, (((k + 1) * ny + j + 1) * nx + i + 1) * parts);
                    for (var q = 0; q < parts; q++)
                    {
                        // 2次の B スプラインが、点の上で元の値を通るように、とがりの分を足しておく。
                        var c = raw[at + q];
                        var bend = raw[at + q + parts] + raw[at + q - parts] + raw[at + q + nx * parts] + raw[at + q - nx * parts] + raw[at + q + nx * ny * parts] + raw[at + q - nx * ny * parts] - 6 * c;
                        values[to + q] = c - bend / 8;
                    }
                }
        });
        var (size, growth, pace) = Sphere(raw, nx, ny, nz);
        // 表面積から決まる半径 R だけで作れる、時間の向きの矢印（児玉ベクトル）は、球に近い時空では、座標の選び方によらず、遠くの人の時計の向きになる。
        var rate = frames.Count == 0 ? 0 : (size - frames[^1].Size) / (time - frames[^1].Time);
        frames.Add(new(time, size, growth, growth / pace, rate / pace, values));
        while (frames.Count > 2 && frames[1].Time < time - 2 * (reach + late * mass))
            frames.RemoveAt(0);
    }

    /// <summary>Reach の所の球の、表面積から決まる半径と、その増え方と、α √γᵣᵣ。近くの点の値に、直線を当てはめる。</summary>
    private (double Size, double Growth, double Pace) Sphere(float[] raw, int nx, int ny, int nz)
    {
        var (weight, first, second, sum, slope, paces, tilt) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        for (var k = from.MirrorZ ? grid.FirstZ + 1 : 0; k < nz; k++)
            for (var j = from.MirrorY ? grid.FirstY + 1 : 0; j < ny; j++)
                for (var i = from.MirrorX ? grid.FirstX + 1 : 0; i < nx; i++)
                {
                    var (x, y, z) = (from.Map(i - 1 - grid.FirstX + 0.5, 0), from.Map(j - 1 - grid.FirstY + 0.5, 1), from.Map(k - 1 - grid.FirstZ + 0.5, 2));
                    var place = new Vector3D(x.Place, y.Place, z.Place);
                    var r = place.Length;
                    if (Math.Abs(r / reach - 1) > WarpedSpace.Margin - 1)
                        continue;
                    var v = raw.AsSpan(((k * ny + j) * nx + i) * WarpedFrame.Parts + 4, 6);
                    double xx = 1 + v[0], xy = v[1], xz = v[2], yy = 1 + v[3], yz = v[4], zz = 1 + v[5];
                    // 球の面積は、座標の面積の √(det γ · γⁿⁿ) 倍。n は半径の向き。
                    var n = place * (1 / r);
                    var across = xx * n.X * n.X + yy * n.Y * n.Y + zz * n.Z * n.Z + 2 * (xy * n.X * n.Y + xz * n.X * n.Z + yz * n.Y * n.Z);
                    var volume = xx * (yy * zz - yz * yz) - xy * (xy * zz - yz * xz) + xz * (xy * yz - yy * xz);
                    var size = r * Math.Pow(across / volume, 0.25);
                    var (w, away) = (x.First * y.First * z.First / (r * r), r - reach);
                    (weight, first, second, sum, slope) = (weight + w, first + w * away, second + w * away * away, sum + w * size, slope + w * away * size);
                    var pace = (1 + raw[((k * ny + j) * nx + i) * WarpedFrame.Parts]) / Math.Sqrt(across);
                    (paces, tilt) = (paces + w * pace, tilt + w * away * pace);
                }
        var growth = (weight * slope - first * sum) / (weight * second - first * first);
        var slant = (weight * tilt - first * paces) / (weight * second - first * first);
        return ((sum - growth * first) / weight, growth, (paces - slant * first) / weight);
    }

    /// <summary>今の画面を描くための時空。写る光は、中心のそばを通ってから、格子の値を使う範囲を出るまでの時間だけ前のもの。</summary>
    public WarpedSpace Space(Pose pose, double unit, double now) => new(pose, unit, reach, mass, turn, grid, [.. frames], now - reach - late * mass);

    /// <param name="i">x = 0 の面から数えた番号。負なら、裏返した側。</param>
    private void Fill(Span<float> to, int i, int j, int k, Func<int, int, int, SpacetimePoint> read)
    {
        var (half, count) = (from.Cells / 2, new[] { from.MirrorX, from.MirrorY, from.MirrorZ });
        (int Cell, double Sign) Find(int index, int d) => count[d] ? index < 0 ? (-1 - index, -1) : (index, 1) : (index + half, 1);
        var ((a, sx), (b, sy), (c, sz)) = (Find(i, 0), Find(j, 1), Find(k, 2));
        var p = read(a, b, c);
        var g = p.Shape;
        // 体積 1 の行列の逆は、余因子の行列。
        Span<double> values =
        [
            p.Lapse - 1, sx * p.Shift.X, sy * p.Shift.Y, sz * p.Shift.Z,
            p.Shrink * (g[3] * g[5] - g[4] * g[4]) - 1, sx * sy * p.Shrink * (g[2] * g[4] - g[1] * g[5]), sx * sz * p.Shrink * (g[1] * g[4] - g[2] * g[3]),
            p.Shrink * (g[0] * g[5] - g[2] * g[2]) - 1, sy * sz * p.Shrink * (g[1] * g[2] - g[0] * g[4]), p.Shrink * (g[0] * g[3] - g[1] * g[1]) - 1,
        ];
        for (var q = 0; q < values.Length; q++)
            to[q] = (float)values[q];
    }
}
