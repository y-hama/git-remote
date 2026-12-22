using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>物体の表面の1片。</summary>
/// <param name="Cell">片を持つ格子の番号（HeatShape.Cells の順）。</param>
/// <param name="Point">片の真ん中。</param>
/// <param name="Normal">外へ向かう向き。長さ1。</param>
public readonly record struct HeatPatch(int Cell, Vector3D Point, Vector3D Normal, double Area);

/// <summary>熱を解くための、物体の形。格子ごとの体積、面を通る面積、表面で表す。</summary>
/// <remarks>階段状に数えないので、曲面でも、格子に沿った平らな面や角でも、表面の面積が合う。</remarks>
public sealed class HeatShape
{
    /// <summary>物の境目がある格子を、1辺で幾つに分けて数えるか。粗いと、表面の面積が足りなくなる（4つなら球で 4%、12 なら 1%）。</summary>
    private const int parts = 12;
    /// <summary>格子に物の境目があるかを、1辺で幾つおきの点で調べるか。</summary>
    private const int probes = 4;
    /// <summary>格子の面のすぐ内側を調べる時の、面からの距離。格子の幅を1とする。</summary>
    private const double skin = 1e-6;

    private readonly HeatGrid grid;
    private readonly Func<Vector3D, HeatMaterial?> material;

    public HeatShape(HeatBody body)
    {
        (grid, material) = (body.Grid, body.Material);
        var found = new (double Room, HeatMaterial Mean, Vector3D Middle)[grid.Cells];
        // 格子の6つの面のうち、物が占める割合。面のすぐ内側で数える。
        var open = new double[grid.Cells * 6];
        Parallel.For(0, grid.Z, z =>
        {
            for (var y = 0; y < grid.Y; y++)
                for (var x = 0; x < grid.X; x++)
                {
                    var (i, corner) = (grid.Index(x, y, z), new Vector3D(x, y, z));
                    if (IsUniform(corner))
                    {
                        if (material(grid.At(corner + Vector3D.One * 0.5)) is not { } only)
                            continue;
                        found[i] = (1, only, Vector3D.One * 0.5);
                        open.AsSpan(6 * i, 6).Fill(1);
                        continue;
                    }
                    found[i] = Count(corner);
                    for (var side = 0; side < 6 && found[i].Room > 0; side++)
                        open[6 * i + side] = Share(corner, side);
                }
        });
        Ids = new int[grid.Cells];
        var made = 0;
        for (var i = 0; i < grid.Cells; i++)
            Ids[i] = found[i].Room > 0 ? made++ : -1;
        Cells = new HeatCell<double>[made];
        var patches = new List<HeatPatch>();
        var room = grid.Cell.X * grid.Cell.Y * grid.Cell.Z;
        for (var i = 0; i < grid.Cells; i++)
        {
            if (Ids[i] < 0)
                continue;
            var (fill, m, middle) = found[i];
            var (corner, place) = (new Vector3D(i % grid.X, i / grid.X % grid.Y, i / (grid.X * grid.Y)), new[] { i % grid.X, i / grid.X % grid.Y, i / (grid.X * grid.Y) });
            var cell = new HeatCell<double> { Capacity = m.Density * m.Capacity * fill * room, Latent = m.Density * m.Latent * fill * room, Melting = m.Melting, Glow = m.Emissivity * HeatMaterial.Radiation, Outside = body.Outside.Temperature, Transfer = body.Outside.Transfer };
            var (paths, near) = (new double[6], new int[6]);
            // 表面を通る熱は、物の真ん中から表面までの距離に反比例する。
            var (surface, ease, cut) = (0.0, 0.0, Vector3D.Zero);
            for (var side = 0; side < 6; side++)
            {
                var (axis, up) = (side / 2, side % 2);
                var face = room / Along(grid.Cell, axis);
                var own = open[6 * i + side];
                cut += Unit(axis) * ((up == 0 ? -own : own) * face);
                var inside = up == 0 ? Along(middle, axis) : 1 - Along(middle, axis);
                var (stride, size) = axis == 0 ? (1, grid.X) : axis == 1 ? (grid.X, grid.Y) : (grid.X * grid.Y, grid.Z);
                var other = place[axis] + 2 * up - 1 is var at && at >= 0 && at < size ? i + (2 * up - 1) * stride : -1;
                var shared = other >= 0 && Ids[other] >= 0 ? Math.Min(own, open[6 * other + (side ^ 1)]) : 0;
                if (shared > 0 && m.Conductivity > 0 && found[other].Mean.Conductivity > 0)
                {
                    // 隣との間は、それぞれの物の真ん中から境の面まで進む。欠けた格子では、真ん中が格子の中心からずれる。
                    var beyond = up == 0 ? 1 - Along(found[other].Middle, axis) : Along(found[other].Middle, axis);
                    near[side] = Ids[other];
                    paths[side] = shared * face / (Along(grid.Cell, axis) * (inside / m.Conductivity + beyond / found[other].Mean.Conductivity));
                }
                // 格子の面にちょうど重なる表面。
                if (own - shared > 1e-9)
                    Add(Unit(axis) * (2 * up - 1), (own - shared) * face, inside * Along(grid.Cell, axis));
            }
            // 格子の中を横切る表面。閉じた面では、向きを付けた面積の和が 0 になる。
            if (cut.Length > 1e-6 * Math.Cbrt(room * room))
                Add(cut * (-1 / cut.Length), cut.Length, fill * room / (2 * cut.Length));
            (cell.Surface, cell.Depth) = (surface, ease > 0 ? surface / ease : Math.Cbrt(room) / 2 / m.Conductivity);
            (cell.Lower, cell.Upper) = (new(paths[0], paths[2], paths[4]), new(paths[1], paths[3], paths[5]));
            (cell.LowerX, cell.UpperX, cell.LowerY, cell.UpperY, cell.LowerZ, cell.UpperZ) = (near[0], near[1], near[2], near[3], near[4], near[5]);
            Cells[Ids[i]] = cell;

            void Add(Vector3D normal, double area, double depth)
            {
                surface += area;
                ease += area * m.Conductivity / depth;
                patches.Add(new(Ids[i], grid.At(corner + middle) + normal * depth, normal, area));
            }
        }
        Patches = [.. patches];
    }

    /// <summary>物がある格子だけを並べたもの。隣の番号も、この並びでの番号。</summary>
    public HeatCell<double>[] Cells { get; }
    /// <summary>格子の番号から、Cells での番号。物が無ければ −1。</summary>
    public int[] Ids { get; }
    public HeatPatch[] Patches { get; }

    /// <summary>点を含む格子の、Cells での番号。物が無ければ −1。</summary>
    public int Find(Vector3D p)
    {
        var (x, y, z) = ((int)Math.Floor(p.X / grid.Cell.X), (int)Math.Floor(p.Y / grid.Cell.Y), (int)Math.Floor(p.Z / grid.Cell.Z));
        return x < 0 || y < 0 || z < 0 || x >= grid.X || y >= grid.Y || z >= grid.Z ? -1 : Ids[grid.Index(x, y, z)];
    }

    private static double Along(Vector3D v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
    private static Vector3D Unit(int axis) => axis == 0 ? Vector3D.UnitX : axis == 1 ? Vector3D.UnitY : Vector3D.UnitZ;

    /// <summary>格子の全体が、同じ物で満たされているか、空か。</summary>
    private bool IsUniform(Vector3D corner)
    {
        HeatMaterial? kind = null;
        for (var k = 0; k < (probes + 1) * (probes + 1) * (probes + 1); k++)
        {
            var at = new Vector3D(k % (probes + 1), k / (probes + 1) % (probes + 1), k / ((probes + 1) * (probes + 1))) * ((1 - 2 * skin) / probes) + Vector3D.One * skin;
            var here = material(grid.At(corner + at));
            if (k == 0)
                kind = here;
            else if (here != kind)
                return false;
        }
        return true;
    }

    private (double Room, HeatMaterial Mean, Vector3D Middle) Count(Vector3D corner)
    {
        var (n, density, conductivity, capacity, emissivity, middle) = (0, 0.0, 0.0, 0.0, 0.0, Vector3D.Zero);
        // 融け方は、1つの物体の中で同じとする。
        var (latent, melting) = (0.0, 0.0);
        for (var k = 0; k < parts * parts * parts; k++)
        {
            var at = new Vector3D(k % parts + 0.5, k / parts % parts + 0.5, k / (parts * parts) + 0.5) * (1.0 / parts);
            if (material(grid.At(corner + at)) is not { } m)
                continue;
            n++;
            middle += at;
            density += m.Density;
            conductivity += m.Conductivity;
            capacity += m.Density * m.Capacity;
            emissivity += m.Emissivity;
            latent += m.Density * m.Latent;
            melting = m.Melting;
        }
        return n == 0 ? default : ((double)n / (parts * parts * parts), new(density / n, conductivity / n, capacity / density, emissivity / n) { Latent = latent / density, Melting = melting }, middle * (1.0 / n));
    }

    private double Share(Vector3D corner, int side)
    {
        var (axis, level, n) = (side / 2, side % 2 == 0 ? skin : 1 - skin, 0);
        for (var k = 0; k < parts * parts; k++)
        {
            var (u, v) = ((k % parts + 0.5) / parts, (k / parts + 0.5) / parts);
            var p = axis == 0 ? new Vector3D(level, u, v) : axis == 1 ? new Vector3D(u, level, v) : new Vector3D(u, v, level);
            n += material(grid.At(corner + p)) is null ? 0 : 1;
        }
        return (double)n / (parts * parts);
    }
}
