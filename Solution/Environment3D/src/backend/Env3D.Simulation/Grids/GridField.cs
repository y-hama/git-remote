using Env3D.Core.Mathematics;

namespace Env3D.Simulation.Grids;

/// <summary>
/// 共有の格子 (設計 08 §2、S08-T01)。軸に沿った箱を Nx × Ny × Nz のセルに分け、名前付きの量 (チャンネル) をセルごとに持つ。
/// 統計量 (S08)・流体 (S09)・場と可視化 (S11) が使う。セル (i, j, k) の中心は Origin + (i + ½, j + ½, k + ½) h。
/// 粒子の量はセルの中心の間で線形に配分する (CIC: 雲の中の粒子法)。配分も読み出しも決まった順で行うので、結果は決定的。
/// </summary>
public sealed class GridField
{
    public Vec3d Origin { get; }
    /// <summary>セルの一辺 (m)。セルは立方体。</summary>
    public double H { get; }
    public int Nx { get; }
    public int Ny { get; }
    public int Nz { get; }
    public int CellCount => Nx * Ny * Nz;
    public double CellVolume => H * H * H;

    private readonly Dictionary<string, double[]> _channels = new(StringComparer.Ordinal);

    public GridField(Vec3d origin, double h, int nx, int ny, int nz)
    {
        if (!(h > 0) || nx < 1 || ny < 1 || nz < 1) throw new ArgumentException("格子の大きさが不正です");
        Origin = origin; H = h; Nx = nx; Ny = ny; Nz = nz;
    }

    /// <summary>
    /// 点の集まりを囲む格子を作る (いちばん長い辺を n セル、立方体のセル)。周りに margin セルの余白を足す
    /// (CIC の配分が外にこぼれないように)。点がなければ原点の 1 m の箱。
    /// </summary>
    public static GridField Fit(IReadOnlyList<Vec3d> points, int n = 64, int margin = 1)
    {
        if (n < 1) throw new ArgumentOutOfRangeException(nameof(n));
        if (points.Count == 0) return new GridField(new Vec3d(-0.5, -0.5, -0.5), 1.0 / n, n, n, n);
        var lo = points[0]; var hi = points[0];
        foreach (var p in points)
        {
            lo = new Vec3d(Math.Min(lo.X, p.X), Math.Min(lo.Y, p.Y), Math.Min(lo.Z, p.Z));
            hi = new Vec3d(Math.Max(hi.X, p.X), Math.Max(hi.Y, p.Y), Math.Max(hi.Z, p.Z));
        }
        var d = hi - lo;
        double size = Math.Max(d.X, Math.Max(d.Y, d.Z));
        if (!(size > 0)) size = Math.Max(1e-9, Math.Abs(lo.X) * 1e-6 + 1e-9);
        double h = size / n;
        int Cells(double e) => Math.Max(1, (int)Math.Ceiling(e / h - 1e-9)) + 2 * margin;
        return new GridField(lo - new Vec3d(margin * h, margin * h, margin * h), h, Cells(d.X), Cells(d.Y), Cells(d.Z));
    }

    public int Index(int i, int j, int k) => (k * Ny + j) * Nx + i;

    public Vec3d CellCenter(int i, int j, int k) => Origin + new Vec3d((i + 0.5) * H, (j + 0.5) * H, (k + 0.5) * H);

    /// <summary>名前のチャンネル (なければ 0 で作る)。</summary>
    public double[] Channel(string name)
    {
        if (!_channels.TryGetValue(name, out var a)) _channels[name] = a = new double[CellCount];
        return a;
    }

    public bool Has(string name) => _channels.ContainsKey(name);
    public IEnumerable<string> ChannelNames => _channels.Keys;

    /// <summary>点を含むセル (外なら false)。</summary>
    public bool TryCell(Vec3d p, out int i, out int j, out int k)
    {
        var r = (p - Origin) / H;
        i = (int)Math.Floor(r.X); j = (int)Math.Floor(r.Y); k = (int)Math.Floor(r.Z);
        return i >= 0 && j >= 0 && k >= 0 && i < Nx && j < Ny && k < Nz;
    }

    /// <summary>
    /// CIC の重み: 点 p を囲む 8 つのセルの中心の番号と重み (和は 1) を sink に渡す。格子の外にはみ出したセルは渡さない
    /// (その分の重みは失われる。Fit の余白があれば起きない)。
    /// </summary>
    public void Weights(Vec3d p, Action<int, double> sink)
    {
        var r = (p - Origin) / H - new Vec3d(0.5, 0.5, 0.5);
        int i0 = (int)Math.Floor(r.X), j0 = (int)Math.Floor(r.Y), k0 = (int)Math.Floor(r.Z);
        double fx = r.X - i0, fy = r.Y - j0, fz = r.Z - k0;
        for (int c = 0; c < 8; c++)
        {
            int i = i0 + (c & 1), j = j0 + ((c >> 1) & 1), k = k0 + ((c >> 2) & 1);
            if (i < 0 || j < 0 || k < 0 || i >= Nx || j >= Ny || k >= Nz) continue;
            double w = ((c & 1) != 0 ? fx : 1 - fx) * (((c >> 1) & 1) != 0 ? fy : 1 - fy) * (((c >> 2) & 1) != 0 ? fz : 1 - fz);
            if (w != 0) sink(Index(i, j, k), w);
        }
    }

    /// <summary>量 value を点 p から CIC で channel に足す (全体の和は保たれる)。</summary>
    public void Deposit(string channel, Vec3d p, double value)
    {
        var a = Channel(channel);
        Weights(p, (c, w) => a[c] += w * value);
    }

    /// <summary>チャンネルの値を点 p で三重線形に補間する (CIC の配分と対の読み出し)。</summary>
    public double Sample(string channel, Vec3d p)
    {
        var a = Channel(channel);
        double s = 0;
        Weights(p, (c, w) => s += w * a[c]);
        return s;
    }

    /// <summary>チャンネルの全セルの和。</summary>
    public double Sum(string channel) => Channel(channel).Sum();
}
