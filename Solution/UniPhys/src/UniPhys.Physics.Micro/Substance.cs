using UniPhys.Core;

namespace UniPhys.Physics.Micro;

/// <summary>粒子で表す物質。SI 単位。</summary>
/// <param name="Kinds">含まれる粒子の種類。電荷は電気素量を単位とする。</param>
/// <param name="Radii">描く時の半径。種類の順。</param>
/// <param name="Colors">描く時の色。null なら物体の色。</param>
/// <param name="Cell">結晶の1周期の辺の長さ。絶対零度で圧力が 0 になる値。</param>
/// <param name="Sites">1周期の中の粒子の位置（辺の長さを1とする）と種類。</param>
public sealed record Substance(ParticleKind[] Kinds, double[] Radii, Vector3D?[] Colors, double Cell, (Vector3D At, int Kind)[] Sites)
{
    public const double AtomicMass = 1.66053906660e-27, ElectronVolt = 1.602176634e-19, Boltzmann = 1.380649e-23, Planck = 6.62607015e-34;
    private const double angstrom = 1e-10, calorie = 4184 / 6.02214076e23;

    private static readonly (Vector3D, int)[] cubic = [(new(0, 0, 0), 0), (new(0.5, 0.5, 0), 0), (new(0.5, 0, 0.5), 0), (new(0, 0.5, 0.5), 0)];

    public static readonly IReadOnlyDictionary<string, Substance> All = new Dictionary<string, Substance>
    {
        // Lennard-Jones の係数は Ashcroft–Mermin の表 20.2（固体の希ガス）。
        ["neon"] = Noble(20.180, 2.74, 0.0031),
        ["argon"] = Noble(39.948, 3.40, 0.0104),
        ["krypton"] = Noble(83.798, 3.65, 0.0140),
        ["xenon"] = Noble(131.293, 3.98, 0.0200),
        // 反発と引力の係数は Joung–Cheatham（2008）の SPC/E 用。電荷は ±1。半径はイオン半径（Shannon）。
        ["salt"] = Salt(),
    };

    /// <summary>波として動かす粒子の質量。</summary>
    public static readonly IReadOnlyDictionary<string, double> WaveMass = new Dictionary<string, double>
    {
        ["electron"] = 9.1093837e-31, ["neutron"] = 1.67492750e-27, ["helium"] = 4.002602 * AtomicMass, ["sodium"] = 22.989769 * AtomicMass, ["rubidium"] = 86.909181 * AtomicMass,
    };

    /// <summary>1周期の質量。</summary>
    public double CellMass => Sites.Sum(s => Kinds[s.Kind].Mass);

    private static Substance Noble(double mass, double size, double well)
    {
        var kind = new ParticleKind(mass * AtomicMass, size * angstrom, well * ElectronVolt);
        // 面心立方格子で、1粒子あたり 2ε[A₁₂(σ/r)¹² − A₆(σ/r)⁶] が最小になる隣との距離（A₁₂ = 12.13、A₆ = 14.45）。
        var nearest = Math.Pow(2 * 12.13188 / 14.45392, 1.0 / 6) * kind.Size;
        return new([kind], [nearest / 2], [null], nearest * Math.Sqrt(2), cubic);
    }

    private static Substance Salt()
    {
        var toSize = 2 / Math.Pow(2, 1.0 / 6) * angstrom;
        (Vector3D, int)[] sites = [.. cubic, .. cubic.Select(c => (c.Item1 + new Vector3D(0.5, 0, 0), 1))];
        return new([new(22.990 * AtomicMass, 1.212 * toSize, 0.3526418 * calorie, 1), new(35.453 * AtomicMass, 2.711 * toSize, 0.0127850 * calorie, -1)],
            [1.02 * angstrom, 1.81 * angstrom], [new(0.55, 0.3, 0.85), new(0.25, 0.75, 0.3)], 5.72 * angstrom, sites);
    }
}
