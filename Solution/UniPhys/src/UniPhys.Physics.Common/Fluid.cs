using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>
/// 流体（SI 単位）。気体と液体を1つの状態方程式 p = (γ − 1) ρ e − γ P∞ で表す（stiffened gas）。
/// </summary>
/// <param name="Density">基準の状態の密度。</param>
/// <param name="Pressure">基準の状態の圧力。</param>
/// <param name="Gamma">1 + グリュナイゼン係数。理想気体では比熱比になる。</param>
/// <param name="SoundSpeed">基準の状態の音速。P∞ はここから決まり、理想気体では 0 になる。</param>
/// <param name="Viscosity">粘性率 μ。</param>
public sealed record FluidMaterial(double Density, double Pressure, double Gamma, double SoundSpeed, double Viscosity)
{
    /// <summary>20 ℃、1気圧の水。グリュナイゼン係数は、熱膨張率 2.07e-4 /K と比熱 4182 J/(kg·K) から求めた。</summary>
    /// <summary>気体との境目の表面張力 [N/m]。0 なら考えない。20 ℃ の水と空気では 0.0728。</summary>
    public double SurfaceTension { get; init; }

    /// <summary>20 ℃、1気圧の水。グリュナイゼン係数は、熱膨張率 2.07e-4 /K と比熱 4182 J/(kg·K) から求めた。</summary>
    public static readonly FluidMaterial Water = new(998.2, 101325, 1.109, 1482, 1.002e-3);

    public static FluidMaterial IdealGas(double density, double pressure, double gamma, double viscosity) =>
        new(density, pressure, gamma, Math.Sqrt(gamma * pressure / density), viscosity);

    /// <summary>
    /// ひずみが緩和するより速い変化で現れる、横波の速さ。ρ cs² = p + P∞ とする。
    /// </summary>
    /// <remarks>
    /// 気体では分子運動論の値 ρ cs² = p に一致する。粘りの無い流体はひずみを持たないので 0。
    /// 緩和時間は θ = μ / (ρ cs²) になり、θ より十分に遅い流れは cs によらず Navier–Stokes 方程式に従う。
    /// </remarks>
    public double ShearSpeed => Viscosity == 0 ? 0 : SoundSpeed / Math.Sqrt(Gamma);
    public double LongitudinalSpeed => Math.Sqrt(SoundSpeed * SoundSpeed + ShearSpeed * ShearSpeed * 4 / 3);
}

/// <summary>1つの点の流体の状態（SI 単位）。</summary>
/// <param name="Pressure">基準の圧力との差。</param>
public readonly record struct FluidPoint(double Density, double Pressure, Vector3D Velocity);

public enum FluidEdge
{
    /// <summary>反対側の端とつながる。</summary>
    Periodic,
    /// <summary>動かない壁。壁に触れた流体は止まる。</summary>
    Wall,
}

/// <summary>流体で満たされた計算領域。原点が下側の角で、一辺 CellSize の立方体の格子に分ける。</summary>
public sealed record FluidGrid(int X, int Y, int Z, double CellSize, FluidEdge EdgeX = FluidEdge.Periodic, FluidEdge EdgeY = FluidEdge.Periodic, FluidEdge EdgeZ = FluidEdge.Periodic)
{
    public int Cells => X * Y * Z;
    public Vector3D Center(int index) => new Vector3D(index % X + 0.5, index / X % Y + 0.5, index / (X * Y) + 0.5) * CellSize;
}

/// <summary>水の熱の性質と、始めの温度。</summary>
/// <param name="Conductivity">熱伝導率 [W/(m·K)]。</param>
/// <param name="Capacity">1 kg を 1 K 温めるのに要る熱 [J/(kg·K)]。</param>
/// <param name="Expansion">1 K 温まった時に体積が増える割合 [1/K]。</param>
/// <param name="Temperature">時刻0の温度 [K]。引数は格子の中心。</param>
/// <param name="Floor">計算領域の底の温度 [K]。null なら熱を通さない。</param>
/// <param name="Ceiling">計算領域の天井の温度 [K]。</param>
public sealed record WaterHeat(double Conductivity, double Capacity, double Expansion, Func<Vector3D, double> Temperature, double? Floor = null, double? Ceiling = null)
{
    /// <summary>水面が光として出す熱の割合と、水面の上の空気。始めの値では、水面は熱を通さない。</summary>
    public double Emissivity { get; init; }
    /// <summary>粘性率が10倍になる、温度の下がり方 [K] と、FluidMaterial の粘性率になる温度 [K]。null なら、粘性率は温度によらない。</summary>
    public (double Tenfold, double Temperature)? Thickening { get; init; }
    public HeatSurroundings Outside { get; init; }
    /// <summary>温度で変わる性質の表。null の項目は、温度によらない値（膨張率は一定）として計算する。</summary>
    public WaterCurves? Curves { get; init; }

    /// <summary>温度 temperature [K] での熱伝導率。水の無い格子（NaN）では、表を使わない値。</summary>
    public double ConductivityAt(double temperature) => Curves?.Conductivity is { } table && !double.IsNaN(temperature) ? table.At(temperature) : Conductivity;
}

/// <summary>流体の性質の、温度の表。</summary>
/// <param name="Density">密度 [kg/m³]。浮き沈みに、膨張率の代わりに使う（水の密度が 4 ℃で最も大きいことも現れる）。</param>
/// <param name="Viscosity">粘性率 [Pa·s]。</param>
/// <param name="Conductivity">熱伝導率 [W/(m·K)]。</param>
public sealed record WaterCurves(HeatCurve? Density, HeatCurve? Viscosity, HeatCurve? Conductivity);
