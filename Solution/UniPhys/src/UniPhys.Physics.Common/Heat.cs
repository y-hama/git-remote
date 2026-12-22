using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>熱に関わる材料の性質。</summary>
/// <param name="Conductivity">熱伝導率 [W/(m·K)]。</param>
/// <param name="Capacity">1 kg を 1 K 温めるのに要る熱 [J/(kg·K)]。</param>
/// <param name="Emissivity">放射率。黒体なら 1、放射しないなら 0。</param>
public readonly record struct HeatMaterial(double Density, double Conductivity, double Capacity, double Emissivity = 0)
{
    /// <summary>ステファン–ボルツマン定数 [W/(m²·K⁴)]。</summary>
    public const double Radiation = 5.670374419e-8;

    /// <summary>温度のむらが広がる速さ [m²/s]。</summary>
    public double Diffusivity => Conductivity / (Density * Capacity);
}

/// <summary>物体の外側。一様な温度の壁に囲まれているとみなす。</summary>
/// <param name="Temperature">壁と、触れている気体や液体の温度 [K]。</param>
/// <param name="Transfer">触れている気体や液体が運ぶ熱の、温度差 1 K、面積 1 m² あたりの大きさ [W/(m²·K)]。真空なら 0。</param>
public readonly record struct HeatSurroundings(double Temperature, double Transfer = 0);

/// <summary>物体を覆う立方体の格子。座標の原点は格子の角。</summary>
public readonly record struct HeatGrid(int X, int Y, int Z, double CellSize)
{
    public int Cells => X * Y * Z;
    public int Index(int x, int y, int z) => (z * Y + y) * X + x;
    public Vector3D Center(int i) => new Vector3D(i % X + 0.5, i / X % Y + 0.5, i / (X * Y) + 0.5) * CellSize;
}
