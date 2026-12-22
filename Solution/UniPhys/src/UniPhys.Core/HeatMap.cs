using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>1つの物体の温度の分布。格子の真ん中ごとの値を持つ。</summary>
/// <param name="Corner">格子の角の位置。</param>
/// <param name="Cell">格子1つの幅。</param>
/// <param name="Kelvin">温度 [K]。並びは X、Y、Z の順。物の無い格子にも、表面の温度を求められるように、近くの格子から延ばした値が入る。</param>
public sealed record TemperatureGrid(int X, int Y, int Z, Vector3D Corner, Vector3D Cell, float[] Kelvin)
{
    /// <summary>角の位置が、物体に固定した座標ではなく、ワールドの座標か。形の変わる水で使う。</summary>
    public bool IsWorld { get; init; }
}

/// <summary>温度を計算する物体の、ある時刻の温度の分布。</summary>
/// <param name="Low">再生を始めてから今までで、最も低い温度 [K]。色分けの下の端に使う。</param>
/// <param name="High">再生を始めてから今までで、最も高い温度 [K]。</param>
public sealed record HeatMap(double Low, double High, ImmutableDictionary<Guid, TemperatureGrid> Bodies)
{
    /// <summary>色分けの範囲 [K]。</summary>
    public (double Low, double High) Range(ViewSettings view) => view.HeatRange ?? (Low, High);
}
