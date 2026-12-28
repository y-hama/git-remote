using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>物体の一部。大きさ Size の立方体の中の、体積 Volume [m³]、密度 Density [kg/m³]、速度 Velocity [m/s] の物。SI 単位、ワールド座標。</summary>
public readonly record struct MatterPiece(Vector3D Position, double Size, double Volume, double Density, Vector3D Velocity);

/// <summary>
/// 物理どうしが作用をやり取りする窓口。物体は、解き方（格子、網目、粒子）によらず一片の集まりとして見せ、
/// 相手（水、気体など）は、一片を読んで、速度の変化か、位置と密度から決まる加速度を返す。
/// </summary>
public interface IMatter
{
    /// <summary>time だけ進める。触れる相手の剛体も、同じだけ進める。</summary>
    void Advance(double time);

    /// <summary>今ある一片。</summary>
    IReadOnlyList<MatterPiece> Read();

    /// <summary>直前の <see cref="Read"/> と同じ順で、速度の変化を加える。</summary>
    void Kick(IReadOnlyList<Vector3D> changes);

    /// <summary>
    /// この後の進みで加え続ける加速度 [m/s²]。引数は位置と密度。
    /// 同じ相手（from）からの値は置き換え、違う相手の値は足し合わせる。
    /// </summary>
    void Press(object from, Func<Vector3D, double, Vector3D> acceleration);
}
