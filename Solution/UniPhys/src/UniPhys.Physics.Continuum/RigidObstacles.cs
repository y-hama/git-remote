using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>剛体のソルバの物体を、弾性体が触れる相手として見せる。</summary>
/// <param name="bodies">solids と同じ並びの物体。</param>
/// <param name="cellSize">弾性体の格子の幅。式で表せない形の距離を、この間隔で持つ。</param>
public sealed class RigidObstacles(RigidSolver solids, IReadOnlyList<ContinuumBody> bodies, double cellSize) : IObstacles
{
    /// <summary>初めの配置での、形の座標からワールド座標への移し方。</summary>
    private readonly Pose[] start = [.. bodies.Select(b => b.Exact?.Pose ?? new Pose((b.Min + b.Max) * 0.5, QuaternionD.Identity))];

    public IReadOnlyList<ObstacleForm> Forms { get; } = [.. bodies.Select(b =>
    {
        if (b.Exact is { } exact)
            return new ObstacleForm(exact.Shape.Form.Kind, exact.Shape.Form.Size, exact.Shape.Radius, b.Contact.Friction);
        // 大きな物体では、表面の点の数を抑える。
        var side = b.Max - b.Min;
        var spacing = Math.Max(cellSize, Math.Sqrt(2 * (side.X * side.Y + side.Y * side.Z + side.Z * side.X) / 60_000));
        return new ObstacleForm(SolidKind.Sampled, side * 0.5, side.Length / 2, b.Contact.Friction, new RigidShape(b, spacing).Samples((b.Min + b.Max) * 0.5));
    })];

    public ObstacleState State(int index)
    {
        var pose = solids.Placement(index) * start[index];
        return new(pose, solids.VelocityAt(index, pose.Position), solids.Speed(index).Angular);
    }

    public void Push(int index, Vector3D impulse, Vector3D at, Vector3D turn) => solids.Push(index, impulse, at, turn);
    public void Advance(double time) => solids.Run(time);
    public IReadOnlyList<Attractor> Attractors() => solids.Attractors();
}
