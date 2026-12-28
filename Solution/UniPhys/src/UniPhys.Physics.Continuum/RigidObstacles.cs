using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>剛体のソルバの物体を、弾性体が触れる相手として見せる。</summary>
/// <param name="bodies">motion と同じ並びの物体。</param>
/// <param name="cellSize">弾性体の格子の幅。式で表せない形の距離を、この間隔で持つ。</param>
/// <param name="remote">電気と磁気の力を受ける、剛体と弾性体。どちらも受けなければ null。</param>
/// <param name="longestStep">弾性体の時間刻みの上限 [s]。</param>
public sealed class RigidObstacles(IRigidMotion motion, IReadOnlyList<ContinuumBody> bodies, double cellSize, RemoteBodies? remote, double longestStep) : IObstacles
{
    /// <summary>初めの配置での、形の座標からワールド座標への移し方。</summary>
    private readonly Pose[] start = [.. bodies.Select(b => b.Exact?.Pose ?? new Pose((b.Min + b.Max) * 0.5, QuaternionD.Identity))];

    public IReadOnlyList<ObstacleForm> Forms { get; } = [.. bodies.Select(b =>
    {
        if (b.Exact is { } exact)
            return new ObstacleForm(exact.Shape.Form.Kind, exact.Shape.Form.Size, exact.Shape.Radius, b.Contact);
        // 大きな物体では、表面の点の数を抑える。
        var side = b.Max - b.Min;
        var spacing = Math.Max(cellSize, Math.Sqrt(2 * (side.X * side.Y + side.Y * side.Z + side.Z * side.X) / 60_000));
        return new ObstacleForm(SolidKind.Sampled, side * 0.5, side.Length / 2, b.Contact, new RigidShape(b, spacing).Samples((b.Min + b.Max) * 0.5));
    })];

    public ObstacleState State(int index)
    {
        var pose = motion.Placement(index) * start[index];
        return new(pose, motion.VelocityAt(index, pose.Position), motion.Speed(index).Angular);
    }

    public bool Present(int index) => motion.Present(index);
    public void Push(int index, Vector3D impulse, Vector3D at, Vector3D turn) => motion.Push(index, impulse, at, turn);
    public void Advance(double time)
    {
        if (remote is null)
            motion.Run(time);
        else
            remote.Advance(time);
    }
    public double LongestStep => longestStep;
    public bool Reaches => remote?.Any ?? false;
    public void Place(int soft, Vector3D center, QuaternionD turn, Vector3D velocity, Vector3D angular) => remote?.Place(soft, center, turn, velocity, angular);
    public (Vector3D Force, Vector3D Moment) Remote(int soft) => remote?.Next(soft) ?? default;
    public IReadOnlyList<Attractor> Attractors() => motion.Attractors();
}
