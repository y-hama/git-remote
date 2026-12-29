using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 周りの媒質が弾性体に働かせる力。剛体と同じ式（<see cref="Aerodynamics{T, TReal}"/>）を、変形していない形に当てはめて、
/// 重心に働く力とモーメントにする。格子で解く物体にも、格子を使わずに動かす物体にも、同じ窓口（離れた相手から受ける力）で渡す。
/// 風圧で形が変わることは表さない。
/// </summary>
public sealed partial class ElasticField
{
    private MediumData<double> medium;
    private AirShape[]? shapes;

    public void Surround(Medium around, Vector3D low, Vector3D high)
    {
        medium = AirShape.Data(around, low, high);
        shapes = around.Kind == MediumKind.Vacuum ? null : [.. bodies.Select(b => Shaped(b.Shape))];
    }

    internal static AirShape Shaped(ContinuumBody body)
    {
        if (body.Exact is var (solid, _) && solid.Form.Kind != SolidKind.Sampled)
            return AirShape.Of(solid.Form.Kind, solid.Form.Size, solid.Center, solid.Volume);
        // 式で表せない形は、囲む直方体とみなす。
        var half = (body.Max - body.Min) * 0.5;
        return AirShape.Of(SolidKind.Box, half, Vector3D.Zero, 8 * half.X * half.Y * half.Z);
    }

    /// <summary>これから time の間の媒質の力を決めて、運動量などの出入りを数える。</summary>
    private void Blow(double time)
    {
        if (shapes is null)
            return;
        foreach (var region in regions)
        foreach (var i in region.Members)
        {
            var b = bodies[i];
            if (!b.Present)
                continue;
            var coasting = region.Solver is null;
            var center = coasting ? b.Start + Shift(b) : Now(b);
            var (velocity, angular) = coasting ? (Speed(b), b.Coasting.Spin) : (b.Moving, b.Angular);
            var (low, high) = (medium.Low, medium.High);
            if (center.X > low.X && center.X < high.X && center.Y > low.Y && center.Y < high.Y && center.Z > low.Z && center.Z < high.Z)
            {
                pull.Push(i, default, default);
                continue;
            }
            var around = Aerodynamics<double, Fp64>.At(medium, center.Z);
            var relative = velocity - new Vector3D(around.Flow.X, around.Flow.Y, around.Flow.Z);
            var twist = b.Coasting.Twist;
            var turn = coasting
                ? twist.Length > 0 ? QuaternionD.FromAxisAngle(twist, twist.Length) : QuaternionD.Identity
                : b.Turn;
            if (b.Shape.Exact is var (_, pose))
                turn = (turn * pose.Rotation).Normalized();
            var (force, moment) = shapes[i].Act(turn, around, relative, angular);
            // 抵抗が強すぎて行き過ぎないように、力を求め直すまでの間で平均する。
            if (relative.Length > 0 && b.Mass > 0)
                force *= Aerodynamics<double, Fp64>.Average(force.Length * time * interval / (b.Mass * relative.Length));
            force += gravity * (-around.Density * shapes[i].Shape.Volume);
            pull.Push(i, force, moment);
            driven += new ConservedTotals(0, force * time, (Vector3D.Cross(center, force) + moment) * time, (Vector3D.Dot(force, velocity) + Vector3D.Dot(moment, angular)) * time, 0);
        }
    }
}
