using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>物体の、描く時刻での姿勢（ワールド座標）、速度、過去の動き。動く物体の子は、親に乗って動く。</summary>
public readonly record struct Ride(Pose Pose, Vector3D Velocity, ImmutableArray<Passage> Past)
{
    public static Ride Of(Scene scene, SceneNode node)
    {
        var light = scene.View.LightSpeed ?? Spacetime.LightSpeed;
        var pose = scene.WorldPose(node.Id);
        for (SceneNode? at = node; at is not null; at = at.Parent is { } up ? scene.Nodes[up] : null)
        {
            if (at.Motion == Vector3D.Zero && at.Past.IsEmpty)
                continue;
            if (at.Id == node.Id)
                return new(pose, at.Motion, at.Past);
            var carrier = scene.WorldPose(at.Id);
            var own = carrier.Inverse() * pose;
            return new(On(carrier, at.Motion), at.Motion, [.. at.Past.Select(p => p with { Pose = On(p.Pose, p.Velocity) })]);

            // 親からの離れ方も、親と一緒に動く人が見るものなので、動く向きに縮む。
            Pose On(Pose from, Vector3D velocity)
            {
                var beta = velocity * (1 / light);
                var gamma = 1 / Math.Sqrt(1 - Vector3D.Dot(beta, beta));
                var away = from.Rotation.Rotate(own.Position);
                return new(from.Position + away - beta * (Vector3D.Dot(beta, away) * gamma / (gamma + 1)), from.Rotation * own.Rotation);
            }
        }
        return new(pose, Vector3D.Zero, []);
    }

    /// <summary>物体 target（無ければ、動かない点 point）の中心が、Pose の所から見える所。光が出た時の位置。</summary>
    public Vector3D Seen(Scene scene, Guid? target, Vector3D point)
    {
        if (target is not { } id)
            return point;
        var ride = Of(scene, scene.Nodes[id]);
        var eye = Pose.Position;
        var past = ride.Past.IsEmpty ? [new Passage(ride.Pose, ride.Velocity, 0, double.PositiveInfinity)] : ride.Past;
        var light = scene.View.LightSpeed ?? Spacetime.LightSpeed;
        foreach (var p in past)
        {
            // |away − v t| = c t を満たす、t 秒前。
            var away = p.Pose.Position - eye;
            var (v, rest) = (Vector3D.Dot(away, p.Velocity), light * light - Vector3D.Dot(p.Velocity, p.Velocity));
            var t = (-v + Math.Sqrt(v * v + rest * Vector3D.Dot(away, away))) / rest;
            if (t < p.Until)
                return p.Pose.Position - p.Velocity * Math.Max(t, p.Since);
        }
        return ride.Pose.Position;
    }
}
