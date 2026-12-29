using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>点（ひもや網目の節点）と剛体の接触。解き方によらず使う。</summary>
public static class NodeContact
{
    /// <summary>ワールドの点 p から剛体の表面までの距離（中では負）と、外向きの法線。遠い時は、距離に大きな値を返す。</summary>
    public static (double Distance, Vector3D Normal) Surface(ObstacleForm form, in ObstacleState state, Vector3D p)
    {
        var local = state.Pose.Inverse().Transform(p);
        var (distance, normal) = form.Kind == SolidKind.Sampled ? Sampled(form.Samples!, local) : Exact(form, local);
        return (distance, state.Pose.Rotation.Rotate(normal));
    }

    private static (double, Vector3D) Exact(ObstacleForm form, Vector3D p)
    {
        var (d, n) = ObstacleDistance<double, Fp64>.Look(new() { Kind = (int)form.Kind, Size = new(form.Size.X, form.Size.Y, form.Size.Z), Axes = new() { M00 = 1, M11 = 1, M22 = 1 } }, new(p.X, p.Y, p.Z), default);
        return (d, new(n.X, n.Y, n.Z));
    }

    private static (double, Vector3D) Sampled(DistanceSamples s, Vector3D p)
    {
        double? At(Vector3D at)
        {
            var q = (at - s.Low) * (1 / s.Spacing);
            if (q.X < 0 || q.Y < 0 || q.Z < 0 || q.X >= s.X - 1 || q.Y >= s.Y - 1 || q.Z >= s.Z - 1)
                return null;
            var (i, j, k) = ((int)q.X, (int)q.Y, (int)q.Z);
            var (u, v, w) = (q.X - i, q.Y - j, q.Z - k);
            var sum = 0.0;
            for (var c = 0; c < 8; c++)
            {
                var (a, b, e) = (c & 1, c >> 1 & 1, c >> 2);
                sum += s.Values[((k + e) * s.Y + j + b) * s.X + i + a] * (a == 0 ? 1 - u : u) * (b == 0 ? 1 - v : v) * (e == 0 ? 1 - w : w);
            }
            return sum;
        }
        var h = s.Spacing / 2;
        if (At(p) is not { } d || At(p + new Vector3D(h, 0, 0)) is not { } px || At(p - new Vector3D(h, 0, 0)) is not { } mx
            || At(p + new Vector3D(0, h, 0)) is not { } py || At(p - new Vector3D(0, h, 0)) is not { } my
            || At(p + new Vector3D(0, 0, h)) is not { } pz || At(p - new Vector3D(0, 0, h)) is not { } mz)
            return (double.MaxValue, Vector3D.UnitZ);
        var gradient = new Vector3D(px - mx, py - my, pz - mz);
        return gradient.Length > 0 ? (d, gradient.Normalized()) : (double.MaxValue, Vector3D.UnitZ);
    }
}
