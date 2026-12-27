using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>ハンドルの1回のドラッグ。常に開始時からの変化で求めるので、途中の通知が抜けても、配置の結果は同じになる。</summary>
public sealed class GizmoDrag
{
    private readonly Scene scene;
    private readonly Gizmo gizmo;
    private readonly Camera camera;
    private readonly int axis, width, height;
    private readonly double start, size;
    private readonly double snap;
    /// <summary>刻む時の、回転の刻み [rad] と拡縮の刻み。</summary>
    public const double AngleStep = Math.PI / 12, ScaleStep = 0.1;
    private double last;

    private GizmoDrag(Scene scene, Guid node, Gizmo gizmo, int axis, Camera camera, double px, double py, int width, int height, double snap)
    {
        this.snap = snap;
        (this.scene, Node, this.gizmo, this.axis, this.camera, this.width, this.height) = (scene, node, gizmo, axis, camera, width, height);
        size = gizmo.Size(camera);
        start = last = Measure(px, py) ?? 0;
    }

    public Guid Node { get; }
    /// <summary>最後の Update での、対象のワールド座標での目標。拡縮では変わらない。</summary>
    public Pose Target { get; private set; }
    /// <summary>最後の Update までに回した軸と角度。1周を超えても数え続ける。回転でなければ null。</summary>
    public (Vector3D Axis, double Angle)? Spin { get; private set; }

    /// <summary>画素の位置にハンドルがあればドラッグを始める。</summary>
    public static GizmoDrag? Begin(Scene scene, Guid node, GizmoMode mode, Camera camera, double px, double py, int width, int height, double snap = 0) =>
        Gizmo.For(scene, node, mode) is { } gizmo && gizmo.HitTest(camera, px, py, width, height) is { } axis
            ? new(scene, node, gizmo, axis, camera, px, py, width, height, snap)
            : null;

    /// <summary>現在の画素の位置に対応する編集。位置を求められない向きなら null。</summary>
    public SceneEdit? Update(double px, double py)
    {
        if (Measure(px, py) is not { } current)
            return null;
        var node = scene.Nodes[Node];
        var a = gizmo.Axis(axis);
        if (gizmo.Mode == GizmoMode.Scale)
        {
            var s = ((SceneObject)node).Scale;
            var factor = Math.Max(0.01, 1 + (current - start) / size);
            if (snap > 0)
            {
                var from = axis switch { 0 => s.X, 1 => s.Y, _ => s.Z };
                factor = Math.Max(ScaleStep, Round(from * factor, ScaleStep)) / from;
            }
            return new SceneEdit.SetScale(Node, axis switch { 0 => s with { X = s.X * factor }, 1 => s with { Y = s.Y * factor }, _ => s with { Z = s.Z * factor } });
        }
        var world = scene.WorldPose(Node);
        if (gizmo.Mode == GizmoMode.Rotate)
        {
            last = current += 2 * Math.PI * Math.Round((last - current) / (2 * Math.PI));
            if (snap > 0)
                current = start + Round(current - start, AngleStep);
            Spin = (a, current - start);
        }
        else if (snap > 0)
        {
            // 動かした量ではなく、着いた先の座標を刻みにそろえる。
            var from = Vector3D.Dot(world.Position, a);
            current = start + Round(from + current - start, snap) - from;
        }
        var moved = gizmo.Mode == GizmoMode.Move
            ? world with { Position = world.Position + a * (current - start) }
            : new(gizmo.Center + QuaternionD.FromAxisAngle(a, current - start).Rotate(world.Position - gizmo.Center), (QuaternionD.FromAxisAngle(a, current - start) * world.Rotation).Normalized());
        Target = moved;
        return new SceneEdit.SetPose(Node, node.Parent is { } parent ? scene.WorldPose(parent).Inverse() * moved : moved);
    }

    private static double Round(double value, double step) => Math.Round(value / step) * step;

    /// <summary>移動・拡縮では軸に沿った位置、回転では軸まわりの角度。</summary>
    private double? Measure(double px, double py)
    {
        var d = camera.Direction(px, py, width, height);
        var a = gizmo.Axis(axis);
        var toCenter = gizmo.Center - camera.Position;
        var slope = Vector3D.Dot(a, d);
        if (gizmo.Mode != GizmoMode.Rotate)
        {
            var denominator = 1 - slope * slope;
            return denominator < 1e-4 ? null : (Vector3D.Dot(toCenter, d) * slope - Vector3D.Dot(toCenter, a)) / denominator;
        }
        var u = gizmo.Axis((axis + 1) % 3);
        var v = gizmo.Axis((axis + 2) % 3);
        if (Math.Abs(slope) > 0.2)
        {
            var t = Vector3D.Dot(toCenter, a) / slope;
            if (t <= 0)
                return null;
            var p = d * t - toCenter;
            return Math.Atan2(Vector3D.Dot(p, v), Vector3D.Dot(p, u));
        }
        // 円を横から見ている時は、画面上の動いた長さを角度に換算する。
        var tangent = Vector3D.Cross(a, camera.Forward).Normalized();
        var closest = d * (Vector3D.Dot(toCenter, camera.Forward) / Vector3D.Dot(d, camera.Forward)) - toCenter;
        return -Vector3D.Dot(closest, tangent) / size;
    }
}
