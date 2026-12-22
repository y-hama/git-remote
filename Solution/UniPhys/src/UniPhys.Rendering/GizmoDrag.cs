using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>ハンドルの1回のドラッグ。常に開始時からの変化で求めるので、途中の通知が抜けても結果は同じになる。</summary>
public sealed class GizmoDrag
{
    private readonly Scene scene;
    private readonly Gizmo gizmo;
    private readonly Camera camera;
    private readonly int axis, width, height;
    private readonly double start, size;

    private GizmoDrag(Scene scene, Guid node, Gizmo gizmo, int axis, Camera camera, double px, double py, int width, int height)
    {
        (this.scene, Node, this.gizmo, this.axis, this.camera, this.width, this.height) = (scene, node, gizmo, axis, camera, width, height);
        size = gizmo.Size(camera);
        start = Measure(px, py) ?? 0;
    }

    public Guid Node { get; }

    /// <summary>画素の位置にハンドルがあればドラッグを始める。</summary>
    public static GizmoDrag? Begin(Scene scene, Guid node, GizmoMode mode, Camera camera, double px, double py, int width, int height) =>
        Gizmo.For(scene, node, mode) is { } gizmo && gizmo.HitTest(camera, px, py, width, height) is { } axis
            ? new(scene, node, gizmo, axis, camera, px, py, width, height)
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
            return new SceneEdit.SetScale(Node, axis switch { 0 => s with { X = s.X * factor }, 1 => s with { Y = s.Y * factor }, _ => s with { Z = s.Z * factor } });
        }
        var world = scene.WorldPose(Node);
        var moved = gizmo.Mode == GizmoMode.Move
            ? world with { Position = world.Position + a * (current - start) }
            : world with { Rotation = (QuaternionD.FromAxisAngle(a, current - start) * world.Rotation).Normalized() };
        return new SceneEdit.SetPose(Node, node.Parent is { } parent ? scene.WorldPose(parent).Inverse() * moved : moved);
    }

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
