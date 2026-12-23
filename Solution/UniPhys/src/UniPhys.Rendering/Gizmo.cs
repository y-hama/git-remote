using ILGPU.Algorithms;
using UniPhys.Core;

namespace UniPhys.Rendering;

public enum GizmoMode { Move, Rotate, Scale }

/// <summary>選択対象に重ねるハンドル。軸は X, Y, Z の順。移動と回転はワールド軸、拡縮は対象の軸に沿う。フィックスした関節の回転は、関節の軸に沿う。</summary>
public sealed record Gizmo(GizmoMode Mode, Vector3D Center, Vector3D AxisX, Vector3D AxisY, Vector3D AxisZ)
{
    /// <summary>画面の短辺に対するハンドルの長さ。</summary>
    public const double ScreenSize = 0.16;

    public static Gizmo? For(Scene scene, Guid? selection, GizmoMode mode)
    {
        if (selection is not { } id || !scene.Nodes.TryGetValue(id, out var node) || (mode == GizmoMode.Scale && node is SceneGroup))
            return null;
        var pose = scene.WorldPose(id) with { Position = scene.HandlePoint(id) };
        return mode == GizmoMode.Scale || mode == GizmoMode.Rotate && node is SceneObject { IsFixedJoint: true }
            ? new(mode, pose.Position, pose.Rotation.Rotate(Vector3D.UnitX), pose.Rotation.Rotate(Vector3D.UnitY), pose.Rotation.Rotate(Vector3D.UnitZ))
            : new(mode, pose.Position, Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ);
    }

    public Vector3D Axis(int index) => index switch { 0 => AxisX, 1 => AxisY, _ => AxisZ };

    /// <summary>ワールド座標でのハンドルの長さ。中心がカメラの後ろなら 0。</summary>
    public double Size(Camera camera)
    {
        var depth = Vector3D.Dot(Center - camera.Position, camera.Forward);
        return Math.Max(0, depth) * 2 * Math.Tan(camera.Fov / 2) * ScreenSize;
    }

    /// <summary>画素の位置にあるハンドルの軸番号。無ければ null。表示より太く判定する。</summary>
    public int? HitTest(Camera camera, double px, double py, int width, int height)
    {
        var data = GizmoData.Create(this, camera, width, height);
        if (data.Size <= 0)
            return null;
        var direction = Float3.From(camera.Direction(px, py, width, height));
        // 太い判定では隣の軸と重なるため、見えている線の上なら、その軸を優先する。
        var (axis, _) = data.Evaluate(direction, 1.5f);
        if (axis < 0)
            (axis, _) = data.Evaluate(direction, 6f);
        return axis < 0 ? null : axis;
    }
}

/// <summary>カーネルに渡すハンドル。長さは注視距離を1とし、カメラが原点。</summary>
public struct GizmoData
{
    public Float3 Center, AxisX, AxisY, AxisZ;
    public GizmoMode Mode;
    public float Size, PixelSize;

    public static GizmoData Create(Gizmo gizmo, Camera camera, int width, int height) => new()
    {
        Center = Float3.From((gizmo.Center - camera.Position) * (1 / camera.Focus)),
        AxisX = Float3.From(gizmo.AxisX), AxisY = Float3.From(gizmo.AxisY), AxisZ = Float3.From(gizmo.AxisZ),
        Mode = gizmo.Mode,
        Size = (float)(gizmo.Size(camera) / camera.Focus),
        PixelSize = (float)camera.PixelSize(width, height),
    };

    /// <summary>光線に重なる軸と、その不透明度。軸が無ければ −1。</summary>
    /// <param name="halfWidth">線の半幅 [画素]。</param>
    public readonly (int Axis, float Alpha) Evaluate(Float3 d, float halfWidth)
    {
        var axis = -1;
        var best = 0f;
        var bestT = Intersection.Miss;
        for (var i = 0; i < 3; i++)
        {
            var a = i == 0 ? AxisX : i == 1 ? AxisY : AxisZ;
            var (distance, t) = Mode == GizmoMode.Rotate ? Ring(d, a) : Arrow(d, a, halfWidth);
            var alpha = XMath.Clamp(halfWidth + 0.5f - distance, 0f, 1f);
            if (alpha > 0f && (alpha > best + 0.5f || (alpha > best - 0.5f && t < bestT)))
                (axis, best, bestT) = (i, alpha, t);
        }
        return (axis, best);
    }

    /// <summary>軸の線分までの距離 [画素]。先端は、移動なら矢じり、拡縮なら四角に近い太い端にする。</summary>
    private readonly (float Distance, float T) Arrow(Float3 d, Float3 a, float halfWidth)
    {
        var b = Float3.Dot(a, d);
        var da = Float3.Dot(a, Center);
        var dd = Float3.Dot(d, Center);
        var denominator = 1f - b * b;
        var s = denominator > 1e-6f ? (dd * b - da) / denominator : 0f;
        s = XMath.Clamp(s, 0f, Size);
        var p = Center + a * s;
        var t = Float3.Dot(p, d);
        if (t <= 0f)
            return (float.MaxValue, t);
        var pixels = (p - d * t).Length() / (t * PixelSize);
        var tip = s / Size;
        var extra = 0f;
        if (Mode == GizmoMode.Move && tip > 0.8f) extra = (1f - tip) * 5f * 5f;
        if (Mode == GizmoMode.Scale && tip > 0.9f) extra = 4f;
        // 中心付近は3軸が重なるため、つかめないようにする。
        return (tip < 0.1f && denominator > 1e-6f ? float.MaxValue : pixels - extra, t);
    }

    /// <summary>円周までの距離 [画素]。正面から見た円は平面で、横から見た円は球面の帯として求める。</summary>
    private readonly (float Distance, float T) Ring(Float3 d, Float3 n)
    {
        var distance = float.MaxValue;
        var hit = Intersection.Miss;
        var slope = Float3.Dot(d, n);
        if (XMath.Abs(slope) > 0.2f)
        {
            var t = Float3.Dot(Center, n) / slope;
            if (t > 0f)
            {
                distance = XMath.Abs((d * t - Center).Length() - Size) * XMath.Abs(slope) / (t * PixelSize);
                hit = t;
            }
        }
        else
        {
            var tc = Float3.Dot(Center, d);
            var h = Size * Size - (d * tc - Center).LengthSquared();
            if (h > 0f)
            {
                var root = XMath.Sqrt(h);
                for (var k = -1; k <= 1; k += 2)
                {
                    var t = tc + k * root;
                    var off = XMath.Abs(Float3.Dot(d * t - Center, n)) / (t * PixelSize);
                    if (t > 0f && off < distance)
                        (distance, hit) = (off, t);
                }
            }
        }
        return (distance, hit);
    }
}
