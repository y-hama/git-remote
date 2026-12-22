using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>観測者の姿勢と画角。Fov は短辺方向の視野角 [rad]。</summary>
/// <param name="Focus">注視点までの距離の目安。描画の長さの基準に使う。</param>
/// <param name="Owner">このカメラを持つオブジェクト。自分の内側が写らないよう、描画から除く。</param>
public sealed record Camera(Vector3D Position, Vector3D Right, Vector3D Up, Vector3D Forward, double Fov, double Focus, Guid? Owner = null)
{
    public static Camera Of(Scene scene)
    {
        if (scene.View.ActiveCamera is not { } id)
            return Of(scene.View.FreeCamera);
        var pose = scene.WorldPose(id);
        var trait = ((SceneObject)scene.Nodes[id]).Trait(TraitKeys.Camera)!;
        var fov = trait.Real("fov");
        Vector3D? gaze = trait.Text("follow") switch
        {
            "lookAt" => trait.Reference("target") is { } target ? scene.WorldPose(target).Position : null,
            "point" => trait.Vector("point"),
            _ => null,
        };
        if (gaze is { } g && (g - pose.Position) is { Length: > 0 } to)
            return LookAlong(pose.Position, to.Normalized(), fov, to.Length, id);

        // 注視するものが無ければ、自分の軸を向く。上は +Z、Z 軸を向く時だけ +Y とする。
        var axis = trait.Text("axis");
        var direction = axis[1] switch { 'x' => Vector3D.UnitX, 'y' => Vector3D.UnitY, _ => Vector3D.UnitZ } * (axis[0] == '-' ? -1 : 1);
        var forward = pose.Rotation.Rotate(direction);
        var up = pose.Rotation.Rotate(axis[1] == 'z' ? Vector3D.UnitY : Vector3D.UnitZ);
        return new(pose.Position, Vector3D.Cross(forward, up), up, forward, fov, 8 * Units.CharacteristicLength(scene.Scale), id);
    }

    public static Camera Of(FreeCamera c)
    {
        var (sa, ca) = Math.SinCos(c.Azimuth);
        var (se, ce) = Math.SinCos(c.Elevation);
        var back = new Vector3D(ce * ca, ce * sa, se);
        // 真上・真下でも向きが決まるよう、右方向は方位角から直接求める。
        var right = new Vector3D(-sa, ca, 0);
        return new(c.Target + back * c.Distance, right, Vector3D.Cross(back, right), -back, c.Fov, c.Distance);
    }

    private static Camera LookAlong(Vector3D position, Vector3D forward, double fov, double focus, Guid owner)
    {
        var side = Vector3D.Cross(forward, Vector3D.UnitZ);
        var right = side.Length > 1e-9 ? side.Normalized() : Vector3D.UnitX;
        return new(position, right, Vector3D.Cross(right, forward), forward, fov, focus, owner);
    }

    /// <summary>1画素の幅。視線方向の長さ1の位置での値。</summary>
    public double PixelSize(int width, int height) => 2 * Math.Tan(Fov / 2) / Math.Min(width, height);

    /// <summary>
    /// width×height で見えている範囲をすべて含むように、縦横比が aspect（幅÷高さ）の画像の視野を決める。
    /// 位置と向きは変えず、足りない方向だけを広げるので、物体の形は引き伸ばされない。
    /// </summary>
    public Camera Contain(double width, double height, double aspect)
    {
        var s = Math.Tan(Fov / 2) / Math.Min(width, height);
        var ty = Math.Max(height * s, width * s / aspect);
        return this with { Fov = 2 * Math.Atan(Math.Min(ty, ty * aspect)) };
    }

    /// <summary>画素座標を通る光線の方向（正規化済み、ワールド座標）。画素の中心は整数＋0.5。</summary>
    public Vector3D Direction(double px, double py, int width, int height)
    {
        var s = PixelSize(width, height) / 2;
        return (Right * ((2 * px - width) * s) + Up * ((height - 2 * py) * s) + Forward).Normalized();
    }
}

/// <summary>カーネルに渡すカメラ。長さは注視距離を1とする。位置は常に原点。</summary>
/// <param name="top">画像を帯に分けて描く時の、帯の上端の行。</param>
/// <param name="lineWidth">補助線の太さ [画素]。1画素を細かく分けて描く時に、分けた数だけ太くする。</param>
/// <param name="shift">光線を画素の中心からずらす量 [画素]。</param>
public readonly struct CameraData(Camera camera, int width, int height, int top = 0, int lineWidth = 1, (double X, double Y) shift = default)
{
    private readonly float middleX = (float)(0.5 + shift.X), middleY = (float)(0.5 + shift.Y);
    public readonly int Width = width, Height = height, Top = top, LineWidth = lineWidth;
    public readonly Float3 Right = Float3.From(camera.Right), Up = Float3.From(camera.Up), Forward = Float3.From(camera.Forward);
    public readonly float PixelSize = (float)camera.PixelSize(width, height);

    /// <summary>画素の番号から、光線を通す画素座標を求める。</summary>
    public (float X, float Y) Center(int index) => (index % Width + middleX, Top + index / Width + middleY);

    public Float3 Direction(float px, float py) =>
        (Right * ((px - Width * 0.5f) * PixelSize) + Up * ((Height * 0.5f - py) * PixelSize) + Forward).Normalized();
}
