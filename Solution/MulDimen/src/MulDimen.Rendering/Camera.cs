using System.Numerics;

namespace MulDimen.Rendering;

/// <summary>3次元の視点。右手系で Z 軸が上。注視点のまわりを回る。</summary>
/// <param name="Yaw">注視点から見た、視点の水平の向き（ラジアン）。0 で +X 側。</param>
/// <param name="Pitch">視点の高さの向き（ラジアン）。正で上から見下ろす。</param>
/// <param name="Parallel">遠近を付けない。どの奥行きでも、注視点の所と同じ大きさに見える。</param>
public sealed record Camera(float Yaw, float Pitch, float Distance, Vector3 Target, bool Parallel = false)
{
    public const float MinDistance = 0.5f, MaxDistance = 30;
    private const float MaxPitch = MathF.PI / 2, MaxOffset = 5;
    /// <summary>画像の短い辺に入る画角の半分の正接（全体で約 40 度）。</summary>
    public const float HalfView = 0.364f;

    public static Camera Home { get; } = new(-0.95f, 0.42f, 3.4f, Vector3.Zero);

    /// <summary>XY 平面を真正面から、X を右、Y を上にして、遠近なしで見る。</summary>
    public static Camera Front { get; } = new(-MathF.PI / 2, MaxPitch, 3.1f, Vector3.Zero, true);

    /// <summary>視点から注視点へ向かう向き。</summary>
    public Vector3 Forward => -new Vector3(MathF.Cos(Pitch) * MathF.Cos(Yaw), MathF.Cos(Pitch) * MathF.Sin(Yaw), MathF.Sin(Pitch));
    public Vector3 Right => new(-MathF.Sin(Yaw), MathF.Cos(Yaw), 0);
    public Vector3 Up => Vector3.Cross(Right, Forward);
    public Vector3 Position => Target - Forward * Distance;

    /// <summary>画像の短い辺を 1 とした移動量で、見る向きを変える。物をつかんで回すように動く。</summary>
    public Camera Orbit(float dx, float dy) =>
        this with { Yaw = MathF.IEEERemainder(Yaw - dx * MathF.PI, MathF.Tau), Pitch = Math.Clamp(Pitch + dy * MathF.PI, -MaxPitch, MaxPitch) };

    /// <summary>つかんだ物が、カーソルに付いてくるように平行移動する。</summary>
    public Camera Pan(float dx, float dy)
    {
        var scale = 2 * HalfView * Distance;
        var target = Target + (Up * dy - Right * dx) * scale;
        return this with { Target = Vector3.Clamp(target, new(-MaxOffset), new(MaxOffset)) };
    }

    /// <summary>正で近づく。1 で約 1 割。</summary>
    public Camera Zoom(float steps) => this with { Distance = Math.Clamp(Distance * MathF.Pow(0.9f, steps), MinDistance, MaxDistance) };

    /// <summary>点の、画像の中の位置（画素）と、視点からの奥行き。</summary>
    public (float X, float Y, float Depth) Project(Vector3 p, int width, int height)
    {
        var d = p - Position;
        var depth = Vector3.Dot(d, Forward);
        var scale = Focal(width, height) / (Parallel ? Distance : depth);
        return (width / 2f + Vector3.Dot(d, Right) * scale, height / 2f - Vector3.Dot(d, Up) * scale, depth);
    }

    /// <summary>奥行き 1 にある長さ 1 が、何画素に見えるか。</summary>
    public static float Focal(int width, int height) => Math.Min(width, height) / (2 * HalfView);
}
