using Env3D.Core.Mathematics;

namespace Env3D.Rendering;

/// <summary>カメラの状態 (正本はバックエンド、倍精度)。設計 02 §4。</summary>
public sealed record CameraState(Vec3d Position, Quatd Rotation, double FovYDeg, double Near, double Far)
{
    /// <summary>カメラ座標系: 前方 -Z、上 +Y、右 +X (OpenGL と同じ)。</summary>
    public Vec3d Forward => Rotation.Rotate(new Vec3d(0, 0, -1));
    public Vec3d Up => Rotation.Rotate(new Vec3d(0, 1, 0));
    public Vec3d Right => Rotation.Rotate(new Vec3d(1, 0, 0));

    /// <summary>画面上の点 (u, v は 0〜1、左上が原点) を通る光線の方向 (正規化済み、倍精度)。描画器の画素中心と同じ式。</summary>
    public Vec3d RayDirection(double u, double v, double aspect)
    {
        double tan = Math.Tan(FovYDeg * Math.PI / 360);
        double sx = (u * 2 - 1) * tan * aspect, sy = (1 - v * 2) * tan;
        return (Forward + Right * sx + Up * sy).Normalized();
    }

    public static CameraState Default => LookAt(new Vec3d(0, 2, 8), Vec3d.Zero, 50);

    /// <summary>注視点までの距離から近・遠クリップを自動で決める (原子から天体までの大きさに対応)。</summary>
    public static CameraState FromPose(Vec3d position, Quatd rotation, double fovYDeg, double pivotDistance)
    {
        double d = pivotDistance > 0 && double.IsFinite(pivotDistance) ? pivotDistance : 1;
        return new CameraState(position, rotation.Normalized(), fovYDeg, d * 1e-4, d * 1e5) { PivotDistance = d };
    }

    /// <summary>注視点までの距離 (操作の速さの基準)。</summary>
    public double PivotDistance { get; init; } = 1;

    /// <summary>位置と注視点から作る (上方向は +Y)。</summary>
    public static CameraState LookAt(Vec3d position, Vec3d target, double fovYDeg)
    {
        var f = (target - position).Normalized();
        var worldUp = new Vec3d(0, 1, 0);
        if (Math.Abs(Vec3d.Dot(f, worldUp)) > 0.999999) worldUp = new Vec3d(0, 0, -1);
        var r = Vec3d.Cross(f, worldUp).Normalized();
        var u = Vec3d.Cross(r, f);
        // 列 = (右, 上, 後ろ) の回転行列から四元数を作る
        var q = FromBasis(r, u, -f);
        double dist = Math.Max(1e-9, (target - position).Length);
        return FromPose(position, q, fovYDeg, dist);
    }

    private static Quatd FromBasis(Vec3d x, Vec3d y, Vec3d z)
    {
        double m00 = x.X, m01 = y.X, m02 = z.X, m10 = x.Y, m11 = y.Y, m12 = z.Y, m20 = x.Z, m21 = y.Z, m22 = z.Z;
        double tr = m00 + m11 + m22;
        Quatd q;
        if (tr > 0)
        {
            double s = Math.Sqrt(tr + 1.0) * 2;
            q = new Quatd((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s);
        }
        else if (m00 > m11 && m00 > m22)
        {
            double s = Math.Sqrt(1.0 + m00 - m11 - m22) * 2;
            q = new Quatd(0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s);
        }
        else if (m11 > m22)
        {
            double s = Math.Sqrt(1.0 + m11 - m00 - m22) * 2;
            q = new Quatd((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s);
        }
        else
        {
            double s = Math.Sqrt(1.0 + m22 - m00 - m11) * 2;
            q = new Quatd((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s);
        }
        return q.Normalized();
    }
}

public enum RenderPrecision { Single, Double }

/// <summary>描画の要求。</summary>
public readonly record struct RenderRequest(CameraState Camera, int Width, int Height, RenderPrecision Precision = RenderPrecision.Single, int Quality = 0);

public sealed record RenderCapabilities(string Name, bool SupportsDouble);

/// <summary>
/// 描画用の公開状態 (設計 01 §3.3)。Primitives は SceneVersion が同じなら同じ内容 (描画器はこれで GPU への転送を省く)。
/// </summary>
public sealed record RenderView(long Step, double Time, IReadOnlyList<RenderPrimitive> Primitives, long SceneVersion, RenderEnvironment? Environment = null)
{
    public RenderEnvironment Env => Environment ?? RenderEnvironment.Default;
    public RenderView(long step, double time) : this(step, time, [], 0) { }
    public static readonly RenderView Empty = new(0, 0);
}

/// <summary>描画器 (設計 02 §6)。S04 でレイトレーサに差し替える。</summary>
public interface IRenderer : IDisposable
{
    RenderCapabilities Capabilities { get; }
    /// <summary>target.Pixels (RGBA8, 上の行から) に描く。</summary>
    void Render(in RenderRequest req, RenderView view, FrameBuffer target);
}

/// <summary>静止時に描き重ねてきれいにする描画器。WantsMoreFrames の間は、何も変わらなくても描画ループが描き続ける。</summary>
public interface IProgressiveRenderer : IRenderer
{
    bool WantsMoreFrames { get; }
}
