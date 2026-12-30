using ILGPU.Algorithms;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>観測者の姿勢と画角。Fov は短辺方向の視野角 [rad]。</summary>
/// <param name="Focus">注視点までの距離の目安。描画の長さの基準に使う。</param>
/// <param name="Owner">このカメラを持つオブジェクト。自分の内側が写らないよう、描画から除く。</param>
public sealed record Camera(Vector3D Position, Vector3D Right, Vector3D Up, Vector3D Forward, double Fov, double Focus, Guid? Owner = null)
{
    /// <summary>これより遅い動き（光速に対する割合）は、見え方に影響しないとみなす。</summary>
    public const double Slow = 1e-4;

    /// <summary>観測者の速度 ÷ 光速。向き（Forward など）は、観測者と一緒に動く人から見たもの。</summary>
    public Vector3D Speed { get; init; }
    public bool Moves => Speed.Length >= Slow;

    /// <summary>レンズの開口の直径 [m]。0 なら点（どの距離もくっきり写る）。</summary>
    public double Aperture { get; init; }
    /// <summary>ピントを合わせる距離 [m]。向きに沿って測る。0 なら注視点までの距離（<see cref="Focus"/>）。</summary>
    public double FocusDistance { get; init; }
    /// <summary>露光時間 [s]（シミュレーションの時間）。0 なら一瞬。録画で、この間の動きがぶれて写る。</summary>
    public double ExposureTime { get; init; }
    /// <summary>画面の白にあたる光の量で、画素にたまる電子の数。0 なら素子の雑音を加えない（<see cref="Sensor"/>）。</summary>
    public double Electrons { get; init; }
    /// <summary>読み出し雑音の標準偏差 [電子]。</summary>
    public double ReadNoise { get; init; }

    /// <summary>
    /// 開口の中の1点を通して見るカメラ（薄いレンズ）。位置を開口の中でずらし、ピントの面の点が同じ画素に写るように、光線の位置を
    /// shift [画素] だけずらす。sample ごとに開口の中をむらなく選び、平均すると、ピントの面から離れた物がぼける。
    /// </summary>
    public (Camera Camera, (double X, double Y) Shift) Through(int sample, int width, int height)
    {
        var (radius, turn) = (Aperture / 2 * Math.Sqrt(Halton(sample, 5)), 2 * Math.PI * Halton(sample, 7));
        var (right, up) = (radius * Math.Cos(turn), radius * Math.Sin(turn));
        var apart = (FocusDistance > 0 ? FocusDistance : Focus) * PixelSize(width, height);
        return (this with { Position = Position + Right * right + Up * up }, (-right / apart, up / apart));
    }

    /// <summary>0〜1 をむらなく埋める数列。</summary>
    internal static double Halton(int index, int radix)
    {
        var (value, place) = (0.0, 1.0);
        for (; index > 0; index /= radix)
            value += (place /= radix) * (index % radix);
        return value;
    }

    /// <summary>ワールド座標で to の向きを、観測者から見た向きにする（光行差）。reverse なら逆向きに直す。</summary>
    public Vector3D Aberrated(Vector3D to, bool reverse = false)
    {
        if (!Moves)
            return to;
        var beta = reverse ? -Speed : Speed;
        var gamma = 1 / Math.Sqrt(1 - Vector3D.Dot(beta, beta));
        var along = Vector3D.Dot(beta, to);
        return (to + beta * (gamma * (gamma * along / (gamma + 1) + 1))).Normalized();
    }

    public static Camera Of(Scene scene) => scene.View.ActiveCamera is { } id ? Of(scene, id) : Of(scene.View.FreeCamera);

    /// <summary>特性「カメラ」を持つオブジェクト id から見る。</summary>
    public static Camera Of(Scene scene, Guid id)
    {
        var ride = Ride.Of(scene, scene.Nodes[id]);
        var (pose, speed) = (ride.Pose, ride.Velocity * (1 / (scene.View.LightSpeed ?? Spacetime.LightSpeed)));
        var trait = ((SceneObject)scene.Nodes[id]).Trait(TraitKeys.Camera)!;
        var fov = trait.Real("fov");
        var (aperture, focus) = (trait.Real("aperture"), trait.Real("focusDistance"));
        var (electrons, read) = (trait.Real("electrons"), trait.Real("readNoise"));
        var exposed = trait.Real("exposureTime");
        Vector3D? gaze = trait.Text("follow") switch
        {
            "lookAt" => trait.Reference("target") is { } target ? scene.WorldPose(target).Position : null,
            "point" => trait.Vector("point"),
            _ => null,
        };
        if (gaze is { } g && (g - pose.Position) is { Length: > 0 } to)
        {
            // 目に見える所は、光が出た時の所で、向きも観測者の動きで変わる。
            var seen = ride.Seen(scene, trait.Text("follow") == "lookAt" ? trait.Reference("target") : null, g) - pose.Position;
            return LookAlong(pose.Position, (new Camera(default, default, default, default, 0, 0) { Speed = speed }).Aberrated(seen.Normalized()), fov, seen.Length, id) with { Speed = speed, Aperture = aperture, FocusDistance = focus, Electrons = electrons, ReadNoise = read, ExposureTime = exposed };
        }

        // 注視するものが無ければ、自分の軸を向く。上は +Z、Z 軸を向く時だけ +Y とする。
        var axis = trait.Text("axis");
        var direction = axis[1] switch { 'x' => Vector3D.UnitX, 'y' => Vector3D.UnitY, _ => Vector3D.UnitZ } * (axis[0] == '-' ? -1 : 1);
        var forward = pose.Rotation.Rotate(direction);
        var up = pose.Rotation.Rotate(axis[1] == 'z' ? Vector3D.UnitY : Vector3D.UnitZ);
        return new(pose.Position, Vector3D.Cross(forward, up), up, forward, fov, 8, id) { Speed = speed, Aperture = aperture, FocusDistance = focus, Electrons = electrons, ReadNoise = read, ExposureTime = exposed };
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
        return Aberrated((Right * ((2 * px - width) * s) + Up * ((height - 2 * py) * s) + Forward).Normalized(), true);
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
    public Float3 Right { get; init; } = Float3.From(camera.Right);
    public Float3 Up { get; init; } = Float3.From(camera.Up);
    public Float3 Forward { get; init; } = Float3.From(camera.Forward);
    public float PixelSize { get; init; } = (float)camera.PixelSize(width, height);

    /// <summary>撮像素子の雑音の値（<see cref="Sensor"/>）。</summary>
    public readonly float Electrons = (float)camera.Electrons, ReadNoise = (float)camera.ReadNoise;

    /// <summary>開口の半径と、ピントを合わせる距離。長さの単位は m（<see cref="CameraBatch"/> が使う）。</summary>
    public readonly float LensRadius = (float)(camera.Aperture / 2), LensFocus = (float)(camera.FocusDistance > 0 ? camera.FocusDistance : camera.Focus);

    /// <summary>画素座標に写るピントの面の点を、開口の中の sample 番目の点から見る光線。</summary>
    public (Float3 Origin, Float3 Direction) Through(float px, float py, int sample)
    {
        var d = Direction(px, py);
        var (radius, turn) = (LensRadius * XMath.Sqrt(Radical(sample, 5)), 2f * XMath.PI * Radical(sample, 7));
        var origin = Right * (radius * XMath.Cos(turn)) + Up * (radius * XMath.Sin(turn));
        return (origin, (d * (LensFocus / Float3.Dot(d, Forward)) - origin).Normalized());
    }

    private static float Radical(int index, int radix)
    {
        var (value, place) = (0f, 1f);
        for (; index > 0; index /= radix)
            value += (place /= radix) * (index % radix);
        return value;
    }

    /// <summary>撮像素子の雑音を引く、何枚目の画像か。</summary>
    public uint Shot { get; init; }

    /// <summary>ざらついた面の映り込みの光線の数。後で平均する光線では少なくする。0 なら、ばらつきに応じて決める。</summary>
    public int GlossRays { get; init; }

    /// <summary>続けて出す画像の何枚目か。前の画と混ぜる時に、間接光の道すじを毎回変えるために使う。</summary>
    public int Frame { get; init; }

    /// <summary>後で足す何枚目か（1 から）。初めの画像と、平均しない画像では 0。</summary>
    public int GlossSample { get; init; }

    /// <summary>後で足す画像で、画素ごとに決める乱数の種。</summary>
    public uint GlossSeed { get; init; }

    /// <summary>観測者の速度 ÷ 光速と、ローレンツ因子 γ。止まっていれば γ を 0 とする。</summary>
    public readonly Float3 Speed = camera.Moves ? Float3.From(camera.Speed) : default;
    public readonly float Gamma = camera.Moves ? (float)(1 / Math.Sqrt(1 - Vector3D.Dot(camera.Speed, camera.Speed))) : 0f;

    /// <summary>画素の番号から、光線を通す画素座標を求める。</summary>
    public (float X, float Y) Center(int index) => (index % Width + middleX, Top + index / Width + middleY);

    /// <summary>画素座標を通る光線の向き。観測者が動く時は、光行差の分だけ直した、ワールド座標での向き。</summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    public Float3 Direction(float px, float py)
    {
        var d = (Right * ((px - Width * 0.5f) * PixelSize) + Up * ((Height * 0.5f - py) * PixelSize) + Forward).Normalized();
        return Gamma == 0f ? d : RayTracer.Aberrated(d, Speed * -1f, Gamma).To.Normalized();
    }

    /// <summary>ワールド座標で d の向きから来る光の振動数が、観測者には何倍に見えるか。</summary>
    public float Shift(Float3 d) => Gamma == 0f ? 1f : Gamma * (1f + Float3.Dot(Speed, d));
}
