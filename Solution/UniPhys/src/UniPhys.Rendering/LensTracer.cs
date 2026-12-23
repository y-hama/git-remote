using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>光を曲げる天体。長さは注視距離を1とし、カメラを原点とする。</summary>
public struct LensData
{
    /// <summary>天体の今の中心。</summary>
    public Float3 Center;
    /// <summary>速度 ÷ 光速。</summary>
    public Float3 Speed;
    /// <summary>GM/c² と、天体の半径。</summary>
    public float Mass, Radius;
    /// <summary>この動きをしていた間（<see cref="ShapeData"/> と同じ）。</summary>
    public float Since, Until;

    public readonly bool IsUnseen(float length) => Until != 0f && (length < Since || length >= Until);
    public readonly Float3 At(float length) => Center - Speed * length;
}

/// <summary>天体のまわりを通る光の、位置と運動量（長さは屈折率）と、かかった時間。</summary>
/// <remarks>
/// 止まっている1つの天体のまわりの時空は、屈折率 n = (1 + U/2)³ ÷ (1 − U/2) の、平らな空間と同じ道すじを与える（等方座標の Schwarzschild 解。厳密）。
/// U = GM/rc² を足し合わせて、2つ以上の天体に使う。U の1次まで正しい。
/// </remarks>
public readonly struct LensRay(Float3 x, Float3 p, float time, float depth)
{
    public readonly Float3 X = x, P = p;
    /// <summary>かかった時間と、重力の深さ。</summary>
    /// <remarks>深さは、ILGPU 1.5.3 がこの型と <see cref="Hit"/> を取り違えないように、並びを変える役目も持つ（<see cref="KerrRay"/> と同じ）。</remarks>
    public readonly float Time = time, Depth = depth;

    /// <summary>1本の光線を進める回数の上限。</summary>
    public const int MostSteps = 600;
    /// <summary>天体までの距離に対する、1歩の長さ。</summary>
    private const float stride = 0.2f;

    /// <summary>重力の深さ U と、その勾配。</summary>
    /// <param name="to">光をさかのぼる向き（長さ1）。止まっている人から見る時は 0。</param>
    public static (float Depth, Float3 Slope) Pull(Float3 x, Float3 to, float length, ArrayView<LensData> lenses)
    {
        var depth = 0f;
        var slope = new Float3(0f, 0f, 0f);
        for (var i = 0; i < lenses.IntLength; i++)
        {
            var lens = lenses[i];
            if (lens.IsUnseen(length))
                continue;
            var away = x - lens.At(length);
            // 天体と一緒に動く人が見る光の強さに合わせる。向かってくる天体は、光を強く曲げる。
            var meet = 1f + Float3.Dot(lens.Speed, to);
            var mass = lens.Mass * meet * meet / (1f - lens.Speed.LengthSquared());
            var r = away.Length();
            // 天体の中は、密度が一様とみなす。
            if (r < lens.Radius)
            {
                var cube = mass / (lens.Radius * lens.Radius * lens.Radius);
                depth += 0.5f * cube * (3f * lens.Radius * lens.Radius - r * r);
                slope += away * -cube;
                continue;
            }
            depth += mass / r;
            slope += away * (-mass / (r * r * r));
        }
        return (depth, slope);
    }

    /// <summary>止まっている時計の進み。</summary>
    public static float Clock(float depth) => (1f - 0.5f * depth) / (1f + 0.5f * depth);

    /// <summary>屈折率。</summary>
    public static float Index(float depth)
    {
        var a = 1f + 0.5f * depth;
        return a * a * a / (1f - 0.5f * depth);
    }

    private static LensRay Rate(LensRay ray, ArrayView<LensData> lenses)
    {
        var (depth, slope) = Pull(ray.X, ray.P.Normalized(), ray.Time, lenses);
        var n = Index(depth);
        // H = (p² − n²)/2。時間は n² ずつ進む。
        return new(ray.P, slope * (0.5f * n * n * (3f / (1f + 0.5f * depth) + 1f / (1f - 0.5f * depth))), n * n, depth);
    }

    private LensRay Moved(LensRay rate, float step) => new(X + rate.X * step, P + rate.P * step, Time + rate.Time * step, rate.Depth);

    /// <summary>4次の Runge–Kutta 法で、およそ長さ size だけ進める。</summary>
    public static LensRay Advanced(LensRay ray, float size, ArrayView<LensData> lenses)
    {
        var step = size / ray.P.Length();
        var a = Rate(ray, lenses);
        var b = Rate(ray.Moved(a, step * 0.5f), lenses);
        var c = Rate(ray.Moved(b, step * 0.5f), lenses);
        var d = Rate(ray.Moved(c, step), lenses);
        return new(ray.X + (a.X + (b.X + c.X) * 2f + d.X) * (step / 6f), ray.P + (a.P + (b.P + c.P) * 2f + d.P) * (step / 6f), ray.Time + (a.Time + (b.Time + c.Time) * 2f + d.Time) * (step / 6f), d.Depth);
    }

    /// <summary>次の1歩の長さ。もう fine より大きく曲がらない時は <see cref="Intersection.Miss"/>。</summary>
    /// <param name="fine">無視してよい角。</param>
    public static float Step(LensRay ray, float fine, ArrayView<LensData> lenses)
    {
        var step = Intersection.Miss;
        var d = ray.P.Normalized();
        for (var i = 0; i < lenses.IntLength; i++)
        {
            var lens = lenses[i];
            // 速さの変わる天体は、この先で別の動きに替わる。
            var away = lens.At(ray.Time) - ray.X;
            if (lens.Until != 0f)
            {
                if (ray.Time >= lens.Until)
                    continue;
                if (ray.Time < lens.Since)
                {
                    step = XMath.Min(step, XMath.Max(lens.Since - ray.Time, 1e-4f * lens.Since));
                    continue;
                }
                step = XMath.Min(step, XMath.Max(lens.Until - ray.Time, 1e-4f * lens.Until));
            }
            var along = Float3.Dot(away, d);
            var near = XMath.Sqrt(XMath.Max(away.LengthSquared() - along * along, lens.Radius * lens.Radius * 0.01f));
            if (4f * lens.Mass < fine * near)
                continue;
            // 天体からこれより離れた所では、残りの道のりで曲がる角が fine より小さい。
            var reach = XMath.Max(near, XMath.Sqrt(lens.Mass * near / fine));
            if (along > 1.2f * reach)
                step = XMath.Min(step, along - reach);
            else if (along > -reach)
                step = XMath.Min(step, stride * XMath.Max(away.Length(), lens.Radius));
        }
        return step;
    }
}

/// <summary>重い天体のそばで曲がる光の描画。曲がりが画素より小さいシーンでは使わない。</summary>
public sealed partial class RayTracer
{
    private Action<Index1D, int, CameraData, ArrayView<LensData>, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<uint>, ArrayView<float>, ArrayView<Float3>>? lensed;
    private Action<Index1D, CameraData, ArrayView<LensData>, int, ArrayView<ShapeData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<int>>? lensedPick;
    private readonly Input<LensData> lensInput = new(accelerator);

    /// <summary>曲がる角が、画素のこの割合より小さければ、まっすぐ進むとみなす。</summary>
    private const float Fine = 0.05f;

    /// <summary>シーンの天体のうち、画面で分かるほど光を曲げうる物。どれも曲げなければ、空。</summary>
    private static List<LensData> Lenses(Scene scene, Camera camera, float pixel)
    {
        var lenses = new List<LensData>();
        if (scene.Scale == SceneScale.Micro || Hole(scene) is not null)
            return lenses;
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>())
        {
            if (node.Trait(TraitKeys.Dynamics) is not { } dynamics || node.Trait(TraitKeys.Shape) is not { } shape || Volume(shape, node.Scale) is not (> 0 and var volume))
                continue;
            var mass = dynamics.Real("density") * volume * Units.GravitationalRadius;
            var radius = Math.Cbrt(volume * 3 / (4 * Math.PI));
            // 縁をかすめる光が、最も大きく曲がる。
            if (!(4 * mass / radius > Fine * pixel))
                continue;
            var ride = Ride.Of(scene, node);
            var data = new LensData { Mass = (float)(mass / camera.Focus), Radius = (float)(radius / camera.Focus) };
            LensData At(Vector3D position, Vector3D velocity) => data with { Center = Float3.From((position - camera.Position) * (1 / camera.Focus)), Speed = Float3.From(velocity * (1 / light)) };
            if (ride.Past.IsEmpty)
                lenses.Add(At(ride.Pose.Position, ride.Velocity));
            foreach (var past in ride.Past)
                lenses.Add(At(past.Pose.Position, past.Velocity) with { Since = (float)(past.Since * light / camera.Focus), Until = (float)(past.Until * light / camera.Focus) });
        }
        return lenses;
    }

    /// <summary>形の体積。形がメッシュなら 0（光を曲げないとみなす）。</summary>
    private static double Volume(Trait shape, Vector3D scale)
    {
        double Cube(string key) => Math.Pow(shape.Real(key), 3);
        return scale.X * scale.Y * scale.Z * shape.Text("kind") switch
        {
            "sphere" => 4 * Math.PI / 3 * Cube("radius"),
            "box" => shape.Vector("size").X * shape.Vector("size").Y * shape.Vector("size").Z,
            "cylinder" => Math.PI * shape.Real("radius") * shape.Real("radius") * shape.Real("height"),
            "cone" => Math.PI / 3 * shape.Real("radius") * shape.Real("radius") * shape.Real("height"),
            "torus" => 2 * Math.PI * Math.PI * shape.Real("majorRadius") * shape.Real("minorRadius") * shape.Real("minorRadius"),
            _ => 0,
        };
    }

    /// <summary>光の道すじの、当たった所。</summary>
    private readonly struct Arrival(Float3 from, int id, Float3 direction, Hit hit, float length)
    {
        public readonly Float3 From = from;
        public readonly int Id = id;
        public readonly Float3 Direction = direction;
        public readonly Hit Hit = hit;
        public readonly float Length = length;
    }

    private static Arrival Arrive(Float3 d, CameraData camera, ArrayView<LensData> lenses, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles)
    {
        var deep = LensRay.Pull(new(0f, 0f, 0f), new(0f, 0f, 0f), 0f, lenses).Depth;
        var ray = new LensRay(new(0f, 0f, 0f), d * LensRay.Index(deep), 0f, deep);
        var (id, found, from, direction, length) = (-1, new Hit { T = Intersection.Miss }, ray.X, d, 0f);
        // まだ当たり判定をしていない部分の始まり。ほぼまっすぐな間は、何歩か進めてから、まとめて1本の線分で調べる。
        var begin = ray;
        for (var k = 0; k < LensRay.MostSteps; k++)
        {
            var step = LensRay.Step(ray, camera.PixelSize * Fine, lenses);
            var last = !(step < Intersection.Miss) || k == LensRay.MostSteps - 1;
            if (!last)
            {
                ray = LensRay.Advanced(ray, step, lenses);
                // 向きが turn だけ変わる弧と、両端を結ぶ線分とは、最大で turn × 長さ ÷ 8 だけ離れる。
                var way = ray.X - begin.X;
                var turn = (ray.P.Normalized() - begin.P.Normalized()).Length();
                if (turn * way.Length() < 8f * Fine * camera.PixelSize * begin.Time)
                    continue;
            }
            var size = Intersection.Miss;
            var pace = 1f;
            for (var part = begin.Time == ray.Time ? 1 : 0; part < (last ? 2 : 1) && id < 0; part++)
            {
                // 最後は、残りの部分を調べた後に、その先のまっすぐな部分を調べる。
                (from, direction, length, size, pace) = (ray.X, ray.P.Normalized(), ray.Time, Intersection.Miss, 1f);
                if (part == 0)
                {
                    var way = ray.X - begin.X;
                    size = way.Length();
                    (from, direction, length, pace) = (begin.X, way * (1f / size), begin.Time, (ray.Time - begin.Time) / size);
                }
                var (hit, other) = Nearest(from, direction, length, camera, shapes, nodes, triangles, size, pace);
                if (other >= 0)
                {
                    (id, found) = (other, hit);
                    length += hit.T * pace;
                }
            }
            if (last || id >= 0)
                break;
            begin = ray;
        }
        return new(from, id, direction, found, length);
    }

    private static void LensedPickKernel(Index1D index, CameraData camera, ArrayView<LensData> lenses, int pixel, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<int> result) =>
        result[index] = Arrive(Ray(camera, pixel), camera, lenses, shapes, nodes, triangles).Id;

    private static void LensedBlock(Index1D block, int size, CameraData camera, ArrayView<LensData> lenses, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth, ArrayView<uint> color, ArrayView<float> depth, ArrayView<Float3> normal)
    {
        var end = XMath.Min((block + 1) * size, color.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var d = Ray(camera, i);
            var seen = Arrive(d, camera, lenses, shapes, nodes, triangles);
            depth[i] = Intersection.Miss;
            color[i] = Pack(new(0f, 0f, 0f));
            if (seen.Id < 0)
                continue;
            var (p, still) = (seen.From + seen.Direction * seen.Hit.T, new Float3(0f, 0f, 0f));
            // 重力の深い所から出た光は、振動数が下がって届く。
            var slowed = LensRay.Clock(LensRay.Pull(p, still, seen.Length, lenses).Depth) / LensRay.Clock(LensRay.Pull(still, still, 0f, lenses).Depth);
            var light = Lit(seen.Id, seen.Hit, seen.From, seen.Direction, seen.Length, camera.Shift(d) * slowed, camera, shapes, lights, nodes, triangles, warmth);
            (depth[i], normal[i]) = (seen.Length, Facing(seen.Hit, seen.Direction).Normal);
            light = Dazzling(light, seen.Id, shapes, lights);
            color[i] = Pack(new(Srgb(light.X), Srgb(light.Y), Srgb(light.Z)));
        }
    }
}
