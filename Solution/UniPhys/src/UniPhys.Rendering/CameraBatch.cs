using ILGPU;
using UniPhys.Compute;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>物体の座標からワールド座標への変換。回転は四元数。</summary>
public struct BodyPose
{
    public Float3 Position;
    public float X, Y, Z, W;

    public static BodyPose From(Pose p) => new() { Position = Float3.From(p.Position), X = (float)p.Rotation.X, Y = (float)p.Rotation.Y, Z = (float)p.Rotation.Z, W = (float)p.Rotation.W };

    public readonly Float3 Rotate(Float3 v)
    {
        var axis = new Float3(X, Y, Z);
        var t = Float3.Cross(axis, v) * 2f;
        return v + t * W + Float3.Cross(axis, t);
    }

    public readonly Float3 Transform(Float3 v) => Rotate(v) + Position;
}

/// <summary>どれだけの数の、どんな画像を求めるか。</summary>
public readonly struct BatchSize(int bodies, int cameras, int shapes, int lights, int width, int height)
{
    public readonly int Bodies = bodies, Cameras = cameras, Shapes = shapes, Lights = lights, Width = width, Height = height;
    public int Pixels => Width * Height;
}

/// <summary>物体に付いたカメラ。向きと位置は、付いている物体の座標で表す。</summary>
public struct MountedCamera
{
    public CameraData View;
    public Float3 Position;
    /// <summary>付いている物体の番号。動かない物なら −1。</summary>
    public int Body;
    /// <summary>1 なら、Target を画面の中心に置く。Target は、物体 TargetBody の座標で表す。</summary>
    public int Gazes, TargetBody;
    public Float3 Target;
}

/// <summary>
/// 同じ剛体のシーンをいくつも並べて動かす時に、体に付けたカメラの画像を、すべての世界の分まとめて求める。
/// 画素の計算は画面と同じ関数を使う。姿勢も画像もデバイスのメモリに置いたままなので、物理から学習まで CPU を通らない。
/// </summary>
/// <remarks>剛体の、基本形状とメッシュだけを描く。間接光は、画面と同じく「間接光」の表示が有効なら描く。温度の色、光の遅れ、曲がった時空、補助線は含めない。1つのスレッドから使う。</remarks>
public sealed class CameraBatch : IDisposable
{
    private readonly Action<Index1D, BatchSize, ArrayView<BodyPose>, ArrayView<MountedCamera>, ArrayView<int>, ArrayView<int>, ArrayView<ShapeData>, ArrayView<int>, ArrayView<LightData>, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<CameraData>, uint> place;
    private readonly Action<Index1D, int, BatchSize, ArrayView<CameraData>, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<uint>, ArrayView<float>, ArrayView<Float3>> trace;
    private readonly MemoryBuffer1D<MountedCamera, Stride1D.Dense> mounted;
    private readonly MemoryBuffer1D<int, Stride1D.Dense> shapeBodies, shapeCameras, lightBodies;
    private readonly MemoryBuffer1D<ShapeData, Stride1D.Dense> shapes, placedShapes;
    private readonly MemoryBuffer1D<LightData, Stride1D.Dense> lights, placedLights;
    private readonly MemoryBuffer1D<CameraData, Stride1D.Dense> views;
    private readonly MemoryBuffer1D<BvhNode, Stride1D.Dense> nodes;
    private readonly MemoryBuffer1D<TriangleData, Stride1D.Dense> triangles;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> tables;
    private readonly BatchSize size;
    /// <summary>間接光を足すカーネル。描かないシーンでは null（カーネルを準備しない）。</summary>
    private readonly Action<Index1D, int, BatchSize, ArrayView<CameraData>, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<uint>, ArrayView<Float3>>? bounce;
    private readonly MemoryBuffer1D<Float3, Stride1D.Dense>? direct;
    /// <summary>1回のカーネル呼び出しで描く画素の数。理由は RayTracer と同じ。</summary>
    private readonly int block;

    /// <param name="accelerator">姿勢と画像を置くデバイス。学習の物理と同じものを渡す。</param>
    /// <param name="scene">時刻0のシーン。すべての世界で、形、色、光源が同じとみなす。環境光による表示の有無に従う。</param>
    /// <param name="bodies">動く物。物体か「一体」グループの ID と、姿勢を表す座標系の、時刻0での姿勢（ワールド座標）。座標系の原点は、重心など、どこでもよい。</param>
    /// <param name="cameras">特性「カメラ」を持つ物体。中にある物体かグループが bodies にあれば、それに付いて動く。</param>
    /// <param name="meshes">メッシュファイルのパスから BVH を得る。</param>
    public CameraBatch(Accelerator accelerator, Scene scene, IReadOnlyList<(Guid Node, Pose Start)> bodies, IReadOnlyList<Guid> cameras, int worlds, int width, int height, Func<string, MeshBvh?> meshes)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(worlds, 1);
        ArgumentOutOfRangeException.ThrowIfLessThan(cameras.Count, 1);
        ArgumentOutOfRangeException.ThrowIfLessThan(width, 1);
        ArgumentOutOfRangeException.ThrowIfLessThan(height, 1);
        var numbers = bodies.Select((b, i) => (b.Node, i)).ToDictionary(b => b.Node, b => b.i);
        int Body(Guid id)
        {
            for (Guid? at = id; at is { } node; at = scene.Nodes[node].Parent)
                if (numbers.TryGetValue(node, out var i))
                    return i;
            return -1;
        }
        Pose Rest(int body) => body < 0 ? Pose.Identity : bodies[body].Start;
        Vector3D In(int body, Vector3D direction) => Rest(body).Inverse().Rotation.Rotate(direction);

        // 原点にカメラを置いて求めた値は、時刻0のワールド座標で表した形になる。それを、付いている物体の座標に直す。
        var plain = scene with { View = scene.View with { ShowHeat = false, Glow = null, LightSpeed = null } };
        var (data, owners, lamps, tree, faces, table) = RayTracer.Prepare(meshes, [], plain, new(default, Vector3D.UnitX, Vector3D.UnitY, -Vector3D.UnitZ, 1, 1), null, null, RayTracer.LightRays, false);
        var carriers = owners.Select(Body).ToArray();
        for (var i = 0; i < data.Count; i++)
        {
            var (shape, rest) = (data[i], Rest(carriers[i]));
            var (r0, r1, r2) = (Wide(shape.R0), Wide(shape.R1), Wide(shape.R2));
            shape.T += Float3.From(new(Vector3D.Dot(r0, rest.Position), Vector3D.Dot(r1, rest.Position), Vector3D.Dot(r2, rest.Position)));
            (shape.R0, shape.R1, shape.R2) = (Float3.From(In(carriers[i], r0)), Float3.From(In(carriers[i], r1)), Float3.From(In(carriers[i], r2)));
            shape.Center = Float3.From(rest.Inverse().Transform(Wide(shape.Center)));
            data[i] = shape;
        }
        // 光源は、Prepare が加えた順（ツリーの順）に並ぶ。最後に環境光が付くことがある。
        var lit = scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Light) is not null).Select(n => Body(n.Id)).ToArray();
        var holders = lamps.Select((_, i) => i < lit.Length ? lit[i] : -1).ToArray();
        for (var i = 0; i < lamps.Count; i++)
        {
            var (lamp, body) = (lamps[i], holders[i]);
            lamp.Vector = Float3.From(lamp.Kind == LightKind.Directional ? In(body, Wide(lamp.Vector)) : Rest(body).Inverse().Transform(Wide(lamp.Vector)));
            (lamp.AxisX, lamp.AxisY, lamp.AxisZ) = (Float3.From(In(body, Wide(lamp.AxisX))), Float3.From(In(body, Wide(lamp.AxisY))), Float3.From(In(body, Wide(lamp.AxisZ))));
            lamps[i] = lamp;
        }
        var eyes = cameras.Select(id =>
        {
            var trait = (scene.Nodes[id] as SceneObject)?.Trait(TraitKeys.Camera) ?? throw new ArgumentException("カメラではない物がある", nameof(cameras));
            var (body, camera) = (Body(id), Camera.Of(scene, id));
            var eye = new MountedCamera
            {
                Body = body, Position = Float3.From(Rest(body).Inverse().Transform(camera.Position)), TargetBody = -1,
                View = new(camera with { Right = In(body, camera.Right), Up = In(body, camera.Up), Forward = In(body, camera.Forward), Speed = default }, width, height),
            };
            var (target, point) = trait.Text("follow") switch
            {
                "lookAt" when trait.Reference("target") is { } t => (Body(t), scene.WorldPose(t).Position),
                "point" => (-1, trait.Vector("point")),
                _ => (-1, (Vector3D?)null),
            };
            if (point is { } p && (p - camera.Position).Length > 0)
                (eye.Gazes, eye.TargetBody, eye.Target) = (1, target, Float3.From(Rest(target).Inverse().Transform(p)));
            return eye;
        }).ToList();

        ArgumentOutOfRangeException.ThrowIfGreaterThan((long)worlds * cameras.Count * Math.Max((long)width * height, data.Count), int.MaxValue, nameof(worlds));
        (Worlds, size) = (worlds, new(bodies.Count, cameras.Count, data.Count, lamps.Count, width, height));
        block = accelerator.AcceleratorType == AcceleratorType.CPU ? 256 : 1;
        place = accelerator.LoadKernel<BatchSize, ArrayView<BodyPose>, ArrayView<MountedCamera>, ArrayView<int>, ArrayView<int>, ArrayView<ShapeData>, ArrayView<int>, ArrayView<LightData>, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<CameraData>, uint>(PlaceKernel);
        trace = accelerator.LoadKernel<int, BatchSize, ArrayView<CameraData>, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<uint>, ArrayView<float>, ArrayView<Float3>>(TraceKernel);
        if (scene.View.IndirectLight && (lamps.Any(l => l.Kind != LightKind.Ambient) || data.Any(s => s.Glow > 0f)))
        {
            RayTracer.SurroundByPaths(lamps);
            bounce = accelerator.LoadKernel<int, BatchSize, ArrayView<CameraData>, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<uint>, ArrayView<Float3>>(BounceKernel);
            // 間接光を足すまで、直接の光を、画面の値に直す前の量で持つ。
            direct = accelerator.Allocate1D<Float3>((long)worlds * cameras.Count * width * height);
        }
        // 空のバッファは作れないため、要素が無い時も1つ分を確保する。数は size で渡す。
        MemoryBuffer1D<T, Stride1D.Dense> Hold<T>(IReadOnlyCollection<T> items) where T : unmanaged => accelerator.Allocate1D(items.Count > 0 ? items.ToArray() : [default]);
        (mounted, shapeBodies, lightBodies, shapes, lights) = (Hold(eyes), Hold(carriers), Hold(holders), Hold(data), Hold(lamps));
        (nodes, triangles, tables) = (Hold(tree), Hold(faces), Hold(table));
        // カメラ自身の形は、内側が写らないよう、そのカメラの画像にだけ出さない。
        shapeCameras = Hold(owners.Select(o => cameras.ToList().IndexOf(o)).ToArray());
        placedShapes = accelerator.Allocate1D<ShapeData>((long)worlds * cameras.Count * Math.Max(1, data.Count));
        placedLights = accelerator.Allocate1D<LightData>((long)worlds * cameras.Count * Math.Max(1, lamps.Count));
        views = accelerator.Allocate1D<CameraData>((long)worlds * cameras.Count);
    }

    /// <summary>開口があるカメラで、1画素に使う開口の中の点の数。</summary>
    private const int LensPoints = 16;

    private uint shots;

    public int Worlds { get; }
    /// <summary>画像の要素の数。世界、カメラ、行（上から）、列の順に並ぶ。</summary>
    public long Length => views.Length * size.Pixels;

    /// <summary>すべての世界の画像を求める命令を、デバイスの列に積む。終わるのは待たない。</summary>
    /// <param name="poses">世界、物体（bodies の順）の順に並べた、今の姿勢。</param>
    /// <param name="color">RGBA 各8ビット。画面と同じ sRGB の値。</param>
    /// <param name="depth">カメラの向きに測った奥行き [m]。何も無い所は 0。</param>
    public void Render(ArrayView<BodyPose> poses, ArrayView<uint> color, ArrayView<float> depth) => Render(poses, color, depth, 0, Worlds);

    /// <summary>first 番から count 個の世界だけを描く。配列はすべての世界の分を渡し、ほかの世界の画像は変えない。1回の命令を短く区切る時に使う。</summary>
    public void Render(ArrayView<BodyPose> poses, ArrayView<uint> color, ArrayView<float> depth, int first, int count)
    {
        if (poses.Length != (long)Worlds * size.Bodies || color.Length != Length || depth.Length != Length)
            throw new ArgumentException("配列の長さが、世界、物体、画素の数と合わない");
        ArgumentOutOfRangeException.ThrowIfNegative(first);
        ArgumentOutOfRangeException.ThrowIfLessThan(count, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(count, Worlds - first);
        // 選んだ世界の分だけを切り出して渡すので、カーネルは範囲を知らなくてよい。
        ArrayView<Float3> Held() => direct is null ? default : Part(direct.View.AsContiguous(), size.Cameras * (long)size.Pixels);
        ArrayView<T> Part<T>(ArrayView<T> all, long each) where T : unmanaged => all.SubView(first * each, count * each);
        long images = size.Cameras, pixels = images * size.Pixels;
        var seen = Part(views.View.AsContiguous(), images);
        var (bodies, things, lamps) = (Part(poses, size.Bodies), Part(placedShapes.View.AsContiguous(), images * size.Shapes), Part(placedLights.View.AsContiguous(), images * size.Lights));
        place((Index1D)(int)seen.Length, size, bodies, mounted.View, shapeBodies.View, shapeCameras.View, shapes.View, lightBodies.View, lights.View, things, lamps, seen,
            // 素子の雑音は、描くたびに変える。区切って描く時は、最初の区切りで番号を進める。
            first == 0 ? ++shots : shots);
        trace((Index1D)(int)((count * pixels + block - 1) / block), block, size, seen, things, lamps, nodes.View, triangles.View, tables.View, Part(color, pixels), Part(depth, pixels), Held());
        bounce?.Invoke((Index1D)(int)((count * pixels + block - 1) / block), block, size, seen, things, lamps, nodes.View, triangles.View, tables.View, Part(color, pixels), Held());
    }

    public void Dispose()
    {
        direct?.Dispose();
        foreach (var buffer in new MemoryBuffer[] { mounted, shapeBodies, shapeCameras, lightBodies, shapes, lights, nodes, triangles, tables, placedShapes, placedLights, views })
            buffer.Dispose();
    }

    private static Vector3D Wide(Float3 v) => new(v.X, v.Y, v.Z);

    private static BodyPose Of(ArrayView<BodyPose> poses, int first, int body) => body < 0 ? new() { W = 1f } : poses[first + body];

    /// <summary>1枚の画像について、物体と光源を、カメラを原点とする座標に置く。</summary>
    private static void PlaceKernel(Index1D index, BatchSize size, ArrayView<BodyPose> poses, ArrayView<MountedCamera> cameras, ArrayView<int> shapeBodies, ArrayView<int> shapeCameras, ArrayView<ShapeData> shapes,
        ArrayView<int> lightBodies, ArrayView<LightData> lights, ArrayView<ShapeData> placedShapes, ArrayView<LightData> placedLights, ArrayView<CameraData> views, uint shot)
    {
        var world = index / size.Cameras * size.Bodies;
        var number = index % size.Cameras;
        var camera = cameras[number];
        var mount = Of(poses, world, camera.Body);
        var at = mount.Transform(camera.Position);
        var (right, up, forward) = (mount.Rotate(camera.View.Right), mount.Rotate(camera.View.Up), mount.Rotate(camera.View.Forward));
        if (camera.Gazes != 0)
        {
            // Camera.Of と同じく、上は +Z とし、真上と真下を向く時は、右を +X とする。
            var to = Of(poses, world, camera.TargetBody).Transform(camera.Target) - at;
            if (to.LengthSquared() > 0f)
            {
                forward = to.Normalized();
                var side = new Float3(forward.Y, -forward.X, 0f);
                right = side.LengthSquared() > 1e-12f ? side.Normalized() : new(1f, 0f, 0f);
                up = Float3.Cross(right, forward);
            }
        }
        views[index] = camera.View with { Right = right, Up = up, Forward = forward, Shot = shot };
        for (var i = 0; i < size.Shapes; i++)
        {
            var shape = shapes[i];
            var pose = Of(poses, world, shapeBodies[i]);
            var offset = at - pose.Position;
            (shape.R0, shape.R1, shape.R2) = (pose.Rotate(shape.R0), pose.Rotate(shape.R1), pose.Rotate(shape.R2));
            shape.T += shape.ToLocal(offset);
            shape.Center = pose.Rotate(shape.Center) - offset;
            // 負にすると、どの光線も届かないとみなされる。
            shape.ReachSquared = shapeCameras[i] == number ? -1e30f : shape.ReachSquared;
            placedShapes[index * size.Shapes + i] = shape;
        }
        for (var i = 0; i < size.Lights; i++)
        {
            var light = lights[i];
            var pose = Of(poses, world, lightBodies[i]);
            light.Vector = light.Kind == LightKind.Directional ? pose.Rotate(light.Vector) : pose.Transform(light.Vector) - at;
            (light.AxisX, light.AxisY, light.AxisZ) = (pose.Rotate(light.AxisX), pose.Rotate(light.AxisY), pose.Rotate(light.AxisZ));
            placedLights[index * size.Lights + i] = light;
        }
    }

    private static void TraceKernel(Index1D block, int count, BatchSize size, ArrayView<CameraData> views, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> tables, ArrayView<uint> color, ArrayView<float> depth, ArrayView<Float3> held)
    {
        var end = XMath.Min((block + 1) * count, color.IntLength);
        for (var i = block * count; i < end; i++)
        {
            var view = i / size.Pixels;
            var camera = views[view];
            var (own, lamps) = (shapes.SubView(view * size.Shapes, size.Shapes), lights.SubView(view * size.Lights, size.Lights));
            var (x, y) = camera.Center(i % size.Pixels);
            var d = camera.Direction(x, y);
            var (hit, id) = RayTracer.Nearest(new(0f, 0f, 0f), d, 0f, camera.PixelSize, own, nodes, triangles);
            var seen = new Float3(0f, 0f, 0f);
            // 開口があるカメラは、開口の中の多くの点から見た光の量を平均する。奥行きは、中心から見た値。
            var points = camera.LensRadius > 0f ? LensPoints : 1;
            for (var k = 0; k < points; k++)
            {
                var (start, way) = points > 1 ? camera.Through(x, y, k + 1) : (new Float3(0f, 0f, 0f), d);
                var (first, what) = points > 1 ? RayTracer.Nearest(start, way, 0f, camera.PixelSize, own, nodes, triangles) : (hit, id);
                seen += what >= 0 ? RayTracer.Dazzling(RayTracer.Lit(what, first, start, way, first.T, 1f, camera, own, lamps, nodes, triangles, tables), what, own, lamps)
                    : RayTracer.Scenery(way, lamps, tables);
            }
            seen *= 1f / points;
            if (held.Length > 0)
                held[i] = seen;
            var shown = Film.Tone(Sensor.Read(seen, camera.Electrons, camera.ReadNoise, Sensor.Seed((uint)i, camera.Shot)));
            color[i] = RayTracer.Pack(new(RayTracer.Srgb(shown.X), RayTracer.Srgb(shown.Y), RayTracer.Srgb(shown.Z)));
            depth[i] = id >= 0 ? hit.T * Float3.Dot(d, camera.Forward) : 0f;
        }
    }

    /// <summary>描いた画像に、2回以上跳ね返って届く光を足す。乱数の種と足し方は画面と同じなので、同じ画像になる。</summary>
    private static void BounceKernel(Index1D block, int count, BatchSize size, ArrayView<CameraData> views, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> tables, ArrayView<uint> color, ArrayView<Float3> held)
    {
        var end = XMath.Min((block + 1) * count, color.IntLength);
        for (var i = block * count; i < end; i++)
        {
            var view = i / size.Pixels;
            var pixel = i % size.Pixels;
            var camera = views[view];
            var (own, lamps) = (shapes.SubView(view * size.Shapes, size.Shapes), lights.SubView(view * size.Lights, size.Lights));
            var (x, y) = camera.Center(pixel);
            var seed = AreaLight.Mixed((uint)pixel + 0x51633e2du);
            var bounced = new Float3(0f, 0f, 0f);
            if (camera.LensRadius > 0f)
                for (var k = 0; k < RayTracer.Paths; k++)
                {
                    var (start, way) = camera.Through(x, y, k + 1);
                    bounced += RayTracer.Walk(way, k, 1, seed, camera, own, lamps, nodes, triangles, tables, start);
                }
            else
                bounced = RayTracer.Walk(camera.Direction(x, y), 0, RayTracer.Paths, seed, camera, own, lamps, nodes, triangles, tables);
            bounced *= 1f / RayTracer.Paths;
            var light = Film.Tone(Sensor.Read(held[i] + bounced, camera.Electrons, camera.ReadNoise, Sensor.Seed((uint)i, camera.Shot)));
            color[i] = RayTracer.Pack(new(RayTracer.Srgb(light.X), RayTracer.Srgb(light.Y), RayTracer.Srgb(light.Z)));
        }
    }
}
