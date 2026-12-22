using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>RGBA 各8ビットの画像。補助線とハンドルの色は、不透明度を掛ける前の値。</summary>
public sealed record Image(int Width, int Height, byte[] Rgba);

/// <summary>画素ごとの、最初に当たった物体。</summary>
public sealed record IdBuffer(int Width, int Height, int[] Indices, Guid[] Objects)
{
    public Guid? At(int x, int y)
    {
        if (x < 0 || y < 0 || x >= Width || y >= Height)
            return null;
        var i = Indices[y * Width + x];
        return i < 0 ? null : Objects[i];
    }
}

/// <summary>平坦な空間の簡易レイトレーサ。すべてのレイヤーを同じ光線から求める。</summary>
/// <param name="meshes">メッシュファイルのパスから BVH を得る。読めなければ null。</param>
public sealed class RayTracer(Accelerator accelerator, Func<string, MeshBvh?> meshes) : IDisposable
{
    private readonly Action<Index1D, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<uint>, ArrayView<int>, ArrayView<float>> trace =
        accelerator.LoadAutoGroupedStreamKernel<Index1D, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<uint>, ArrayView<int>, ArrayView<float>>(TraceKernel);
    private readonly Action<Index1D, CameraData, GuideData, ArrayView<float>, ArrayView<uint>> guide =
        accelerator.LoadAutoGroupedStreamKernel<Index1D, CameraData, GuideData, ArrayView<float>, ArrayView<uint>>(GuideKernel);
    private readonly Action<Index1D, CameraData, GizmoData, ArrayView<uint>> gizmoKernel =
        accelerator.LoadAutoGroupedStreamKernel<Index1D, CameraData, GizmoData, ArrayView<uint>>(GizmoKernel);

    private MemoryBuffer1D<uint, Stride1D.Dense>? color;
    private MemoryBuffer1D<int, Stride1D.Dense>? ids;
    private MemoryBuffer1D<float, Stride1D.Dense>? depth;

    /// <summary>物体を描く。続けて呼ぶ RenderGuides は、ここで求めた奥行きで隠れる部分を判定する。</summary>
    public (Image Image, IdBuffer Ids) RenderScene(Scene scene, Camera camera, int width, int height)
    {
        Resize(width * height);
        var (shapes, objects, lights, nodes, triangles) = Prepare(scene, camera);
        // 空のバッファは作れないため、要素が無い時も1つ確保し、有効な長さだけを渡す。
        using var shapeBuffer = Upload(shapes);
        using var lightBuffer = Upload(lights);
        using var nodeBuffer = Upload(nodes);
        using var triangleBuffer = Upload(triangles);
        trace(width * height, new(camera, width, height), View(shapeBuffer, shapes), View(lightBuffer, lights),
            View(nodeBuffer, nodes), View(triangleBuffer, triangles), color!.View, ids!.View, depth!.View);
        accelerator.Synchronize();
        return (ReadImage(width, height), new(width, height, ids.GetAsArray1D(), [.. objects]));
    }

    public Image RenderGuides(Scene scene, Camera camera, int width, int height)
    {
        if (depth?.Length != width * height)
            throw new InvalidOperationException("先に RenderScene を同じ大きさで呼ぶ");
        guide(width * height, new(camera, width, height), GuideData.Create(scene.View, camera), depth.View, color!.View);
        accelerator.Synchronize();
        return ReadImage(width, height);
    }

    public Image RenderGizmo(Gizmo gizmo, Camera camera, int width, int height)
    {
        Resize(width * height);
        gizmoKernel(width * height, new(camera, width, height), GizmoData.Create(gizmo, camera, width, height), color!.View);
        accelerator.Synchronize();
        return ReadImage(width, height);
    }

    public void Dispose()
    {
        color?.Dispose();
        ids?.Dispose();
        depth?.Dispose();
    }

    private (List<ShapeData>, List<Guid>, List<LightData>, List<BvhNode>, List<TriangleData>) Prepare(Scene scene, Camera camera)
    {
        var shapes = new List<ShapeData>();
        var objects = new List<Guid>();
        var lights = new List<LightData>();
        var nodes = new List<BvhNode>();
        var triangles = new List<TriangleData>();
        var offsets = new Dictionary<MeshBvh, int>();
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            var pose = scene.WorldPose(node.Id);
            if (node.Trait(TraitKeys.Light) is { } light)
            {
                var directional = light.Text("kind") == "directional";
                lights.Add(new()
                {
                    IsDirectional = directional ? 1 : 0,
                    Vector = Float3.From(directional ? pose.Rotation.Rotate(Vector3D.UnitZ) : (pose.Position - camera.Position) * (1 / camera.Focus)),
                    Color = Float3.From(light.Vector("color") * light.Real("intensity")),
                });
            }
            if (node.Id == camera.Owner || node.Trait(TraitKeys.Shape) is not { } shape)
                continue;

            var data = new ShapeData { Color = Float3.From(node.Trait(TraitKeys.Appearance)?.Vector("color") ?? new(0.8, 0.8, 0.8)) };
            Vector3D half;
            switch (shape.Text("kind"))
            {
                case "sphere":
                    data.Kind = ShapeKind.Sphere;
                    half = Vector3D.One * shape.Real("radius");
                    break;
                case "box":
                    data.Kind = ShapeKind.Box;
                    half = shape.Vector("size") * 0.5;
                    break;
                case "cylinder" or "cone":
                    data.Kind = shape.Text("kind") == "cone" ? ShapeKind.Cone : ShapeKind.Cylinder;
                    half = new(shape.Real("radius"), shape.Real("radius"), shape.Real("height") / 2);
                    break;
                case "torus":
                    data.Kind = ShapeKind.Torus;
                    data.Minor = (float)(shape.Real("minorRadius") / shape.Real("majorRadius"));
                    half = Vector3D.One * shape.Real("majorRadius");
                    break;
                default:
                    if (meshes(shape.Text("file")) is not { } mesh)
                        continue;
                    if (!offsets.TryGetValue(mesh, out var first))
                    {
                        offsets.Add(mesh, first = nodes.Count);
                        var firstTriangle = triangles.Count;
                        foreach (var n in mesh.Nodes)
                            nodes.Add(n with { Skip = n.Skip + first, FirstTriangle = n.FirstTriangle + firstTriangle });
                        triangles.AddRange(mesh.Triangles);
                    }
                    (data.Kind, data.FirstNode, data.NodeCount) = (ShapeKind.Mesh, first, mesh.Nodes.Count);
                    half = Vector3D.One * mesh.Radius;
                    break;
            }
            half = new(half.X * node.Scale.X, half.Y * node.Scale.Y, half.Z * node.Scale.Z);
            // 逆変換の行。差は FP64 で取り、FP32 にするのは最後だけにする。
            var offset = camera.Position - pose.Position;
            Vector3D Row(Vector3D axis, double h) => pose.Rotation.Rotate(axis) * (1 / h);
            var (r0, r1, r2) = (Row(Vector3D.UnitX, half.X), Row(Vector3D.UnitY, half.Y), Row(Vector3D.UnitZ, half.Z));
            data.T = Float3.From(new(Vector3D.Dot(r0, offset), Vector3D.Dot(r1, offset), Vector3D.Dot(r2, offset)));
            (data.R0, data.R1, data.R2) = (Float3.From(r0 * camera.Focus), Float3.From(r1 * camera.Focus), Float3.From(r2 * camera.Focus));
            shapes.Add(data);
            objects.Add(node.Id);
        }
        if (lights.Count == 0)
            lights.Add(new() { IsDirectional = 1, Vector = Float3.From((camera.Up * 0.6 - camera.Right * 0.4 - camera.Forward).Normalized()), Color = new(1f, 1f, 1f) });
        return (shapes, objects, lights, nodes, triangles);
    }

    private MemoryBuffer1D<T, Stride1D.Dense> Upload<T>(List<T> items) where T : unmanaged =>
        accelerator.Allocate1D(items.Count > 0 ? items.ToArray() : new T[1]);

    private static ArrayView<T> View<T>(MemoryBuffer1D<T, Stride1D.Dense> buffer, List<T> items) where T : unmanaged =>
        buffer.View.AsContiguous().SubView(0, items.Count);

    private void Resize(int pixels)
    {
        if (color?.Length == pixels)
            return;
        Dispose();
        color = accelerator.Allocate1D<uint>(pixels);
        ids = accelerator.Allocate1D<int>(pixels);
        depth = accelerator.Allocate1D<float>(pixels);
    }

    private Image ReadImage(int width, int height)
    {
        var bytes = new byte[width * height * 4];
        System.Runtime.InteropServices.MemoryMarshal.AsBytes<uint>(color!.GetAsArray1D()).CopyTo(bytes);
        return new(width, height, bytes);
    }

    private static void TraceKernel(Index1D index, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<uint> color, ArrayView<int> ids, ArrayView<float> depth)
    {
        var d = camera.Direction(index.X % camera.Width + 0.5f, index.X / camera.Width + 0.5f);
        var best = new Hit { T = Intersection.Miss };
        var id = -1;
        for (var i = 0; i < shapes.IntLength; i++)
        {
            var hit = Intersection.Intersect(shapes[i], d, nodes, triangles);
            if (hit.T < best.T)
                (best, id) = (hit, i);
        }
        ids[index] = id;
        depth[index] = best.T;
        if (id < 0)
        {
            color[index] = Pack(new(0f, 0f, 0f), 1f);
            return;
        }
        var n = best.Normal.Normalized();
        if (Float3.Dot(n, d) > 0f)
            n *= -1f;
        var p = d * best.T;
        var light = new Float3(0.08f, 0.08f, 0.08f);
        for (var i = 0; i < lights.IntLength; i++)
        {
            var l = lights[i];
            var to = l.IsDirectional != 0 ? l.Vector : l.Vector - p;
            light += l.Color * XMath.Max(0f, Float3.Dot(n, to.Normalized()));
        }
        var c = shapes[id].Color;
        color[index] = Pack(new(Srgb(c.X * light.X), Srgb(c.Y * light.Y), Srgb(c.Z * light.Z)), 1f);
    }

    private static void GuideKernel(Index1D index, CameraData camera, GuideData guide, ArrayView<float> depth, ArrayView<uint> color)
    {
        float px = index.X % camera.Width + 0.5f, py = index.X / camera.Width + 0.5f;
        var d = camera.Direction(px, py);
        var limit = depth[index];
        var result = new Float3(0f, 0f, 0f);
        var alpha = 0f;

        // グリッド: z=0 の面との交点と、隣の画素の交点との差から、線を画素幅で描く。
        var t = guide.CameraZ / -d.Z;
        if (guide.ShowGrid != 0 && t > 0f && t < limit)
        {
            var dx = camera.Direction(px + 1f, py);
            var dy = camera.Direction(px, py + 1f);
            var p = d * t;
            var px1 = dx * (guide.CameraZ / -dx.Z) - p;
            var py1 = dy * (guide.CameraZ / -dy.Z) - p;
            var fx = XMath.Sqrt(px1.X * px1.X + py1.X * py1.X);
            var fy = XMath.Sqrt(px1.Y * px1.Y + py1.Y * py1.Y);
            var x = p.X + guide.CameraX;
            var y = p.Y + guide.CameraY;
            var minor = XMath.Max(Line(x, guide.Spacing, fx), Line(y, guide.Spacing, fy)) * 0.25f;
            var major = XMath.Max(Line(x, guide.Spacing * 10f, fx), Line(y, guide.Spacing * 10f, fy)) * 0.55f;
            result = new(0.6f, 0.65f, 0.7f);
            alpha = XMath.Max(minor, major);
        }

        if (guide.ShowAxes != 0)
        {
            for (var i = 0; i < 3; i++)
            {
                var a = new Float3(i == 0 ? 1f : 0f, i == 1 ? 1f : 0f, i == 2 ? 1f : 0f);
                var b = Float3.Dot(a, d);
                var denominator = 1f - b * b;
                if (denominator < 1e-8f)
                    continue;
                var s = (Float3.Dot(guide.Origin, d) * b - Float3.Dot(guide.Origin, a)) / denominator;
                var p = guide.Origin + a * s;
                var along = Float3.Dot(p, d);
                if (along <= 0f || along >= limit)
                    continue;
                var distance = (p - d * along).Length() / (along * camera.PixelSize);
                // 負の側は薄くして、向きが分かるようにする。
                var strength = XMath.Clamp(1.5f - distance, 0f, 1f) * (s >= 0f ? 1f : 0.35f);
                if (strength > alpha)
                    (result, alpha) = (AxisColor(i), strength);
            }
        }
        color[index] = Pack(result, alpha);
    }

    private static void GizmoKernel(Index1D index, CameraData camera, GizmoData gizmo, ArrayView<uint> color)
    {
        color[index] = 0;
        if (gizmo.Size <= 0f)
            return;
        var (axis, alpha) = gizmo.Evaluate(camera.Direction(index.X % camera.Width + 0.5f, index.X / camera.Width + 0.5f), 1.5f);
        if (axis >= 0)
            color[index] = Pack(AxisColor(axis), alpha);
    }

    /// <summary>間隔ごとの線の濃さ。線が画素より細かくなる遠方では消していく。</summary>
    private static float Line(float x, float spacing, float footprint)
    {
        var distance = XMath.Abs(x - spacing * XMath.Floor(x / spacing + 0.5f));
        return XMath.Clamp(1f - distance / footprint, 0f, 1f) * XMath.Clamp(1.5f - 4f * footprint / spacing, 0f, 1f);
    }

    private static Float3 AxisColor(int axis) =>
        axis == 0 ? new(0.95f, 0.3f, 0.3f) : axis == 1 ? new(0.35f, 0.8f, 0.35f) : new(0.35f, 0.55f, 1f);

    private static float Srgb(float v)
    {
        v = XMath.Clamp(v, 0f, 1f);
        return v <= 0.0031308f ? 12.92f * v : 1.055f * XMath.Pow(v, 1f / 2.4f) - 0.055f;
    }

    private static uint Pack(Float3 c, float a) =>
        (uint)(c.X * 255f + 0.5f) | (uint)(c.Y * 255f + 0.5f) << 8 | (uint)(c.Z * 255f + 0.5f) << 16 | (uint)(a * 255f + 0.5f) << 24;
}

public struct LightData
{
    /// <summary>平行光では光源へ向かう向き、点光源では位置（カメラが原点、注視距離が1）。</summary>
    public Float3 Vector;
    public Float3 Color;
    public int IsDirectional;
}

/// <summary>補助線の設定。長さは注視距離を1とする。</summary>
public struct GuideData
{
    public int ShowGrid, ShowAxes;
    public float CameraX, CameraY, CameraZ, Spacing;
    public Float3 Origin;

    /// <summary>グリッドの間隔は注視距離に合わせて10倍ずつ変える。</summary>
    public static double GridSpacing(Camera camera) => Math.Pow(10, Math.Floor(Math.Log10(camera.Focus)));

    public static GuideData Create(ViewSettings view, Camera camera)
    {
        var spacing = GridSpacing(camera);
        var period = spacing * 10;
        var unit = 1 / camera.Focus;
        return new()
        {
            ShowGrid = view.ShowGrid ? 1 : 0,
            ShowAxes = view.ShowAxes ? 1 : 0,
            // 原点から遠くても線の位置がずれないよう、周期で割った余りを FP64 で求める。
            CameraX = (float)(Math.IEEERemainder(camera.Position.X, period) * unit),
            CameraY = (float)(Math.IEEERemainder(camera.Position.Y, period) * unit),
            CameraZ = (float)(camera.Position.Z * unit),
            Spacing = (float)(spacing * unit),
            Origin = Float3.From(camera.Position * -unit),
        };
    }
}
