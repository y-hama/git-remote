using System.Diagnostics;
using UniPhys.Compute;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>RGBA 各8ビットの不透明な画像。</summary>
public sealed record Image(int Width, int Height, byte[] Rgba);

/// <summary>平坦な空間の簡易レイトレーサ。すべてのレイヤーを同じ光線から求める。</summary>
/// <param name="meshes">メッシュファイルのパスから BVH を得る。読めなければ null。</param>
public sealed partial class RayTracer(Accelerator accelerator, Func<string, MeshBvh?> meshes) : IDisposable
{
    private readonly Action<Index1D, int, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<uint>, ArrayView<float>, ArrayView<Float3>, ArrayView<int>, ArrayView<Float3>> trace =
        accelerator.LoadKernel<int, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<uint>, ArrayView<float>, ArrayView<Float3>, ArrayView<int>, ArrayView<Float3>>(TraceBlock);
    private readonly Action<Index1D, int, CameraData, GuideData, ArrayView<float>, ArrayView<Float3>, ArrayView<uint>> guide =
        accelerator.LoadKernel<int, CameraData, GuideData, ArrayView<float>, ArrayView<Float3>, ArrayView<uint>>(GuideBlock);
    private readonly Action<Index1D, int, CameraData, GizmoData, ArrayView<uint>> handle =
        accelerator.LoadKernel<int, CameraData, GizmoData, ArrayView<uint>>(GizmoBlock);
    private readonly Action<Index1D, int, int, ArrayView<uint>, ArrayView<Float3>, ArrayView<Float3>> add = accelerator.LoadKernel<int, int, ArrayView<uint>, ArrayView<Float3>, ArrayView<Float3>>(AddBlock);
    private readonly Action<Index1D, int, float, ArrayView<Float3>, ArrayView<uint>> average = accelerator.LoadKernel<int, float, ArrayView<Float3>, ArrayView<uint>>(AverageBlock);
    private readonly Action<Index1D, int, ArrayView<uint>, ArrayView<Float3>> develop = accelerator.LoadKernel<int, ArrayView<uint>, ArrayView<Float3>>(DevelopBlock);
    private readonly Action<Index1D, int, ArrayView<uint>, ArrayView<uint>, ArrayView<Float3>> uncover = accelerator.LoadKernel<int, ArrayView<uint>, ArrayView<uint>, ArrayView<Float3>>(UncoverBlock);
    private readonly Action<Index1D, CameraData, int, ArrayView<ShapeData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<int>> pick =
        accelerator.LoadKernel<CameraData, int, ArrayView<ShapeData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<int>>(PickKernel);

    /// <summary>
    /// 1回のカーネル呼び出しで描く画素の数。CPU では呼び出しの手間が画素の計算より重いため、まとめて描く。
    /// 画素ごとの計算は変わらないので、画像は同じになる。
    /// </summary>
    private readonly int blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? CpuBlockSize : 1;

    private const int CpuBlockSize = 256;

    /// <summary>置いた形の流体を、容器に重ねるために広げる幅の、注視距離に対する比。面の上から次の区間を始める時のずらし幅より大きくする。</summary>
    private const double TouchMargin = 1e-3;

    /// <summary>1本の光線をたどる区間の数の上限。向かい合った鏡のように、光がほとんど弱まらない時に打ち切る。</summary>
    private const int MostCrossings = 64;

    /// <summary>これより小さい割合の光は追わない。画面の明るい所の値の1段より小さい。</summary>
    private const float Faint = 1f / 1024f;

    /// <summary>止まった画面に足す光線の、1画素の本数の下限と上限。その間は、平均の残りの誤差を測って止める（<see cref="Settled"/>）。</summary>
    public const int FewestSamples = 16, MostSamples = 4096;

    /// <summary>これ以上足しても、画面の値がほとんど変わらないか。<see cref="Render"/> で描き直すと false に戻る。</summary>
    /// <remarks>
    /// 本数が倍になった時の画像どうしを比べる。N 本の平均と 2N 本の平均の差は、N 本の平均に残る誤差と同じ大きさなので、
    /// 画面の値で2段以上違う画素が 1000 に1つ以下になれば、残りの誤差は見分けられない。シーンや機種に合わせた値を持たずに済む。
    /// </remarks>
    public bool Settled { get; private set; }

    private byte[]? settling;
    private int settlingCount;

    /// <summary>点光源の強さを決める距離。スケールの代表長さに対する倍率。</summary>
    private const double LightReach = Exposure.Reach;

    /// <summary>周りの光の影を調べる光線の数。止まっている画面では、足して平均するほど増える。</summary>
    private const int SurroundingRays = 16, PlayingSurroundingRays = 4, SubpixelRays = 8, MostSurroundingRays = 8;
    /// <summary>囲む球の半径と距離の比の2乗が、これより大きい物が近くにあれば、周りの光へ向ける光線を増やす。</summary>
    private const float FarShade = 0.06f;

    /// <summary>1つの所から、光る面へ飛ばす光線の数。画面と、画素を分けずに保存する画像。</summary>
    internal const int LightRays = 16, SavedLightRays = 64;

    private readonly SlicePaint paint = new(accelerator);
    private readonly Film film = new(accelerator);
    private readonly JointMarks marks = new(accelerator);
    private readonly Input<ShapeData> shapeInput = new(accelerator);
    private readonly Input<LightData> lightInput = new(accelerator);
    private readonly Input<LightData> edgeInput = new(accelerator);
    private readonly Input<BvhNode> nodeInput = new(accelerator);
    private readonly Input<TriangleData> triangleInput = new(accelerator);
    private readonly Input<float> warmthInput = new(accelerator);
    private readonly Dictionary<Guid, SurfaceBvh> deformed = [];
    private readonly MemoryBuffer1D<int, Stride1D.Dense> picked = accelerator.Allocate1D<int>(1);
    private MemoryBuffer1D<uint, Stride1D.Dense>? color;
    private MemoryBuffer1D<float, Stride1D.Dense>? depth;
    /// <summary>画素の値（0〜1）に収まらない分の光の量。画素の値と足すと、描いた光の量になる。階調の曲線は、足して平均した後に通す。</summary>
    private MemoryBuffer1D<Float3, Stride1D.Dense>? excess;
    /// <summary>画素に写っている物体の番号。</summary>
    private MemoryBuffer1D<int, Stride1D.Dense>? ids;
    private MemoryBuffer1D<Float3, Stride1D.Dense>? normal;
    /// <summary>1画素に何本もの光線を通す時の、光の量の合計。</summary>
    private MemoryBuffer1D<Float3, Stride1D.Dense>? sum;
    private PageLockedArray1D<uint>? staging;
    private Action<Index1D, int, float, CameraData, ArrayView<Float3>, ArrayView<uint>, ArrayView<Float3>>? expose;
    /// <summary>雑音を加えて出した画像の数。</summary>
    private uint shots;
    /// <summary>重ね描きする前の画像。帯に分けて描く時に、重ね描きした画素を見分ける。</summary>
    private MemoryBuffer1D<uint, Stride1D.Dense>? covered;

    /// <summary>直前の Render で、計算と、画像をデバイスから読み出すのにかかった時間。</summary>
    public (TimeSpan Compute, TimeSpan Transfer) LastTimes { get; private set; }

    /// <summary>物体を描き、シーンの表示設定に従う補助線と、ハンドルを重ねる。</summary>
    /// <param name="surfaces">変形した物体の、今の表面。元の形の代わりに描く。</param>
    /// <param name="reuse">使い終えた画像の領域。大きさが同じなら書き込み先に使う。</param>
    /// <param name="joints">関節の印を重ねるか。</param>
    /// <param name="smooth">輪郭の画素に光線を足し、間接光のざらつきを均すか。画面に出す時に使う。</param>
    /// <param name="playing">再生中の画像か。周りの光と間接光の光線を減らして速く描く。ざらつきは増えるが、明るさは偏らない。</param>
    public Image Render(Scene scene, Camera camera, int width, int height, Gizmo? gizmo = null, byte[]? reuse = null, IReadOnlyDictionary<Guid, Surface>? surfaces = null, HeatMap? heat = null, bool joints = false, bool smooth = false, bool playing = false, IReadOnlyList<(Vector3D Min, Vector3D Max)>? boxes = null) =>
        Draw(scene, new(camera, width, height), camera, height, gizmo, reuse, surfaces, heat, joints: joints, smooth: smooth, paths: playing ? PlayingPaths : Paths, playing: playing, boxes: boxes)!;

    /// <summary>直前の Render と同じ画面に、画素の中の別の場所を通る光線を1本ずつ加え、平均した画像にする。輪郭や影のぎざぎざが減る。</summary>
    /// <param name="sample">何本目の光線か。Render が 0 で、1 から順に呼ぶ。</param>
    /// <param name="read">画像を読み出すか。読み出さない時は null を返す。</param>
    public Image? Refine(int sample, bool read, Scene scene, Camera camera, int width, int height, Gizmo? gizmo = null, byte[]? reuse = null, IReadOnlyDictionary<Guid, Surface>? surfaces = null, HeatMap? heat = null, bool joints = false, bool smooth = false, IReadOnlyList<(Vector3D Min, Vector3D Max)>? boxes = null)
    {
        var (jx, jy) = (Camera.Halton(sample, 2) - 0.5, Camera.Halton(sample, 3) - 0.5);
        // 開口があるカメラは、足す1枚ごとに、開口の中の別の点を通して見る。
        var lensed = false;
        if (camera.Aperture > 0)
        {
            var (moved, shift) = camera.Through(sample, width, height);
            (camera, jx, jy, lensed) = (moved, jx + shift.X, jy + shift.Y, true);
        }
        return Draw(scene, new CameraData(camera, width, height, shift: (jx, jy)) with { GlossRays = RefineGlossRays, GlossSample = sample }, camera, height, gizmo, reuse, surfaces, heat, sample, read, joints, smooth: smooth, boxes: boxes, lensed: lensed);
    }

    /// <summary>width×height の画像のうち、top 行から rows 行だけを描く。全体を一度に描いた時と同じ画素になる。</summary>
    /// <param name="lineWidth">補助線の太さ [画素]。</param>
    /// <param name="over">画素の値の上限を超えた光の量の受け先。後で画素を平均する時は、平均してから上限で切る。</param>
    internal Image RenderBand(Scene scene, Camera camera, int width, int height, int top, int rows, int lineWidth, byte[]? reuse, IReadOnlyDictionary<Guid, Surface>? surfaces, HeatMap? heat = null, Float3[]? over = null, (double X, double Y) shift = default)
    {
        var image = Draw(scene, new(camera, width, height, top, lineWidth, shift), camera, rows, null, reuse, surfaces, heat, raw: true, rays: Math.Max(LightRays, SavedLightRays / (lineWidth * lineWidth)), paths: Math.Max(Paths, SavedPaths / (lineWidth * lineWidth)))!;
        if (over is not null)
            excess!.View.AsContiguous().SubView(0, width * rows).CopyToCPU(accelerator.DefaultStream, over.AsSpan(0, width * rows));
        return image;
    }

    private Image? Draw(Scene scene, CameraData view, Camera camera, int height, Gizmo? gizmo, byte[]? reuse, IReadOnlyDictionary<Guid, Surface>? surfaces, HeatMap? heat, int sample = 0, bool read = true, bool joints = false, int rays = LightRays, int paths = Paths, bool smooth = false, bool raw = false, bool playing = false, IReadOnlyList<(Vector3D Min, Vector3D Max)>? boxes = null, bool lensed = false)
    {
        var width = view.Width;
        var start = Stopwatch.GetTimestamp();
        var pixels = width * height;
        Resize(pixels);
        var blocks = (pixels + blockSize - 1) / blockSize;
        var (shapes, objects, lights, nodes, triangles, warmth) = Prepare(scene, camera, surfaces, scene.View.ShowHeat || scene.View.Glow is not null ? heat : null, rays);
        // 間接光は、それまでに求めた分の平均を使うので、初めの画像ほどざらつく。途中で初めの画像を捨てて、足し直す。
        var indirect = scene.View.IndirectLight && !camera.Moves && (lights.Any(l => l.Kind != LightKind.Ambient) || shapes.Any(s => s.Glow > 0f));
        if (playing)
            SurroundedBy(lights, PlayingSurroundingRays);
        if (indirect)
            SurroundByPaths(lights);
        // 続けて出す画像の間接光は、前の画と混ぜる。推定を使わない時と、保存する画像では混ぜない。
        var carry = indirect && smooth && !raw && sample == 0 && Carries;
        if (sample == 0 && !carry)
            Forget();
        var restart = !indirect ? 0 : sample >= 64 ? 64 : sample >= 16 ? 16 : 0;
        // 推定で補った初めの画像は、足した平均に含めない。
        // 開口を通して平均する時は、点のカメラで描いた初めの画像も含めない。
        if (sample > 0 && (Estimated || lensed) && restart == 0)
            restart = 1;
        ShapeTree.Append(shapes, nodes);
        var (things, lamps, tree, faces, tables) = (shapeInput.Upload(shapes), lightInput.Upload(lights), nodeInput.Upload(nodes), triangleInput.Upload(triangles), warmthInput.Upload(warmth));
        // 画面の初めの画像は、ざらついた面の映り込みを別に求めて、ノイズを除く。
        var denoise = smooth && sample == 0 && shapes.Any(s => s.Rough >= GrainyFrom);
        trace(blocks, blockSize, denoise ? view with { GlossRays = SeparateReflections } : view, things, lamps, tree, faces, tables, color!.View, depth!.View, normal!.View, ids!.View, excess!.View);
        // 続けて足す画像は、光線の位置をずらすので、平均するうちに輪郭が滑らかになる。
        if (denoise)
            DenoiseGloss(blocks, view, things, lamps, tree, faces, tables);
        if (smooth && sample == 0)
            SmoothEdges(blocks, view, things, edgeInput.Upload(PerSubpixel(lights)), tree, faces, tables);
        if (indirect)
            // 光線が少ないうちほど、広く均す。十分に足した後は、均さない。
            AddBounced(blocks, carry ? view with { Frame = frames++ % 256 } : view, carry ? (objects, Look(camera, lights, shapes)) : null, shapes, sample, paths, !smooth ? 0 : carry ? 3 : sample < 4 ? 4 : sample < 16 ? 3 : sample < 64 ? 2 : 0, things, lamps, tree, faces, tables);
        // 重ね合わせまでデバイスで行い、読み出しと圧縮を1枚で済ませる。
        var slices = surfaces is null ? null : scene.InTreeOrder().Select(n => surfaces.GetValueOrDefault(n.Id)?.Slice).OfType<FieldSlice>().ToArray();
        var overlaid = scene.View.ShowGrid || scene.View.ShowAxes || slices is { Length: > 0 } || joints || boxes is { Count: > 0 } || gizmo is not null || !scene.Strokes.IsEmpty;
        if (overlaid)
            color!.View.CopyTo(accelerator.DefaultStream, (covered ??= accelerator.Allocate1D<uint>(color.Length)).View);
        if (scene.View.ShowGrid || scene.View.ShowAxes)
            guide(blocks, blockSize, view, GuideData.Create(scene.View, camera), depth!.View, normal!.View, color!.View);
        if (slices is { Length: > 0 })
            paint.Draw(blocks, blockSize, view, camera, slices, depth!.View, color!.View);
        if (joints || boxes is { Count: > 0 } || !scene.Strokes.IsEmpty)
            marks.Draw(blocks, blockSize, view, camera, scene, joints, boxes ?? [], color!.View);
        if (gizmo is not null)
            handle(blocks, blockSize, view, GizmoData.Create(gizmo, camera, width, height), color!.View);
        if (overlaid)
            uncover(blocks, blockSize, color!.View, covered!.View, excess!.View);
        // 光の量のまま足して平均してから、階調の曲線を通す。帯に分けて描く時は、呼び出し元が平均してから通す。
        if (!raw)
        {
            add(blocks, blockSize, sample == restart ? 1 : 0, color!.View, excess!.View, (sum ??= accelerator.Allocate1D<Float3>(pixels)).View);
            if (view.Electrons > 0f && (sample == 0 || read))
            {
                // 続けて出す画像は1枚ごとに雑音を変え、止まった画面の描き足しは同じ雑音のままにする。
                expose ??= accelerator.LoadKernel<int, float, CameraData, ArrayView<Float3>, ArrayView<uint>, ArrayView<Float3>>(ExposeBlock);
                expose(blocks, blockSize, sample == 0 ? -1f : 1f / (sample - restart + 1), view with { Shot = sample == 0 ? ++shots : 0u }, sum.View, color.View, excess.View);
            }
            else if (sample == 0)
                develop(blocks, blockSize, color.View, excess.View);
            else if (read)
                average(blocks, blockSize, 1f / (sample - restart + 1), sum.View, color.View);
        }
        accelerator.Synchronize();
        if (sample == 0)
            (Settled, settlingCount) = (false, 0);
        if (!read)
            return null;
        var computed = Stopwatch.GetTimestamp();

        color.View.CopyToPageLockedAsync(staging!);
        accelerator.Synchronize();
        var bytes = reuse?.Length == pixels * 4 ? reuse : GC.AllocateUninitializedArray<byte>(pixels * 4);
        MemoryMarshal.AsBytes(staging!.Span).CopyTo(bytes);
        if (sample > 0 && int.IsPow2(sample + 1))
            Compare(bytes, sample + 1, restart);
        LastTimes = (Stopwatch.GetElapsedTime(start, computed), Stopwatch.GetElapsedTime(computed));
        return new(width, height, bytes);
    }

    /// <summary>count 本の平均の画像を、半分の本数の平均と比べて、<see cref="Settled"/> を決める。</summary>
    /// <param name="restart">平均に含める最初の光線の番号。これより前の平均とは比べない。</param>
    private void Compare(byte[] bytes, int count, int restart)
    {
        if (settlingCount * 2 == count && settlingCount > restart + 1 && count >= FewestSamples && settling!.Length == bytes.Length)
        {
            var changed = 0;
            for (var i = 0; i < bytes.Length; i += 4)
                if (Math.Abs(bytes[i] - settling[i]) > 1 || Math.Abs(bytes[i + 1] - settling[i + 1]) > 1 || Math.Abs(bytes[i + 2] - settling[i + 2]) > 1)
                    changed++;
            Settled = changed <= bytes.Length / 4 / 1000;
        }
        if (settling?.Length != bytes.Length)
            settling = new byte[bytes.Length];
        bytes.CopyTo(settling, 0);
        settlingCount = count;
    }

    /// <summary>画素を通る光線が最初に当たる物体。画像と同じ光線を1本だけ追う。</summary>
    public Guid? Pick(Scene scene, Camera camera, int width, int height, int x, int y, IReadOnlyDictionary<Guid, Surface>? surfaces = null)
    {
        if (x < 0 || y < 0 || x >= width || y >= height)
            return null;
        var view = new CameraData(camera, width, height);
        var (shapes, objects, _, nodes, triangles, _) = Prepare(scene, camera, surfaces, null, picking: true);
        pick(1, view, y * width + x, shapeInput.Upload(shapes), nodeInput.Upload(nodes), triangleInput.Upload(triangles), picked.View);
        accelerator.Synchronize();
        var i = picked.GetAsArray1D()[0];
        return i < 0 ? null : objects[i];
    }

    public void Dispose()
    {
        paint.Dispose();
        marks.Dispose();
        shapeInput.Dispose();
        lightInput.Dispose();
        edgeInput.Dispose();
        nodeInput.Dispose();
        triangleInput.Dispose();
        warmthInput.Dispose();
        picked.Dispose();
        ReleaseTargets();
    }

    private void ReleaseTargets()
    {
        color?.Dispose();
        depth?.Dispose();
        normal?.Dispose();
        ids?.Dispose();
        excess?.Dispose();
        covered?.Dispose();
        covered = null;
        past?.Dispose();
        present?.Dispose();
        pastShapes?.Dispose();
        mixed?.Dispose();
        (past, present, pastShapes, mixed) = (null, null, null, null);
        Forget();
        edges?.Dispose();
        reflected?.Dispose();
        variance?.Dispose();
        toneGuide?.Dispose();
        (reflected, variance, toneGuide) = (null, null, null);
        softA?.Dispose();
        softB?.Dispose();
        places?.Dispose();
        places = null;
        (edges, softA, softB) = (null, null, null);
        sum?.Dispose();
        sum = null;
        bounced?.Dispose();
        bounced = null;
        staging?.Dispose();
    }

    private void Resize(int pixels)
    {
        if (color?.Length == pixels)
            return;
        ReleaseTargets();
        color = accelerator.Allocate1D<uint>(pixels);
        depth = accelerator.Allocate1D<float>(pixels);
        normal = accelerator.Allocate1D<Float3>(pixels);
        ids = accelerator.Allocate1D<int>(pixels);
        excess = accelerator.Allocate1D<Float3>(pixels);
        staging = accelerator.AllocatePageLocked1D<uint>(pixels);
    }

    private (List<ShapeData>, List<Guid>, List<LightData>, List<BvhNode>, List<TriangleData>, List<float>) Prepare(Scene scene, Camera camera, IReadOnlyDictionary<Guid, Surface>? surfaces, HeatMap? heat, int rays = 0, bool picking = false) =>
        Prepare(meshes, deformed, scene, camera, surfaces, heat, rays, picking);

    /// <summary>シーンの物体と光源を、カメラを原点とするカーネルの入力にする。</summary>
    /// <param name="deformed">変形した表面の BVH。描くたびに同じものを渡すと、作り直さずに済む。</param>
    internal static (List<ShapeData>, List<Guid>, List<LightData>, List<BvhNode>, List<TriangleData>, List<float>) Prepare(Func<string, MeshBvh?> meshes, Dictionary<Guid, SurfaceBvh> deformed, Scene scene, Camera camera, IReadOnlyDictionary<Guid, Surface>? surfaces, HeatMap? heat, int rays, bool picking)
    {
        // 無くなった表面の BVH は捨てる。
        foreach (var id in deformed.Keys.Where(id => surfaces?.ContainsKey(id) != true).ToList())
            deformed.Remove(id);
        var light = scene.View.LightSpeed ?? Spacetime.LightSpeed;
        var shapes = new List<ShapeData>();
        var objects = new List<Guid>();
        var lights = new List<LightData>();
        var nodes = new List<BvhNode>();
        var triangles = new List<TriangleData>();
        var warmth = new List<float>();
        var offsets = new Dictionary<MeshBvh, (int Node, int Triangle)>();
        var sources = new Dictionary<Guid, int>();
        rays = AreaLight.Rays(scene.Nodes.Values.OfType<SceneObject>().Count(n => n.Trait(TraitKeys.Light)?.Text("kind") == "area"), rays);
        var (shift, albedo) = (-1, -1);
        // 露出は、光の量の単位を変えるのと同じ。照明と周りの光に掛けて描く。シーンの光の量は変えない。
        var exposure = Exposure.Of(scene);
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            var ride = Ride.Of(scene, node);
            var pose = ride.Pose;
            if (node.Trait(TraitKeys.Light) is { } lamp)
            {
                var directional = lamp.Text("kind") == "directional";
                var range = LightReach * 1 / camera.Focus;
                lights.Add(new()
                {
                    Kind = directional ? LightKind.Directional : lamp.Text("kind") == "area" ? LightKind.Area : LightKind.Point,
                    Vector = Float3.From(directional ? pose.Rotation.Rotate(Vector3D.UnitZ) : (pose.Position - camera.Position) * (1 / camera.Focus)),
                    Color = Float3.From(lamp.Vector("color") * (lamp.Real("intensity") * exposure)),
                    RangeSquared = (float)(range * range),
                });
                if (!directional)
                    sources.Add(node.Id, lights.Count - 1);
            }
            if (node.Trait(TraitKeys.FieldSlice) is { } section)
            {
                Frame(node.Id, pose, new(section.Real("width") / 2, section.Real("height") / 2, 0));
                continue;
            }
            // 計算が作った面は、形状が無くても描く。
            var shape = node.Trait(TraitKeys.Shape);
            // ひもは、計算が表面を作る前も、まっすぐな管として同じ描き方をする。
            var drawn = surfaces?.GetValueOrDefault(node.Id) ?? (shape?.Text("kind") == "cord"
                ? CordGeometry.Tube(CordGeometry.Line(shape.Real("length") * node.Scale.X, shape.Real("radius") * node.Scale.Y, pose), shape.Real("radius") * node.Scale.Y)
                : null);
            var made = drawn?.Layout.Triangles.Length > 0;
            var shines = sources.TryGetValue(node.Id, out var own) && lights[own].Kind == LightKind.Area;
            if (node.Id == camera.Owner && !shines || shape is null && !made)
                continue;

            var looks = node.Trait(TraitKeys.Appearance);
            var data = new ShapeData { Color = Float3.From(looks?.Vector("color") ?? new(0.8, 0.8, 0.8)) };
            // 模様は、物体に固定した座標で描く。変形する面は、座標が面に付いていかないので、平均の色で描く。
            if (!made && !shines && looks?.Text("pattern") is "rings" or "speckle")
                (data.Pattern, data.Contrast, data.Fineness) = ((int)(looks.Text("pattern") == "rings" ? PatternKind.Rings : PatternKind.Speckle),
                    (float)looks.Real("patternContrast"), (float)(camera.Focus / looks.Real("patternSize")));
            // 別の時刻の姿。後ろが透けるように、色を重ねるだけにする。
            if (looks?.Text("material") == "veil")
                data.IsGuide = 2;
            // 自分で光る面は、光を通さない。
            if (looks?.Text("material") == "catcher" && !shines)
                data.Catcher = 1;
            if (looks?.Text("material") == "clear" && !shines)
            {
                var left = looks.Vector("transmission");
                double Loss(double share) => -Math.Log(Math.Clamp(share, 1e-30, 1)) * camera.Focus;
                (data.Index, data.Absorption) = ((float)looks.Real("index"), Float3.From(new(Loss(left.X), Loss(left.Y), Loss(left.Z))));
                data.Fluid = node.Trait(TraitKeys.Dynamics)?.Text("model") == "fluid" ? 1 : 0;
            }
            else if (looks?.Text("finish") is "glossy" or "metal" && !shines)
                (data.Finish, data.Coat) = (looks.Text("finish") == "metal" ? SurfaceFinish.Metal : SurfaceFinish.Glossy, (float)looks.Real("coatIndex"));

            // 分布の幅は、粗さの2乗にする。値の変わり方が、見た目の変わり方にそろう。
            if (data.Finish != SurfaceFinish.Matte && looks!.Real("roughness") is var roughness and > 0)
                (data.Rough, data.AlbedoFirst) = ((float)Math.Max(0.002, roughness * roughness), Albedos());
            // 再生する前は、物体の全体が初めの温度にある。
            var known = heat?.Bodies.GetValueOrDefault(node.Id);
            if (!scene.View.ShowHeat && scene.View.Glow is { } brightest && !picking && data.Index == 0f && node.Trait(TraitKeys.Heat) is { } warm
                && (known ?? new(1, 1, 1, Vector3D.Zero, Vector3D.One, [(float)warm.Real("temperature")])) is var glowing)
            {
                Chart(glowing, t => t / DopplerTable.White);
                data.Glow = (float)(warm.Real("emissivity") / DopplerTable.Brightest(brightest / DopplerTable.White));
                data.ShiftFirst = Tints();
            }
            else if (scene.View.ShowHeat && known is { } map)
            {
                // 色の付いた面が見えるように、透明な物も不透明に描く。
                (data.Index, data.Finish) = (0f, SurfaceFinish.Matte);
                var (low, high) = heat!.Range(scene.View);
                Chart(map, t => high > low ? (t - low) / (high - low) : 0.5);
            }

            // 温度の分布を、格子の値を value で直して渡す。
            void Chart(TemperatureGrid map, Func<double, double> value)
            {
                (data.HeatX, data.HeatY, data.HeatZ, data.HeatFirst) = (map.X, map.Y, map.Z, warmth.Count);
                var frame = map.IsWorld ? Pose.Identity : pose;
                var from = frame.Inverse().Transform(camera.Position) - map.Corner;
                data.HeatOrigin = Float3.From(new(from.X / map.Cell.X - 0.5, from.Y / map.Cell.Y - 0.5, from.Z / map.Cell.Z - 0.5));
                Float3 Line(Vector3D axis, double cell) => Float3.From(frame.Rotation.Rotate(axis) * (camera.Focus / cell));
                (data.H0, data.H1, data.H2) = (Line(Vector3D.UnitX, map.Cell.X), Line(Vector3D.UnitY, map.Cell.Y), Line(Vector3D.UnitZ, map.Cell.Z));
                warmth.AddRange(map.Kelvin.Select(t => (float)value(t)));
            }
            Vector3D half;
            var scale = node.Scale;
            var (firstTriangle, faces) = (0, (IReadOnlyList<TriangleData>)[]);
            switch (shape?.Text("kind"))
            {
                case var _ when drawn is { } surface:
                    if (!deformed.TryGetValue(node.Id, out var bvh) || bvh.Layout != surface.Layout && !bvh.Layout.Triangles.AsSpan().SequenceEqual(surface.Layout.Triangles))
                        deformed[node.Id] = bvh = new(surface);
                    bvh.Update(surface);
                    (data.Kind, data.FirstNode, data.NodeCount, data.InWorld) = (ShapeKind.Mesh, nodes.Count, bvh.Nodes.Count, 1);
                    firstTriangle = triangles.Count;
                    faces = bvh.Triangles;
                    Append(bvh.Nodes, bvh.Triangles);
                    (half, scale, pose) = (Vector3D.One * bvh.Radius, Vector3D.One, new(bvh.Center, QuaternionD.Identity));
                    break;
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
                    if (meshes(shape!.Text("file")) is not { } mesh)
                        continue;
                    if (!offsets.TryGetValue(mesh, out var first))
                    {
                        offsets.Add(mesh, first = (nodes.Count, triangles.Count));
                        Append(mesh.Nodes, mesh.Triangles);
                    }
                    (data.Kind, data.FirstNode, data.NodeCount) = (ShapeKind.Mesh, first.Node, mesh.Nodes.Count);
                    (firstTriangle, faces) = (first.Triangle, mesh.Triangles);
                    half = Vector3D.One * mesh.Radius;
                    break;
            }
            half = new(half.X * scale.X, half.Y * scale.Y, half.Z * scale.Z);
            // 計算の前の流体は置いた形のままで、容器の面とぴったり重なる。同じ所の2つの面はどちらに先に当たるか決まらないので、
            // 流体をわずかに広げて固体の中へ入れる（重なる所は固体が優先する）。水面などの位置のずれは、注視距離の 0.1%。
            if (data.Fluid != 0 && !made)
                half += Vector3D.One * (camera.Focus * TouchMargin);
            if (shines)
                Shine(own, data, pose, half, firstTriangle, faces);
            if (node.Id == camera.Owner)
                continue;
            data.Speed = Float3.From(ride.Velocity * (1 / light));
            if (ride.Past.IsEmpty)
                Place(data, node.Id, pose, half);
            // 途中で速さが変わった物体は、それぞれの動きをしていた間に光が出た所だけを描く。
            foreach (var past in ride.Past.Where(p => camera.Moves || Reaches(p)))
                Place(data with { Speed = Float3.From(past.Velocity * (1 / light)), Since = (float)(past.Since * light / camera.Focus), Until = (float)(past.Until * light / camera.Focus) }, node.Id, past.Pose, half);
        }
        var view = scene.View;
        if (view.Surroundings == Surroundings.Clear && Daylight.SunLux(view.SunElevation, view.Turbidity) is > 0 and var direct)
            // 太陽の直射は、平行光の照明として扱う。影、ハイライト、間接光がそのまま働く。
            lights.Add(new()
            {
                Kind = LightKind.Directional,
                Vector = Float3.From(Daylight.Toward(view.SunElevation, view.SunAzimuth)),
                Color = Float3.From(Skies.SunColor(view.SunElevation, view.Turbidity) * (direct * view.ClearScale / ViewSettings.LuxPerUnit * exposure)),
            });
        if (Skies.Of(view) is var (panorama, lux))
        {
            var level = (float)(lux / ViewSettings.LuxPerUnit * exposure);
            var around = new LightData
            {
                Kind = LightKind.Surroundings,
                Color = new(level, level, level),
                Rays = Math.Max(SurroundingRays, rays),
                FirstTriangle = warmth.Count,
                TriangleCount = panorama.Width,
                NodeCount = panorama.Height,
                Volume = panorama.Uniform ? 1f : 0f,
                Side = view.Surroundings == Surroundings.Image ? (float)view.SurroundingsTurn : 0f,
            };
            if (view.Surroundings == Surroundings.Clear)
            {
                // 背景に写る太陽の円盤。明るさは、直射の照度を円盤の立体角で割った値。
                around.AxisX = Float3.From(Daylight.Toward(view.SunElevation, view.SunAzimuth));
                around.AxisY = Float3.From(Skies.SunColor(view.SunElevation, view.Turbidity)
                    * (Daylight.SunLux(view.SunElevation, view.Turbidity) * view.ClearScale / ViewSettings.LuxPerUnit * exposure * Math.PI / (2 * Math.PI * (1 - Math.Cos(Daylight.SunRadius)))));
            }
            warmth.AddRange(panorama.Data);
            lights.Add(around);
        }
        if (scene.View.AmbientLight)
            lights.Add(new() { Kind = LightKind.Ambient });
        return (shapes, objects, lights, nodes, triangles, warmth);

        // その動きをしていた間に出た光が、今カメラに届きうるか。
        bool Reaches(Passage p)
        {
            var a = p.Pose.Position - p.Velocity * p.Since - camera.Position;
            if (double.IsInfinity(p.Until))
                return p.Since * light < a.Length;
            var b = p.Pose.Position - p.Velocity * p.Until - camera.Position;
            return p.Until * light > Math.Min(a.Length, b.Length) && p.Since * light < Math.Max(a.Length, b.Length);
        }

        // 光源 index を、半分の大きさ half で pose に置いた単位形状の、表面の全体が光る物にする。
        void Shine(int index, ShapeData data, Pose pose, Vector3D half, int firstTriangle, IReadOnlyList<TriangleData> faces)
        {
            var size = half * (1 / camera.Focus);
            var lamp = lights[index];
            lamp.Vector = Float3.From((pose.Position - camera.Position) * (1 / camera.Focus));
            (lamp.AxisX, lamp.AxisY, lamp.AxisZ) = (Float3.From(pose.Rotation.Rotate(Vector3D.UnitX) * size.X), Float3.From(pose.Rotation.Rotate(Vector3D.UnitY) * size.Y), Float3.From(pose.Rotation.Rotate(Vector3D.UnitZ) * size.Z));
            (lamp.Shape, lamp.Minor, lamp.FirstNode, lamp.NodeCount) = (data.Kind, data.Minor, data.FirstNode, data.NodeCount);
            var (area, side) = (0.0, 0.0);
            (lamp.FirstTriangle, lamp.FirstArea) = (firstTriangle, warmth.Count);
            if (data.Kind == ShapeKind.Mesh)
                (area, lamp.TriangleCount) = AreaLight.Sort(faces, size, warmth);
            else
                (area, side) = AreaLight.Area(data.Kind, size, data.Minor);
            if (!(area > 0))
                return;
            (lamp.Area, lamp.Side, lamp.Base) = ((float)area, (float)side, (float)(Math.PI * size.X * size.Y));
            lamp.Volume = (float)(size.X * size.Y * size.Z);
            // 単位形状はどれも ±1 の立方体に、メッシュは半径1の球に収まる。
            lamp.Reach = (float)(data.Kind switch
            {
                ShapeKind.Box => size.Length,
                ShapeKind.Cylinder or ShapeKind.Cone => Math.Sqrt(Math.Pow(Math.Max(size.X, size.Y), 2) + size.Z * size.Z),
                _ => Math.Max(size.X, Math.Max(size.Y, size.Z)) * (1 + data.Minor),
            });
            // 出す光の合計を、同じ強さの点の光源と同じにする。どの向きにも同じ輝度の面から出る光は、面積 × 輝度 × π。
            lamp.Radiance = (float)(4 * lamp.RangeSquared / area);
            lamp.Rays = rays;
            lights[index] = lamp;
        }

        // 粗い面の反射の明るさの表の始めの番号。
        int Albedos()
        {
            if (albedo < 0)
            {
                albedo = warmth.Count;
                warmth.AddRange(Albedo.Value);
            }
            return albedo;
        }

        // 温度と振動数の変化を、色へ直す表の始めの番号。
        int Tints()
        {
            if (shift < 0)
            {
                shift = warmth.Count;
                warmth.AddRange(DopplerTable.Values);
            }
            return shift;
        }

        // 単位形状を、半分の大きさ half で pose に置く。
        void Place(ShapeData data, Guid id, Pose pose, Vector3D half)
        {
            // 逆変換の行。差は FP64 で取り、FP32 にするのは最後だけにする。
            var offset = camera.Position - pose.Position;
            Vector3D Row(Vector3D axis, double h) => pose.Rotation.Rotate(axis) * (1 / h);
            var (r0, r1, r2) = (Row(Vector3D.UnitX, half.X), Row(Vector3D.UnitY, half.Y), Row(Vector3D.UnitZ, half.Z));
            data.T = Float3.From(new(Vector3D.Dot(r0, offset), Vector3D.Dot(r1, offset), Vector3D.Dot(r2, offset)));
            (data.R0, data.R1, data.R2) = (Float3.From(r0 * camera.Focus), Float3.From(r1 * camera.Focus), Float3.From(r2 * camera.Focus));
            data.Center = Float3.From(offset * (-1 / camera.Focus));
            data.Extent = Float3.From(half * (data.Fineness / camera.Focus));
            var beta = new Vector3D(data.Speed.X, data.Speed.Y, data.Speed.Z);
            var moves = beta.Length >= Camera.Slow;
            if (!moves)
                data.Speed = default;
            if (moves || camera.Moves)
            {
                // 過去の光円錐の上で光線をたどる。光線は光速で時間をさかのぼるので、物体に乗った人の座標でも直線になる。
                // 剛体は、物体に乗った人の見る形で与えられる。形が計算の結果なら、すでにワールド座標での形になっている。
                if (!moves)
                    beta = Vector3D.Zero;
                var gamma = 1 / Math.Sqrt(1 - Vector3D.Dot(beta, beta));
                var stretch = data.InWorld != 0 ? 0 : gamma * gamma / (gamma + 1);
                Vector3D Boost(Vector3D row) => row + beta * (Vector3D.Dot(row, beta) * stretch);
                var (b0, b1, b2) = (Boost(r0), Boost(r1), Boost(r2));
                data.T = Float3.From(new(Vector3D.Dot(b0, offset), Vector3D.Dot(b1, offset), Vector3D.Dot(b2, offset)));
                (data.R0, data.R1, data.R2) = (Float3.From(b0 * camera.Focus), Float3.From(b1 * camera.Focus), Float3.From(b2 * camera.Focus));
                data.Drift = Float3.From(new Vector3D(Vector3D.Dot(b0, beta), Vector3D.Dot(b1, beta), Vector3D.Dot(b2, beta)) * camera.Focus);
                (data.Gamma, data.ShiftFirst) = ((float)gamma, Tints());
            }
            // 単位形状はどれも ±1 の立方体に収まる。小半径の分だけはみ出すトーラスを除く。
            var reach = half.Length * (1 + data.Minor) / camera.Focus;
            // 動く物体は、見える所が今の場所と違う。囲む球では省けない。
            data.ReachSquared = moves ? 1e30f : (float)(reach * reach);
            if (moves && data.Until is > 0f and < float.PositiveInfinity)
            {
                // 描く間が限られていれば、その間に通った所を囲む。
                var middle = (data.Until - data.Since) / 2;
                data.Center -= data.Speed * (data.Since + middle);
                reach += beta.Length * middle;
                data.ReachSquared = (float)(reach * reach);
            }
            if (sources.TryGetValue(id, out var source))
            {
                // 点か面の光源を持つ物体は自分で光り、自分の光を遮らない。面の光源は、その輝度のとおりに光る。
                data.Emission = lights[source].Kind == LightKind.Area ? lights[source].Color * (MathF.PI * lights[source].Radiance)
                    // 点の光源の球は、露出によらず、光の色と強さのままで光って見せる。
                    : Float3.From(((SceneObject)scene.Nodes[id]).Trait(TraitKeys.Light)!.Vector("color") * ((SceneObject)scene.Nodes[id]).Trait(TraitKeys.Light)!.Real("intensity"));
                data.Source = source + 1;
            }
            shapes.Add(data);
            objects.Add(id);
        }

        // 容器は、中が見えるように、縁の12本の細い棒だけを描く。
        void Frame(Guid id, Pose pose, Vector3D half)
        {
            var width = 0.004 * Math.Max(half.X, Math.Max(half.Y, half.Z));
            for (var i = 0; i < 12; i++)
            {
                var (a, b) = (i % 4 < 2 ? -1 : 1, i % 2 == 0 ? -1 : 1);
                var (at, size) = (i / 4) switch
                {
                    0 => (new Vector3D(0, a * (half.Y + width), b * (half.Z + width)), new Vector3D(half.X + 2 * width, width, width)),
                    1 => (new Vector3D(a * (half.X + width), 0, b * (half.Z + width)), new Vector3D(width, half.Y + 2 * width, width)),
                    _ => (new Vector3D(a * (half.X + width), b * (half.Y + width), 0), new Vector3D(width, width, half.Z + 2 * width)),
                };
                Place(new() { Kind = ShapeKind.Box, Color = new(0.6f, 0.65f, 0.7f), IsGuide = 1 }, id, new(pose.Transform(at), pose.Rotation), size);
            }
        }

        void Append(IReadOnlyList<BvhNode> addedNodes, IReadOnlyList<TriangleData> addedTriangles)
        {
            var (first, firstTriangle) = (nodes.Count, triangles.Count);
            foreach (var n in addedNodes)
                nodes.Add(n with { Skip = n.Skip + first, FirstTriangle = n.FirstTriangle + firstTriangle });
            triangles.AddRange(addedTriangles);
        }
    }

    /// <summary>start から d の向き（長さ1）へ進む光線が、最初に当たる物体。</summary>
    /// <param name="length">カメラから start までの道のり。</param>
    /// <param name="limit">これより先は調べない。</param>
    /// <param name="pace">光が長さ1を進むのにかかる時間。重力の深い所では、遠くの人の時計で測ると1より長い。</param>
    /// <remarks>
    /// 水と、水が触れる壁のように、透明な面と不透明な面が重なる時は、不透明な面に当てる。丸め誤差で前後が入れ替わると、画素ごとに違う面が見えてしまう。
    /// </remarks>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    internal static (Hit Hit, int Id) Nearest(Float3 start, Float3 d, float length, float pixelSize, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, float limit = Intersection.Miss, float pace = 1f)
    {
        var best = new Hit { T = Intersection.Miss };
        var (id, nearest) = (-1, limit);
        ShapeTree.Begin(nodes, shapes.IntLength, out var node, out var end, out var next, out var stop);
        // 次の番号へ進む所は1つにする（仕様06「カーネルのループの書き方」）。
        for (; next < stop || ShapeTree.Advance(nodes, start, d, nearest, ref node, end, ref next, ref stop); next++)
        {
            var i = next;
            // 過去の動きの多くは、光がここを通る時刻と重ならない。全体を読む前に省く。
            ref var kept = ref shapes[i];
            if (kept.IsGuide == 2 || kept.Until != 0f && (length > kept.Until || length + limit * pace < kept.Since))
                continue;
            if (kept.IsMissedBy(start, d))
                continue;
            // 大きな構造体は写さない。
            var hit = Intersection.Intersect(in kept, kept.From(start, length), kept.Drift * pace, d, nodes, triangles, nearest);
            if (kept.IsUnseen(length + hit.T * pace))
                continue;
            // 面を離れる時に進む長さ（Leave）の2倍までを、重なっているとみなす。
            var at = kept.Index == 0f ? hit.T : hit.T + (length + hit.T) * pixelSize * 0.1f;
            if (at < nearest)
                (best, id, nearest) = (hit, i, at);
        }
        return (best, id);
    }

    /// <summary>start から光源までの間で、遮られずに届く光の割合。透明な物体は、反射と吸収の分だけ弱める。</summary>
    /// <param name="length">カメラから start までの道のり。光はその分だけ前に start を出た。</param>
    /// <param name="near">間に入りうる物体（<see cref="Between"/>）。</param>
    /// <remarks>透明な物体の表面で光が曲がる効果は含めない。水の底にできる光の網目は現れない。</remarks>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static Float3 Reaching(Float3 start, Float3 direction, float distance, float length, int source, ulong near, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles)
    {
        var left = new Float3(1f, 1f, 1f);
        if (near == 0ul && shapes.IntLength <= 64)
            return left;
        ShapeTree.Begin(nodes, shapes.IntLength, out var node, out var end, out var next, out var stop);
        // 間に入りうる物体が少数に絞れている時は、組をたどるより、印を順に見る方が速い。
        if (near != ulong.MaxValue && shapes.IntLength <= 64)
            (end, stop) = (node, shapes.IntLength);
        // 次の番号へ進む所は1つにする（仕様06「カーネルのループの書き方」）。
        for (; next < stop || ShapeTree.Advance(nodes, start, direction, distance, ref node, end, ref next, ref stop); next++)
        {
            var i = next;
            if (i < 64 && (near >> i & 1ul) == 0ul)
                continue;
            ref var kept = ref shapes[i];
            if (kept.Source == source || kept.IsGuide != 0 || kept.IsMissedBy(start, direction))
                continue;
            var entry = kept.From(start, length);
            if (kept.Index == 0f)
            {
                var at = Intersection.Intersect(in kept, entry, kept.Drift, direction, nodes, triangles, distance, any: kept.Until == 0f).T;
                if (at < distance && !kept.IsUnseen(length + at))
                    return new(0f, 0f, 0f);
                continue;
            }
            // 表面を横切るたびに、反射した残りだけが進み、中にいる間は吸収される。
            var from = 0f;
            for (var k = 0; k < MostCrossings; k++)
            {
                var hit = Intersection.Intersect(in kept, entry, kept.Drift, direction, nodes, triangles, distance - from);
                if (!(from + hit.T < distance) || kept.IsUnseen(length + from + hit.T))
                    break;
                var along = Float3.Dot(hit.Normal.Normalized(), direction);
                if (along > 0f)
                    left = left.Times(kept.Remaining(hit.T));
                left *= 1f - Optics.Reflectance(XMath.Abs(along), 1f, kept.Index);
                if (XMath.Max(left.X, XMath.Max(left.Y, left.Z)) < Faint)
                    break;
                var step = hit.T * (1f + 1e-5f) + 1e-6f;
                from += step;
                entry += kept.ToLocal(direction * step) + kept.Drift * step;
            }
        }
        return left;
    }

    /// <summary>start と、光る面 l を囲む球との間に入りうる物体。i 番目の物体を下から i 番目のビットで表す。65個目からは調べない。</summary>
    /// <param name="own">start のある物体。へこみの無い形なら、外側の面から出る光線を遮らない。</param>
    /// <param name="n">start のある面の、光を受ける側を向く法線。</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static ulong Between(Float3 start, Float3 n, LightData l, int source, int own, ArrayView<ShapeData> shapes)
    {
        var to = l.Vector - start;
        var far = to.Length();
        var (sin, reach) = (l.Reach / far, far + l.Reach);
        var cos = XMath.Sqrt(XMath.Max(0f, 1f - sin * sin));
        var found = 0ul;
        for (var i = 0; i < XMath.Min(64, shapes.IntLength); i++)
        {
            ref var shape = ref shapes[i];
            var away = shape.Center - start;
            var square = away.LengthSquared();
            var size = shape.ReachSquared * 1.02f + (square + start.LengthSquared()) * 2e-6f;
            var blocks = shape.Source != source && shape.IsGuide == 0 && !(i == own && shape.Gamma == 0f && shape.Kind <= ShapeKind.Cone && Float3.Dot(away, n) < 0f);
            if (blocks && square > size && sin < 1f)
            {
                // 2つの球が、start から見て重なるか。
                var distance = XMath.Sqrt(square);
                var other = XMath.Sqrt(size) / distance;
                blocks = distance * (1f - other) < reach && Float3.Dot(away, to) / (distance * far) > cos * XMath.Sqrt(1f - other * other) - sin * other - 1e-5f;
            }
            found |= blocks ? 1ul << i : 0ul;
        }
        return found;
    }

    /// <summary>画面に直接写る光る面の色。カメラが表せるより明るい時は、色合いを保って、最も明るい色にする。</summary>
    internal static Float3 Dazzling(Float3 seen, int id, ArrayView<ShapeData> shapes, ArrayView<LightData> lights)
    {
        // 面の光源も点の光源の球も、カメラが表せるより明るい時は、色合いを保って、最も明るい色にする。
        return shapes[id].Source > 0 ? Film.Untoned(Kept(seen)) : seen;
    }

    /// <summary>透明な物体を横切り、映る面で反射しながら光線を追い、見える光の量を求める。</summary>
    /// <param name="inside">始点を囲む透明な物体の番号。無ければ −1。</param>
    /// <param name="length">カメラから始点までの道のり。画素の幅を求めるのに使う。</param>
    /// <remarks>
    /// 透明な面では、反射と屈折の両方を追う。割合の大きい方を続けて追い、小さい方は <see cref="Branches"/> に残して後で追う。
    /// 残りの割合が <see cref="Faint"/> より小さい光は追わないので、枝の数は面の数だけ倍にはならない。
    /// </remarks>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static Float3 Follow(Float3 start, Float3 d, int inside, float length, float arriving, int hide, int most, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth)
    {
        var left = new Float3(1f, 1f, 1f);
        var light = new Float3(0f, 0f, 0f);
        var branches = new Branches();
        var ended = false;
        // カメラから鏡とガラスだけを経て最初に当たる粗い面は、画面に直接見える面と同じく、何本かの映り込みの平均にする。
        // 再帰はできないので、その面を覚えておき、1本の道を追い終えるたびに、次の映り込みの向きから追い直す（扇）。
        var sharp = hide == ShowLamps ? 1 : 0;
        var fan = default(Fan);
        for (var k = 0; k < MostCrossings; k++)
        {
            if (ended)
            {
                if (branches.Take(out var next))
                    (start, d, left, inside, length, hide, sharp, ended) = (next.Start, next.D, next.Left, next.Inside, next.Length, next.Hide, next.Sharp, false);
                else if (fan.Next < fan.Count)
                {
                    // 区間の数の上限は、扇の1本ごとに数え直す。
                    k = 0;
                    var (u, w) = AreaLight.Spread(fan.First + fan.Next++, fan.Seed);
                    var (toward, share) = Scattered(shapes[fan.Id], fan.Shade, fan.V, u, w, warmth);
                    if (!(Float3.Dot(toward, fan.N) > 0f && share.X + share.Y + share.Z > 0f))
                        continue;
                    (start, d, left, inside, length) = (Leave(fan.P, toward, fan.Length, camera), toward, fan.Left.Times(share) * (1f / fan.Count), fan.Inside, fan.Length);
                    (hide, sharp, ended) = (HideAll, 0, false);
                }
                else
                    break;
            }
            var (hit, id) = Nearest(start, d, length, camera.PixelSize, shapes, nodes, triangles);
            if (id < 0)
            {
                light += left.Times(Background(d, lights, warmth));
                ended = true;
                continue;
            }
            length += hit.T;
            if (Media.Current(inside) is var medium and >= 0)
                left = left.Times(shapes[medium].Remaining(hit.T));
            var (n, shade) = Facing(hit, d);
            if (Float3.Dot(shade, d) >= 0f)
                shade = n;
            var p = start + d * hit.T;
            if (shapes[id].Index == 0f)
            {
                var share = shapes[id].Mirrored(-Float3.Dot(shade, d));
                var rough = shapes[id].Mirrors ? shapes[id].Rough : 0f;
                var off = n * (length * camera.PixelSize * 0.5f);
                var spread = rough > 0f && sharp != 0 && fan.Count == 0;
                if (rough > 0f)
                    light += left.Times(Highlights(spread, spread || rough >= WideLobe, spread ? Extra(camera, rough) : 1, id, p + off, shade, d * -1f, length, shapes, lights, nodes, triangles, warmth));
                // 金属は、光をすべて表で返す。色の付いた光は出ない。
                if (shapes[id].Finish != SurfaceFinish.Metal)
                {
                    var seen = Shade(id, p, off, shade, d, length, arriving, most, shapes, lights, nodes, triangles, warmth);
                    if (Counted(id, hide, shapes, lights))
                        seen -= shapes[id].Emission;
                    light += left.Times(new Float3(1f, 1f, 1f) - share).Times(seen);
                }
                if (!shapes[id].Mirrors)
                {
                    ended = true;
                    continue;
                }
                if (spread)
                {
                    var count = GlossRaysFirst;
                    fan = new Fan
                    {
                        P = p, N = n, Shade = shade, V = d * -1f, Left = left, Length = length, Id = id, Inside = inside, Count = count,
                        // 後で足す画像では、画素ごとの1つの点の列の続きを使う（<see cref="Mirrored"/> と同じ）。
                        Seed = camera.GlossSample > 0 ? camera.GlossSeed : AreaLight.Seed(p, 97),
                        First = camera.GlossSample > 0 ? (camera.GlossSample - 1) * count : 0,
                    };
                    ended = true;
                    continue;
                }
                var to1 = new Float3(0f, 0f, 0f);
                if (rough > 0f)
                {
                    // 2つ目より先のざらついた面では、光線を1本だけ選んで追う。
                    var (u, w) = AreaLight.Spread(k, AreaLight.Seed(p, 101));
                    (to1, share) = Scattered(shapes[id], shade, d * -1f, u, w, warmth);
                    if (!(Float3.Dot(to1, n) > 0f))
                    {
                        ended = true;
                        continue;
                    }
                    sharp = 0;
                    // 滑らかに近い面に映る面の光源は、反射の向きの光線が当たった時に足す。
                    hide = rough >= WideLobe ? HideDirect : HidePoints;
                }
                left = left.Times(share);
                // 画面の値の1段より小さくなった反射は、追わない。
                if (XMath.Max(left.X, XMath.Max(left.Y, left.Z)) < Faint)
                {
                    ended = true;
                    continue;
                }
                // くっきり映る鏡の先では、ハイライトとして数えていないので、光る面の色を足し直す。
                if (rough == 0f)
                    hide = hide == HideAll && IsPlaneMirror(shapes[id]) ? HideArea : ShowLamps;
                d = rough > 0f ? to1 : Optics.Reflected(d, shade, n);
                start = Leave(p, d, length, camera);
                continue;
            }
            var (from, to, through) = Media.Cross(inside, id, shapes);
            var reflectance = Optics.Reflectance(-Float3.Dot(shade, d), from, to);
            var back = Optics.Reflected(d, shade, n);
            var on = Optics.Refracted(d, shade, from / to);
            // 透明な面の先の光源は、ハイライトに数えていないので、光る面の色を足す。
            hide = ShowLamps;
            var reflects = reflectance > 0.5f;
            var weak = left * (reflects ? 1f - reflectance : reflectance);
            if (XMath.Max(weak.X, XMath.Max(weak.Y, weak.Z)) >= Faint)
            {
                var other = reflects ? on : back;
                branches.Add(new Branch(Leave(p, other, length, camera), other, weak, reflects ? through : inside, length, hide, sharp));
            }
            left *= reflects ? reflectance : 1f - reflectance;
            if (!reflects)
                (d, inside) = (on, through);
            else
                d = back;
            start = Leave(p, d, length, camera);
            ended = XMath.Max(left.X, XMath.Max(left.Y, left.Z)) < Faint;
        }
        return light;
    }

    /// <summary>今いる面にもう一度当たらないよう、面の上の点 p から d の向きへ、画素の幅の 1/20 だけ進んだ点。光線の上を進むので、像はずれない。</summary>
    private static Float3 Leave(Float3 p, Float3 d, float length, CameraData camera) => p + d * (length * camera.PixelSize * 0.05f);

    /// <summary>光線の来た側を向く法線。1つ目は面そのもの、2つ目は明るさと屈折の計算に使う、滑らかにつないだもの。</summary>
    private static (Float3 Normal, Float3 Shade) Facing(Hit hit, Float3 d)
    {
        var n = hit.Normal.Normalized();
        var shade = Float3.Dot(hit.Smooth, hit.Smooth) > 0f ? hit.Smooth.Normalized() : n;
        if (Float3.Dot(n, d) > 0f)
        {
            n *= -1f;
            shade *= -1f;
        }
        return (n, shade);
    }

    private static Float3 Ray(CameraData camera, int pixel)
    {
        var (x, y) = camera.Center(pixel);
        return camera.Direction(x, y);
    }

    private static void PickKernel(Index1D index, CameraData camera, int pixel, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<int> result) =>
        result[index] = Nearest(new(0f, 0f, 0f), Ray(camera, pixel), 0f, camera.PixelSize, shapes, nodes, triangles).Id;

    private static void TraceBlock(Index1D block, int size, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth, ArrayView<uint> color, ArrayView<float> depth, ArrayView<Float3> normal, ArrayView<int> ids, ArrayView<Float3> excess)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            Trace(i, camera, shapes, lights, nodes, triangles, warmth, color, depth, normal, ids, excess);
        }
    }

    private static void Trace(int index, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth, ArrayView<uint> color, ArrayView<float> depth, ArrayView<Float3> normal, ArrayView<int> ids, ArrayView<Float3> excess)
    {
        var d = Ray(camera, index);
        var (best, id) = Nearest(new(0f, 0f, 0f), d, 0f, camera.PixelSize, shapes, nodes, triangles);
        (depth[index], ids[index]) = (best.T, id);
        if (id >= 0)
            normal[index] = Facing(best, d).Normal;
        if (camera.GlossSample > 0)
            camera = camera with { GlossSeed = AreaLight.Mixed((uint)index * 0x9E3779B9u + 97u) };
        var seen = Seen(d, best, id, camera, shapes, lights, nodes, triangles, warmth);
        Keep(index, seen, color, excess);
    }

    /// <summary>カメラから d の向きの光線が物体 id に当たった時に、見える光の量。何にも当たらなければ id は負。</summary>
    private static Float3 Seen(Float3 d, Hit hit, int id, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth)
    {
        var seen = id >= 0 ? new Float3(0f, 0f, 0f) : Scenery(d, lights, warmth);
        if (id >= 0)
            seen = Dazzling(Lit(id, hit, new(0f, 0f, 0f), d, hit.T, camera.Shift(d), camera, shapes, lights, nodes, triangles, warmth), id, shapes, lights);
        return Veiled(seen, d, hit.T, shapes, nodes, triangles);
    }

    /// <summary>seen の手前にある、別の時刻の姿を、透けるように重ねる。輪郭ほど濃くして、形を分かりやすくする。</summary>
    private static Float3 Veiled(Float3 seen, Float3 d, float limit, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles)
    {
        for (var i = 0; i < shapes.IntLength; i++)
        {
            if (shapes[i].IsGuide != 2)
                continue;
            var shape = shapes[i];
            if (shape.IsMissedBy(new(0f, 0f, 0f), d))
                continue;
            shape.T = shape.From(new(0f, 0f, 0f), 0f);
            var hit = Intersection.Intersect(shape, d, nodes, triangles, limit);
            if (!(hit.T < limit))
                continue;
            var share = 0.2f + 0.5f * (1f - XMath.Abs(Float3.Dot(hit.Normal.Normalized(), d)));
            seen = seen * (1f - share) + shape.Color * share;
        }
        return seen;
    }

    /// <summary>start から d の向きの光線が最初に当たった物体 id から、カメラへ届く光の量。</summary>
    /// <param name="length">カメラから、当たった所までの道のり。</param>
    internal static Float3 Lit(int id, Hit hit, Float3 start, Float3 d, float length, float arriving, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth)
    {
        var (n, shade) = Facing(hit, d);
        // 影の光線は、丸め誤差で自分自身に当たらないよう、画素の幅より小さくずらして始める。
        var (p, off) = (start + d * hit.T, n * (length * camera.PixelSize * 0.5f));
        if (shapes[id].Index == 0f)
        {
            // 映る面は、この光線をもう一度たどりながら、反射した先を足していく。
            if (shapes[id].Mirrors && shapes[id].Rough > 0f)
                return Blurred(id, p, n, Float3.Dot(shade, d) < 0f ? shade : n, d, length, arriving, camera, shapes, lights, nodes, triangles, warmth);
            return shapes[id].Mirrors
                ? Follow(start, d, -1, length - hit.T, arriving, ShowLamps, int.MaxValue, camera, shapes, lights, nodes, triangles, warmth)
                : Shade(id, p, off, shade, d, length, arriving, int.MaxValue, shapes, lights, nodes, triangles, warmth);
        }
        // 最初に当たった透明な面では、反射した光と屈折した光の両方を追う。補間した法線が裏を向く縁では、元の面の法線を使う。
        var facing = Float3.Dot(shade, d) < 0f ? shade : n;
        var share = Optics.Reflectance(-Float3.Dot(facing, d), 1f, shapes[id].Index);
        var (back, on) = (Optics.Reflected(d, facing, n), Optics.Refracted(d, facing, 1f / shapes[id].Index));
        return Follow(Leave(p, back, length, camera), back, -1, length, arriving, ShowLamps, int.MaxValue, camera, shapes, lights, nodes, triangles, warmth) * share
            + Follow(Leave(p, on, length, camera), on, id, length, arriving, ShowLamps, int.MaxValue, camera, shapes, lights, nodes, triangles, warmth) * (1f - share);
    }

    /// <summary>不透明な物体 id の、p にある面から d の向きの光線の側へ返る光の量。影は、同じ面に遮られないよう off だけ離れた所から調べる。</summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static Float3 Shade(int id, Float3 p, Float3 off, Float3 shade, Float3 d, float length, float arriving, int most, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth)
    {
        if (shapes[id].HeatX > 0 && shapes[id].Glow == 0f)
        {
            // 陰影を付けると、色から温度を読めなくなる。
            var tint = HeatColors.Of(Warmth(shapes[id], p, warmth));
            return Film.Untoned(new(Linear(tint.X), Linear(tint.Y), Linear(tint.Z)));
        }
        if (shapes[id].Catcher != 0)
            return Caught(id, p + off, shade, d, length, most, shapes, lights, nodes, triangles, warmth);
        if (shapes[id].Gamma != 0f)
            return ShadeMoving(id, p, off.Length(), shade, d, length, arriving, shapes, lights, nodes, triangles, warmth);
        var light = Gather(id, p + off, shade, length, most, shapes, lights, nodes, triangles, warmth);
        if (lights.IntLength > 0 && lights[lights.IntLength - 1].Kind == LightKind.Ambient)
        {
            // 上からの柔らかい光と、視点からの光。どの向きの面も暗くならず、形も分かる。
            var ambient = 0.4f + 0.2f * shade.Z - 0.3f * Float3.Dot(shade, d);
            light += new Float3(ambient, ambient, ambient);
        }
        // off の長さは、画素の幅の半分。
        var c = SurfacePattern.Painted(shapes[id], p, length, 2f * off.Length());
        var e = shapes[id].Emission;
        // 熱で出る光は、明るすぎて表せない所でも、色合いを保つ。
        return shapes[id].Glow > 0f ? Film.Untoned(Kept(c.Times(light) + e + Glowing(shapes[id], p, warmth))) : c.Times(light) + e;
    }

    /// <summary>光源が、物体 id の start にある、法線 shade の面を直接照らす光の量。見やすくするための環境光は含めない。</summary>
    /// <param name="most">1つの光る面へ飛ばす光線の数の上限。2以上。</param>
    private static Float3 Gather(int id, Float3 start, Float3 shade, float length, int most, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth)
    {
        var light = new Float3(0f, 0f, 0f);
        for (var i = 0; i < lights.IntLength; i++)
        {
            var l = lights[i];
            if (l.Kind == LightKind.Ambient)
                continue;
            l.Rays = XMath.Min(l.Rays, most);
            if (l.Kind == LightKind.Surroundings)
            {
                light += Surrounded(id, i, l, start, shade, length, shapes, nodes, triangles, warmth);
                continue;
            }
            if (l.Kind == LightKind.Area)
            {
                light += l.Color.Times(Spread(id, i, l, start, shade, length, shapes, nodes, triangles, warmth));
                continue;
            }
            var to = l.Kind == LightKind.Directional ? l.Vector : l.Vector - start;
            var distance = l.Kind == LightKind.Directional ? Intersection.Miss : to.Length();
            to = to.Normalized();
            var facing = Float3.Dot(shade, to);
            if (facing <= 0f)
                continue;
            light += l.Color.Times(Reaching(start, to, distance, length, i + 1, ulong.MaxValue, shapes, nodes, triangles)) * (l.Kind == LightKind.Directional ? facing : facing * l.RangeSquared / (distance * distance));
        }
        return light;
    }

    /// <summary>
    /// 影だけを受ける面の、start で d の向きの光線に返る光。後ろの周りの光（画像の床や机）に、物に遮られて届く照度と、遮られない照度の比を掛ける。
    /// 画像の面が、光を均等に跳ね返すつや消しとみなす近似。光る面の影と、照明が画像の面を明るくする分は、重ねない。
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static Float3 Caught(int id, Float3 start, Float3 shade, Float3 d, float length, int most, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth)
    {
        var (lit, open) = (new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f));
        var none = shapes.SubView(0, 0);
        for (var i = 0; i < lights.IntLength; i++)
        {
            var l = lights[i];
            if (l.Kind == LightKind.Ambient || l.Kind == LightKind.Area)
                continue;
            if (l.Kind == LightKind.Surroundings)
            {
                // 間接光を描く時は光線の数が 0 なので、ここでは数を決め直す。同じ向きの組で、遮られる時と遮られない時を比べる。
                l.Rays = XMath.Min(l.Rays > 0 ? l.Rays : SurroundingRays, most);
                lit += Surrounded(id, i, l, start, shade, length, shapes, nodes, triangles, warmth);
                open += Surrounded(id, i, l, start, shade, length, none, nodes, triangles, warmth);
                continue;
            }
            var to = l.Kind == LightKind.Directional ? l.Vector : l.Vector - start;
            var distance = l.Kind == LightKind.Directional ? Intersection.Miss : to.Length();
            to = to.Normalized();
            var facing = Float3.Dot(shade, to);
            if (facing <= 0f)
                continue;
            var full = l.Color * (l.Kind == LightKind.Directional ? facing : facing * l.RangeSquared / (distance * distance));
            open += full;
            lit += full.Times(Reaching(start, to, distance, length, i + 1, ulong.MaxValue, shapes, nodes, triangles));
        }
        var behind = Scenery(d, lights, warmth);
        return new(open.X > 1e-6f ? behind.X * lit.X / open.X : behind.X, open.Y > 1e-6f ? behind.Y * lit.Y / open.Y : behind.Y, open.Z > 1e-6f ? behind.Z * lit.Z / open.Z : behind.Z);
    }

    /// <summary>周りの光 l の、d の向きから来る光の量。白いつや消しの面を、どの向きからも同じだけ照らした時の面の値と同じ単位。</summary>
    private static Float3 Arriving(LightData l, Float3 d, ArrayView<float> table) =>
        EnvironmentMap.Look(table, l.FirstTriangle, l.TriangleCount, l.NodeCount, Turned(d, -l.Side)).Times(l.Color);

    private static Float3 Turned(Float3 d, float angle) => angle == 0f ? d
        : new(d.X * XMath.Cos(angle) - d.Y * XMath.Sin(angle), d.X * XMath.Sin(angle) + d.Y * XMath.Cos(angle), d.Z);

    /// <summary>画素の中に足す光線の1本あたりの、光源へ向ける光線の数を減らした写し。画素の中で何本も平均するので、合わせた本数は足りる。</summary>
    private static List<LightData> PerSubpixel(List<LightData> lights) => [.. lights.Select(l =>
    {
        if (l.Kind == LightKind.Area)
            l.Rays = Math.Min(l.Rays, Math.Max(SubpixelRays, l.Rays / 2));
        return l;
    })];

    /// <summary>
    /// 間接光を描く時で、明るい向きが偏っていなければ、周りの光は、光の道すじが外へ抜けた時に足す（<see cref="Walk"/>）。影を調べる光線を
    /// 別に飛ばさないので速く、ざらつきは間接光と一緒に均せる。直接の光の側では足さないように、光線の数を 0 にする。
    /// </summary>
    internal static void SurroundByPaths(List<LightData> lights) => SurroundedBy(lights, 0, uniformOnly: true);

    private static void SurroundedBy(List<LightData> lights, int rays, bool uniformOnly = false)
    {
        for (var i = 0; i < lights.Count; i++)
            if (lights[i].Kind == LightKind.Surroundings && (!uniformOnly || lights[i].Volume != 0f))
            {
                var around = lights[i];
                around.Rays = rays;
                lights[i] = around;
            }
    }

    /// <summary>何にも当たらない光線が d の向きから受ける、周りの光。</summary>
    internal static Float3 Background(Float3 d, ArrayView<LightData> lights, ArrayView<float> table)
    {
        for (var i = 0; i < lights.IntLength; i++)
            if (lights[i].Kind == LightKind.Surroundings)
                return Arriving(lights[i], d, table);
        return new(0f, 0f, 0f);
    }

    /// <summary>カメラに直接写る背景。太陽の円盤を含む。</summary>
    internal static Float3 Scenery(Float3 d, ArrayView<LightData> lights, ArrayView<float> table)
    {
        for (var i = 0; i < lights.IntLength; i++)
            if (lights[i].Kind == LightKind.Surroundings)
            {
                var l = lights[i];
                var light = Arriving(l, d, table);
                return Float3.Dot(d, l.AxisX) > 0.999989f ? light + l.AxisY : light;
            }
        return new(0f, 0f, 0f);
    }

    /// <summary>周りの光が、長さ1の法線 shade の面を直接照らす光の量。物に遮られた向きの分は届かない。</summary>
    /// <remarks>
    /// 向きは、面の傾きの余弦に比例した選び方と、表の明るい向きほど多い選び方の2つで半分ずつ選び、両方の確率を合わせて重みを付ける
    /// （多重重点サンプリング）。偏りは無い。明るい向きが偏っていない表は、余弦の選び方だけを使う。
    /// <para>
    /// 何にも遮られない時の量は、表に前もって積分してあり、ざらつかない。光線で調べるのは、その内の遮られる分だけにする（制御変量法）。
    /// 遮る物の無い面はざらつかず、影の境目もぼけない。表の量を使う割合は、光線を2組に分けて、片方の組の届いた割合からもう片方を決める
    /// ので、偏らない。全部遮られる所では割合が 0 になり、室内などでざらつきが増えることも無い。
    /// </para>
    /// </remarks>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Float3 Surrounded(int id, int index, LightData l, Float3 start, Float3 shade, float length, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        var light = new Float3(0f, 0f, 0f);
        if (l.Rays == 0)
            return light;
        // 近くの物に遮られうる面では、光線を増やして半影の粒を抑える。本数は物の配置だけで決まり、光線の当たり方によらないので偏らない。
        if (l.Rays >= 4 && l.Rays < MostSurroundingRays )
            l.Rays = XMath.Max(l.Rays, Needed(id, start, shade, shapes));
        var bright = l.Volume != 0f ? 0 : l.Rays / 2;
        var level = l.Rays - bright;
        // 2組のどちらにも2つの選び方が同じ数ずつ入らない時は、遮られない量を使わない。
        var split = (level & 1) == 0 && (bright & 1) == 0;
        var (reach0, open0, reach1, open1) = (new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f));
        var seed = AreaLight.Seed(start, index);
        for (var k = 0; k < l.Rays; k++)
        {
            Float3 to;
            if (k < level)
            {
                var (u, v) = AreaLight.Spread(k, seed);
                var (wide, turn) = (XMath.Sqrt(u), 2f * XMath.PI * v);
                to = AreaLight.Turned(shade, wide * XMath.Cos(turn), wide * XMath.Sin(turn), XMath.Sqrt(XMath.Max(0f, 1f - u))).Normalized();
            }
            else
            {
                var (u, v) = AreaLight.Spread(k - level, AreaLight.Mixed(seed + 0x7F4A7C15u));
                to = Turned(EnvironmentMap.Choose(table, l.FirstTriangle, l.TriangleCount, l.NodeCount, u, v), l.Side);
            }
            var facing = Float3.Dot(shade, to) * (1f / XMath.PI);
            if (!(facing > 0f))
                continue;
            var chance = level * facing;
            if (bright > 0)
                chance += bright * EnvironmentMap.Chance(table, l.FirstTriangle, l.TriangleCount, l.NodeCount, Turned(to, -l.Side));
            var open = Arriving(l, to, table) * (facing / chance);
            var reach = Reaching(start, to, Intersection.Miss, length, index + 1, ulong.MaxValue, shapes, nodes, triangles).Times(open);
            if (((k < level ? k : k - level) & 1) == 0)
                (reach0, open0) = (reach0 + reach, open0 + open);
            else
                (reach1, open1) = (reach1 + reach, open1 + open);
        }
        light = reach0 + reach1;
        if (!split)
            return light;
        var (share0, share1) = (Passed(reach1, open1) > 0f ? 1f : 0f, Passed(reach0, open0) > 0f ? 1f : 0f);
        var whole = EnvironmentMap.Unshadowed(table, l.FirstTriangle, l.TriangleCount, l.NodeCount, Turned(shade, -l.Side)).Times(l.Color);
        light += whole * (0.5f * (share0 + share1)) - open0 * share0 - open1 * share1;
        // 割り引いた残りがわずかに負になる向きの偏りがある画素は、0 にする。
        return new(XMath.Max(0f, light.X), XMath.Max(0f, light.Y), XMath.Max(0f, light.Z));
    }

    /// <summary>物体 id の start にある法線 shade の面から見て、ほかの物を囲む球が空を占める広さの目安に応じた、光線の数。</summary>
    private static int Needed(int id, Float3 start, Float3 shade, ArrayView<ShapeData> shapes)
    {
        var most = 0f;
        for (var i = 0; i < shapes.IntLength; i++)
        {
            if (i == id)
                continue;
            ref var shape = ref shapes[i];
            if (shape.IsGuide != 0)
                continue;
            var to = shape.Center - start;
            if (Float3.Dot(shade, to) > -XMath.Sqrt(shape.ReachSquared))
                most = XMath.Max(most, shape.ReachSquared / XMath.Max(to.LengthSquared(), 1e-12f));
        }
        return most > FarShade ? MostSurroundingRays : 0;
    }

    /// <summary>遮られない時の量 open のうち、reach が届いた割合。</summary>
    private static float Passed(Float3 reach, Float3 open)
    {
        var whole = open.X + open.Y + open.Z;
        return whole > 0f ? XMath.Clamp((reach.X + reach.Y + reach.Z) / whole, 0f, 1f) : 0f;
    }

    /// <summary>光る面 l が、長さ1の法線 shade の面を照らす光の量。色は掛けていない。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Float3 Spread(int id, int index, LightData l, Float3 start, Float3 shade, float length, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        var light = new Float3(0f, 0f, 0f);
        // 光る面が、同じ物体のほかの所を照らす光は含めない。
        if (shapes[id].Source == index + 1)
            return light;
        var (view, seed, near) = (AreaLight.See(l, start, table), AreaLight.Seed(start, index), Between(start, shade, l, index + 1, id, shapes));
        for (var k = 0; k < l.Rays; k++)
        {
            var ray = AreaLight.Ray(l, view, start, shade, k, seed, nodes, triangles, table);
            var facing = ray.Reaches != 0 ? Float3.Dot(shade, ray.To) : 0f;
            if (facing > 0f)
                light += Reaching(start, ray.To, ray.Distance, length, index + 1, near, shapes, nodes, triangles) * (ray.Weight * facing);
        }
        return light;
    }

    /// <summary>動く物体の面から返る光。光の向きと強さと色を物体に乗った人の見方に直し、反射した後で、カメラの見方に戻す。</summary>
    private static Float3 ShadeMoving(int id, Float3 p, float gap, Float3 shade, Float3 d, float length, float arriving, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        var shape = shapes[id];
        var (beta, gamma) = (shape.Speed, shape.Gamma);
        if (shape.SpeedTurn.LengthSquared() > 0f)
        {
            beta += shape.SpeedTurn * shape.Share(length);
            gamma = 1f / XMath.Sqrt(1f - beta.LengthSquared());
        }
        // 縮んで見える形の法線を、物体に乗った人の見る形の法線に戻す。
        var n = (shade - beta * (Float3.Dot(beta, shade) * gamma / (gamma + 1f))).Normalized();
        var (view, away) = Aberrated(d, beta, gamma);
        if (Float3.Dot(n, view) > 0f)
            n *= -1f;
        // 物体から目までに、振動数は arriving/away 倍になる。
        var last = arriving / away;
        var start = p + n * gap;
        var color = DopplerTable.Tinted(shape.ShiftFirst, last, last, shape.Emission, table);
        for (var i = 0; i < lights.IntLength; i++)
        {
            var l = lights[i];
            if (l.Kind == LightKind.Surroundings)
            {
                // 動く物体の面では、周りの光は、影を調べず、面の向きの光だけで近似する。
                color += DopplerTable.Tinted(shape.ShiftFirst, last, last, shape.Color.Times(l.Color) * ((1f + n.Z) * 0.5f), table);
                continue;
            }
            if (l.Kind == LightKind.Ambient)
            {
                // 見やすくするための光なので、物体と一緒に動くとみなす。
                color += DopplerTable.Tinted(shape.ShiftFirst, last, last, shape.Color * (0.4f + 0.2f * n.Z - 0.3f * Float3.Dot(n, view)), table);
                continue;
            }
            if (l.Kind == LightKind.Area)
            {
                if (shape.Source == i + 1)
                    continue;
                var (wide, seed, near) = (AreaLight.See(l, start, table), AreaLight.Seed(start, i), Between(start, n, l, i + 1, id, shapes));
                for (var k = 0; k < l.Rays; k++)
                {
                    var ray = AreaLight.Ray(l, wide, start, n, k, seed, nodes, triangles, table);
                    var (from, shifted) = Aberrated(ray.To, beta, gamma);
                    var tilt = ray.Reaches != 0 ? Float3.Dot(n, from) : 0f;
                    if (tilt > 0f)
                        color += DopplerTable.Tinted(shape.ShiftFirst, shifted * last, last,
                            shape.Color.Times(l.Color).Times(Reaching(start, ray.To, ray.Distance, length, i + 1, near, shapes, nodes, triangles)) * (tilt * ray.Weight / (shifted * shifted)), table);
                }
                continue;
            }
            var to = l.Kind == LightKind.Directional ? l.Vector : l.Vector - start;
            var distance = l.Kind == LightKind.Directional ? Intersection.Miss : to.Length();
            to = to.Normalized();
            var (seen, first) = Aberrated(to, beta, gamma);
            var facing = Float3.Dot(n, seen);
            if (facing <= 0f)
                continue;
            // 光源の見かけの広さは、振動数の倍率の2乗に反比例する。
            var strength = facing / (first * first) * (l.Kind == LightKind.Directional ? 1f : l.RangeSquared / (distance * distance));
            var reach = Reaching(start, to, distance, length, i + 1, ulong.MaxValue, shapes, nodes, triangles);
            if (reach.X + reach.Y + reach.Z > 0f)
                color += DopplerTable.Tinted(shape.ShiftFirst, first * last, last, shape.Color.Times(l.Color).Times(reach) * strength, table);
        }
        return color;
    }

    /// <summary>to の向きから来る光を、速度 beta の人が見る向きと、その人にとっての振動数の倍率。</summary>
    internal static (Float3 To, float Factor) Aberrated(Float3 to, Float3 beta, float gamma)
    {
        var along = Float3.Dot(beta, to);
        var factor = gamma * (1f + along);
        return ((to + beta * (gamma * (gamma * along / (gamma + 1f) + 1f))) * (1f / factor), factor);
    }

    /// <summary>熱い面の p から出る光。放射率 × 黒体の光で、最も明るく写す温度の黒体を1とする。</summary>
    private static Float3 Glowing(ShapeData shape, Float3 p, ArrayView<float> table)
    {
        var heat = XMath.Max(Warmth(shape, p, table), 0f);
        return heat > 0.02f ? DopplerTable.Tinted(shape.ShiftFirst, heat, heat, new(shape.Glow, shape.Glow, shape.Glow), table) : new(0f, 0f, 0f);
    }

    /// <summary>画面に出せない明るさの光を、赤・緑・青の比を保って、最も明るい色にする。</summary>
    private static Float3 Kept(Float3 light) => light * (1f / XMath.Max(1f, XMath.Max(light.X, XMath.Max(light.Y, light.Z))));

    /// <summary>p での温度を、周りの8つの格子から求める。色分けの範囲を 0〜1 とした値。</summary>
    private static float Warmth(ShapeData shape, Float3 p, ArrayView<float> warmth)
    {
        // 表面は、格子の真ん中より外にある。そこまでは、端の2つの格子を通る直線を延ばす。
        var (x, i) = Place(Float3.Dot(shape.H0, p) + shape.HeatOrigin.X, shape.HeatX);
        var (y, j) = Place(Float3.Dot(shape.H1, p) + shape.HeatOrigin.Y, shape.HeatY);
        var (z, k) = Place(Float3.Dot(shape.H2, p) + shape.HeatOrigin.Z, shape.HeatZ);
        var sum = 0f;
        for (var n = 0; n < 8; n++)
        {
            var (a, b, c) = (n & 1, n >> 1 & 1, n >> 2);
            var weight = (a == 0 ? 1f - x : x) * (b == 0 ? 1f - y : y) * (c == 0 ? 1f - z : z);
            if (weight != 0f)
                sum += weight * warmth[shape.HeatFirst + ((k + c) * shape.HeatY + j + b) * shape.HeatX + i + a];
        }
        return sum;

        static (float, int) Place(float at, int count)
        {
            if (count == 1)
                return (0f, 0);
            at = XMath.Clamp(at, -0.5f, count - 0.5f);
            var first = XMath.Min((int)at, count - 2);
            return (at - first, first);
        }
    }

    private static void GuideBlock(Index1D block, int size, CameraData camera, GuideData guide, ArrayView<float> depth, ArrayView<Float3> normal, ArrayView<uint> color)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            Guide(i, camera, guide, depth, normal, color);
        }
    }

    private static void Guide(int index, CameraData camera, GuideData guide, ArrayView<float> depth, ArrayView<Float3> normal, ArrayView<uint> color)
    {
        var (px, py) = camera.Center(index);
        var d = camera.Direction(px, py);
        var limit = depth[index];
        var surface = d * limit;
        var n = normal[index];
        // 面の上にある線を隠さないための許容値。画素の幅の 1/50 なので、見た目の前後は変わらない。
        var tolerance = limit * camera.PixelSize * 0.02f;

        // グリッド: z=0 の面との交点と、隣の画素の交点との差から、線を画素幅で描く。
        var gridAlpha = 0f;
        var t = guide.CameraZ / -d.Z;
        if (guide.ShowGrid != 0 && t > 0f && !Behind(d * t, limit, surface, n, tolerance))
        {
            var dx = camera.Direction(px + 1f, py);
            var dy = camera.Direction(px, py + 1f);
            var p = d * t;
            var px1 = dx * (guide.CameraZ / -dx.Z) - p;
            var py1 = dy * (guide.CameraZ / -dy.Z) - p;
            var fx = XMath.Sqrt(px1.X * px1.X + py1.X * py1.X) * camera.LineWidth;
            var fy = XMath.Sqrt(px1.Y * px1.Y + py1.Y * py1.Y) * camera.LineWidth;
            var x = p.X + guide.CameraX;
            var y = p.Y + guide.CameraY;
            var minor = XMath.Max(Line(x, guide.Spacing, fx), Line(y, guide.Spacing, fy)) * 0.25f;
            var major = XMath.Max(Line(x, guide.Spacing * 10f, fx), Line(y, guide.Spacing * 10f, fy)) * 0.55f;
            gridAlpha = XMath.Max(minor, major);
        }

        // 奥から順に重ねる。グリッドの面より奥の Z 軸、グリッド、面の上の X・Y 軸と手前の Z 軸の順。
        var result = color[index];
        var ax = new GuideLine();
        var ay = new GuideLine();
        var az = new GuideLine();
        if (guide.ShowAxes != 0)
        {
            ax = AxisLine(0, d, camera, guide, limit, surface, n, tolerance);
            ay = AxisLine(1, d, camera, guide, limit, surface, n, tolerance);
            az = AxisLine(2, d, camera, guide, limit, surface, n, tolerance);
            if (az.Position * guide.CameraZ < 0f)
            {
                result = Blend(result, az.Color, az.Alpha);
                az.Alpha = 0f;
            }
        }
        result = Blend(result, new(0.6f, 0.65f, 0.7f), gridAlpha);
        if (ax.Distance < ay.Distance) (ax, ay) = (ay, ax);
        if (ay.Distance < az.Distance) (ay, az) = (az, ay);
        if (ax.Distance < ay.Distance) (ax, ay) = (ay, ax);
        result = Blend(result, ax.Color, ax.Alpha);
        result = Blend(result, ay.Color, ay.Alpha);
        color[index] = Blend(result, az.Color, az.Alpha);
    }

    /// <summary>
    /// 補助線上の点が、画素に見えている面より奥にあるか。面の接平面からの高さで比べる。
    /// 視線方向の距離で比べると、線には画素の幅があるため、面に沿う線の片側が隠れてしまう。
    /// </summary>
    private static bool Behind(Float3 point, float limit, Float3 surface, Float3 normal, float tolerance) =>
        limit < Intersection.Miss && Float3.Dot(normal, point - surface) < -tolerance;

    private static GuideLine AxisLine(int axis, Float3 d, CameraData camera, GuideData guide, float limit, Float3 surface, Float3 normal, float tolerance)
    {
        var line = new GuideLine { Color = AxisColor(axis) };
        var a = new Float3(axis == 0 ? 1f : 0f, axis == 1 ? 1f : 0f, axis == 2 ? 1f : 0f);
        var b = Float3.Dot(a, d);
        var denominator = 1f - b * b;
        if (denominator < 1e-8f)
            return line;
        line.Position = (Float3.Dot(guide.Origin, d) * b - Float3.Dot(guide.Origin, a)) / denominator;
        var p = guide.Origin + a * line.Position;
        line.Distance = Float3.Dot(p, d);
        if (line.Distance <= 0f || Behind(p, limit, surface, normal, tolerance))
            return line;
        var pixels = (p - d * line.Distance).Length() / (line.Distance * camera.PixelSize * camera.LineWidth);
        // 負の側は薄くして、向きが分かるようにする。
        line.Alpha = XMath.Clamp(1.5f - pixels, 0f, 1f) * (line.Position >= 0f ? 1f : 0.35f);
        return line;
    }

    private static void GizmoBlock(Index1D block, int size, CameraData camera, GizmoData gizmo, ArrayView<uint> color)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            DrawGizmo(i, camera, gizmo, color);
        }
    }

    private static void DrawGizmo(int index, CameraData camera, GizmoData gizmo, ArrayView<uint> color)
    {
        if (gizmo.Size <= 0f)
            return;
        var d = Ray(camera, index);
        // ハンドルを囲む球から外れる画素は、すぐに終える。
        var reach = gizmo.Size * 1.1f + 8f * gizmo.PixelSize * gizmo.Center.Length();
        if ((d * Float3.Dot(gizmo.Center, d) - gizmo.Center).LengthSquared() > reach * reach)
            return;
        var (axis, alpha) = gizmo.Evaluate(d, 1.5f);
        if (axis >= 0)
            color[index] = Blend(color[index], AxisColor(axis), alpha);
    }

    /// <summary>間隔ごとの線の濃さ。線が画素より細かくなる遠方では消していく。</summary>
    private static float Line(float x, float spacing, float footprint)
    {
        var distance = XMath.Abs(x - spacing * XMath.Floor(x / spacing + 0.5f));
        return XMath.Clamp(1f - distance / footprint, 0f, 1f) * XMath.Clamp(1.5f - 4f * footprint / spacing, 0f, 1f);
    }

    private static Float3 AxisColor(int axis) =>
        axis == 0 ? new(0.95f, 0.3f, 0.3f) : axis == 1 ? new(0.35f, 0.8f, 0.35f) : new(0.35f, 0.55f, 1f);

    private static void AddBlock(Index1D block, int size, int first, ArrayView<uint> color, ArrayView<Float3> excess, ArrayView<Float3> sum)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            var light = Held(color[i], excess[i]);
            sum[i] = first != 0 ? light : sum[i] + light;
        }
    }

    /// <summary>素子の雑音を加えてから、階調の曲線を通す。weight が負なら今の画像、そうでなければ足した光の量の weight 倍を使う。</summary>
    private static void ExposeBlock(Index1D block, int size, float weight, CameraData camera, ArrayView<Float3> sum, ArrayView<uint> color, ArrayView<Float3> excess)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            var light = weight < 0f ? Held(color[i], excess[i]) : sum[i] * weight;
            var shown = Film.Tone(Sensor.Read(light, camera.Electrons, camera.ReadNoise, Sensor.Seed((uint)i, camera.Shot)));
            color[i] = Pack(new(Srgb(shown.X), Srgb(shown.Y), Srgb(shown.Z)));
        }
    }

    private static void AverageBlock(Index1D block, int size, float weight, ArrayView<Float3> sum, ArrayView<uint> color)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            var shown = Film.Tone(sum[i] * weight);
            color[i] = Pack(new(Srgb(shown.X), Srgb(shown.Y), Srgb(shown.Z)));
        }
    }

    /// <summary>画素の値と超えた分に分けて持つ光の量。</summary>
    private static Float3 Held(uint color, Float3 excess) =>
        new Float3(Linear(color & 255), Linear(color >> 8 & 255), Linear(color >> 16 & 255)) + excess;

    private static void Keep(int i, Float3 light, ArrayView<uint> color, ArrayView<Float3> excess)
    {
        color[i] = Pack(new(Srgb(light.X), Srgb(light.Y), Srgb(light.Z)));
        // 画素の値に丸めた分と、収まらない分を残す。足すと、元の光の量になる。
        excess[i] = light - Held(color[i], new(0f, 0f, 0f));
    }

    /// <summary>1本だけで描いた画像の明るい所に、階調の曲線を通す。曲線が変えない明るさの画素は、そのまま。</summary>
    private static void DevelopBlock(Index1D block, int size, ArrayView<uint> color, ArrayView<Float3> excess)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            var light = Held(color[i], excess[i]);
            if (!(XMath.Max(light.X, XMath.Max(light.Y, light.Z)) > Film.Shoulder))
                continue;
            var shown = Film.Tone(light);
            color[i] = Pack(new(Srgb(shown.X), Srgb(shown.Y), Srgb(shown.Z)));
        }
    }

    /// <summary>重ね描きした画素は、後で階調の曲線を通しても、重ねた色のままになる光の量にする。</summary>
    private static void UncoverBlock(Index1D block, int size, ArrayView<uint> color, ArrayView<uint> before, ArrayView<Float3> excess)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            if (color[i] == before[i])
                continue;
            var shown = Held(color[i], new(0f, 0f, 0f));
            excess[i] = Film.Untoned(shown) - shown;
        }
    }

    /// <summary>画素の値が表す光の量。平均は、画素の値ではなく光の量で行う。</summary>
    internal static float Linear(uint value) => Linear(value / 255f);

    private static float Linear(float v) => v <= 0.04045f ? v / 12.92f : XMath.Pow((v + 0.055f) / 1.055f, 2.4f);

    internal static float Srgb(float v)
    {
        v = XMath.Clamp(v, 0f, 1f);
        return v <= 0.0031308f ? 12.92f * v : 1.055f * XMath.Pow(v, 1f / 2.4f) - 0.055f;
    }

    internal static uint Pack(Float3 c) =>
        (uint)(c.X * 255f + 0.5f) | (uint)(c.Y * 255f + 0.5f) << 8 | (uint)(c.Z * 255f + 0.5f) << 16 | 0xff000000u;

    internal static uint Blend(uint below, Float3 c, float a) =>
        Pack(new Float3((below & 255) / 255f, (below >> 8 & 255) / 255f, (below >> 16 & 255) / 255f) * (1f - a) + c * a);
}

/// <summary>カーネルへの入力。毎回確保し直さず、足りなくなった時だけ広げる。</summary>
internal sealed class Input<T>(Accelerator accelerator) : IDisposable where T : unmanaged
{
    private MemoryBuffer1D<T, Stride1D.Dense>? buffer;

    public ArrayView<T> Upload(List<T> items)
    {
        // 空のバッファは作れないため、要素が無い時も確保し、有効な長さだけを渡す。
        if (buffer is null || buffer.Length < items.Count)
        {
            buffer?.Dispose();
            buffer = accelerator.Allocate1D<T>(Math.Max(16, items.Count * 2));
        }
        var view = buffer.View.SubView(0, items.Count);
        if (items.Count > 0)
            view.CopyFromCPU(items.ToArray());
        return view.AsContiguous();
    }

    public void Dispose() => buffer?.Dispose();
}

public enum LightKind { Point, Directional, Ambient, Area, Surroundings }

public struct LightData
{
    /// <summary>平行光では光源へ向かう向き、点と面の光源では位置（カメラが原点、注視距離が1）。</summary>
    public Float3 Vector;
    public Float3 Color;
    public LightKind Kind;
    /// <summary>点と面の光源で、Color の明るさになる距離の2乗。</summary>
    public float RangeSquared;

    // ここから下は、面の光源だけで使う。光る形は、今いる所にある単位形状（ShapeData と同じ）で表す。
    public ShapeKind Shape;
    /// <summary>単位形状の X・Y・Z 軸の、長さ1あたりの向きと大きさ。互いに垂直。</summary>
    public Float3 AxisX, AxisY, AxisZ;
    /// <summary>トーラスの小半径（大半径を1とする）。</summary>
    public float Minor;
    public int FirstNode, NodeCount, FirstTriangle, TriangleCount;
    /// <summary>メッシュの三角形を選ぶための表（<see cref="AreaLight.Sort"/>）の、始めの番号。</summary>
    public int FirstArea;
    /// <summary>表面積と、そのうち円柱と円錐の側面、底面1つの面積。</summary>
    public float Area, Side, Base;
    /// <summary>単位形状に対する体積の倍率。</summary>
    public float Volume;
    /// <summary>物体を囲む球の半径。</summary>
    public float Reach;
    /// <summary>Color を1とした時の輝度。</summary>
    public float Radiance;
    /// <summary>1つの所から光る面へ飛ばす光線の数。</summary>
    public int Rays;

    public readonly Float3 ToWorld(Float3 v) => AxisX * v.X + AxisY * v.Y + AxisZ * v.Z;
    public readonly Float3 ToLocal(Float3 v) => new(Float3.Dot(AxisX, v) / AxisX.LengthSquared(), Float3.Dot(AxisY, v) / AxisY.LengthSquared(), Float3.Dot(AxisZ, v) / AxisZ.LengthSquared());
    /// <summary>物体の向きに合わせた座標。大きさは変えない。</summary>
    public readonly Float3 Along(Float3 v) => new(Float3.Dot(AxisX, v) / AxisX.Length(), Float3.Dot(AxisY, v) / AxisY.Length(), Float3.Dot(AxisZ, v) / AxisZ.Length());
    /// <summary>単位形状での面の向き（長さは面積）を、ワールド座標に直す。</summary>
    public readonly Float3 Outward(Float3 n) => AxisX * (n.X * Volume / AxisX.LengthSquared()) + AxisY * (n.Y * Volume / AxisY.LengthSquared()) + AxisZ * (n.Z * Volume / AxisZ.LengthSquared());
    /// <summary>start から出る光線との交点を調べるための形。</summary>
    public readonly ShapeData AsShape(Float3 start) => new()
    {
        Kind = Shape, Minor = Minor, FirstNode = FirstNode, NodeCount = NodeCount, T = ToLocal(start - Vector),
        R0 = AxisX * (1f / AxisX.LengthSquared()), R1 = AxisY * (1f / AxisY.LengthSquared()), R2 = AxisZ * (1f / AxisZ.LengthSquared()),
    };
}

/// <summary>1つの画素に重なる軸線。</summary>
internal struct GuideLine
{
    public Float3 Color;
    public float Alpha;
    /// <summary>視点からの距離と、原点から測った軸上の位置。</summary>
    public float Distance, Position;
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
