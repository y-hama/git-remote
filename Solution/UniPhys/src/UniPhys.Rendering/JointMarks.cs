using ILGPU;
using UniPhys.Compute;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>関節の位置と軸を示す印。物体の中に隠れるので、手前に重ねて描く。フィックスした関節は緑、ほかは橙色。物理には影響しない。</summary>
/// <remarks>ちょうつがいは輪とそれを貫く軸、玉は3つの輪、スライドは両端に矢じりのある軸。つないだ物の中心へ、細い線を引く。</remarks>
public sealed class JointMarks(Accelerator accelerator) : IDisposable
{
    /// <summary>画面の短辺に対する、印の輪の半径。</summary>
    private const double screenSize = 0.018;
    private const int around = 20;

    private readonly Action<Index1D, int, CameraData, ArrayView<MarkData>, ArrayView<MarkLine>, ArrayView<uint>> draw =
        accelerator.LoadKernel<int, CameraData, ArrayView<MarkData>, ArrayView<MarkLine>, ArrayView<uint>>(MarkBlock);
    private readonly Input<MarkData> marks = new(accelerator);
    private readonly Input<MarkLine> lines = new(accelerator);

    private static IEnumerable<SceneObject> Joints(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Joint) is not null);

    /// <summary>ワールド座標での印の大きさ。カメラの後ろなら 0。</summary>
    private static double Size(Camera camera, Vector3D at) => Math.Max(0, Vector3D.Dot(at - camera.Position, camera.Forward)) * 2 * Math.Tan(camera.Fov / 2) * screenSize;

    /// <summary>画素の位置にある印の関節。重なっていれば手前のもの。無ければ null。</summary>
    public static Guid? Pick(Scene scene, Camera camera, double x, double y, int width, int height)
    {
        var d = camera.Direction(x, y, width, height);
        return Joints(scene).Select(n => (n.Id, To: scene.WorldPose(n.Id).Position - camera.Position)).Select(j => (j.Id, Depth: Vector3D.Dot(j.To, d), j.To))
            .Where(j => j.Depth > 0 && (j.To - d * j.Depth).Length < Size(camera, camera.Position + j.To)).OrderBy(j => j.Depth).Select(j => (Guid?)j.Id).FirstOrDefault();
    }

    /// <param name="joints">関節の印を描くか。</param>
    /// <param name="boxes">選択オブジェクトを囲む直方体。角の部分だけを描いて、どれを選んでいるかを示す。</param>
    public void Draw(int blocks, int blockSize, CameraData view, Camera camera, Scene scene, bool joints, IReadOnlyList<(Vector3D Min, Vector3D Max)> boxes, ArrayView<uint> color)
    {
        var (groups, all) = Collect(scene, camera, joints, boxes);
        if (groups.Count > 0)
            draw(blocks, blockSize, view, marks.Upload(groups), lines.Upload(all), color);
    }

    private static (List<MarkData>, List<MarkLine>) Collect(Scene scene, Camera camera, bool joints, IReadOnlyList<(Vector3D Min, Vector3D Max)> boxes)
    {
        var (groups, all) = (new List<MarkData>(), new List<MarkLine>());
        Float3 At(Vector3D p) => Float3.From((p - camera.Position) * (1 / camera.Focus));
        foreach (var (min, max) in boxes)
        {
            var first = all.Count;
            for (var corner = 0; corner < 8; corner++)
            {
                var at = new Vector3D((corner & 1) == 0 ? min.X : max.X, (corner & 2) == 0 ? min.Y : max.Y, (corner & 4) == 0 ? min.Z : max.Z);
                // 角から、3つの辺に沿って、辺の 1/4 の長さの線を引く。
                foreach (var along in new Vector3D[] { new((corner & 1) == 0 ? max.X - min.X : min.X - max.X, 0, 0), new(0, (corner & 2) == 0 ? max.Y - min.Y : min.Y - max.Y, 0), new(0, 0, (corner & 4) == 0 ? max.Z - min.Z : min.Z - max.Z) })
                    all.Add(new() { From = At(at), To = At(at + along * 0.25), HalfWidth = 0.9f, Opacity = 0.9f });
            }
            Close(first, new(0.1f, 0.85f, 0.8f));
        }
        // 重ねる線（重心の軌跡など）。続く数本ずつを1組にして、離れた画素では調べない。
        foreach (var color in scene.Strokes.GroupBy(s => s.Color))
        foreach (var run in color.Chunk(8))
        {
            var first = all.Count;
            foreach (var stroke in run)
                all.Add(new() { From = At(stroke.From), To = At(stroke.To), HalfWidth = (float)stroke.Width, Opacity = 0.95f });
            Close(first, Float3.From(color.Key));
        }
        foreach (var node in joints ? Joints(scene) : [])
        {
            var (trait, pose) = (node.Trait(TraitKeys.Joint)!, scene.WorldPose(node.Id));
            var size = Size(camera, pose.Position);
            if (size <= 0)
                continue;
            foreach (var side in new[] { "first", "second" })
                if (trait.Reference(side) is { } id && scene.Nodes.GetValueOrDefault(id) is { } part && (part as SceneObject)?.Trait(TraitKeys.Dynamics)?.Text("model") != "fixed")
                {
                    var start = all.Count;
                    all.Add(new() { From = At(pose.Position), To = At(scene.HandlePoint(id)), HalfWidth = 0.6f, Opacity = 0.55f });
                    Close(start, Tone(node.IsFixedJoint));
                }
            var first = all.Count;
            void Add(Vector3D a, Vector3D b) => all.Add(new() { From = At(pose.Transform(a * size)), To = At(pose.Transform(b * size)), HalfWidth = 1.5f, Opacity = 0.95f });
            void Ring(Vector3D u, Vector3D v, double radius)
            {
                for (var i = 0; i < around; i++)
                {
                    var (s0, c0) = Math.SinCos(2 * Math.PI * i / around);
                    var (s1, c1) = Math.SinCos(2 * Math.PI * (i + 1) / around);
                    Add((u * c0 + v * s0) * radius, (u * c1 + v * s1) * radius);
                }
            }
            var (x, y, z) = (Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ);
            switch (trait.Text("kind"))
            {
                case "ball":
                    Ring(x, y, 1);
                    Ring(y, z, 1);
                    Ring(z, x, 1);
                    break;
                case "slide":
                    Add(z * -2.2, z * 2.2);
                    foreach (var end in new[] { -1, 1 })
                    foreach (var way in new[] { x, -x, y, -y })
                        Add(z * (2.2 * end), z * (1.5 * end) + way * 0.4);
                    break;
                default:
                    Ring(x, y, 1);
                    Add(z * -1.7, z * 1.7);
                    break;
            }
            Close(first, Tone(node.IsFixedJoint));
        }
        return (groups, all);

        // 線の組を囲む球。離れた画素では、線を1本ずつ調べずに済ませる。
        static Float3 Tone(bool isFixed) => isFixed ? new(0.25f, 0.95f, 0.45f) : new(1f, 0.62f, 0.1f);
        void Close(int start, Float3 tone)
        {
            var own = all.Skip(start).ToArray();
            var center = own.Aggregate(new Float3(), (sum, l) => sum + l.From + l.To) * (0.5f / own.Length);
            groups.Add(new() { Middle = center, Reach = own.Max(l => Math.Max((l.From - center).Length(), (l.To - center).Length())), Start = start, End = all.Count, Color = tone });
        }
    }

    private static void MarkBlock(Index1D block, int size, CameraData camera, ArrayView<MarkData> marks, ArrayView<MarkLine> lines, ArrayView<uint> color)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            var (px, py) = camera.Center(i);
            var d = camera.Direction(px, py);
            var alpha = 0f;
            var tone = new Float3();
            for (var m = 0; m < marks.IntLength; m++)
            {
                var mark = marks[m];
                var along = XMath.Max(Float3.Dot(mark.Middle, d), 0f);
                var reach = mark.Reach + 3f * camera.PixelSize * mark.Middle.Length();
                var near = (d * along - mark.Middle).LengthSquared() <= reach * reach;
                for (var k = near ? mark.Start : mark.End; k < mark.End; k++)
                {
                    var cover = Cover(lines[k], d, camera.PixelSize);
                    if (cover > alpha)
                        (alpha, tone) = (cover, mark.Color);
                }
            }
            if (alpha > 0f)
                color[i] = RayTracer.Blend(color[i], tone, alpha);
        }
    }

    /// <summary>光線が線分の上を通る濃さ。</summary>
    private static float Cover(MarkLine line, Float3 d, float pixel)
    {
        var a = line.To - line.From;
        var (aa, ad, af, df) = (Float3.Dot(a, a), Float3.Dot(a, d), Float3.Dot(a, line.From), Float3.Dot(d, line.From));
        var denominator = aa - ad * ad;
        var s = denominator > 1e-6f * aa ? XMath.Clamp((ad * df - af) / denominator, 0f, 1f) : 0f;
        var p = line.From + a * s;
        var t = Float3.Dot(p, d);
        if (t <= 0f)
            return 0f;
        return line.Opacity * XMath.Clamp(line.HalfWidth + 0.5f - (p - d * t).Length() / (t * pixel), 0f, 1f);
    }

    public void Dispose()
    {
        marks.Dispose();
        lines.Dispose();
    }
}

/// <summary>1つの印の、線の範囲と、線を囲む球。長さは注視距離を1とし、カメラを原点とする。</summary>
public struct MarkData
{
    public Float3 Middle, Color;
    public float Reach;
    public int Start, End;
}

public struct MarkLine
{
    public Float3 From, To;
    /// <summary>線の半幅 [画素] と濃さ。</summary>
    public float HalfWidth, Opacity;
}
