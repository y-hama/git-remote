using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>「映像を並べる」にしたカメラの映像を、画面の1枚ごとに、同じ時刻の状態から描く。描画のスレッドだけから使う。</summary>
/// <remarks>学習で使う画像（<see cref="CameraBatch"/>）と同じに見えるよう、補助線は描かず、光線は1画素に1本で、ノイズを均さない。間接光は「間接光」の表示に従う。</remarks>
public sealed class CameraMonitors(Accelerator accelerator, Func<string, MeshBvh?> meshes) : IDisposable
{
    // 画面と大きさが違うので、画面とは別のものを使う。並べるカメラが無ければ作らない。
    private RayTracer? tracer;
    private object? drawn;

    /// <summary>最後に描いた映像。ツリーの順。</summary>
    public IReadOnlyList<CameraShot> Shots { get; private set; } = [];

    /// <summary>前に描いた時から変わっていれば描き直す。視点だけを動かした時は、描き直さない。</summary>
    /// <returns>描くのにかかった時間。</returns>
    public (TimeSpan Compute, TimeSpan Transfer) Update(EngineState s, IReadOnlyDictionary<Guid, Surface>? surfaces)
    {
        var view = s.Scene.View;
        var now = (s.Shown.Nodes, s.Step, view.AmbientLight, view.ShowHeat, view.HeatRange, view.Glow, view.IndirectLight);
        var (compute, transfer) = (TimeSpan.Zero, TimeSpan.Zero);
        if (now.Equals(drawn))
            return (compute, transfer);
        drawn = now;
        var scene = s.Shown with { View = s.Shown.View with { ShowGrid = false, ShowAxes = false } };
        var shots = new List<CameraShot>();
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            if (node.Trait(TraitKeys.Camera) is not { } camera || camera.Text("monitor") != "on")
                continue;
            // 初めの1枚はカーネルの準備を含むため、負荷に数えない。
            var ready = tracer is not null;
            tracer ??= new(accelerator, meshes);
            var (eye, width, height) = (Camera.Of(scene, node.Id), (int)Math.Round(camera.Real("width")), (int)Math.Round(camera.Real("height")));
            var image = tracer.Render(scene, eye, width, height, surfaces: surfaces, heat: s.World?.Heat);
            // 開口があるカメラは、学習で使う画像と同じ数の開口の中の点を平均する。
            for (var k = 1; eye.Aperture > 0 && k <= MonitorLensPoints; k++)
                image = tracer.Refine(k, k == MonitorLensPoints, scene, eye, width, height, surfaces: surfaces, heat: s.World?.Heat) ?? image;
            shots.Add(new(node.Id, scene.CameraLabel(node.Id), image));
            if (ready)
                (compute, transfer) = (compute + tracer.LastTimes.Compute, transfer + tracer.LastTimes.Transfer);
        }
        Shots = shots;
        return (compute, transfer);
    }

    private const int MonitorLensPoints = 16;

    public void Dispose() => tracer?.Dispose();
}
