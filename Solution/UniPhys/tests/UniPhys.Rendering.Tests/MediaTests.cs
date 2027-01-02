using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

public class MediaTests
{
    // 水の表面は、隙間ができないように固体の中まで続けて作る。重なる所は固体とみなすので、
    // 水がガラスの中へ入り込む深さを変えても、画面はほぼ変わらない。
    // 影を調べる光線は重なりを区別せず、面がぴったり重なる所もあるので、少しは変わる（直す前は 5% の値が違った。今は 1.3%）。
    [Fact]
    public void WaterInsideGlassDoesNotShow()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        var scene = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "ck-float.uniphys.json"), out _);
        var water = scene.Nodes.Values.OfType<SceneObject>().Single(n => n.Trait(TraitKeys.Dynamics)?.Text("model") == "fluid");
        using var devices = new ComputeDevices(true);
        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);
        byte[] Draw(double width)
        {
            // 手前のガラスの壁は y = -0.24〜-0.18。水の幅を変えて、壁の中への入り込みを変える。
            var shape = water.Trait(TraitKeys.Shape)!;
            var wider = water with { Traits = water.Traits.Replace(shape, shape with { Values = shape.Values.SetItem("size", new PropertyValue.Vector(new(0.6, width, 0.22))) }) };
            var changed = scene with { Nodes = scene.Nodes.SetItem(water.Id, wider) };
            return tracer.Render(changed, Camera.Of(changed), 160, 90).Rgba;
        }
        var (shallow, deep) = (Draw(0.40), Draw(0.44));
        // 置いた形のまま（壁の面にぴったり接する）でも、線や帯が出ない。
        var (touching, inside) = (Draw(0.36), Draw(0.38));
        var lines = touching.Zip(inside).Count(p => Math.Abs(p.First - p.Second) > 2);
        Assert.True(lines <= touching.Length / 200, $"{lines} 個の値が違う");
        var different = shallow.Zip(deep).Count(p => Math.Abs(p.First - p.Second) > 2);
        Assert.True(different <= shallow.Length / 50, $"{different} 個の値が違う");
    }
}
