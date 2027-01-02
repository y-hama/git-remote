using System.Reflection;
using System.Text.Json.Nodes;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

public sealed class SoftBuoyancyTests
{
    /// <summary>水の底に置いた変形する球が水から受ける上向きの力は、浮力と一致する。床に触れる所の圧力の差で、弱まらない。</summary>
    [Fact]
    public void A_soft_ball_on_the_floor_of_a_tank_gets_its_full_buoyancy()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!Directory.Exists(Path.Combine(folder.FullName, "scenes")))
            folder = folder.Parent!;
        var json = JsonNode.Parse(File.ReadAllText(Path.Combine(folder.FullName, "scenes", "ck-sunk.uniphys.json")))!;
        json["detail"] = -1;
        json["checks"] = new JsonArray();
        var dynamics = json["nodes"]!.AsArray().Last()!["traits"]!.AsArray().First(t => (string)t!["key"]! == "dynamics")!["values"]!;
        const double density = 1600;
        dynamics["model"] = "elastic";
        dynamics["density"] = density;
        dynamics["young"] = 1e6;
        dynamics["poisson"] = 0.4;
        var path = Path.Combine(Path.GetTempPath(), $"soft-{Guid.NewGuid():N}.uniphys.json");
        File.WriteAllText(path, json.ToJsonString());
        var scene = SceneSerializer.Load(path, out _);
        File.Delete(path);
        using var devices = new UniPhys.Compute.ComputeDevices(cpuOnly: true);
        using var world = new SceneWorld(scene, devices.AcceleratorFor(UniPhys.Compute.DeviceRole.Physics), _ => null);
        var ball = scene.Nodes.Values.Single(n => n.Name == "沈んだ鋼の球").Id;
        var water = typeof(SceneWorld).GetField("water", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(world)!;
        var solver = typeof(WaterField).GetField("solver", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(water)!;
        double Given() => ((ValueTuple<Vector3D, Vector3D>)solver.GetType().GetProperty("SoftGiven")!.GetValue(solver)!).Item1.Z;
        double time = 0, from = 0, given = 0;
        while (time < 0.5)
        {
            world.Step();
            time += world.TimeStep;
            if (from == 0 && time >= 0.2)
                (from, given) = (time, Given());
        }
        var buoyancy = world.Look().Bodies[ball].Mass * 9.80665 * 998.2 / density;
        Assert.InRange((Given() - given) / (time - from) / buoyancy, 0.99, 1.01);
    }
}
