using UniPhys.Core;
using UniPhys.Physics.Continuum;
using Xunit.Abstractions;

namespace UniPhys.Physics.Tests;

/// <summary>熱、気体、電磁気、万有引力の見本の値が、法則の値と 1% 以内で合う。</summary>
public sealed class FieldCheckTests(ITestOutputHelper output) : IDisposable
{
    private readonly UniPhys.Compute.ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    [Theory]
    [InlineData("m4-heat", 5.0)]
    [InlineData("m4-gas", 1.5)]
    [InlineData("m2-planets", 5.0e7)]
    [InlineData("m5-cyclotron", 1.5e-7)]
    public void Samples_follow_the_laws(string name, double time)
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!Directory.Exists(Path.Combine(folder.FullName, "scenes")))
            folder = folder.Parent!;
        var scene = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", name + ".uniphys.json"), out _);
        var cpu = devices.AcceleratorFor(UniPhys.Compute.DeviceRole.Physics);
        var session = new SimulationSession(scene, s => ChargeWorld.Fits(s) ? new ChargeWorld(s, _ => null) : new SceneWorld(s, cpu, _ => null, new WorldDetail(5, 60_000)));
        Assert.Null(session.Play());
        var watch = System.Diagnostics.Stopwatch.StartNew();
        while (session.Time < time && watch.Elapsed.TotalSeconds < 25)
            session.Tick();
        output.WriteLine($"t = {session.Time:G5}, dt = {session.TimeStep:G4}");
        foreach (var (check, p) in scene.Checks.Zip(session.CheckPoints))
            output.WriteLine($"{check.Name}: {p.Computed:G6} / {p.Expected:G6} ({p.Error:P3})");
        Assert.All(session.CheckPoints, p => Assert.InRange(p.Error!.Value, -0.01, 0.01));
    }
}
