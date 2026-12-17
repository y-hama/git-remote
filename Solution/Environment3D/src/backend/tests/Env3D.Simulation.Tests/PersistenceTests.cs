using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;
using Env3D.Simulation.Persistence;

namespace Env3D.Simulation.Tests;

public class PersistenceTests
{
    private static SceneDocument Scene()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 0.0013;
        for (int i = 1; i <= 5; i++)
        {
            var e = new EntityDocument { Id = new EntityId(i), Name = $"e{i}", Transform = new Transform(new Vec3d(i * 0.1, 0.3, -i), Quatd.Identity, new Vec3d(1, 1, 1)) };
            e.SetComponent("LinearMotion", new LinearMotionComponent { Velocity = new Vec3d(Math.Sqrt(i), 1.0 / i, Math.PI * i) });
            s.Entities.Add(e);
        }
        return s;
    }

    private static SimulationHost NewHost(out LinearMotionModule lin)
    {
        lin = new LinearMotionModule { Drift = 1.234e-7 };
        return new SimulationHost([lin, new ConstantForceModule("gravity", new Vec3d(0, -9.80665, 0.1))]);
    }

    private static CommandFactory Factory()
    {
        var f = new CommandFactory();
        f.Register(ImpulseCommand.TypeName, ImpulseCommand.Parse);
        return f;
    }

    /// <summary>全状態のビット列 (比較用)。</summary>
    private static long[] Bits(SimulationHost h)
    {
        var s = (LinearMotionModule.State)h.State!.Modules[new ModuleId("linear")];
        var r = new List<long> { h.Step.Value, BitConverter.DoubleToInt64Bits(h.Time) };
        foreach (var v in s.Pos.Concat(s.Vel))
            r.AddRange([BitConverter.DoubleToInt64Bits(v.X), BitConverter.DoubleToInt64Bits(v.Y), BitConverter.DoubleToInt64Bits(v.Z)]);
        foreach (var (id, f) in h.Accumulated.ExportCurrent())
            r.AddRange([id.Value, BitConverter.DoubleToInt64Bits(f.X), BitConverter.DoubleToInt64Bits(f.Y), BitConverter.DoubleToInt64Bits(f.Z)]);
        return [.. r];
    }

    /// <summary>決まった手順で操作しながら進める。</summary>
    private static void Drive(SimulationHost h, LinearMotionModule lin, int fromStep, int toStep)
    {
        lin.OnStep = ctx => { if (ctx.Step.Value % 7 == 3) ctx.Accumulated.AddNext(new EntityId(2), new Vec3d(0.5, 0, ctx.Step.Value * 1e-3)); };
        for (int step = fromStep; step < toStep; step++)
        {
            if (step % 13 == 5) h.Enqueue(new ImpulseCommand(new EntityId(1 + step % 5), new Vec3d(0.01 * step, -0.3, 1.0 / (step + 1))));
            h.StepFrames(1);
        }
    }

    [Fact]
    public void SaveRestore_BitIdentical_AndContinuesIdentically()
    {
        using var a = NewHost(out var linA);
        var logA = new RunLog(a);
        a.Load(Scene());
        Drive(a, linA, 0, 50);
        var ms = new MemoryStream();
        Snapshot.Save(a, ms, logA);
        var atSave = Bits(a);
        Drive(a, linA, 50, 120);
        var finalA = Bits(a);

        using var b = NewHost(out var linB);
        var logB = new RunLog(b);
        ms.Position = 0;
        var header = Snapshot.Load(b, ms, logB);
        Assert.Equal(50, header.Step);
        Assert.Equal(SimStatus.Paused, b.Status);
        Assert.Equal(atSave, Bits(b));                  // 復元直後に一致
        Drive(b, linB, 50, 120);
        Assert.Equal(finalA, Bits(b));                  // 続きも一致
        Assert.Equal(logA.Current!.Commands.Count, logB.Current!.Commands.Count);
    }

    [Fact]
    public void Replay_BitIdentical()
    {
        using var a = NewHost(out var linA);
        var logA = new RunLog(a);
        a.Load(Scene());
        Drive(a, linA, 0, 200);
        var final = Bits(a);
        var run = logA.Snapshot()!;
        Assert.Equal(Enumerable.Range(0, 200).Count(s => s % 13 == 5), run.Commands.Count);

        using var b = NewHost(out var linB);
        linB.OnStep = ctx => { if (ctx.Step.Value % 7 == 3) ctx.Accumulated.AddNext(new EntityId(2), new Vec3d(0.5, 0, ctx.Step.Value * 1e-3)); };
        RunLog.Replay(b, run, Factory(), 200);
        Assert.Equal(final, Bits(b));
    }

    [Fact]
    public void ResetStartsNewRun()
    {
        using var a = NewHost(out var lin);
        var log = new RunLog(a);
        a.Load(Scene());
        Drive(a, lin, 0, 20);
        Assert.NotEmpty(log.Current!.Commands);
        a.Reset();
        Assert.Empty(log.Current!.Commands);
    }

    [Fact]
    public void FileRoundTrip_AndRejectsGarbage()
    {
        using var a = NewHost(out var lin);
        a.Load(Scene());
        Drive(a, lin, 0, 10);
        var path = Path.Combine(Path.GetTempPath(), $"env3d-{Guid.NewGuid():N}.e3snap");
        try
        {
            Snapshot.Save(a, path);
            using var b = NewHost(out _);
            Snapshot.Load(b, path);
            Assert.Equal(Bits(a), Bits(b));
        }
        finally { File.Delete(path); }
        using var c = NewHost(out _);
        Assert.Throws<InvalidDataException>(() => Snapshot.Load(c, new MemoryStream(new byte[16])));
    }
}
