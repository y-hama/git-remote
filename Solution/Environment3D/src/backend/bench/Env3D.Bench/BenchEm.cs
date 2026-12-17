using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Fields;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Control;

/// <summary>荷電粒子の計測 (S07-T07、V07-9)。</summary>
internal static class BenchEm
{
    /// <summary>
    /// 中性のプラズマ (電子と陽子 n/2 個ずつ、半径 1 mm の正規分布、300 K) を磁場 0.1 T の中で進め、
    /// 1 フレーム (木の構築 + 場の計算 + 押し出し) の時間 (秒、5 フレームの中央値。最初の 2 フレームは準備) を返す。
    /// </summary>
    public static double PlasmaFrame(Env3D.Compute.ComputeDevice dev, int n)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = 1e-12;
        var f = new EntityDocument { Id = new EntityId(1), Name = "磁場" };
        f.SetComponent(ElectromagneticFieldComponent.Name, new ElectromagneticFieldComponent { B = new Vec3d(0, 0, 0.1) });
        s.Entities.Add(f);
        foreach (var (id, sp) in new[] { (2, "electron"), (3, "proton") })
        {
            var e = new EntityDocument { Id = new EntityId(id), Name = sp };
            e.SetComponent(ParticleSetComponent.Name, new ParticleSetComponent
            {
                Species = sp, Count = n / 2, Distribution = "gaussian", Scale = 1e-3, Velocities = "thermal", Temperature = 300, Seed = id, Softening = 1e-6,
            });
            s.Entities.Add(e);
        }
        using var host = new SimulationHost([new ElectromagnetismModule()], dev);
        host.Load(s);
        host.StepFrames(2);
        var t = new List<double>();
        for (int k = 0; k < 5; k++)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            host.StepFrames(1);
            t.Add(sw.Elapsed.TotalSeconds);
        }
        t.Sort();
        return t[2];
    }
}
