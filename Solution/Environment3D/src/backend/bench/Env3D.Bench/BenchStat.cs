using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Physics.Statistical;
using Env3D.Simulation.Control;

/// <summary>統計力学の計測 (S08-T08)。</summary>
internal static class BenchStat
{
    /// <summary>
    /// 熱浴付きの気体 (アルゴン n 個、600 K、300 K の熱浴、一辺 10 cm の鏡面の箱) の 1 フレームの時間 (秒、5 フレームの中央値。最初の 2 フレームは準備)。
    /// サンプル「箱の中の気体」と同じ設定。
    /// </summary>
    public static double GasFrame(Env3D.Compute.ComputeDevice dev, int n)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = 1e-6;
        var gas = new EntityDocument { Id = new EntityId(1), Name = "アルゴン" };
        gas.SetComponent(ParticleSetComponent.Name, new ParticleSetComponent
        {
            Species = "custom", Mass = 6.6335209e-26, ChargeNumber = 0, Count = n, Distribution = "box", Scale = 0.05, Velocities = "thermal", Temperature = 600, Interacting = false,
        });
        s.Entities.Add(gas);
        var bath = new EntityDocument { Id = new EntityId(2), Name = "熱浴" };
        bath.SetComponent(HeatBathComponent.Name, new HeatBathComponent { Temperature = 300, Friction = 2000 });
        s.Entities.Add(bath);
        var box = new EntityDocument { Id = new EntityId(3), Name = "容器" };
        box.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.05, 0.05, 0.05) });
        box.SetComponent(ContainerComponent.Name, new ContainerComponent { Walls = "specular" });
        s.Entities.Add(box);
        using var host = new SimulationHost([new ElectromagnetismModule(), new StatisticalModule()], dev);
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
