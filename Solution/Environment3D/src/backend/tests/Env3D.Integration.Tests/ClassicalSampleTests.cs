using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;

namespace Env3D.Integration.Tests;

/// <summary>重いので、他のテスト (通信の待ち時間があるもの) と並べて走らせない。</summary>
[CollectionDefinition(nameof(ClassicalSampleTests), DisableParallelization = true)]
public sealed class ClassicalSampleCollection;

/// <summary>S06 のサンプルシーン (scripts/gen-samples.py で作る) が読めて、物理として正しく動く。</summary>
[Collection(nameof(ClassicalSampleTests))]
public sealed class ClassicalSampleTests
{
    private static (SimulationHost Host, BodiesState B, SceneDocument Scene) Open(string name)
    {
        var scene = SceneSerializer.Load(Path.Combine(SceneFileTests.SamplesDir(), name + ".e3scene"));
        var host = new SimulationHost([new BodiesModule()]);
        host.Load(scene);
        Assert.NotEqual(SimStatus.Faulted, host.Status);
        return (host, (BodiesState)host.State!.Modules[BodiesModule.ModuleIdValue], scene);
    }

    private static int Index(BodiesState b, SceneDocument s, string name) =>
        Array.IndexOf(b.Ids, s.Entities.Single(e => e.Name == name).Id);

    /// <summary>太陽系: 天文単位で G = 4π² なので、地球は 1 年 (= 1 秒) で元の位置の近くに戻る。</summary>
    [Fact]
    public void SolarSystem_EarthOrbitsInOneYear()
    {
        var (h, b, s) = Open("太陽系");
        using var _ = h;
        Assert.Equal(4 * Math.PI * Math.PI, s.Settings.Constants.G, 6);
        int earth = Index(b, s, "地球");
        var x0 = b.Position[earth];
        h.StepFrames(1000);   // 1 年
        Assert.True((b.Position[earth] - x0).Length < 0.02, $"1 年後の地球の位置のずれ {(b.Position[earth] - x0).Length:G3} AU");
        Assert.True(b.Conservative.All(c => c), "惑星が保存系で積分されていない");
    }

    /// <summary>8 の字解: 1 周期 (6.3259) で元の配置に戻る。</summary>
    [Fact]
    public void FigureEight_ReturnsAfterOnePeriod()
    {
        var (h, b, _) = Open("8 の字解 (3 体問題)");
        using var _h = h;
        var x0 = b.Position.ToArray();
        h.StepFrames(6326);
        for (int i = 0; i < 3; i++)
            Assert.True((b.Position[i] - x0[i]).Length < 1e-3, $"星 {i + 1} のずれ {(b.Position[i] - x0[i]).Length:G3}");
    }

    /// <summary>テニスラケットの定理: 中間の軸まわりの回転は裏返る (角速度の y 成分の符号が変わる)。</summary>
    [Fact]
    public void TennisRacket_Flips()
    {
        var (h, b, _) = Open("テニスラケットの定理");
        using var _h = h;
        bool flipped = false;
        for (int k = 0; k < 40 && !flipped; k++)
        {
            h.StepFrames(100);
            var wl = b.Rotation[0].Conjugate.Rotate(b.AngularVelocity[0]);
            var axis = b.Frame[0].Rotate(new Vec3d(0, 1, 0));   // 局所の +y (箱の中間の軸) の主軸系での向き
            flipped = Vec3d.Dot(wl, axis) < 0;
        }
        Assert.True(flipped, "4 秒以内に裏返らない");
    }

    /// <summary>コマ: 倒れずに回り続ける間、軸が鉛直のまわりを回る (歳差運動)。床を突き抜けない。</summary>
    [Fact]
    public void Top_PrecessesWithoutFalling()
    {
        var (h, b, _) = Open("コマ");
        using var _h = h;
        Vec3d Axis() => (b.Rotation[0] * b.Frame[0].Conjugate).Normalized().Rotate(new Vec3d(0, 1, 0));
        var a0 = Axis();
        h.StepFrames(1500);
        var a1 = Axis();
        Assert.True(a1.Y > Math.Cos(Math.PI / 3), $"倒れた (軸の y 成分 {a1.Y:F3})");
        double az0 = Math.Atan2(a0.Z, a0.X), az1 = Math.Atan2(a1.Z, a1.X);
        Assert.True(Math.Abs(Math.IEEERemainder(az1 - az0, 2 * Math.PI)) > 0.1, "軸の向きが回らない");
        Assert.True(b.Position[0].Y > 0.05, $"床を突き抜けた ({b.Position[0].Y:F3})");
    }

    /// <summary>積み木 1,000 個: 読めて、崩れて床の上に積もる (爆発・沈み込みがない)。</summary>
    [Fact]
    public void Blocks_Settle()
    {
        var (h, b, _) = Open("積み木 1000 個");
        using var _h = h;
        Assert.Equal(1000, b.Count);
        h.StepFrames(60);   // 1 秒: 下の段が床に着き、上の段が落ちてくる
        for (int i = 0; i < b.Count; i++)
        {
            Assert.True(b.Position[i].Y > 0 && b.Position[i].Y < 6, $"{b.Ids[i]}: {b.Position[i]}");
            Assert.True(b.Velocity[i].Length < 20, $"{b.Ids[i]} が飛んだ: {b.Velocity[i]}");
        }
    }

    /// <summary>銀河の衝突: 10 万体の粒子群が読めて、1 ステップ進む。</summary>
    [Fact]
    public void Galaxies_LoadWithOneHundredThousandBodies()
    {
        var (h, b, _) = Open("銀河の衝突");
        using var _h = h;
        Assert.Equal(100000, b.Clouds.Count);
        var x0 = b.Clouds.X[0];
        h.StepFrames(1);
        Assert.NotEqual(x0, b.Clouds.X[0]);
        Assert.Equal(2, b.Clouds.Items.Length);
    }
}
