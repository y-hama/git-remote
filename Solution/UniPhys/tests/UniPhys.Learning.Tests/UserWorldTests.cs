using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

public sealed class UserWorldTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static Scene Quadruped()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "m2-quadruped.uniphys.json"), out _);
    }

    private const string Code = """
        static void Setup(Setup s)
        {
            s.Angle("FrontLeftHip", reach: 0.3f, most: 45);
            s.Vary("Torso", joint: 0.05f);
        }
        static void Image(Pixels p, ref Features f)
        {
            var sum = 0f;
            for (var y = 0; y < p.Height; y++)
                for (var x = 0; x < p.Width; x++)
                    sum += p.Depth(x, y) > 0 ? 1 : 0;
            f.Add(sum / (p.Width * p.Height));
        }
        static void Observe(Unit u, ref Observation o)
        {
            o.Add(u.Joint("FrontLeftHip").Angle);
            o.Add(u.Camera("HeadCamera", 0));
            o.Add(u.Body("Torso").Down);
        }
        static float Reward(Unit u) => u.Body("Torso").Position.Z;
        static bool Done(Unit u) => u.Time > 0.03f;
        """;

    private UserWorld World(string code, int worlds) => new(Accelerator, Quadruped(), code, new(worlds, ImageSize: 8), _ => null, _ => null, worlds);

    [Fact]
    public void 書いたコードの観測と報酬と打ち切りが働く()
    {
        using var world = World(Code, 2);
        Assert.Equal(5, world.Observations);
        var (seen, features) = world.Look();
        Assert.InRange(features.SelectMany(f => f).Max(), 0.01f, 1f);
        Assert.Equal(-1f, seen[4], 3);
        using var actions = Accelerator.Allocate1D(new float[2]);
        using var rewards = Accelerator.Allocate1D<float>(2);
        using var ends = Accelerator.Allocate1D<int>(2);
        world.Act(actions.View, rewards.View, ends.View);
        Assert.True(rewards.GetAsArray1D()[0] > 0.1f);
        Assert.Equal(0, ends.GetAsArray1D()[0]);
        world.Act(actions.View, rewards.View, ends.View);
        Assert.Equal((int)WorldEnd.Ended, ends.GetAsArray1D()[0]);
    }

    [Fact]
    public void 書いたコードの世界で学習を1回進められる()
    {
        using var world = World(Code, 8);
        using var trainer = new PpoTrainer(Accelerator, world, new(Steps: 8) { Policy = [16], Critic = [16] });
        trainer.Learn();
        Assert.True(double.IsFinite(trainer.Read().Reward));
    }

    [Fact]
    public void 学習の流れの順の書き方で_同じように働く()
    {
        using var world = World("""
            static void Actions(ActionSpace actions) => actions.Angle("FrontLeftHip", range: 0.3f, maxTorque: 45);
            static void Reset(TrialStart start) => start.Randomize("Torso", jointAngle: 0.05f);
            static void See(Pixels image, ref Features features) => features.Add(image.Find(1, 0.5f, 0).Found ? 1 : 0);
            static void Observe(Unit unit, ref Observation observation)
            {
                observation.Add(unit.Camera("HeadCamera", 0));
                observation.AddLastActions(unit);
                observation.Add(unit.Body("Torso").Forward);
            }
            static float Reward(Unit unit) => unit.Body("Torso").Position.Z - 0.01f * (unit.ActionEffort + unit.ActionJerk);
            """, 2);
        Assert.Equal(5, world.Observations);
        Assert.Equal(["Robot.FrontLeftHip"], world.ActionJoints.Select(n => n.Contains('.') ? n : "Robot." + n));
        using var actions = Accelerator.Allocate1D(new float[2]);
        using var rewards = Accelerator.Allocate1D<float>(2);
        using var ends = Accelerator.Allocate1D<int>(2);
        world.Act(actions.View, rewards.View, ends.View);
        Assert.True(rewards.GetAsArray1D()[0] > 0.1f);
        Assert.Equal(0, ends.GetAsArray1D()[0]);
    }

    [Theory]
    [InlineData("s.Angle(\"FrontLeftHip\"", "s.Angle(\"無い関節\"", "無い関節")]
    [InlineData("u.Body(\"Torso\").Position.Z", "u.Body(\"無い物\").Position.Z", "行: ユニットに「無い物」")]
    [InlineData("=> u.Body(\"Torso\").Position.Z", "=> nothing", "行:")]
    public void 間違いは理由を示して断る(string from, string to, string expected)
    {
        var error = Assert.Throws<UserCodeException>(() => World(Code.Replace(from, to), 1));
        Assert.Contains(expected, error.Message);
    }
}
