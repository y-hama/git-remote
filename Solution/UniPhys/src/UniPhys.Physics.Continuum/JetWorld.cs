using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>止まったガスの中へ、光速に近いガスの噴流を吹き込むシーン。軸のまわりに一様とみなす。</summary>
/// <remarks>長さは吹き出し口の半径、速さは光速、密度はまわりのガスの密度を1とする。</remarks>
public sealed class JetWorld : IWorld
{
    private const double light = Electromagnetism.LightSpeed;
    /// <summary>比熱比。ガスの中の陽子が、光速よりずっと遅く飛び交う間は 5/3。</summary>
    private const double ratio = 5.0 / 3;
    /// <summary>電波の強さが周波数の −0.6 乗に比例するとした時の、圧力と、ドップラー因子にかかる指数。</summary>
    private const double index = 0.6;
    /// <summary>1ステップの長さの上限 [秒]。画面の動きを滑らかにするため。もう1つの上限は、光が吹き出し口の半径を進む時間の割合。</summary>
    private const double longest = 1.0 / 240, share = 0.05;

    private readonly SceneObject node;
    private readonly Pose pose;
    private readonly RelativisticSolver solver;
    private readonly FieldGrid grid;
    private readonly double unit, full;
    private readonly bool both;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => Jets(scene).Any();

    private static IEnumerable<SceneObject> Jets(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Jet) is not null);

    /// <exception cref="WorldException">噴流が2つ以上あるか、一緒に計算できない物がある。</exception>
    public JetWorld(Scene scene, Accelerator accelerator)
    {
        var jets = Jets(scene).ToArray();
        if (jets.Length > 1)
            throw new WorldException(new(jets[1].Id, null, new($"「{jets[1].Name}」を計算できません。宇宙ジェットは、1つのシーンに1つだけ置けます", $"\"{jets[1].Name}\" cannot be computed; a scene can hold only one jet")));
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => n.Trait(TraitKeys.BlackHole) is not null || n.Trait(TraitKeys.Stars) is not null || n.Trait(TraitKeys.Dynamics) is not null) is { } other)
            throw new WorldException(new(other.Id, null, new($"「{other.Name}」は、宇宙ジェットと同じシーンでは計算できません", $"\"{other.Name}\" cannot be computed in a scene with a jet")));
        node = jets[0];
        pose = scene.WorldPose(node.Id);
        var trait = node.Trait(TraitKeys.Jet)!;
        (unit, both) = (trait.Real("radius"), trait.Text("sides") == "both");
        var (speed, density, pressure) = (Speed(trait), trait.Real("light"), Pressure(trait));
        full = Full(trait);
        grid = Grid(trait);
        solver = new(accelerator, grid, new(ratio), p => p.X < 1 && p.Y < 2 * grid.Spacing ? new(density, new(0, speed, 0), pressure) : new(1, Vector3D.Zero, pressure), nozzle: new((int)Math.Round(1 / grid.Spacing), 2));
        TimeStep = Math.Min(longest * scene.TimeScale, share * unit / light);
    }

    private static double Speed(Trait trait) => Math.Sqrt(1 - 1 / (trait.Real("gamma") * trait.Real("gamma")));

    private static double Pressure(Trait trait)
    {
        var sound = Math.Pow(Speed(trait) / trait.Real("mach"), 2);
        return trait.Real("light") * sound / (ratio * (1 - sound / (ratio - 1)));
    }

    /// <summary>先端が進む速さの見積もり。先端の両側で、運動量がつり合うとする。</summary>
    private static double Head(Trait trait)
    {
        double Heavy(double density) => density + ratio / (ratio - 1) * Pressure(trait);
        var balance = Math.Sqrt(Heavy(trait.Real("light")) / Heavy(1)) * trait.Real("gamma");
        return Speed(trait) * balance / (1 + balance);
    }

    /// <summary>先端で止められたガスの圧力の見積もり。電波の強さの基準にする。</summary>
    private static double Full(Trait trait)
    {
        var head = Head(trait);
        return head * head / (1 - head * head) + Pressure(trait);
    }

    private static FieldGrid Grid(Trait trait)
    {
        var cells = trait.Text("grid") switch { "coarse" => 4, "fine" => 16, _ => 8 };
        var length = trait.Real("length");
        return new((int)(Math.Max(8, 0.3 * length) * cells), (int)(length * cells), 1, 1.0 / cells, (FieldEdge.Open, FieldEdge.Open, FieldEdge.Open));
    }

    /// <summary>気体と一緒に動く人が見た、電波の強さ。磁場と熱い電子のエネルギーは、圧力に比例するとみなす。</summary>
    private static double Glow(double pressure, double share, double full) => share * Math.Pow(pressure / full, 1 + (1 + index) / 2);

    /// <summary>始まる前の姿。吹き出し口だけが光る。</summary>
    public static Surface Still(SceneObject node, Pose pose)
    {
        var trait = node.Trait(TraitKeys.Jet)!;
        var grid = Grid(trait);
        var cells = new JetCell[grid.X * 2];
        for (var i = 0; i < cells.Length; i++)
            if ((i % grid.X + 0.5) * grid.Spacing < 1)
                cells[i] = new((float)Glow(Pressure(trait), 1, Full(trait)), 0, (float)(Speed(trait) * trait.Real("gamma")));
        return Drawn(new(pose, trait.Real("radius"), trait.Text("sides") == "both", grid.X, 2, grid.Spacing, cells));
    }

    private static Surface Drawn(JetFlow flow) => new(new([], [], 0), []) { Jet = flow };

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose() => solver.Dispose();

    public void Step()
    {
        if (Halt is not null)
            return;
        steps++;
        try
        {
            solver.Advance(steps * TimeStep * light / unit);
        }
        catch (InvalidOperationException)
        {
            Halt = new("計算が不安定になり、続けられません。ローレンツ因子を小さくするか、噴流の密度を大きくしてください", "The computation became unstable; use a smaller Lorentz factor or a denser jet");
        }
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var (state, shares) = (solver.Read(), solver.Shares());
        var cells = new JetCell[state.Length];
        var (reach, fastest) = (0, 0.0);
        for (var i = 0; i < cells.Length; i++)
        {
            var (at, g) = (state[i], state[i].Gamma);
            cells[i] = new((float)Glow(at.Pressure, shares[i], full), (float)(g * at.Velocity.X), (float)(g * at.Velocity.Y));
            fastest = Math.Max(fastest, g);
            if (shares[i] > 0.5)
                reach = i / grid.X + 1;
        }
        var view = new WorldView(ImmutableDictionary<Guid, Pose>.Empty,
            ImmutableDictionary<Guid, BodyReport>.Empty.Add(node.Id, new(Vector3D.Zero, Vector3D.Zero, 0, 0, 0) { Jet = new(reach * grid.Spacing * unit, fastest) }),
            new(0, 0, 0, 0, 0, 0, 0))
        {
            Surfaces = ImmutableDictionary<Guid, Surface>.Empty.Add(node.Id, Drawn(new(pose, unit, both, grid.X, grid.Y, grid.Spacing, cells))),
            Approximations = [.. Approximations()],
        };
        seen = (steps, view);
        return view;
    }

    private IEnumerable<Approximation> Approximations()
    {
        yield return new(new("噴流", "Jet"), new("特殊相対論の流体の式を、軸のまわりに一様として解く", "Special relativistic fluid equations, uniform around the axis"), new("曲がったりねじれたりする動きは現れない。磁場が流れを変える効果と、電波を出して冷える効果も省く", "Bending and kinks cannot appear; magnetic forces and radiative cooling are neglected"));
        yield return new(new("噴流が出す電波", "Radio waves from the jet"), new("シンクロトロン放射。磁場と熱い電子のエネルギーは、ガスの圧力に比例するとみなす。電波は透き通り、強さは周波数の −0.6 乗に比例する", "Synchrotron waves; the energies of the magnetic field and hot electrons follow the pressure, and the gas is transparent with a spectrum of ν^−0.6"), new("色は、電波の強さを表す。目に見える色ではない", "Colors show radio strength, not visible light"));
        yield return new(new("光が届くまでの動き", "Motion while light travels"), new("省く。今の流れを、すべての場所で同時に見たように描く", "Neglected; the whole flow is drawn at one moment"), new("こちらへ向かう側の長さは本当は長く、遠ざかる側は短く見える。明るさの違い（ビーミング）は含む", "In reality the approaching side looks longer and the receding one shorter; the difference in brightness is included"));
    }
}
