using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>電子と原子核に分かれた水素の気体が、磁場と一緒に動くシーン。奥行きの向きに一様とみなす。</summary>
/// <remarks>計算では、長さは1辺、速さは流れの速さ（爆発では音の速さ）、密度は始めの密度を1とし、磁場は μ₀ = 1 とする単位で測る。</remarks>
public sealed class PlasmaWorld : IWorld
{
    private const double proton = 1.67262192e-27, boltzmann = 1.380649e-23, ratio = 5.0 / 3;
    /// <summary>これより速いと、光速に近い時の効果を省けない（光速に対する割合）。</summary>
    private const double fastest = 0.1;
    /// <summary>1ステップの長さの上限。画面の動きを滑らかにするための秒と、最も速い動きが格子の幅を進む時間に対する割合。計算の1回の刻みより少し短くして、刻みが半端に分かれないようにする。</summary>
    private const double longest = 1.0 / 120, share = 0.2;

    /// <summary>SI 単位での始めの状態と、計算の単位。</summary>
    private sealed record Setup(string Start, double Size, double Density, double Temperature, double Speed, double Magnetic, double Hot, int Side)
    {
        public static Setup Of(Trait t)
        {
            var (density, temperature) = (t.Real("number") * 1e6 * proton, t.Real("temperature"));
            var start = t.Text("start");
            // 陽子1個につき、陽子と電子の2つの粒子が圧力を作る。
            var speed = start == "blast" ? Math.Sqrt(ratio * 2 * boltzmann * temperature / proton) : t.Real("speed");
            return new(start, t.Real("size"), density, temperature, speed, t.Real("field"), t.Real("hot"), t.Text("grid") switch { "coarse" => 128, "fine" => 512, "finest" => 1024, _ => 256 });
        }

        /// <summary>磁場 1 が表す強さ [T]。</summary>
        public double MagneticUnit => Speed * Math.Sqrt(Electromagnetism.Permeability * Density);
        public double Field => Magnetic / MagneticUnit;
        public double Pressure => 2 * boltzmann * Temperature / (proton * Speed * Speed);
        public FieldGrid Grid => new(Side, Side, 1, 1.0 / Side, Start == "blast" ? (FieldEdge.Open, FieldEdge.Open, FieldEdge.Periodic) : (FieldEdge.Periodic, FieldEdge.Periodic, FieldEdge.Periodic));

        public PlasmaState At(Vector3D p)
        {
            const double turn = 2 * Math.PI;
            if (Start == "vortex")
                return new(1, new(-Math.Sin(turn * p.Y), Math.Sin(turn * p.X), 0), Pressure, Vector3D.Zero);
            if (Start == "blast")
            {
                var r = Math.Sqrt((p.X - 0.5) * (p.X - 0.5) + (p.Y - 0.5) * (p.Y - 0.5));
                var inside = (1 - Math.Tanh((r - 0.1) / 0.005)) / 2;
                return new(1, Vector3D.Zero, Pressure * (1 + (Hot - 1) * inside), Vector3D.Zero);
            }
            // 真ん中の帯が、まわりの2倍の密度で、反対の向きに流れる。境目に、流れの 2% ほどの横の揺れを、大きさの違う波で与えて始める。
            const double thick = 0.01, spread = 0.05;
            var (low, high) = (p.Y - 0.25, p.Y - 0.75);
            var band = (Math.Tanh(low / thick) - Math.Tanh(high / thick)) / 2;
            var near = Math.Exp(-low * low / (spread * spread)) + Math.Exp(-high * high / (spread * spread));
            var wave = Math.Sin(2 * turn * p.X) + 0.5 * Math.Sin(3 * turn * p.X + 1) + 0.3 * Math.Sin(5 * turn * p.X + 2);
            return new(1 + band, new(2 * band - 1, 0.015 * near * wave, 0), Pressure, Vector3D.Zero);
        }

        /// <summary>ベクトルポテンシャルの z 成分。渦では閉じた磁力線、爆発では斜め、すれ違う流れでは流れに沿う、まっすぐな磁力線になる。</summary>
        public double Potential(Vector3D p) => Field * (Start switch
        {
            "vortex" => Math.Cos(4 * Math.PI * p.X) / (4 * Math.PI) + Math.Cos(2 * Math.PI * p.Y) / (2 * Math.PI),
            "blast" => (p.Y - p.X) / Math.Sqrt(2),
            _ => p.Y,
        });
    }

    private readonly SceneObject node;
    private readonly Pose pose;
    private readonly Setup setup;
    private readonly PlasmaSolver solver;
    private readonly (double Mass, Vector3D Momentum, double Energy, double Moving) before;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => Sheets(scene).Any();

    private static IEnumerable<SceneObject> Sheets(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Plasma) is not null);

    /// <exception cref="WorldException">2つ以上あるか、一緒に計算できない物があるか、光速に近い。</exception>
    public PlasmaWorld(Scene scene, Accelerator accelerator)
    {
        var sheets = Sheets(scene).ToArray();
        if (sheets.Length > 1)
            throw new WorldException(new(sheets[1].Id, null, new($"「{sheets[1].Name}」を計算できません。磁場を持つ気体は、1つのシーンに1つだけ置けます", $"\"{sheets[1].Name}\" cannot be computed; a scene can hold only one magnetized gas")));
        string[] others = [TraitKeys.BlackHole, TraitKeys.Stars, TraitKeys.Dynamics, TraitKeys.Universe, TraitKeys.Merger, TraitKeys.NeutronStar, TraitKeys.StarPair, TraitKeys.Jet];
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => others.Any(k => n.Trait(k) is not null)) is { } other)
            throw new WorldException(new(other.Id, null, new($"「{other.Name}」は、磁場を持つ気体と同じシーンでは計算できません", $"\"{other.Name}\" cannot be computed in a scene with a magnetized gas")));
        node = sheets[0];
        pose = scene.WorldPose(node.Id);
        setup = Setup.Of(node.Trait(TraitKeys.Plasma)!);
        // 流れ、音、磁力線を伝わる波のうち、最も速いもの。
        var quick = setup.Speed * Math.Max(1, Math.Max(Math.Sqrt(ratio * setup.Pressure * (setup.Start == "blast" ? setup.Hot : 1)), setup.Field));
        if (quick > fastest * Electromagnetism.LightSpeed)
            throw new WorldException(new(node.Id, null, new($"流れか波の速さが、光速の {quick / Electromagnetism.LightSpeed:P0} になります。光速の 10% までにしてください。磁場を弱くするか、陽子の数を増やすか、温度か流れの速さを下げます", $"A flow or wave would move at {quick / Electromagnetism.LightSpeed:P0} of light speed; keep it below 10% with a weaker field, more protons, a lower temperature or a slower flow")));
        solver = new(accelerator, setup.Grid, setup.At, ratio, p => new(0, 0, setup.Potential(p)));
        var state = solver.Read();
        before = (state.Sum(s => s.Density), Momentum(state), state.Sum(s => Energies(s).Moving + Energies(s).Held + Energies(s).Heat), state.Sum(s => s.Density * s.Velocity.Length));
        TimeStep = Math.Min(longest * scene.TimeScale, share * setup.Size / setup.Side / quick);
    }

    /// <summary>始まる前の姿。</summary>
    public static Surface Still(SceneObject node, Pose pose)
    {
        var s = Setup.Of(node.Trait(TraitKeys.Plasma)!);
        var (n, h) = (s.Side, 1.0 / s.Side);
        var (cells, flux) = (new PlasmaCell[n * n], new float[(n + 1) * (n + 1)]);
        Parallel.For(0, n + 1, j =>
        {
            for (var i = 0; i <= n; i++)
            {
                flux[j * (n + 1) + i] = Shown(s, s.Potential(new(i * h, j * h, 0)));
                if (i == n || j == n)
                    continue;
                var p = new Vector3D((i + 0.5) * h, (j + 0.5) * h, 0);
                var (x, y) = ((s.Potential(p + new Vector3D(0, h / 2, 0)) - s.Potential(p - new Vector3D(0, h / 2, 0))) / h, (s.Potential(p - new Vector3D(h / 2, 0, 0)) - s.Potential(p + new Vector3D(h / 2, 0, 0))) / h);
                cells[j * n + i] = Cell(s, s.At(p) with { Magnetic = new(x, y, 0) });
            }
        });
        return Drawn(new(pose, s.Size, n, cells, flux));
    }

    private static Surface Drawn(PlasmaSheet sheet) => new(new([], [], 0), []) { Plasma = sheet };
    /// <summary>磁束を、始めの磁場が正方形を横切る分を1として表す。</summary>
    private static float Shown(Setup s, double flux) => s.Field > 0 ? (float)(flux / s.Field) : 0;
    private static PlasmaCell Cell(Setup s, PlasmaState at) => new((float)at.Density, (float)(at.Pressure / at.Density / s.Pressure), s.Field > 0 ? (float)(at.Magnetic.Length / s.Field) : 0);

    private static Vector3D Momentum(PlasmaState[] state) => state.Aggregate(Vector3D.Zero, (sum, s) => sum + s.Density * s.Velocity);

    /// <summary>体積あたりの、流れ、磁場、熱のエネルギー。</summary>
    private static (double Moving, double Held, double Heat) Energies(PlasmaState s) =>
        (s.Density * Vector3D.Dot(s.Velocity, s.Velocity) / 2, Vector3D.Dot(s.Magnetic, s.Magnetic) / 2, s.Pressure / (ratio - 1));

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
            solver.Advance(steps * TimeStep * setup.Speed / setup.Size);
        }
        catch (InvalidOperationException)
        {
            Halt = new("計算が不安定になり、続けられません。磁場を弱くするか、温度を上げてください", "The computation became unstable; use a weaker field or a higher temperature");
        }
    }

    public WorldView Look()
    {
        if (seen is { } s && (s.Step == steps || Halt is not null))
            return s.View;
        var (state, flux) = (solver.Read(), solver.Potential());
        var cells = new PlasmaCell[state.Length];
        var (mass, moving, held, heat, speed, hot, strong) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        for (var i = 0; i < cells.Length; i++)
        {
            var at = state[i];
            var e = Energies(at);
            (mass, moving, held, heat) = (mass + at.Density, moving + e.Moving, held + e.Held, heat + e.Heat);
            (speed, hot, strong) = (Math.Max(speed, 2 * e.Moving / at.Density), Math.Max(hot, at.Pressure / at.Density), Math.Max(strong, 2 * e.Held));
            cells[i] = Cell(setup, at);
        }
        // 奥行きは1辺と同じ長さとして、全体の量を数える。
        var joule = setup.Density * setup.Speed * setup.Speed * Math.Pow(setup.Size, 3) / cells.Length;
        var warm = setup.Temperature / setup.Pressure;
        var closed = setup.Start != "blast";
        var view = new WorldView(ImmutableDictionary<Guid, Pose>.Empty,
            ImmutableDictionary<Guid, BodyReport>.Empty.Add(node.Id, new(Vector3D.Zero, Vector3D.Zero, setup.Density * Math.Pow(setup.Size, 3) * mass / cells.Length, moving * joule, 0) { Plasma = (Math.Sqrt(speed) * setup.Speed, hot * warm, Math.Sqrt(strong) * setup.MagneticUnit) }),
            // 爆発では気体が端から出ていくので、合計は保存しない。
            new(moving * joule, 0, closed ? mass / before.Mass - 1 : double.NaN, closed ? (Momentum(state) - before.Momentum).Length / before.Moving : double.NaN, double.NaN, closed ? (moving + held + heat) / before.Energy - 1 : double.NaN, cells.Length, PotentialEnergy: held * joule, Heat: heat * joule)
            {
                Temperature = heat * (ratio - 1) / mass * warm, HighestTemperature = hot * warm,
            })
        {
            Surfaces = ImmutableDictionary<Guid, Surface>.Empty.Add(node.Id, Drawn(new(pose, setup.Size, setup.Side, cells, Array.ConvertAll(flux, a => Shown(setup, a))))),
            Approximations = [.. Approximations()],
        };
        seen = (steps, view);
        return view;
    }

    private IEnumerable<Approximation> Approximations()
    {
        // 電子が 90° 曲げられるまでに飛ぶ距離。遠くの粒子との小さな曲がりの積み重ね（クーロン対数 20）を含む。
        var close = 2.30708e-28 / (3 * boltzmann * setup.Temperature);
        var free = 1 / (setup.Density / proton * Math.PI * close * close * 8 * 20);
        yield return new(new("磁場を持つ気体", "Magnetized gas"), new("粒子の集まりを、なめらかな流体とみなす（理想 MHD）。電気抵抗、粘り、熱の伝わりを省く", "Particles are treated as a smooth fluid (ideal MHD) without resistance, viscosity or heat conduction"), new("始めの温度と密度で、粒子がぶつかるまでに飛ぶ距離 ÷ 1辺", "Distance between collisions in the initial gas ÷ side length"), free / setup.Size, 0.1)
        {
            Advice = new("気体が薄すぎて、粒子がほとんどぶつからずに通り抜けます。1辺を長くするか、陽子の数を増やすか、温度を下げてください", "The gas is so thin that particles rarely collide; use a longer side, more protons or a lower temperature"),
        };
        yield return new(new("奥行きの向き", "Depth"), new("一様とみなす", "Uniform"), new("奥行きの向きに崩れる動きは現れない。全体の量は、奥行きを1辺と同じ長さとして数える", "Breakup along the depth cannot appear; totals assume a depth equal to the side"));
        yield return new(new("磁力線のつなぎ替わり", "Reconnection of field lines"), new("格子の幅より細かい所で起こるとみなす", "Happens below the grid spacing"), new("起こる場所は分かるが、進む速さは格子の細かさで変わる", "Its place is right, but its pace depends on the grid"));
        yield return new(new("端", "Edges"), setup.Start == "blast" ? new("気体は、そのまま外へ出ていく", "Gas leaves freely") : new("左右の端と上下の端は、それぞれつながっている", "Opposite edges are joined"), new("外側の様子は計算しない", "Nothing outside is computed"));
        yield return new(new("重力と、光を出して冷える効果", "Gravity and radiative cooling"), new("省く", "Neglected"), new("短い時間の動きだけを見る", "Only short times are followed"));
    }
}
