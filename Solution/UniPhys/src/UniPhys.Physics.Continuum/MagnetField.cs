using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>剛体に、触れ合いと引力のほかに働く力。</summary>
public interface IRemoteForces
{
    /// <summary>物体が time だけ動いた後に呼ばれる。今の配置で物体が受ける力と、点 At のまわりのモーメントを返す。物体の番号は RigidSolver のものか、RemoteForces.Outside。</summary>
    IReadOnlyList<(int Body, Vector3D Force, Vector3D At, Vector3D Moment)> Act(double time);

    /// <summary>力の変化を追える、最も長い時間刻み。</summary>
    double LongestStep { get; }
}

/// <summary>磁石か、電気を通す輪。</summary>
/// <param name="Index">RemoteBodies での番号。</param>
/// <param name="Loops">時刻0の、電流の輪。磁石では、側面を回る電流を重ねて表す。</param>
/// <param name="Size">場が大きく変わる距離。</param>
/// <param name="Circuit">輪の抵抗、自己インダクタンス、電源の電圧。磁石では null。</param>
public sealed record MagneticBody(int Index, CurrentLoop[] Loops, double Size, (double Resistance, double Inductance, double Voltage)? Circuit)
{
    /// <summary>導線1本の半径 [m] と抵抗率 [Ω·m]。磁石では 0。</summary>
    public (double Radius, double Resistivity) Wire { get; init; }

    // 区間 [-1, 1] を8点で足し合わせる、ガウス–ルジャンドルの公式。
    private static readonly (double At, double Weight)[] nodes = [.. new[] { (0.1834346424956498, 0.3626837833783620), (0.5255324099163290, 0.3137066458778873), (0.7966664774136267, 0.2223810344533745), (0.9602898564975363, 0.1012285362903763) }.SelectMany(n => new[] { n, (-n.Item1, n.Item2) })];

    /// <summary>軸の向きに一様に磁化した円柱の磁石。</summary>
    /// <param name="remanence">残留磁束密度 [T]。</param>
    public static MagneticBody Magnet(int index, Pose pose, double radius, double length, double remanence) => new(index,
        [.. nodes.Select(n => new CurrentLoop(pose.Transform(new(0, 0, n.At * length / 2)), pose.Rotation.Rotate(Vector3D.UnitZ), radius, remanence / Electromagnetism.Permeability * n.Weight * length / 2))],
        Math.Min(radius, length / 2), null);

    /// <summary>導線を turns 回巻いた輪。導線は、輪の断面をすき間なく埋めるとみなす。</summary>
    /// <param name="thickness">輪の断面の半径。</param>
    /// <param name="resistivity">導線の抵抗率 [Ω·m]。</param>
    /// <param name="voltage">つないだ電池の電圧 [V]。</param>
    public static MagneticBody Coil(int index, Pose pose, double radius, double thickness, double turns, double resistivity, double voltage)
    {
        var loop = new CurrentLoop(pose.Position, pose.Rotation.Rotate(Vector3D.UnitZ), radius, turns);
        return new(index, [loop], radius, (turns * turns * resistivity * 2 * radius / (thickness * thickness), loop.SelfOfWire(thickness), voltage)) { Wire = (thickness / Math.Sqrt(turns), resistivity) };
    }
}

/// <summary>シーンの磁石とコイル。互いの力と、動きで生まれる電流を、準静的極限で求める。</summary>
public sealed class MagnetField : IRemoteForces
{
    /// <summary>力を足す時の、輪1つあたりの点の数。</summary>
    private const int points = 48;

    private readonly MagneticBody[] magnets, coils;
    private readonly RemoteBodies holders;
    private readonly double[] voltage;
    private readonly Circuits circuits;
    private (double[,] Inductance, double[] Flux) links;
    private double[] acceleration;
    /// <summary>物体ごとの、直前にあったかどうか。</summary>
    private readonly bool[] present;

    public MagnetField(IReadOnlyList<MagneticBody> bodies, RemoteBodies holders)
    {
        this.holders = holders;
        (magnets, coils) = ([.. bodies.Where(b => b.Circuit is null)], [.. bodies.Where(b => b.Circuit is not null)]);
        voltage = [.. coils.Select(c => c.Circuit!.Value.Voltage)];
        circuits = new([.. coils.Select(c => c.Circuit!.Value.Resistance)], new double[coils.Length]);
        acceleration = new double[bodies.Count];
        Thickness = coils.Select(c => c.Wire.Radius / c.Size).DefaultIfEmpty(0).Max();
        present = [.. All.Select(b => holders.Present(b.Index))];
        links = Link();
        Induced = new double[coils.Length];
        holders.Add(this);
    }

    /// <summary>コイルの、物体としての番号、電流 [A]、磁場の変化で生まれた電圧 [V]。</summary>
    public IEnumerable<(int Index, double Current, double Voltage)> States => coils.Select((c, i) => (c.Index, circuits.Current[i], Induced[i]));

    /// <summary>磁場の変化でコイルに生まれた電圧。自分の電流の変化による分も含める。</summary>
    private double[] Induced { get; }

    /// <summary>磁石どうしの位置エネルギーと、コイルの電流が持つ磁場のエネルギー [J]。</summary>
    public double Energy => circuits.Energy(links.Inductance) - Between();
    /// <summary>コイルの抵抗で出た熱 [J]。</summary>
    public double Heat => circuits.Heat;
    /// <summary>電池がした仕事 [J]。</summary>
    public double Work => circuits.Work;
    /// <summary>導線の半径 ÷ 電流が染み込む深さ。今までで最も大きかった値。小さければ、電流は断面に一様に流れる。</summary>
    public double Skin { get; private set; }
    /// <summary>導線の半径 ÷ 輪の半径の、最も大きい値。</summary>
    public double Thickness { get; }
    public int Magnets => magnets.Length;
    public int Coils => coils.Length;

    public double LongestStep
    {
        get
        {
            var step = double.PositiveInfinity;
            foreach (var (i, b) in All.Index())
            {
                if (!Moves(b))
                    continue;
                var speed = holders.VelocityAt(b.Index, Center(b)).Length;
                step = Math.Min(step, Math.Min(speed > 0 ? 0.025 * b.Size / speed : double.PositiveInfinity, acceleration[i] > 0 ? 0.05 * Math.Sqrt(b.Size / acceleration[i]) : double.PositiveInfinity));
            }
            return step;
        }
    }

    private IEnumerable<MagneticBody> All => magnets.Concat(coils);

    /// <summary>
    /// 物体が現れたり消えたりした後に呼ぶ。現れた輪の電流は 0 から始まり、消えた輪の電流は一緒に無くなる。
    /// 出入りで磁束が飛んでも、起電力とはみなさない（出入りは現実に無い操作なので、その分は保存則の帳簿で出入りにする）。
    /// </summary>
    public void Refresh()
    {
        var all = All.ToArray();
        if (all.Index().All(b => holders.Present(b.Item.Index) == present[b.Index]))
            return;
        for (var i = 0; i < coils.Length; i++)
            if (holders.Present(coils[i].Index) != present[magnets.Length + i])
                (circuits.Current[i], Induced[i]) = (0, 0);
        for (var i = 0; i < all.Length; i++)
            present[i] = holders.Present(all[i].Index);
        links = default;
        links = Link();
    }

    public IReadOnlyList<(int Body, Vector3D Force, Vector3D At, Vector3D Moment)> Act(double time)
    {
        if (time > 0)
        {
            var now = Link();
            var middle = circuits.Step(links, now, time, [.. voltage.Select((v, i) => holders.Present(coils[i].Index) ? v : 0)]);
            for (var i = 0; i < coils.Length; i++)
                Induced[i] = coils[i].Circuit!.Value.Resistance * middle[i] - voltage[i];
            links = now;
            var fastest = All.Max(b => holders.VelocityAt(b.Index, Center(b)).Length / b.Size);
            foreach (var c in coils)
                if (c.Wire.Resistivity > 0)
                    Skin = Math.Max(Skin, c.Wire.Radius * Math.Sqrt(Electromagnetism.Permeability * fastest / (2 * c.Wire.Resistivity)));
        }
        var bodies = All.ToArray();
        var loops = bodies.Select((b, i) => Now(b).Select(l => i < magnets.Length ? l : l with { Turns = l.Turns * circuits.Current[i - magnets.Length] }).ToArray()).ToArray();
        var center = bodies.Select(Center).ToArray();
        var pairs = (from a in Enumerable.Range(0, bodies.Length) from b in Enumerable.Range(0, a) where (Moves(bodies[a]) || Moves(bodies[b])) && holders.Present(bodies[a].Index) && holders.Present(bodies[b].Index) select (a, b)).ToArray();
        var pushes = new (Vector3D Force, Vector3D Moment)[pairs.Length];
        Parallel.For(0, pairs.Length, k =>
        {
            var (a, b) = pairs[k];
            foreach (var p in loops[a])
            foreach (var q in loops[b])
            {
                if (p.Turns == 0 || q.Turns == 0)
                    continue;
                var (force, torque) = p.Push(q, points);
                pushes[k] = (pushes[k].Force + force, pushes[k].Moment + torque + Vector3D.Cross(p.Center - center[a], force));
            }
        });
        var total = new (Vector3D Force, Vector3D Moment)[bodies.Length];
        foreach (var ((a, b), (force, moment)) in pairs.Zip(pushes))
        {
            total[a] = (total[a].Force + force, total[a].Moment + moment);
            // 相手は逆向きの力を受ける。2つを合わせた角運動量も変わらない。
            total[b] = (total[b].Force - force, total[b].Moment - moment - Vector3D.Cross(center[a] - center[b], force));
        }
        acceleration = [.. bodies.Select((b, i) => (total[i].Force * holders.Lightness(b.Index)).Length)];
        return [.. bodies.Select((b, i) => (b.Index, total[i].Force, center[i], total[i].Moment))];
    }

    /// <summary>磁石とコイルが作る磁束密度 [T]。磁石の中では、磁化を含まない値ではなく、磁束密度そのものになる。</summary>
    public Vector3D[] Field(Vector3D[] at)
    {
        var loops = Loops();
        var found = new Vector3D[at.Length];
        Parallel.For(0, at.Length, i => found[i] = CurrentLoop.Sum(loops, at[i]));
        return found;
    }

    /// <summary>今の位置と電流の、輪の集まり。</summary>
    private CurrentLoop[] Loops() => [.. magnets.Where(m => holders.Present(m.Index)).SelectMany(Now), .. coils.Index().Where(c => holders.Present(c.Item.Index)).SelectMany(c => Now(c.Item).Select(l => l with { Turns = l.Turns * circuits.Current[c.Index] })).Where(l => l.Turns != 0)];

    private bool Moves(MagneticBody body) => holders.Moves(body.Index);

    private Vector3D Center(MagneticBody body) => holders.Placement(body.Index).Transform(body.Loops.Aggregate(Vector3D.Zero, (sum, l) => sum + l.Center) * (1.0 / body.Loops.Length));

    /// <summary>今の位置と向きの、電流の輪。</summary>
    private CurrentLoop[] Now(MagneticBody body)
    {
        var place = holders.Placement(body.Index);
        return Array.ConvertAll(body.Loops, l => l with { Center = place.Transform(l.Center), Normal = place.Rotation.Rotate(l.Normal) });
    }

    /// <summary>今の配置の、コイルのインダクタンスと、磁石がコイルを貫く磁束。</summary>
    private (double[,] Inductance, double[] Flux) Link()
    {
        var n = coils.Length;
        var now = coils.Select(c => Now(c)[0]).ToArray();
        var fixedLoops = magnets.Where(m => holders.Present(m.Index)).SelectMany(Now).ToArray();
        var inductance = new double[n, n];
        var flux = new double[n];
        for (var i = 0; i < n; i++)
        {
            inductance[i, i] = coils[i].Circuit!.Value.Inductance;
            for (var j = 0; j < i; j++)
                // 動かないコイルどうしのつながりは変わらない。
                inductance[i, j] = inductance[j, i] = !holders.Present(coils[i].Index) || !holders.Present(coils[j].Index) ? 0
                    : links.Flux is null || Moves(coils[i]) || Moves(coils[j]) ? now[i].Flux(now[j]) : links.Inductance[i, j];
        }
        Parallel.For(0, n, i => flux[i] = holders.Present(coils[i].Index) ? fixedLoops.Sum(m => now[i].Flux(m)) : 0);
        return (inductance, flux);
    }

    /// <summary>磁石どうしの、一方の電流 × もう一方が作る磁束の和。</summary>
    private double Between()
    {
        var loops = magnets.Where(m => holders.Present(m.Index)).Select(Now).ToArray();
        var total = 0.0;
        for (var a = 0; a < loops.Length; a++)
            for (var b = 0; b < a; b++)
                total += loops[a].Sum(p => loops[b].Sum(q => p.Flux(q)));
        return total;
    }
}
