using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>重ねる基準の線の種類。画面に示し、「現実と合うか」と「解き方が合うか」を取り違えないようにする。</summary>
public enum CheckBasis
{
    /// <summary>法則から厳密に決まる値。</summary>
    Exact,
    /// <summary>仮定や実験式を含む理論の値。</summary>
    Theory,
    /// <summary>実験で測った値。</summary>
    Measured,
    /// <summary>超えてはいけない上限。</summary>
    Bound,
}

/// <summary>
/// 答えのわかる量の確かめ1つ。どのシーンでも、物（かグループ）の量を計算し、基準の線と重ねる。
/// </summary>
/// <param name="Target">量を測る物かグループ。グループは、中の物を合わせる。</param>
/// <param name="Quantity"><see cref="Checks.Quantities"/> の名前。</param>
/// <param name="Formula"><see cref="Checks.Formulas"/> の名前。空なら、基準は Value そのもの。</param>
/// <param name="Value">基準の値か、式の係数。単位は SI。</param>
/// <param name="Window">平均する時間 [s]。0 なら、その時刻の値。</param>
/// <param name="From">この時刻より前は、比べない（初めの過渡を除く）[s]。</param>
public sealed record Check(string Name, Guid Target, string Quantity, string Formula, double Value, CheckBasis Basis, string Source, double Window = 0, double From = 0);

/// <summary>ある時刻の、確かめ1つの計算の値と基準の値。まだ求められなければ null。</summary>
public readonly record struct CheckPoint(double? Computed, double? Expected)
{
    /// <summary>基準からのずれの割合。基準が 0 の時は null。</summary>
    public double? Error => Computed is { } c && Expected is { } e && e != 0 ? (c - e) / Math.Abs(e) : null;
}

public static class Checks
{
    public const int Most = 16;

    public static readonly ImmutableArray<(string Key, string Ja, string En, string Unit)> Quantities =
    [
        ("height", "中心の高さ", "Center height", "m"),
        ("fallSpeed", "落ちる速さ", "Falling speed", "m/s"),
        ("sideSpeed", "横の速さの大きさ", "Sideways speed", "m/s"),
        ("spin", "回る速さ", "Angular speed", "rad/s"),
        ("turnRate", "1秒に回る数", "Turns per second", "Hz"),
        ("slant", "落ちる向き（鉛直から）", "Fall direction from vertical", "°"),
        ("groundForce", "固定した物が支える力", "Support force from fixed bodies", "N"),
        ("grip", "摩擦の力 ÷ 支える力", "Friction / support", ""),
        ("slip", "触れた点が滑る速さ", "Slip speed at contacts", "m/s"),
    ];

    public static readonly ImmutableArray<(string Key, string Ja, string En)> Formulas =
    [
        ("", "値を指定", "Given value"),
        ("freeFallHeight", "真空の自由落下の高さ z0 + v0 t − g t²/2", "Vacuum free fall height"),
        ("freeFallSpeed", "真空の自由落下の速さ g t − v0", "Vacuum free fall speed"),
        ("terminalSpeed", "つり合いの速さ √(2(m−ρV)g / ρACd)（値は Cd、球）", "Terminal speed (value = Cd, sphere)"),
        ("weight", "重さから浮力を引いた値 (m − ρV) g", "Weight minus buoyancy (m − ρV) g"),
        ("floatHeight", "浮き沈みのつり合いの高さ（アルキメデス）", "Archimedes equilibrium height"),
    ];

    public static ValidationError? Validate(Scene scene, Check check) =>
        !scene.Nodes.ContainsKey(check.Target) ? Invalid("確かめる物がありません", "The checked object does not exist")
        : !Quantities.Any(q => q.Key == check.Quantity) || !Formulas.Any(f => f.Key == check.Formula) ? Invalid("確かめの量か式が正しくありません", "Unknown quantity or formula")
        : !double.IsFinite(check.Value) || !(check.Window >= 0 && check.Window < 1e6) || !(check.From >= 0 && check.From < 1e9) ? Invalid("確かめの値が正しくありません", "The check values are invalid")
        : check.Name.Length is 0 or > 100 || check.Source.Length > 300 ? Invalid("確かめの名前か出どころの長さが正しくありません", "The name or source length is invalid")
        : null;

    private static ValidationError Invalid(string ja, string en) => new(null, "check", new(ja, en));

    /// <summary>グループは中の物すべて。物はそれ自身。</summary>
    internal static IEnumerable<SceneObject> Members(Scene scene, Guid target) => scene.Nodes.GetValueOrDefault(target) switch
    {
        SceneObject o => [o],
        { } group => scene.InTreeOrder().OfType<SceneObject>().Where(o => Inside(scene, o, group.Id)),
        _ => [],
    };

    private static bool Inside(Scene scene, SceneNode node, Guid group)
    {
        for (var at = node.Parent; at is { } id; at = scene.Nodes[id].Parent)
            if (id == group)
                return true;
        return false;
    }
}

/// <summary>確かめの値を、計算の進みに合わせて求める。</summary>
public sealed class CheckRunner
{
    private readonly Scene scene;
    private readonly ImmutableArray<Check> checks;
    /// <summary>確かめごとの、時刻と積み上げた値。平均する時間の分だけ持つ。</summary>
    private readonly List<(double Time, double A, double B)>[] kept;
    private readonly (double Sum, double Last, double Value)[] integrals;
    private readonly double?[] floats;
    private readonly CheckPoint[] points;

    /// <param name="scene">時刻0のシーン。</param>
    public CheckRunner(Scene scene)
    {
        (this.scene, checks) = (scene, scene.Checks);
        kept = [.. checks.Select(_ => new List<(double, double, double)>())];
        integrals = new (double, double, double)[checks.Length];
        floats = [.. checks.Select(c => c.Formula == "floatHeight" ? Archimedes.Height(scene, c.Target) : null)];
        points = new CheckPoint[checks.Length];
    }

    public IReadOnlyList<CheckPoint> Points => points;

    /// <summary>time の時の状態を加える。時刻の順に呼ぶ。</summary>
    public void Add(double time, WorldView view)
    {
        for (var i = 0; i < checks.Length; i++)
        {
            var check = checks[i];
            var computed = Measure(i, check, time, view);
            points[i] = new(computed, time >= check.From ? Expect(i, check, time, view) : null);
        }
    }

    private double? Measure(int i, Check check, double time, WorldView view)
    {
        if (!scene.Nodes.ContainsKey(check.Target))
            return null;
        var members = Checks.Members(scene, check.Target).Where(m => view.Bodies.ContainsKey(m.Id)).ToList();
        var pose = view.Poses.TryGetValue(check.Target, out var p) ? p : scene.WorldPose(check.Target);
        var body = view.Bodies.GetValueOrDefault(check.Target) ?? (members.Count > 0 ? view.Bodies[members[0].Id] : null);
        var list = kept[i];
        double A = 0, B = 0;
        switch (check.Quantity)
        {
            case "height" when check.Window <= 0:
                return pose.Position.Z;
            // 平均する時間があれば、高さを時間で積み上げて、その間の平均を出す（揺れ続ける物の、つり合いの位置を見る）。
            case "height":
                var (area, at, height) = integrals[i];
                if (list.Count > 0)
                    area += (pose.Position.Z + height) / 2 * (time - at);
                integrals[i] = (area, time, pose.Position.Z);
                A = area;
                break;
            case "fallSpeed":
                (A, B) = (pose.Position.Z, 0);
                break;
            case "slant":
                (A, B) = (pose.Position.X, pose.Position.Z);
                break;
            case "sideSpeed" or "spin" or "turnRate":
                if (body is null)
                    return null;
                var now = check.Quantity == "sideSpeed" ? Math.Sqrt(body.Velocity.X * body.Velocity.X + body.Velocity.Y * body.Velocity.Y) : body.AngularVelocity.Length;
                var (sum, last, value) = integrals[i];
                if (list.Count > 0)
                    sum += (now + value) / 2 * (time - last);
                integrals[i] = (sum, time, now);
                A = sum;
                break;
            case "groundForce" or "grip" or "slip":
                // 関節など、力を受ける形の無い物は除く。
                members.RemoveAll(m => view.Bodies[m.Id].Ground is null);
                if (members.Count == 0)
                    return null;
                foreach (var m in members)
                {
                    var g = view.Bodies[m.Id].Ground!.Value;
                    A += g.Normal;
                    B += check.Quantity == "grip" ? g.Friction : g.Slip;
                }
                break;
        }
        list.Add((time, A, B));
        // 平均する時間の始まりより前は、1つだけ残す。
        var drop = 0;
        while (drop + 2 < list.Count && list[drop + 1].Time <= time - check.Window)
            drop++;
        list.RemoveRange(0, drop);
        if (list.Count < 2)
            return null;
        var (t0, a0, b0) = list[0];
        var span = time - t0;
        // 平均する時間に満たない間は、値を出さない。
        if (span <= 0 || span < check.Window * 0.999)
            return null;
        double? result = check.Quantity switch
        {
            "fallSpeed" => (a0 - A) / span,
            "slant" => Math.Atan2(Math.Abs(A - a0), b0 - B) * 180 / Math.PI,
            "height" or "sideSpeed" or "spin" => (A - a0) / span,
            "turnRate" => (A - a0) / span / (2 * Math.PI),
            "groundForce" => (A - a0) / span,
            "grip" or "slip" => A - a0 > 1e-12 ? (B - b0) / (A - a0) : null,
            _ => null,
        };
        return result;
    }

    private static double AirDensity(Scene scene) => scene.Medium.Pressure / (287.05287 * scene.Medium.Temperature);

    private double? Expect(int i, Check check, double time, WorldView view)
    {
        if (check.Formula.Length == 0)
            return check.Value;
        var g = scene.Gravity.Length;
        var members = Checks.Members(scene, check.Target).ToList();
        if (members.Count == 0)
            return null;
        var z = scene.WorldPose(check.Target).Position.Z;
        var v = members[0].Trait(TraitKeys.Dynamics)?.Vector("velocity").Z ?? 0;
        var mass = members.Sum(m => view.Bodies.GetValueOrDefault(m.Id)?.Mass ?? 0);
        switch (check.Formula)
        {
            case "freeFallHeight":
                return z + v * time - g * time * time / 2;
            case "freeFallSpeed":
                return g * time - v;
            case "weight":
                // 周りの空気や水の浮力の分だけ、支える力は小さくなる。体積は、質量 ÷ 密度。
                var around = scene.Medium.Kind switch { MediumKind.Vacuum => 0, MediumKind.Air => AirDensity(scene), _ => scene.Medium.Density };
                var volume = members.Sum(m => view.Bodies.GetValueOrDefault(m.Id)?.Mass is > 0 and var own && m.Trait(TraitKeys.Dynamics)?.Real("density") is > 0 and var density ? own / density : 0);
                return (mass - around * volume) * g;
            case "floatHeight":
                return floats[i];
            case "terminalSpeed":
                if (members is not [var ball] || Archimedes.Sphere(ball) is not { } radius || mass <= 0 || check.Value <= 0 || scene.Medium.Kind == MediumKind.Vacuum)
                    return null;
                // 大気は、地面の気温と気圧の密度を使う。高さによる変化は含まない。
                var rho = scene.Medium.Kind == MediumKind.Air ? AirDensity(scene) : scene.Medium.Density;
                var weight = (mass - rho * 4 / 3 * Math.PI * radius * radius * radius) * g;
                return Math.Sign(weight) * Math.Sqrt(2 * Math.Abs(weight) / (rho * Math.PI * radius * radius * check.Value));
            default:
                return null;
        }
    }
}

/// <summary>
/// 水の塊に浮かぶ物、沈む物の、つり合いの高さ。水の塊の底面の形の水槽に、水が満ちていると仮定する。
/// 浮く物は自分の重さの水を、沈む物は自分の体積の水を押しのけ、その分だけ水面が上がる。
/// </summary>
internal static class Archimedes
{
    public static double? Sphere(SceneObject node) =>
        node.Trait(TraitKeys.Shape) is { } s && s.Text("kind") == "sphere" ? s.Real("radius") * node.Scale.X : null;

    public static double? Height(Scene scene, Guid target)
    {
        var all = scene.InTreeOrder().OfType<SceneObject>().Where(o => o.Trait(TraitKeys.Dynamics) is not null && o.Trait(TraitKeys.Shape) is not null).ToList();
        if (all.SingleOrDefault(o => o.Trait(TraitKeys.Dynamics)!.Text("model") == "fluid") is not { } water
            || water.Trait(TraitKeys.Shape) is not { } tank || tank.Text("kind") != "box")
            return null;
        var size = tank.Vector("size");
        var (area, depth) = (size.X * water.Scale.X * size.Y * water.Scale.Y, size.Z * water.Scale.Z);
        var bottom = scene.WorldPose(water.Id).Position.Z - depth / 2;
        var density = water.Trait(TraitKeys.Dynamics)!.Real("density");
        var pushed = area * depth;
        (double Volume, double Share, SceneObject Node)? wanted = null;
        foreach (var node in all.Where(o => o != water && o.Trait(TraitKeys.Dynamics)!.Text("model") != "fixed"))
        {
            if (Volume(node) is not { } volume)
                return null;
            var share = node.Trait(TraitKeys.Dynamics)!.Real("density") / density;
            pushed += volume * Math.Min(share, 1);
            if (node.Id == target)
                wanted = (volume, share, node);
        }
        if (wanted is not { } it)
            return null;
        var level = bottom + pushed / area;
        var shape = it.Node.Trait(TraitKeys.Shape)!;
        if (Sphere(it.Node) is { } r)
        {
            if (it.Share >= 1)
                return bottom + r;
            // 水面の下の球の冠の体積が、重さの分の水になる深さ。
            double low = 0, high = 2 * r;
            for (var i = 0; i < 60; i++)
            {
                var h = (low + high) / 2;
                (low, high) = Math.PI * h * h * (3 * r - h) / 3 < it.Volume * it.Share ? (h, high) : (low, h);
            }
            return level - low + r;
        }
        var tall = shape.Vector("size").Z * it.Node.Scale.Z;
        return it.Share >= 1 ? bottom + tall / 2 : level - tall * it.Share + tall / 2;
    }

    private static double? Volume(SceneObject node)
    {
        if (Sphere(node) is { } r)
            return 4.0 / 3 * Math.PI * r * r * r;
        var shape = node.Trait(TraitKeys.Shape)!;
        if (shape.Text("kind") != "box")
            return null;
        var s = shape.Vector("size");
        return s.X * s.Y * s.Z * node.Scale.X * node.Scale.Y * node.Scale.Z;
    }
}
