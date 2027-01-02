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
/// <param name="Until">この時刻より後は、比べない（実験の範囲を出た後を除く。斜面の端を過ぎた後など）[s]。0 なら終わりは無い。</param>
public sealed record Check(string Name, Guid Target, string Quantity, string Formula, double Value, CheckBasis Basis, string Source, double Window = 0, double From = 0, double Until = 0);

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
        ("speed", "重心の速さ", "Speed of the center of mass", "m/s"),
        ("travel", "進んだ道のり（重心）", "Distance travelled (center of mass)", "m"),
        ("momentum", "運動量の大きさ", "Magnitude of momentum", "kg·m/s"),
        ("period", "揺れの周期", "Period of swinging", "s"),
        ("swingRatio", "揺れ1回ごとの、最大の回る速さの比", "Ratio of peak angular speed per swing", ""),
        ("periodX", "x の往復の周期", "Period of motion along x", "s"),
        ("periodZ", "高さの往復の周期", "Period of motion in height", "s"),
        ("periodVelocityX", "x の速度の往復の周期（水の揺れなど）", "Period of the x velocity", "s"),
        ("temperature", "平均の温度", "Mean temperature", "K"),
        ("brightness", "カメラの中央の明るさ（2台のまとまりは、1台目÷2台目）", "Brightness at camera center (a group of two: first ÷ second)", ""),
        ("spotAngle", "カメラに写る光の点の向き（正面から）", "Direction of the bright spot seen by the camera", "°"),
    ];

    public static readonly ImmutableArray<(string Key, string Ja, string En)> Formulas =
    [
        ("", "値を指定", "Given value"),
        ("freeFallHeight", "真空の自由落下の高さ z0 + v0 t − g t²/2", "Vacuum free fall height"),
        ("freeFallSpeed", "真空の自由落下の速さ g t − v0", "Vacuum free fall speed"),
        ("terminalSpeed", "つり合いの速さ √(2(m−ρV)g / ρACd)（値は Cd、球）", "Terminal speed (value = Cd, sphere)"),
        ("weight", "重さから浮力を引いた値 (m − ρV) g", "Weight minus buoyancy (m − ρV) g"),
        ("submergedWeight", "水に沈んだ物の重さから浮力を引いた値 (m − ρ水 V) g", "Weight minus buoyancy under water"),
        ("floatHeight", "浮き沈みのつり合いの高さ（アルキメデス）", "Archimedes equilibrium height"),
        ("accelSpeed", "一定の加速度の速さ v0 + a t（値は a。止まった後は 0）", "Speed at constant acceleration (value = a)"),
        ("accelTravel", "一定の加速度の道のり v0 t + a t²/2（値は a。止まった後は一定）", "Distance at constant acceleration (value = a)"),
        ("frictionSpeed", "摩擦で滑る速さ v0 − μ(g t + vz)（値は μ。上下に弾む分も数えた力積と運動量の関係）", "Sliding speed under Coulomb friction (value = μ)"),
        ("cooling", "周りへ熱を渡して冷める温度 T∞ + (T0 − T∞) exp(−hAt/mc)（直方体。内部の温度差が無いとする）", "Newton cooling of a box (uniform inside)"),
        ("initialMomentum", "初めの運動量（運動量の保存）", "Initial momentum (conservation)"),
    ];

    public static ValidationError? Validate(Scene scene, Check check) =>
        !scene.Nodes.ContainsKey(check.Target) ? Invalid("確かめる物がありません", "The checked object does not exist")
        : !Quantities.Any(q => q.Key == check.Quantity) || !Formulas.Any(f => f.Key == check.Formula) ? Invalid("確かめの量か式が正しくありません", "Unknown quantity or formula")
        : !double.IsFinite(check.Value) || !(check.Window >= 0 && check.Window < 1e6) || !(check.From >= 0 && check.From < 1e9) || !(check.Until >= 0 && check.Until < 1e9) ? Invalid("確かめの値が正しくありません", "The check values are invalid")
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
    private readonly double?[] lights;
    /// <summary>往復の確かめごとの、直前の2点と、山の時刻。</summary>
    private readonly ((double Time, double Value) Before, (double Time, double Value) Last, List<double> Tops)[] waves;
    /// <summary>揺れの確かめごとの、初めの回る向き、前の時刻と向きの成分、折り返した時刻。</summary>
    private readonly (Vector3D Axis, double Time, double Along, List<double> Turns)[] swings;

    /// <summary>揺れの比の確かめごとの、今の向き、今の揺れの最大の速さ、終わった揺れの数、最初と最後の揺れの最大。</summary>
    private readonly (Vector3D Axis, int Way, double Peak, int Count, double First, double Last)[] peaks;

    /// <param name="scene">時刻0のシーン。</param>
    /// <param name="light">カメラで光を測る（シーン、カメラ、量）。無ければ、光の確かめは求めない。</param>
    public CheckRunner(Scene scene, Func<Scene, Guid, string, double?>? light = null)
    {
        (this.scene, checks) = (scene, scene.Checks);
        // 光は始めの配置で1回だけ測る。
        lights = [.. checks.Select(c => light is null ? null : Light(c, light))];
        kept = [.. checks.Select(_ => new List<(double, double, double)>())];
        integrals = new (double, double, double)[checks.Length];
        floats = [.. checks.Select(c => c.Formula == "floatHeight" ? Archimedes.Height(scene, c.Target) : null)];
        points = new CheckPoint[checks.Length];
        waves = new ((double, double), (double, double), List<double>)[checks.Length];
        swings = [.. checks.Select(_ => (Vector3D.Zero, 0.0, 0.0, new List<double>()))];
        peaks = new (Vector3D, int, double, int, double, double)[checks.Length];
    }

    public IReadOnlyList<CheckPoint> Points => points;

    private double? Light(Check check, Func<Scene, Guid, string, double?> light)
    {
        if (check.Quantity is not ("brightness" or "spotAngle"))
            return null;
        var cameras = Checks.Members(scene, check.Target).Where(o => o.Trait(TraitKeys.Camera) is not null).Select(o => o.Id).ToList();
        if (cameras.Count == 0)
            return null;
        var first = light(scene, cameras[0], check.Quantity);
        if (check.Quantity != "brightness" || cameras.Count < 2)
            return first;
        return light(scene, cameras[1], check.Quantity) is > 0 and var second ? first / second : null;
    }

    /// <summary>time の時の状態を加える。時刻の順に呼ぶ。</summary>
    public void Add(double time, WorldView view)
    {
        for (var i = 0; i < checks.Length; i++)
        {
            var check = checks[i];
            if (check.Until > 0 && time > check.Until)
            {
                points[i] = default;
                continue;
            }
            var computed = Measure(i, check, time, view);
            points[i] = new(computed, time >= check.From ? Expect(i, check, time, view) : null);
        }
    }

    private double? Measure(int i, Check check, double time, WorldView view)
    {
        if (!scene.Nodes.ContainsKey(check.Target))
            return null;
        if (check.Quantity is "brightness" or "spotAngle")
            return lights[i];
        var members = Checks.Members(scene, check.Target).Where(m => view.Bodies.ContainsKey(m.Id)).ToList();
        var pose = view.Poses.TryGetValue(check.Target, out var p) ? p : scene.WorldPose(check.Target);
        var body = view.Bodies.GetValueOrDefault(check.Target) ?? (members.Count > 0 ? view.Bodies[members[0].Id] : null);
        var list = kept[i];
        double A = 0, B = 0;
        switch (check.Quantity)
        {
            case "speed" or "momentum" or "travel":
                var (momentum, mass) = Momentum(members, view);
                if (mass <= 0)
                    return null;
                var amount = check.Quantity == "momentum" ? momentum.Length : momentum.Length / mass;
                if (check.Quantity != "travel" && check.Window <= 0)
                    return amount;
                var (total, before, previous) = integrals[i];
                if (list.Count > 0)
                    total += (amount + previous) / 2 * (time - before);
                integrals[i] = (total, time, amount);
                if (check.Quantity == "travel")
                {
                    // 道のりは、初めからの積み上げ。
                    if (list.Count == 0)
                        list.Add((time, 0, 0));
                    return total;
                }
                A = total;
                break;
            case "period":
                return body is null ? null : Period(i, time, body.AngularVelocity);
            case "swingRatio":
                return body is null ? null : SwingRatio(i, body.AngularVelocity);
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
            case "temperature":
                return members.Count > 0 && view.Bodies[members[0].Id].Temperature is { } warm ? warm.Mean : null;
            case "periodX" or "periodZ":
                return Repeat(i, time, check.Quantity == "periodX" ? pose.Position.X : pose.Position.Z);
            case "periodVelocityX":
                return body is null ? null : Repeat(i, time, body.Velocity.X);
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
            "height" or "sideSpeed" or "spin" or "speed" or "momentum" => (A - a0) / span,
            "turnRate" => (A - a0) / span / (2 * Math.PI),
            "groundForce" => (A - a0) / span,
            "grip" or "slip" => A - a0 > 1e-12 ? (B - b0) / (A - a0) : null,
            _ => null,
        };
        return result;
    }

    private static (Vector3D Momentum, double Mass) Momentum(IEnumerable<SceneObject> members, WorldView view)
    {
        var (sum, mass) = (Vector3D.Zero, 0.0);
        foreach (var m in members)
            if (m.Trait(TraitKeys.Dynamics)?.Text("model") != "fixed" && view.Bodies.GetValueOrDefault(m.Id) is { Mass: > 0 } b)
                (sum, mass) = (sum + b.Velocity * b.Mass, mass + b.Mass);
        return (sum, mass);
    }

    /// <summary>回る向きが2回折り返すまでを1周期とする。折り返した時刻は、前後の時刻の間を直線で補う。</summary>
    private double? Period(int i, double time, Vector3D spin)
    {
        var (axis, before, previous, turns) = swings[i];
        if (axis.Length == 0)
        {
            // 止まった状態から始まる揺れは、初めて動いた向きを基準にする。
            if (spin.Length > 1e-6)
                swings[i] = (spin * (1 / spin.Length), time, spin.Length, turns);
            return null;
        }
        var along = spin.X * axis.X + spin.Y * axis.Y + spin.Z * axis.Z;
        if (along == 0)
            return turns.Count > 2 ? turns[^1] - turns[^3] : null;
        if (along * previous < 0)
            turns.Add(before + (time - before) * previous / (previous - along));
        swings[i] = (axis, time, along, turns);
        return turns.Count > 2 ? turns[^1] - turns[^3] : null;
    }

    /// <summary>
    /// 回る向きが変わるまでを1回の揺れとし、揺れの中の最大の回る速さが、1回ごとに何倍になるかを返す（終わった揺れの全部の幾何平均）。
    /// 角で立って揺れる物では、ぶつかる前後の回る速さの比になる。揺れが初めの 1% より小さくなった後は数えない。
    /// </summary>
    private double? SwingRatio(int i, Vector3D spin)
    {
        var (axis, way, peak, count, first, last) = peaks[i];
        if (axis.Length == 0)
        {
            if (spin.Length <= 1e-6)
                return null;
            (axis, way) = (spin * (1 / spin.Length), 1);
        }
        var along = spin.X * axis.X + spin.Y * axis.Y + spin.Z * axis.Z;
        if (along * way < -1e-6)
        {
            if (count == 0 || peak > first * 0.01)
                (first, count, last) = (count == 0 ? peak : first, count + 1, peak);
            (way, peak) = (-way, 0);
        }
        peak = Math.Max(peak, Math.Abs(along));
        peaks[i] = (axis, way, peak, count, first, last);
        return count > 1 ? Math.Pow(last / first, 1.0 / (count - 1)) : null;
    }

    /// <summary>
    /// 往復する座標の、山から次の山までの時間（終わった往復の全部の平均）。山の時刻は、前後の3点を通る放物線の頂点にする。
    /// </summary>
    private double? Repeat(int i, double time, double value)
    {
        var (before, last, tops) = waves[i];
        tops ??= [];
        if (before.Time < last.Time && last.Time < time && last.Value > before.Value && last.Value >= value)
        {
            var (a, b) = (before.Time - last.Time, time - last.Time);
            var (da, db) = (before.Value - last.Value, value - last.Value);
            var curve = (da * b - db * a) / (a * b * (a - b));
            var slope = (db * a * a - da * b * b) / (a * b * (a - b));
            tops.Add(curve < 0 ? last.Time - slope / (2 * curve) : last.Time);
        }
        waves[i] = (last, (time, value), tops);
        return tops.Count > 1 ? (tops[^1] - tops[0]) / (tops.Count - 1) : null;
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
            case "cooling":
                var body = members[0];
                if (body.Trait(TraitKeys.Heat) is not { } heat || body.Trait(TraitKeys.Shape) is not { } box || mass <= 0)
                    return null;
                var size = box.Vector("size");
                var area = 2 * (size.X * size.Y + size.Y * size.Z + size.Z * size.X);
                var around2 = heat.Real("surroundings");
                return around2 + (heat.Real("temperature") - around2) * Math.Exp(-heat.Real("transfer") * area * time / (mass * heat.Real("capacity")));
            case "freeFallHeight":
                return z + v * time - g * time * time / 2;
            case "freeFallSpeed":
                return g * time - v;
            case "weight":
                // 周りの空気や水の浮力の分だけ、支える力は小さくなる。体積は、質量 ÷ 密度。
                var around = scene.Medium.Kind switch { MediumKind.Vacuum => 0, MediumKind.Air => AirDensity(scene), _ => scene.Medium.Density };
                var volume = members.Sum(m => view.Bodies.GetValueOrDefault(m.Id)?.Mass is > 0 and var own && m.Trait(TraitKeys.Dynamics)?.Real("density") is > 0 and var density ? own / density : 0);
                return (mass - around * volume) * g;
            case "submergedWeight":
                // 全体が水の中にあると仮定する。水の密度は、シーンの流体の物体の値。
                var water = scene.Nodes.Values.OfType<SceneObject>().FirstOrDefault(n => n.Trait(TraitKeys.Dynamics)?.Text("model") == "fluid")?.Trait(TraitKeys.Dynamics)?.Real("density");
                var displaced = members.Sum(m => view.Bodies.GetValueOrDefault(m.Id)?.Mass is > 0 and var own && m.Trait(TraitKeys.Dynamics)?.Real("density") is > 0 and var density ? own / density : 0);
                return water is { } filled ? (mass - filled * displaced) * g : null;
            case "floatHeight":
                return floats[i];
            case "terminalSpeed":
                if (members is not [var ball] || Archimedes.Sphere(ball) is not { } radius || mass <= 0 || check.Value <= 0 || scene.Medium.Kind == MediumKind.Vacuum)
                    return null;
                // 大気は、地面の気温と気圧の密度を使う。高さによる変化は含まない。
                var rho = scene.Medium.Kind == MediumKind.Air ? AirDensity(scene) : scene.Medium.Density;
                var weight = (mass - rho * 4 / 3 * Math.PI * radius * radius * radius) * g;
                return Math.Sign(weight) * Math.Sqrt(2 * Math.Abs(weight) / (rho * Math.PI * radius * radius * check.Value));
            case "frictionSpeed":
                // 水平の力積は、μ × 上下の力積。上下の力積は、重さの分と、上下の運動量の変化の和。滑っている間だけ成り立つ。
                var (now, held) = Momentum(members, view);
                if (held <= 0)
                    return null;
                var (along, up) = (members.Aggregate(Vector3D.Zero, (sum, m) => sum + (m.Trait(TraitKeys.Dynamics)?.Vector("velocity") ?? Vector3D.Zero) * (view.Bodies.GetValueOrDefault(m.Id)?.Mass ?? 0)) * (1 / held), now.Z / held);
                var left = Math.Max(0, Math.Sqrt(along.X * along.X + along.Y * along.Y) - check.Value * (g * time + up - along.Z));
                return Math.Sqrt(left * left + up * up);
            case "accelSpeed" or "accelTravel" or "initialMomentum":
                var start = Vector3D.Zero;
                foreach (var m in members.Where(m => m.Trait(TraitKeys.Dynamics)?.Text("model") != "fixed"))
                    start += (m.Trait(TraitKeys.Dynamics)?.Vector("velocity") ?? Vector3D.Zero) * (view.Bodies.GetValueOrDefault(m.Id)?.Mass ?? 0);
                mass = members.Where(m => m.Trait(TraitKeys.Dynamics)?.Text("model") != "fixed").Sum(m => view.Bodies.GetValueOrDefault(m.Id)?.Mass ?? 0);
                if (mass <= 0)
                    return null;
                if (check.Formula == "initialMomentum")
                    return start.Length;
                var (v0, a) = (start.Length / mass, check.Value);
                var moving = a < 0 ? Math.Min(time, v0 / -a) : time;
                return check.Formula == "accelSpeed" ? Math.Max(0, v0 + a * moving) : v0 * moving + a * moving * moving / 2;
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
