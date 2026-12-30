using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>画面に出すシーンに、時間の扱い（現れる時刻と消える時刻、世界線、別の時刻の姿、光の遅れ）を加える。</summary>
public static class Spacetime
{
    /// <summary>光の速さの実際の値 [m/s]。</summary>
    public const double LightSpeed = 299_792_458;

    /// <summary>光の遅れを表すために分ける、過去の動きの区間の数の上限。</summary>
    private const int mostPassages = 48;

    /// <summary>time にまだ無いか、もう無い物を、描かないようにしたシーン。</summary>
    public static Scene Present(Scene scene, double time)
    {
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>())
            if (!Lifetime.Of(node).Contains(time))
                scene = scene.Set(node with { Traits = [.. node.Traits.Where(t => t.Key is not (TraitKeys.Shape or TraitKeys.Light or TraitKeys.FieldSlice))] });
        return scene;
    }

    /// <summary>光の速さを遅くした見え方のために、動いた物と、現れたり消えたりする物に、過去の動きを持たせる。</summary>
    /// <param name="shown">time の状態に物を置いたシーン。</param>
    /// <param name="eye">カメラの位置。どこまで昔の動きが要るかを決めるのに使う。</param>
    public static Scene Delayed(Scene shown, Scene start, History history, double time, Vector3D eye)
    {
        var light = shown.View.LightSpeed ?? LightSpeed;
        var result = shown;
        // 見え方の光の速さより速い物は、光の速さの手前として描く。
        Vector3D Limit(Vector3D v) => v.Length > 0.99 * light ? v * (0.99 * light / v.Length) : v;
        foreach (var node in shown.Nodes.Values)
        {
            if (node.Motion.Length > 0.99 * light)
                result = result.Set(node with { Motion = Limit(node.Motion) });
        }
        foreach (var node in result.Nodes.Values)
        {
            var moving = history.Count > 0 && history.Samples[^1].View.Poses.ContainsKey(node.Id);
            var life = node is SceneObject o ? Lifetime.Of(o) : Lifetime.Always;
            if (!moving && life == Lifetime.Always)
                continue;
            var passages = Passages(node.Id, shown.WorldPose(node.Id), Limit(node.Motion), start, moving ? history : null, time, eye, light);
            // 光が出た時に無かった所は、描かない。時刻0からある物は、それより前も同じ動きで続いていたとする。
            var clipped = passages.Select(p => p with { Since = Math.Max(p.Since, time - life.Vanishes), Until = life.Appears > 0 ? Math.Min(p.Until, time - life.Appears) : p.Until })
                .Where(p => p.Until > p.Since).ToImmutableArray();
            var next = result.Nodes[node.Id] with { Past = clipped };
            if (clipped.IsEmpty && next is SceneObject gone)
                next = gone with { Traits = [.. gone.Traits.Where(t => t.Key is not (TraitKeys.Shape or TraitKeys.Light or TraitKeys.FieldSlice))] };
            result = result.Set(next);
        }
        return result;
    }

    private static IEnumerable<Passage> Passages(Guid id, Pose now, Vector3D velocity, Scene start, History? history, double time, Vector3D eye, double light)
    {
        if (history is null)
        {
            yield return new(now, Vector3D.Zero, 0, double.PositiveInfinity);
            yield break;
        }
        // 光が届くのにかかる時間の、数倍までを分ける。それより昔は、まっすぐな1つの動きとする。
        var span = Math.Min(time, 3 * ((now.Position - eye).Length + 1) / light);
        var pieces = Math.Min(mostPassages, history.Count - 1);
        var (newer, at) = (now.Position, time);
        var rotation = now.Rotation;
        for (var k = 1; k <= pieces && span > 0; k++)
        {
            var older = Math.Max(0, time - span * k / pieces);
            var pose = history.At(older)!.Poses.GetValueOrDefault(id, start.WorldPose(id));
            if (at <= older)
                continue;
            velocity = (newer - pose.Position) * (1 / (at - older));
            if (velocity.Length > 0.99 * light)
                velocity *= 0.99 * light / velocity.Length;
            yield return new(new(newer + velocity * (time - at), rotation), velocity, time - at, time - older);
            (newer, at, rotation) = (pose.Position, older, pose.Rotation);
        }
        // 再生を始める前は、置いた所で止まっていた。
        if (at <= 0 && time > 0)
            velocity = Vector3D.Zero;
        yield return new(new(newer + velocity * (time - at), rotation), velocity, time - at, double.PositiveInfinity);
    }

    /// <summary>選択オブジェクトの通り道を線で、別の時刻の姿を透けた姿で加える。</summary>
    /// <param name="shown">time の状態に物を置いたシーン。</param>
    /// <param name="surfaces">shown の変形した物の表面。別の時刻の姿の表面を加える。</param>
    /// <param name="width">線の半径 [m]。</param>
    public static Scene WithTrail(Scene shown, Scene start, History history, Guid selected, double time, double width, ref ImmutableDictionary<Guid, Surface> surfaces)
    {
        if (history.Count < 2 || !start.Nodes.ContainsKey(selected))
            return shown;
        // 選択オブジェクトか、その物を運ぶグループのうち、動いた物。
        Guid? carrier = selected;
        while (carrier is { } c && !history.Samples[^1].View.Poses.ContainsKey(c))
            carrier = start.Nodes[c].Parent;
        if (carrier is not { } moving)
            return shown;
        var from = start.WorldPose(moving).Inverse();
        var parts = start.Subtree(selected).OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Shape) is not null).ToArray();
        if (parts.Length == 0)
            return shown;
        Pose PoseOf(WorldView view, Guid id) => view.Poses.GetValueOrDefault(moving, start.WorldPose(moving)) * (from * start.WorldPose(id));
        var life = parts[0];

        var result = shown;
        var roots = shown.Roots.ToBuilder();
        void Add(SceneObject node)
        {
            result = result.Set(node);
            roots.Add(node.Id);
        }

        const int segments = 120;
        var last = Point(history.First);
        for (var k = 1; k <= segments; k++)
        {
            var at = history.First + (history.Last - history.First) * k / segments;
            var next = Point(at);
            var along = next - last;
            if (along.Length < 2 * width)
                continue;
            if (Lifetime.Of(life).Contains(at))
            {
                var axis = Vector3D.Cross(Vector3D.UnitZ, along);
                var turn = axis.Length > 1e-9 * along.Length ? QuaternionD.FromAxisAngle(axis.Normalized(), Math.Acos(Math.Clamp(along.Z / along.Length, -1, 1)))
                    : along.Z > 0 ? QuaternionD.Identity : QuaternionD.FromAxisAngle(Vector3D.UnitX, Math.PI);
                Add(new SceneObject(Guid.NewGuid(), "")
                {
                    Pose = new((last + next) * 0.5, turn),
                    Traits =
                    [
                        Make(TraitKeys.Shape).With("kind", new PropertyValue.Text("cylinder")).With("radius", new PropertyValue.Real(width)).With("height", new PropertyValue.Real(along.Length + width)),
                        // 過去は橙、今より先（過去の時刻へ戻って見ている時）は青。
                        Make(TraitKeys.Appearance).With("color", new PropertyValue.Vector(at <= time ? new(1, 0.55, 0.1) : new(0.2, 0.6, 1))),
                    ],
                });
            }
            last = next;
        }

        const int ghosts = 6;
        var shownAt = Point(time);
        var extent = history.Samples.Count > 0 ? (history.Last - history.First) / (ghosts + 1) : 0;
        for (var k = 0; k <= ghosts; k++)
        {
            var at = history.First + extent * k;
            var view = history.At(at)!;
            if ((Point(at) - shownAt).Length < 4 * width)
                continue;
            foreach (var part in parts.Where(p => Lifetime.Of(p).Contains(at)))
            {
                var tint = at <= time ? new Vector3D(1, 0.65, 0.3) : new Vector3D(0.35, 0.65, 1);
                var ghost = new SceneObject(Guid.NewGuid(), "")
                {
                    Pose = PoseOf(view, part.Id),
                    Scale = part.Scale,
                    Traits =
                    [
                        part.Trait(TraitKeys.Shape)!,
                        // 「veil」は画面に出す時だけの値で、描画が後ろを透かして重ねる。
                        Make(TraitKeys.Appearance).With("material", new PropertyValue.Text("veil")).With("color", new PropertyValue.Vector(tint)),
                    ],
                };
                Add(ghost);
                if (view.Surfaces.TryGetValue(part.Id, out var surface))
                    surfaces = surfaces.SetItem(ghost.Id, surface);
            }
        }
        return result with { Roots = roots.ToImmutable() };

        // 通り道は重心の世界線。重心を求めない物は、基準の位置の世界線。
        Vector3D Point(double at) => Trail.CenterAt(start, history, selected, at) ?? PoseOf(history.At(at)!, selected).Position;
        static Trait Make(string key) => SchemaCatalog.Find(key)!.CreateDefault();
    }
}
