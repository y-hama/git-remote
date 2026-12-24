using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>グループ全体の形。SceneEditor.Extract で取り出したグループについて調べる。</summary>
public static class GroupShape
{
    /// <summary>グループの物体をすべて包む凸包。座標は、グループの軸に沿い、重心を原点とする。丸い面は、内側に接する細かい多角形で表す。</summary>
    /// <param name="meshes">メッシュのファイル名から、読み込んだメッシュを返す。</param>
    /// <exception cref="MeshFormatException">形を持つ物体が無い。</exception>
    public static Mesh Hull(Scene part, Func<string, Mesh?> meshes)
    {
        return Centered(Hull(part, Solids(part), part.WorldPose(part.Roots[0]), meshes));
    }

    /// <param name="axes">座標の原点と向き。</param>
    internal static Mesh Hull(Scene part, IReadOnlyList<SceneObject> nodes, Pose axes, Func<string, Mesh?> meshes)
    {
        var back = axes.Inverse();
        Vector3D[] points = [.. nodes
            .SelectMany(o => BodySurface.Of(o, back * part.WorldPose(o.Id), meshes, double.PositiveInfinity).Vertices)];
        return ConvexHull.Of(points);
    }

    /// <summary>グループの物体をすべて合わせた外側の面。凹みや穴も残す。座標は、グループの軸に沿い、重心を原点とする。</summary>
    /// <param name="meshes">メッシュのファイル名から、読み込んだメッシュを返す。</param>
    /// <returns>メッシュと、格子より薄くて形が崩れているおそれのある物体の名前。</returns>
    /// <exception cref="MeshFormatException">形を持つ物体が無い。</exception>
    public static (Mesh Mesh, IReadOnlyList<string> Thin) Outline(Scene part, Func<string, Mesh?> meshes)
    {
        var (mesh, thin) = Outline(part, Solids(part), part.WorldPose(part.Roots[0]), meshes);
        return (Centered(mesh), thin);
    }

    /// <param name="axes">座標の原点と向き。</param>
    internal static (Mesh Mesh, IReadOnlyList<string> Thin) Outline(Scene part, IReadOnlyList<SceneObject> nodes, Pose axes, Func<string, Mesh?> meshes)
    {
        var (parts, step, thin) = Prepare(part, nodes, axes, meshes);
        return (OutlineMesh.Of(parts, step), thin);
    }

    /// <summary>グループの物体それぞれの形を残したまま、物体どうしの間を丸い面でつないだ、1つの面。座標は、グループの軸に沿い、重心を原点とする。</summary>
    /// <remarks>
    /// つなぐのは、触れている物どうし、関節でつながる物どうしと、全体を1つにするのに必要な、最も近い物どうし。
    /// グループの中のグループは、1つの物体とみなす。
    /// </remarks>
    /// <param name="strength">つなぐ太さの倍率。</param>
    /// <returns>Outline と同じ。</returns>
    /// <exception cref="MeshFormatException">形を持つ物体が無い。</exception>
    public static (Mesh Mesh, IReadOnlyList<string> Thin) Joined(Scene part, Func<string, Mesh?> meshes, double strength = 1)
    {
        var nodes = Solids(part);
        // 物体が2つ以上に分かれる所まで降り、そのすぐ下の1つずつを物体とみなす。
        Guid[] Path(Guid id)
        {
            var path = new List<Guid>();
            for (Guid? at = id; at is { } here; at = part.Nodes[here].Parent)
                path.Insert(0, here);
            return [.. path];
        }
        var paths = nodes.Select(n => Path(n.Id)).ToArray();
        var level = 0;
        while (level < paths.Min(p => p.Length) - 1 && paths.All(p => p[level] == paths[0][level]))
            level++;
        var keys = paths.Select(p => p[level]).Distinct().ToList();
        int Index(Guid? id) => id is { } there && Path(there) is var path && path.Length > level ? keys.IndexOf(path[level]) : -1;
        var links = part.Nodes.Values.OfType<SceneObject>().Select(n => n.Trait(TraitKeys.Joint)).OfType<Trait>()
            .Select(j => (A: Index(j.Reference("first")), B: Index(j.Reference("second")))).Where(l => l.A >= 0 && l.B >= 0).ToArray();
        var (parts, step, thin) = Prepare(part, nodes, part.WorldPose(part.Roots[0]), meshes);
        Mesh[][] objects = [.. keys.Select(k => parts.Where((_, i) => paths[i][level] == k).ToArray())];
        return (Centered(JoinedMesh.Of(objects, step, links, strength)), thin);
    }

    /// <summary>物体ごとのメッシュと、写し取る格子の幅と、格子より薄い物体の名前。</summary>
    private static (Mesh[] Parts, double Step, IReadOnlyList<string> Thin) Prepare(Scene part, IReadOnlyList<SceneObject> nodes, Pose axes, Func<string, Mesh?> meshes)
    {
        const int coarse = 192, fine = 384;
        var back = axes.Inverse();
        Mesh[] parts = [.. nodes.Select(o => Solid(o, back * part.WorldPose(o.Id), meshes))];
        var thickness = nodes.Select(o => 2 * BodyShape.Of(o, part.WorldPose(o.Id), meshes)!.HalfThickness).ToArray();
        var points = parts.SelectMany(p => p.Vertices);
        var size = Math.Max(points.Max(p => p.X) - points.Min(p => p.X), Math.Max(points.Max(p => p.Y) - points.Min(p => p.Y), points.Max(p => p.Z) - points.Min(p => p.Z)));
        // 薄い物体があれば、その厚さに格子が3つ入るまで細かくする。
        var step = Math.Clamp(thickness.Min() / 3, size / fine, size / coarse);
        return (parts, step, [.. nodes.Where((_, i) => thickness[i] < 1.8 * step).Select(o => o.Name)]);
    }

    /// <summary>物体1つの表面。</summary>
    internal static Mesh Solid(SceneObject node, Pose pose, Func<string, Mesh?> meshes)
    {
        var made = BodySurface.Of(node, pose, meshes, double.PositiveInfinity);
        return new(made.Vertices, made.Layout.Triangles);
    }

    private static SceneObject[] Solids(Scene part) => part.Nodes.Values.OfType<SceneObject>().Where(HasShape).ToArray() is { Length: > 0 } nodes ? nodes : throw NoShape();

    private static Mesh Centered(Mesh mesh)
    {
        var center = mesh.Fill().Center;
        return mesh with { Vertices = [.. mesh.Vertices.Select(v => v - center)] };
    }

    private static MeshFormatException NoShape() => new(new("このグループには、形を持つ物体がありません", "The group has no object with a shape"));

    /// <summary>保存した時の位置から X の向きへ、ほかの物体と重ならない所までのずれ。重なっていなければ 0。</summary>
    /// <remarks>物体を囲む直方体で調べる。床のように、相手より大きい動かない物体は、置く側でも置かれる側でも数えない。</remarks>
    public static Vector3D FreePlace(Scene scene, Scene part, Func<string, Mesh?> meshes)
    {
        var ours = Boxes(part, meshes).ToArray();
        if (ours.Length == 0)
            return Vector3D.Zero;
        var size = (new Vector3D(ours.Max(b => b.Max.X), ours.Max(b => b.Max.Y), ours.Max(b => b.Max.Z)) - new Vector3D(ours.Min(b => b.Min.X), ours.Min(b => b.Min.Y), ours.Min(b => b.Min.Z)));
        // 触れているだけの物は、丸め誤差があっても重なりとしない。
        var touch = 1e-6 * size.Length;
        var others = Boxes(scene, meshes).Where(b => !(b.Fixed && (b.Max - b.Min).Length > size.Length + touch)).ToArray();
        var shift = 0.0;
        for (var moved = true; moved;)
        {
            moved = false;
            foreach (var a in ours)
                foreach (var b in others)
                    if (!(a.Fixed && (a.Max - a.Min).Length > (b.Max - b.Min).Length + touch) && a.Min.X + shift < b.Max.X - touch && a.Max.X + shift > b.Min.X + touch && a.Min.Y < b.Max.Y - touch && a.Max.Y > b.Min.Y + touch && a.Min.Z < b.Max.Z - touch && a.Max.Z > b.Min.Z + touch)
                        (shift, moved) = (b.Max.X - a.Min.X + 0.1 * size.X, true);
        }
        return new(shift, 0, 0);
    }

    internal static bool HasShape(SceneObject node) => node.Trait(TraitKeys.Shape) is { } shape && (shape.Text("kind") != "mesh" || shape.Text("file").Length > 0);

    private static IEnumerable<(Vector3D Min, Vector3D Max, bool Fixed)> Boxes(Scene scene, Func<string, Mesh?> meshes)
    {
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>())
        {
            var pose = scene.WorldPose(node.Id);
            if (node.Trait(TraitKeys.Stars) is { } stars)
            {
                var reach = Vector3D.One * (2.5 * stars.Real("radius"));
                yield return (pose.Position - reach, pose.Position + reach, false);
            }
            else if (node.Trait(TraitKeys.GasStar) is { } gas)
            {
                var reach = Vector3D.One * gas.Real("radius");
                yield return (pose.Position - reach, pose.Position + reach, false);
            }
            else if (node.Trait(TraitKeys.Merger) is { } holes)
            {
                var merger = Merger.Of(holes);
                var reach = Vector3D.One * (merger.Range * merger.Unit);
                yield return (pose.Position - reach, pose.Position + reach, false);
            }
            else if (node.Trait(TraitKeys.NeutronStar) is { } dense)
            {
                var reach = Vector3D.One * (1.6 * NeutronStar.Of(dense).Star.Even * RelativisticStar.Meter);
                yield return (pose.Position - reach, pose.Position + reach, false);
            }
            else if (node.Trait(TraitKeys.StarPair) is { } two)
            {
                var reach = Vector3D.One * (StarPair.Of(two).Range * RelativisticStar.Meter);
                yield return (pose.Position - reach, pose.Position + reach, false);
            }
            // 気体と力の場は、ほかの物体と重ねて置く。
            else if (HasShape(node) && node.Trait(TraitKeys.Gas) is null && node.Trait(TraitKeys.Potential) is null && BodyShape.Of(node, pose, meshes) is { } shape)
                yield return (shape.Min, shape.Max, node.Trait(TraitKeys.Dynamics)?.Text("model") == "fixed");
        }
    }
}
