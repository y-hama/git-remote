using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>関節で分かれる1つの部分をまとめた形。</summary>
/// <param name="Node">まとめた後の物。形状のファイル名は、メッシュを書いた後に決まる。</param>
/// <param name="Thin">格子より薄くて形が崩れているおそれのある物体の名前。</param>
public sealed record JointedPart(SceneObject Node, Mesh Mesh, IReadOnlyList<string> Thin);

/// <summary>関節のあるグループを、関節で分かれる部分ごとに1つのメッシュへまとめる。関節は、そのまま引き継ぐ。</summary>
public static class JointedShape
{
    /// <summary>部分ごとのメッシュと、それらを関節でつなぐグループを作る。</summary>
    /// <param name="part">SceneEditor.Extract で取り出したグループ。</param>
    /// <param name="hull">部分を凸包にするか。そうでなければ輪郭にする。</param>
    /// <returns>部分と、部分を受け取ってグループを組み立てる関数。グループの中に、2つの部分をつなぐ関節が無ければ null。</returns>
    /// <exception cref="MeshFormatException">形を持つ物体が無い。</exception>
    public static (JointedPart[] Parts, Func<IReadOnlyList<string>, Scene> Build)? Of(Scene part, bool hull, Func<string, Mesh?> meshes)
    {
        var root = part.Roots[0];
        var joints = part.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Joint) is not null).ToArray();
        Guid Key(Guid id) => part.UnifiedRoot(id) ?? id;
        Guid?[] Sides(SceneObject joint) => [joint.Trait(TraitKeys.Joint)!.Reference("first"), joint.Trait(TraitKeys.Joint)!.Reference("second")];
        var joined = joints.SelectMany(Sides).OfType<Guid>().Select(Key).ToHashSet();
        if (joined.Count == 0 || part.UnifiedRoot(root) is not null)
            return null;
        var groups = JointPlanner.Divide(part, joined, meshes);
        var back = part.WorldPose(root).Inverse();
        var made = groups.AsParallel().AsOrdered().Select(g => Merge(part, back, g.Key, g.Nodes, Shape(part, g.Nodes, hull, meshes), meshes)).ToArray();
        return (made, Build);

        Scene Build(IReadOnlyList<string> files)
        {
            var top = part.Nodes[root];
            var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch([new SceneEdit.AddGroup(root, top.Name, null), new SceneEdit.SetPose(root, top.Pose)])).Scene;
            scene = SceneEditor.Apply(scene, new SceneEdit.SetCode(root, top.Code.Length > 0 ? top.Code : "Group1")).Scene;
            var target = groups.Zip(made).ToDictionary(g => g.First.Key, g => g.Second.Node.Id);
            void Add(SceneObject node)
            {
                scene = SceneEditor.Apply(scene, new SceneEdit.AddObject(node.Id, node.Name, root, [])).Scene;
                scene = scene with { Nodes = scene.Nodes.SetItem(node.Id, node with { Parent = root }) };
            }
            foreach (var (p, file) in made.Zip(files))
            {
                var shape = p.Node.Trait(TraitKeys.Shape)!;
                Add(p.Node with { Traits = p.Node.Traits.Replace(shape, shape.With("file", new PropertyValue.Text(file))) });
            }
            foreach (var joint in joints)
            {
                var trait = joint.Trait(TraitKeys.Joint)!;
                var moved = trait;
                foreach (var side in new[] { "first", "second" })
                    if (trait.Reference(side) is { } id)
                        moved = moved.With(side, new PropertyValue.Reference(target[Key(id)]));
                Add(joint with { Pose = back * part.WorldPose(joint.Id), Traits = joint.Traits.Replace(trait, moved) });
            }
            return scene;
        }
    }

    private static Func<Pose, (Mesh, IReadOnlyList<string>)> Shape(Scene part, IReadOnlyList<SceneObject> nodes, bool hull, Func<string, Mesh?> meshes) =>
        axes => hull ? (GroupShape.Hull(part, nodes, axes, meshes), []) : GroupShape.Outline(part, nodes, axes, meshes);

    /// <summary>nodes を、形を shape で作った1つの物にまとめる。色や質量などは引き継ぐ。</summary>
    /// <param name="shape">座標の原点と向きを受け取り、その座標の形を返す。</param>
    internal static JointedPart Merge(Scene part, Pose back, Guid key, IReadOnlyList<SceneObject> nodes, Func<Pose, (Mesh, IReadOnlyList<string>)> shapeOf, Func<string, Mesh?> meshes)
    {
        var items = nodes.Select(n =>
        {
            var (volume, center) = GroupShape.Solid(n, part.WorldPose(n.Id), meshes).Fill();
            return (Node: n, Dynamics: n.Trait(TraitKeys.Dynamics), Volume: volume, Center: center);
        }).ToArray();
        // 色や摩擦などは、関節でつないだ物のうち、最も大きい物のものを使う。
        var main = items.Where(i => i.Dynamics is not null && (i.Node.Id == key || part.UnifiedRoot(i.Node.Id) == key)).DefaultIfEmpty(items[0]).MaxBy(i => i.Volume);
        var axes = part.WorldPose(main.Node.Id);
        var (mesh, thin) = shapeOf(axes);
        var (whole, middle) = mesh.Fill();
        var pose = axes with { Position = axes.Transform(middle) };
        mesh = mesh with { Vertices = [.. mesh.Vertices.Select(v => v - middle)] };

        var shape = main.Node.Trait(TraitKeys.Shape)!.With("kind", new PropertyValue.Text("mesh"));
        var traits = main.Node.Traits.Where(t => t.Key is not (TraitKeys.Shape or TraitKeys.Joint or TraitKeys.Electromagnetism));
        if (main.Dynamics is { } dynamics)
        {
            var heavy = items.Where(i => i.Dynamics is not null).Select(i => (i.Dynamics, i.Center, Mass: i.Volume * i.Dynamics!.Real("density"))).ToArray();
            var mass = heavy.Sum(i => i.Mass);
            // 質量を保つ。形を細かい面で表した分のわずかな差なら、密度をそのままにする。
            var density = mass / whole;
            if (heavy.Any(i => i.Dynamics!.Real("density") != dynamics.Real("density")) || Math.Abs(density / dynamics.Real("density") - 1) > 0.01)
                dynamics = dynamics.With("density", new PropertyValue.Real(density));
            if (heavy.Any(i => i.Dynamics!.Text("model") == "fixed"))
                dynamics = dynamics.With("model", new PropertyValue.Text("fixed"));
            // 運動量を保つように、質量で平均する。
            Vector3D Mean(Func<(Trait? Dynamics, Vector3D Center, double Mass), Vector3D> of) => heavy.Aggregate(Vector3D.Zero, (sum, i) => sum + of(i) * i.Mass) * (1 / mass);
            var spin = Mean(i => i.Dynamics!.Vector("angularVelocity"));
            var velocity = Mean(i => i.Dynamics!.Vector("velocity") + Vector3D.Cross(spin, pose.Position - i.Center));
            if (heavy.Length > 1)
                dynamics = dynamics.With("angularVelocity", new PropertyValue.Vector(spin)).With("velocity", new PropertyValue.Vector(velocity));
            if (items.FirstOrDefault(i => i.Dynamics?.Text("support") == "pivot") is { Dynamics: { } held } pinned)
                dynamics = dynamics.With("support", new PropertyValue.Text("pivot"))
                    .With("pivot", new PropertyValue.Vector(pose.Inverse().Transform(part.WorldPose(pinned.Node.Id).Transform(held.Vector("pivot")))));
            traits = traits.Select(t => t.Key == TraitKeys.Dynamics ? dynamics : t);
        }
        return new(main.Node with { Id = Guid.NewGuid(), Name = part.Nodes[key].Name, Pose = back * pose, Scale = Vector3D.One, Traits = [shape, .. traits] }, mesh, thin);
    }
}
