using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>グループから作るメッシュの作り方。</summary>
public enum MeshMethod { Hull, Outline, Joined }

public static partial class GroupShape
{
    /// <summary>グループから、シーンの「追加」に並べるメッシュを作る。</summary>
    /// <param name="part">SceneEditor.Extract で取り出したグループ。</param>
    /// <param name="name">作ったメッシュの表示名。</param>
    /// <param name="strength">なめらかにつなぐ時の、つなぐ太さの倍率。</param>
    /// <returns>
    /// 置く物だけを持つシーン（形は Meshes に持つ）と、形が崩れているおそれのある物の名前。
    /// 置く物は1つのオブジェクト。凸包と輪郭では、関節のあるグループは、部分ごとのメッシュを関節でつないだグループになる。
    /// </returns>
    /// <exception cref="MeshFormatException">形を持つ物体が無い。</exception>
    public static (Scene Asset, IReadOnlyList<string> Thin) Asset(Scene part, MeshMethod method, string name, Func<string, Mesh?> meshes, double strength = 1)
    {
        var root = part.Roots[0];
        var top = part.Nodes[root];
        var code = (top.Code.Length > 0 ? top.Code : "Group") + method;
        var pose = part.WorldPose(root);
        if (method != MeshMethod.Joined && JointedShape.Of(part, method == MeshMethod.Hull, meshes) is var (parts, build))
        {
            var keys = parts.Select(p => SceneMeshes.Key(p.Mesh)).ToArray();
            var group = build(keys);
            var made = group.Nodes[group.Roots[0]];
            group = group with
            {
                Nodes = group.Nodes.SetItem(made.Id, made with { Name = name, Code = code }),
                Meshes = keys.Zip(parts).DistinctBy(k => k.First).ToImmutableDictionary(k => k.First, k => k.Second.Mesh),
            };
            return (group, [.. parts.SelectMany(p => p.Thin)]);
        }

        var nodes = Solids(part);
        var merged = JointedShape.Merge(part, pose.Inverse(), root, nodes, axes => method switch
        {
            MeshMethod.Hull => (Hull(part, nodes, axes, meshes), []),
            MeshMethod.Outline => Outline(part, nodes, axes, meshes),
            _ => Joined(part, nodes, axes, meshes, strength),
        }, meshes);
        var key = SceneMeshes.Key(merged.Mesh);
        var shape = merged.Node.Trait(TraitKeys.Shape)!;
        var placed = merged.Node with
        {
            Name = name, Code = code, Parent = null, Pose = pose * merged.Node.Pose,
            Traits = merged.Node.Traits.Replace(shape, shape.With("file", new PropertyValue.Text(key))),
        };
        var scene = Scene.Create() with { Roots = [placed.Id], Meshes = ImmutableDictionary<string, Mesh>.Empty.Add(key, merged.Mesh) };
        return (scene with { Nodes = scene.Nodes.Add(placed.Id, placed) }, merged.Thin);
    }
}
