using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>シーンの「電磁気」の特性から、磁石とコイルを作る。</summary>
internal static class SceneMagnets
{
    /// <summary>場を厳密に求められる形かを確かめる。</summary>
    /// <param name="exact">形が、つぶれていない円柱やトーラスとして式で表せるか。</param>
    public static void Check(SceneObject node, bool exact)
    {
        var magnet = node.Trait(TraitKeys.Electromagnetism)!.Text("role") == "magnet";
        if (exact && node.Trait(TraitKeys.Shape)?.Text("kind") == (magnet ? "cylinder" : "torus"))
            return;
        throw new WorldException(new(node.Id, null, magnet
            ? new($"「{node.Name}」を磁石にするには、形状を「円柱」にしてください（つぶれた円柱は使えません）", $"\"{node.Name}\" must be a circular cylinder to be a magnet")
            : new($"「{node.Name}」をコイルにするには、形状を「トーラス」にしてください（つぶれた輪は使えません）", $"\"{node.Name}\" must be a circular torus to be a coil")));
    }

    /// <param name="index">RigidSolver での番号。</param>
    public static MagneticBody Body(int index, SceneObject node, Pose pose)
    {
        var (shape, trait) = (node.Trait(TraitKeys.Shape)!, node.Trait(TraitKeys.Electromagnetism)!);
        return trait.Text("role") == "magnet"
            ? MagneticBody.Magnet(index, pose, shape.Real("radius") * node.Scale.X, shape.Real("height") * node.Scale.Z, trait.Real("remanence"))
            : MagneticBody.Coil(index, pose, shape.Real("majorRadius") * node.Scale.X, shape.Real("minorRadius") * node.Scale.X, trait.Real("turns"), trait.Real("resistivity"), trait.Real("voltage"));
    }
}
