namespace UniPhys.Core;

/// <summary>「中性子星」の特性の値と、描き方。</summary>
public sealed record NeutronStar(RelativisticStar Star, double Push, int Cells, bool Inside)
{
    private static RelativisticStar? last;

    public static NeutronStar Of(Trait trait)
    {
        var density = trait.Real("density") / RelativisticStar.Dense;
        // 星を求めるには 0.1 秒ほどかかるので、前と同じなら使い回す。
        var star = last is { } l && l.Density == density ? l : last = new(density);
        return new(star, trait.Real("push"), trait.Text("grid") switch { "coarse" => 48, "fine" => 96, _ => 64 }, trait.Text("display") == "inside");
    }

    /// <summary>まだ動かしていない時に描く、星の表面。</summary>
    public static Surface Preview(SceneObject node, Pose pose) => Draw(pose, Of(node.Trait(TraitKeys.NeutronStar)!).Star.Even);

    /// <summary>半径 radius（計算の座標、太陽の質量の単位）の球。</summary>
    public static Surface Draw(Pose pose, double radius) => Merger.Draw(pose, RelativisticStar.Meter, [(Vector3D.Zero, _ => radius)]);
}
