namespace UniPhys.Core;

/// <summary>「ぶつかる中性子星」の特性の値。単位は G = c = 太陽の質量 = 1。位置は x 軸の上、軌道は xy 面。</summary>
/// <param name="Push">1つめの星の運動量。2つめは逆向き。</param>
/// <param name="View">見せ方。inside、surface、waves。</param>
public sealed record StarPair(RelativisticStar First, RelativisticStar Second, double Apart, Vector3D Push, int Cells, string View)
{
    private static (Trait Trait, StarPair Pair)? last;

    public double Mass => First.Mass + Second.Mass;
    public Vector3D FirstPlace => new(Second.Mass / Mass * Apart, 0, 0);
    public Vector3D SecondPlace => new(-First.Mass / Mass * Apart, 0, 0);
    /// <summary>絵を描く範囲の、中心からの距離。</summary>
    public double Range => View == "waves" ? 60 : 1.4 * (Math.Max(FirstPlace.Length, SecondPlace.Length) + Math.Max(First.Even, Second.Even));

    public static StarPair Of(Trait trait)
    {
        // 星を求めるには 1 秒ほどかかるので、前と同じなら使い回す。
        if (last is { } l && l.Trait == trait)
            return l.Pair;
        double first = trait.Real("first") / StarField.Sun, second = trait.Real("second") / StarField.Sun, apart = trait.Real("apart") / RelativisticStar.Meter;
        var a = RelativisticStar.Of(first);
        var b = first == second ? a : RelativisticStar.Of(second);
        // 触れ合うほど近くからは、始められない。
        apart = Math.Max(apart, 1.15 * (a.Even + b.Even));
        var whole = a.Mass + b.Mass;
        var push = trait.Text("motion") == "orbit" ? whole * Merger.Circle(a.Mass / whole, b.Mass / whole, apart / whole) : 0;
        var pair = new StarPair(a, b, apart, new(0, push, 0), trait.Text("grid") switch { "coarse" => 64, "fine" => 112, _ => 80 }, trait.Text("display"));
        last = (trait, pair);
        return pair;
    }

    /// <summary>まだ動かしていない時に描く、2つの星の表面。</summary>
    public static Surface Preview(SceneObject node, Pose pose)
    {
        var pair = Of(node.Trait(TraitKeys.StarPair)!);
        return Merger.Draw(pose, RelativisticStar.Meter, [(pair.FirstPlace, _ => pair.First.Even), (pair.SecondPlace, _ => pair.Second.Even)]);
    }
}
