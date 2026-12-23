namespace UniPhys.Core;

/// <summary>「気体の星」の特性の値と、描き方。</summary>
/// <param name="Spin">自転の角速度 [rad/s]。向きは、オブジェクトの軸で測る。</param>
public sealed record GasStar(double Mass, double Radius, int Count, Vector3D Velocity, Vector3D Spin)
{
    /// <summary>比熱比。原子がばらばらになった、熱い気体の値。</summary>
    public const double Gamma = 5.0 / 3;
    /// <summary>太陽の半径 [m]。</summary>
    public const double Sun = 6.957e8;
    private static readonly Polytrope shape = new(Gamma);

    public static GasStar Of(Trait trait) =>
        new(trait.Real("mass"), trait.Real("radius"), (int)Math.Round(trait.Real("count")), trait.Vector("velocity"), trait.Vector("angularVelocity"));

    /// <summary>自分の重力で縮むか、散るのにかかる、おおよその時間 [s]。</summary>
    public double Moment => Math.Sqrt(Radius * Radius * Radius / (StarField.Gravity * Mass));

    /// <summary>まだ動かしていない時に描く、気体の粒。</summary>
    public static Surface Preview(SceneObject node, Pose pose)
    {
        var star = Of(node.Trait(TraitKeys.GasStar)!);
        return Draw(star, [.. shape.Points(star.Count).Select(p => pose.Transform(p * star.Radius))], []);
    }

    /// <summary>光る粒の集まり。クリックで選べるよう、粒の間隔くらいの球の当たり判定を付ける。</summary>
    /// <param name="heats">粒ごとの、始めに比べて熱を受けた割合。空なら、受けていない。</param>
    public static Surface Draw(GasStar star, Vector3D[] grains, double[] heats) =>
        new(new([], [], 0), grains) { Balls = [new(grains.Length, star.Radius * Math.Cbrt(1.0 / star.Count))], Shines = true, Tints = [.. heats.Select(Tint)] };

    /// <summary>熱を受けた気体を、物体の色から青白い色へ変える。</summary>
    private static Vector3D Tint(double heat)
    {
        var share = Math.Clamp(Math.Log10(Math.Max(heat, 1)) / 3, 0, 1);
        return new(0.35 - 0.1 * share, 0.35 + 0.2 * share, 0.35 + share);
    }
}
