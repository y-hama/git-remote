namespace UniPhys.Core;

/// <summary>自由カメラの操作。入力は画面上の移動量 [画素]。</summary>
public static class FreeCameraControl
{
    /// <summary>注視点を中心に回る。画面の短辺いっぱいのドラッグで半回転する。</summary>
    public static FreeCamera Orbit(FreeCamera c, double dx, double dy, int shortSide)
    {
        var k = Math.PI / shortSide;
        return c with
        {
            Azimuth = Math.IEEERemainder(c.Azimuth - dx * k, 2 * Math.PI),
            Elevation = Math.Clamp(c.Elevation + dy * k, -Math.PI / 2, Math.PI / 2),
        };
    }

    /// <summary>注視点にある物が、ポインタに付いて動くように平行移動する。</summary>
    public static FreeCamera Pan(FreeCamera c, double dx, double dy, int shortSide)
    {
        var k = 2 * Math.Tan(c.Fov / 2) * c.Distance / shortSide;
        var (sa, ca) = Math.SinCos(c.Azimuth);
        var (se, ce) = Math.SinCos(c.Elevation);
        var right = new Vector3D(-sa, ca, 0);
        var up = new Vector3D(-se * ca, -se * sa, ce);
        return c with { Target = c.Target - right * (dx * k) + up * (dy * k) };
    }

    /// <summary>向きを変えずに、見ている方向へ前後に、画面の右方向へ左右に動く。右と、前（画面の上方向）へ動く量を画素で渡す。</summary>
    public static FreeCamera Walk(FreeCamera c, double dx, double dy, int shortSide)
    {
        var k = 2 * Math.Tan(c.Fov / 2) * c.Distance / shortSide;
        var (sa, ca) = Math.SinCos(c.Azimuth);
        var (se, ce) = Math.SinCos(c.Elevation);
        var right = new Vector3D(-sa, ca, 0);
        var forward = new Vector3D(-ce * ca, -ce * sa, -se);
        return c with { Target = c.Target + right * (dx * k) - forward * (dy * k) };
    }

    /// <summary>注視点までの距離を変える。steps が正なら近づく。</summary>
    public static FreeCamera Zoom(FreeCamera c, double steps, SceneScale scale)
    {
        var unit = Units.CharacteristicLength(scale);
        // マクロでは、中性子星から銀河の集まりまでを見る。
        var farthest = scale == SceneScale.Macro ? 1e18 : 1e6;
        return c with { Distance = Math.Clamp(c.Distance * Math.Pow(0.9, steps), (scale == SceneScale.Macro ? 1e-9 : 1e-3) * unit, farthest * unit) };
    }

    /// <summary>向きを変えずに、物体の全体が画面に収まる所へ動く。</summary>
    public static FreeCamera Fit(FreeCamera c, Scene scene, Guid id)
    {
        var parts = scene.Subtree(id).OfType<SceneObject>().Select(n => (scene.WorldPose(n.Id).Position, Reach: Reach(n))).ToArray();
        if (parts.Length == 0)
            return c;
        var middle = parts.Aggregate(Vector3D.Zero, (sum, p) => sum + p.Position) * (1.0 / parts.Length);
        var reach = parts.Max(p => (p.Position - middle).Length + p.Reach);
        return c with { Target = middle, Distance = 1.1 * (reach > 0 ? reach : Units.CharacteristicLength(scene.Scale)) / Math.Sin(Math.Min(c.Fov, 3) / 2) };
    }

    /// <summary>物体の中心から端までの、おおよその長さ。形が無ければ 0。</summary>
    private static double Reach(SceneObject node)
    {
        if (node.Trait(TraitKeys.Stars) is { } stars)
            return 2.5 * stars.Real("radius");
        if (node.Trait(TraitKeys.GasStar) is { } gas)
            return 1.5 * gas.Real("radius");
        if (node.Trait(TraitKeys.Jet) is { } jet)
            return jet.Real("length") * jet.Real("radius");
        if (node.Trait(TraitKeys.Plasma) is { } plasma)
            return 0.6 * plasma.Real("size");
        if (node.Trait(TraitKeys.Universe) is { } universe)
            return universe.Real("radius");
        if (node.Trait(TraitKeys.Merger) is { } merger)
            return 0.8 * Merger.Of(merger).Range * Merger.Of(merger).Unit;
        if (node.Trait(TraitKeys.NeutronStar) is { } star)
            return 1.6 * NeutronStar.Of(star).Star.Even * RelativisticStar.Meter;
        if (node.Trait(TraitKeys.StarPair) is { } two)
            return StarPair.Of(two).Range * RelativisticStar.Meter;
        if (node.Trait(TraitKeys.Shape) is not { } shape)
            return 0;
        var size = shape.Text("kind") switch
        {
            "sphere" => shape.Real("radius"),
            "box" => shape.Vector("size").Length / 2,
            "cylinder" or "cone" => Math.Sqrt(shape.Real("radius") * shape.Real("radius") + shape.Real("height") * shape.Real("height") / 4),
            "torus" => shape.Real("majorRadius") + shape.Real("minorRadius"),
            _ => Units.CharacteristicLength(SceneScale.Normal),
        };
        return size * Math.Max(Math.Abs(node.Scale.X), Math.Max(Math.Abs(node.Scale.Y), Math.Abs(node.Scale.Z)));
    }
}
