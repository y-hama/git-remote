namespace UniPhys.Core;

/// <summary>露出。描く時に光の量へ掛ける値。</summary>
/// <remarks>
/// 自動の時は、写真の入射光式の露出計（半球の受光部を上に向けたもの）と同じく、物のある所へ届く光の量から決める。
/// 反射率 18% の板が、写真の標準どおりの中間の灰色（光の量で 0.18）になる。画面に写っている物の明るさからは決めないので、
/// 視点を動かしても、画面、静止画、録画、学習のカメラのどれでも同じ値になり、明るさがちらつかない。
/// </remarks>
public static class Exposure
{
    /// <summary>自動の時に、光を正面から受ける反射率 100% の面を写す値。反射率 18% の板が 0.18 になる。</summary>
    private const double Target = 1;

    /// <summary>点の光源の強さを表す、面までの距離 [m]。</summary>
    public const double Reach = 5;

    public static double Of(Scene scene)
    {
        var chosen = Math.Pow(2, scene.View.ExposureStops);
        if (!scene.View.AutoExposure)
            return chosen;
        var objects = scene.Nodes.Values.OfType<SceneObject>().ToList();
        var lamps = objects.Where(n => n.Trait(TraitKeys.Light) is not null).Select(n =>
        {
            var lamp = n.Trait(TraitKeys.Light)!;
            var color = lamp.Vector("color") * lamp.Real("intensity");
            var pose = scene.WorldPose(n.Id);
            return (Level: 0.2126 * color.X + 0.7152 * color.Y + 0.0722 * color.Z, Far: lamp.Text("kind") == "directional", pose.Position, Toward: pose.Rotation.Rotate(Vector3D.UnitZ));
        }).ToList();
        var view = scene.View;
        // 周りから水平な面に届く分。晴れた空では、太陽の直射を受光部の向きに合わせて加える。
        var around = view.Surroundings switch
        {
            Surroundings.None => 0,
            Surroundings.Clear => (Daylight.SkyLux(view.SunElevation, view.Turbidity)
                + Daylight.SunLux(view.SunElevation, view.Turbidity) * Dome(Daylight.Toward(view.SunElevation, view.SunAzimuth))) * view.ClearScale / ViewSettings.LuxPerUnit,
            _ => view.SurroundingsLux / ViewSettings.LuxPerUnit,
        };
        // 物ごとの、中心に届く光の量。影は数えない。中央の値を代表にするので、光源のすぐそばの物に左右されない。
        var lit = objects.Where(n => n.Trait(TraitKeys.Shape) is not null && n.Trait(TraitKeys.Light) is null)
            .Select(n => scene.WorldPose(n.Id).Position)
            .Select(p => around + lamps.Sum(l => l.Far ? l.Level * Dome(l.Toward)
                : l.Level * Reach * Reach / Math.Max(Math.Pow((l.Position - p).Length, 2), 0.01) * Dome((l.Position - p).Normalized())))
            .Order().ToList();
        var level = lit.Count > 0 ? lit[lit.Count / 2] : around + lamps.Sum(l => l.Level);
        return level > 0 ? chosen * Math.Clamp(Target / level, 1.0 / 4096, 4096) : chosen;
    }

    /// <summary>上に向けた半球の受光部が、to の向きの光を受ける割合。真上が 1、水平が半分、真下が 0。</summary>
    private static double Dome(Vector3D to) => (1 + to.Z) / 2;
}
