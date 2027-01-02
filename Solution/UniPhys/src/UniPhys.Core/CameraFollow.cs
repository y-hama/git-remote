namespace UniPhys.Core;

/// <summary>動く物を追う表示。カメラの向きと距離は変えず、注視点を、追う物が配置から動いた分だけずらす。</summary>
public static class CameraFollow
{
    /// <summary>追う物が、配置の場所から動いた量。追わない時と、追う物が無い時は 0。</summary>
    public static Vector3D Offset(Scene placed, Scene shown, Guid? selected)
    {
        if (!placed.View.Follow || placed.View.ActiveCamera is not null)
            return Vector3D.Zero;
        var target = selected is { } id && placed.Nodes.ContainsKey(id) ? id
            : placed.View.FollowTarget is { } kept && placed.Nodes.ContainsKey(kept) ? kept : placed.Nodes.Values.OfType<SceneObject>()
            .Where(o => o.Trait(TraitKeys.Dynamics) is { } d && d.Text("model") != "fixed")
            .OrderBy(o => o.Name, StringComparer.Ordinal).ThenBy(o => o.Id).Select(o => (Guid?)o.Id).FirstOrDefault();
        return target is { } found && shown.Nodes.ContainsKey(found) ? shown.WorldPose(found).Position - placed.WorldPose(found).Position : Vector3D.Zero;
    }

    /// <summary>表示するシーンの自由カメラを、追う分だけ動かす。</summary>
    public static Scene Apply(Scene placed, Scene shown, Guid? selected) => Offset(placed, shown, selected) is var by && by == Vector3D.Zero ? shown
        : shown with { View = shown.View with { FreeCamera = shown.View.FreeCamera with { Target = shown.View.FreeCamera.Target + by } } };
}
