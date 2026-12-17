using Env3D.Core.Ids;
using Env3D.Core.Mathematics;

namespace Env3D.Core.Scene;

/// <summary>
/// 親子関係の計算。EntityDocument.Transform は親に対する相対 (局所) の配置 (Unity と同じ)。
/// 世界の拡大は成分ごとの積で近似する (回転した親の不均一拡大は斜めのゆがみを表せない。Unity の lossyScale と同じ扱い)。
/// </summary>
public static class SceneGraph
{
    public static Transform Compose(Transform parent, Transform child) => new(
        parent.TransformPoint(child.Position),
        (parent.Rotation * child.Rotation).Normalized(),
        new Vec3d(parent.Scale.X * child.Scale.X, parent.Scale.Y * child.Scale.Y, parent.Scale.Z * child.Scale.Z));

    /// <summary>Compose(parent, x) = world となる x (親の逆変換)。拡大は成分ごとの比。</summary>
    public static Transform Relative(Transform parent, Transform world)
    {
        var inv = parent.Rotation.Conjugate;
        var d = inv.Rotate(world.Position - parent.Position);
        var s = parent.Scale;
        return new Transform(
            new Vec3d(d.X / s.X, d.Y / s.Y, d.Z / s.Z),
            (inv * world.Rotation).Normalized(),
            new Vec3d(world.Scale.X / s.X, world.Scale.Y / s.Y, world.Scale.Z / s.Z));
    }

    /// <summary>世界座標での配置。親の連鎖をたどる (循環していれば例外)。</summary>
    public static Transform WorldTransform(SceneDocument scene, EntityDocument e)
    {
        var t = e.Transform;
        var seen = new HashSet<EntityId> { e.Id };
        var p = e.Parent;
        while (p is { } pid)
        {
            if (!seen.Add(pid)) throw new InvalidOperationException($"親子関係が循環しています (エンティティ {pid})");
            var parent = scene.Find(pid);
            if (parent is null) break;
            t = Compose(parent.Transform, t);
            p = parent.Parent;
        }
        return t;
    }

    /// <summary>非表示の親を持つものは非表示。</summary>
    public static bool IsVisible(SceneDocument scene, EntityDocument e)
    {
        for (EntityDocument? cur = e; cur is not null; cur = cur.Parent is { } p ? scene.Find(p) : null)
        {
            if (!cur.Visible) return false;
            if (cur.Parent == cur.Id) break;
        }
        return true;
    }
}
