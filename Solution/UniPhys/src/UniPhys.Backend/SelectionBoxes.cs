using UniPhys.Core;
using UniPhys.Physics;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>物体を囲む直方体。選択オブジェクトの枠と、範囲で囲んで選ぶ時の判定に使う。</summary>
public static class SelectionBoxes
{
    /// <summary>id の物体(グループは中の全部)を囲む直方体。形が無ければ null。</summary>
    public static (Vector3D Min, Vector3D Max)? Of(Scene scene, Guid id, Func<string, Mesh?> meshes)
    {
        if (!scene.Nodes.ContainsKey(id))
            return null;
        (Vector3D Min, Vector3D Max)? all = null;
        foreach (var node in scene.Subtree(id).OfType<SceneObject>())
            if (node.Trait(TraitKeys.Shape) is { } shape && (shape.Text("kind") != "mesh" || shape.Text("file").Length > 0)
                && BodyShape.Of(node, scene.WorldPose(node.Id), meshes) is { } body)
                all = all is { } a
                    ? (new(Math.Min(a.Min.X, body.Min.X), Math.Min(a.Min.Y, body.Min.Y), Math.Min(a.Min.Z, body.Min.Z)), new(Math.Max(a.Max.X, body.Max.X), Math.Max(a.Max.Y, body.Max.Y), Math.Max(a.Max.Z, body.Max.Z)))
                    : (body.Min, body.Max);
        return all;
    }

    /// <summary>
    /// 直方体 box を、ほかの物にめり込まない高さまで上げる量。上から置いた時と同じく、重なった物の上に載せる。
    /// except は、数えない物(置こうとしている物)。気体は重ねて置くので数えない。
    /// </summary>
    public static double Rise(Scene scene, (Vector3D Min, Vector3D Max) box, IReadOnlySet<Guid> except, Func<string, Mesh?> meshes)
    {
        const double touch = 1e-6;
        var others = scene.Nodes.Values.OfType<SceneObject>().Where(n => !except.Contains(n.Id) && n.Trait(TraitKeys.Gas) is null)
            .Select(n => Of(scene, n.Id, meshes)).OfType<(Vector3D Min, Vector3D Max)>()
            .Where(o => box.Min.X < o.Max.X - touch && box.Max.X > o.Min.X + touch && box.Min.Y < o.Max.Y - touch && box.Max.Y > o.Min.Y + touch)
            .OrderBy(o => o.Min.Z).ToList();
        var rise = 0.0;
        foreach (var o in others)
            if (box.Min.Z + rise < o.Max.Z - touch && box.Max.Z + rise > o.Min.Z + touch)
                rise = o.Max.Z - box.Min.Z;
        return rise;
    }

    /// <summary>
    /// 指した所に置くためのずれ。box は指した所に置いた時の直方体。ほかの物に重なる時は、同じ面の上で、指した所に最も近い空いた所にする。
    /// 近くに空きが無ければ、重なった物の上に載せる。
    /// </summary>
    public static Vector3D FreeNear(Scene scene, (Vector3D Min, Vector3D Max) box, IReadOnlySet<Guid> except, Func<string, Mesh?> meshes)
    {
        var rise = Rise(scene, box, except, meshes);
        if (rise == 0)
            return Vector3D.Zero;
        var size = box.Max - box.Min;
        var center = (box.Min + box.Max) * 0.5;
        // 置く面。指した所の高さに上の面がある物。無ければ床で、広さに限りが無い。
        var support = scene.Nodes.Values.OfType<SceneObject>().Where(n => !except.Contains(n.Id)).Select(n => Of(scene, n.Id, meshes)).OfType<(Vector3D Min, Vector3D Max)>()
            .Where(o => Math.Abs(o.Max.Z - box.Min.Z) < 1e-6 && center.X >= o.Min.X && center.X <= o.Max.X && center.Y >= o.Min.Y && center.Y <= o.Max.Y)
            .Select(o => ((Vector3D Min, Vector3D Max)?)o).FirstOrDefault();
        var step = Math.Max(size.X, size.Y) / 8;
        for (var ring = 1; ring <= 16 && step > 0; ring++)
            foreach (var offset in Enumerable.Range(0, 8 * ring).Select(i => Math.Tau * i / (8 * ring)).Select(a => new Vector3D(Math.Cos(a), Math.Sin(a), 0) * (ring * step)))
            {
                var at = center + offset;
                if (support is { } s && (at.X < s.Min.X || at.X > s.Max.X || at.Y < s.Min.Y || at.Y > s.Max.Y))
                    continue;
                if (Rise(scene, (box.Min + offset, box.Max + offset), except, meshes) == 0)
                    return new(Math.Round(offset.X, 2), Math.Round(offset.Y, 2), 0);
            }
        return new(0, 0, rise);
    }

    /// <summary>画面の範囲で囲んだ物。中心が範囲の中に写り、写る大きさが範囲より小さい物。床のように、囲んだ範囲より大きい物は選ばない。</summary>
    public static IEnumerable<Guid> Inside(Scene scene, Camera camera, int width, int height, double x0, double y0, double x1, double y1, Func<string, Mesh?> meshes)
    {
        var (left, right, top, bottom) = (Math.Min(x0, x1), Math.Max(x0, x1), Math.Min(y0, y1), Math.Max(y0, y1));
        var scale = camera.PixelSize(width, height) / 2;
        (double X, double Y)? Screen(Vector3D p)
        {
            var v = p - camera.Position;
            var depth = Vector3D.Dot(v, camera.Forward);
            return depth > 0 ? ((Vector3D.Dot(v, camera.Right) / depth / scale + width) / 2, (height - Vector3D.Dot(v, camera.Up) / depth / scale) / 2) : null;
        }
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            // 形の無い光源とカメラは、位置の点で判定する。
            var box = Of(scene, node.Id, meshes) ?? (scene.WorldPose(node.Id).Position, scene.WorldPose(node.Id).Position);
            if (Screen((box.Min + box.Max) * 0.5) is not { } center || center.X < left || center.X > right || center.Y < top || center.Y > bottom)
                continue;
            var corners = Enumerable.Range(0, 8).Select(i => Screen(new((i & 1) == 0 ? box.Min.X : box.Max.X, (i & 2) == 0 ? box.Min.Y : box.Max.Y, (i & 4) == 0 ? box.Min.Z : box.Max.Z))).ToList();
            if (corners.All(c => c is not null) && (corners.Max(c => c!.Value.X) - corners.Min(c => c!.Value.X)) * (corners.Max(c => c!.Value.Y) - corners.Min(c => c!.Value.Y)) <= (right - left) * (bottom - top))
                yield return node.Id;
        }
    }
}
