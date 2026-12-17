using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;

namespace Env3D.Rendering;

public enum PrimitiveKind { Sphere = 0, Box = 1, Cylinder = 2, Capsule = 3, Plane = 4, Mesh = 5 }

/// <summary>描画プリミティブ (世界座標、倍精度)。描画器が物理モジュールの内部を知らずに描けるようにする (設計 01 §3.3)。</summary>
public sealed record RenderPrimitive(EntityId Entity, PrimitiveKind Kind, Transform World, double Radius, double HalfHeight, Vec3d HalfExtents,
    Vec3d Color, MeshAsset? Mesh = null, MaterialComponent? Material = null);

/// <summary>
/// シーン (Shape・Material・Transform) から描画プリミティブを作る (設計 03 §3 の ShapeRenderContributor)。
/// シーンの版 (Version) が変わったときだけ作り直す。
/// </summary>
public static class ScenePrimitives
{
    public static readonly Vec3d DefaultColor = new(0.8, 0.8, 0.8);

    public static IReadOnlyList<RenderPrimitive> Build(SceneDocument scene, MeshLibrary? meshes, Action<EntityId, string>? onError = null)
    {
        var list = new List<RenderPrimitive>();
        foreach (var e in scene.Entities)
        {
            var shape = e.GetComponent<ShapeComponent>(CommonComponents.Shape);
            if (shape is null || !SceneGraph.IsVisible(scene, e)) continue;
            try
            {
                var w = SceneGraph.WorldTransform(scene, e);
                var mat = e.GetComponent<MaterialComponent>(CommonComponents.Material);
                var color = mat?.BaseColor ?? DefaultColor;
                PrimitiveKind kind = shape.Kind switch
                {
                    "sphere" => PrimitiveKind.Sphere,
                    "box" => PrimitiveKind.Box,
                    "cylinder" => PrimitiveKind.Cylinder,
                    "capsule" => PrimitiveKind.Capsule,
                    "plane" => PrimitiveKind.Plane,
                    "mesh" => PrimitiveKind.Mesh,
                    _ => throw new ArgumentException($"未知の形状 {shape.Kind}"),
                };
                MeshAsset? mesh = null;
                if (kind == PrimitiveKind.Mesh)
                {
                    if (meshes is null || string.IsNullOrEmpty(shape.MeshPath)) throw new ArgumentException("メッシュのパスがありません");
                    mesh = meshes.Load(shape.MeshPath);
                }
                list.Add(new RenderPrimitive(e.Id, kind, w, shape.Radius, shape.HalfHeight, shape.HalfExtents, color, mesh, mat));
            }
            catch (Exception ex) when (ex is ArgumentException or IOException or FormatException or InvalidDataException or InvalidOperationException)
            {
                onError?.Invoke(e.Id, ex.Message);
            }
        }
        return list;
    }
}
