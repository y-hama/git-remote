using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;

namespace Env3D.Rendering;

public enum PrimitiveKind { Sphere = 0, Box = 1, Cylinder = 2, Capsule = 3, Plane = 4, Mesh = 5 }

/// <summary>描画プリミティブ (世界座標、倍精度)。描画器が物理モジュールの内部を知らずに描けるようにする (設計 01 §3.3)。</summary>
public sealed record RenderPrimitive(EntityId Entity, PrimitiveKind Kind, Transform World, double Radius, double HalfHeight, Vec3d HalfExtents,
    Vec3d Color, MeshAsset? Mesh = null, MaterialComponent? Material = null, ShapeComponent? Shape = null, EmissionComponent? Emission = null);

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
                if (mat is null && e.Components.TryGetValue("FluidVolume", out var fluid)) mat = LiquidMaterial(fluid);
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
                var emission = e.GetComponent<EmissionComponent>(CommonComponents.Emission);
                list.Add(new RenderPrimitive(e.Id, kind, w, shape.Radius, shape.HalfHeight, shape.HalfExtents, color, mesh, mat, shape, emission));
            }
            catch (Exception ex) when (ex is ArgumentException or IOException or FormatException or InvalidDataException or InvalidOperationException)
            {
                onError?.Invoke(e.Id, ex.Message);
            }
        }
        return list;
    }

    /// <summary>
    /// 材質を指定していない液体 (S09-T06) の材質: 透明 (透過 1)、滑らか、屈折率は種類から (水 1.333、油 1.47、グリセリン 1.473。20 ℃・589 nm)。
    /// 液体の表面は物理側がメッシュにして渡す (FluidState の ISurfaceState)。気体は null (粒子の表示のまま)。
    /// </summary>
    public static MaterialComponent? LiquidMaterial(System.Text.Json.JsonElement fluidVolume)
    {
        string kind = fluidVolume.ValueKind == System.Text.Json.JsonValueKind.Object && fluidVolume.TryGetProperty("fluid", out var f) && f.ValueKind == System.Text.Json.JsonValueKind.String
            ? f.GetString() ?? "water" : "water";
        double? ior = kind switch { "water" or "custom" => 1.333, "oil" => 1.47, "glycerin" => 1.473, _ => null };
        return ior is { } n ? new MaterialComponent { BaseColor = new Vec3d(0.9, 0.96, 1.0), Roughness = 0.02, Transmission = 1, Ior = n } : null;
    }
}

public enum LightKind { Directional = 0, Point = 1, Spot = 2, Sphere = 3 }

/// <summary>
/// 描画用の光源 (世界座標、倍精度、物理単位)。Direction は光の進む向き (局所 -Y)。
/// Color はスペクトル (強さ 1) の画面の色 (リアルタイム用)、Spec はパストレース用のスペクトル (設計 04 §10)。
/// </summary>
public sealed record RenderLight(EntityId Entity, LightKind Kind, Vec3d Position, Vec3d Direction, Vec3d Color,
    double Irradiance, double Power, double Radiance, double Radius, double AngularRadiusDeg, double InnerAngleDeg, double OuterAngleDeg,
    SpectrumSpec? Spec = null)
{
    /// <summary>光源が 1 つもないときの確認用の平行光 (S02〜S04-T02 の仮の光と同じ向き)。</summary>
    public static RenderLight Fallback { get; } = new(default, LightKind.Directional, Vec3d.Zero,
        -new Vec3d(0.42, 0.85, 0.32).Normalized(), new Vec3d(1, 1, 1), 1000, 0, 0, 0, 0.27, 0, 0);
}

/// <summary>描画の環境 (光源・露出など)。SceneDirectory は発光の画像の相対パスの基準。</summary>
public sealed record RenderEnvironment(IReadOnlyList<RenderLight> Lights, RenderSettingsDocument Settings, string? SceneDirectory = null)
{
    public static RenderEnvironment Default { get; } = new([RenderLight.Fallback], new RenderSettingsDocument());

    /// <summary>シーンから作る。見えない光源は除く。光源も発光する物体もなく DefaultLight なら確認用の光を入れる。</summary>
    public static RenderEnvironment Build(SceneDocument scene, string? sceneDirectory = null)
    {
        var lights = new List<RenderLight>();
        foreach (var e in scene.Entities)
        {
            var l = e.GetComponent<LightComponent>(CommonComponents.Light);
            if (l is null || !SceneGraph.IsVisible(scene, e)) continue;
            var w = SceneGraph.WorldTransform(scene, e);
            var kind = l.Kind switch
            {
                "point" => LightKind.Point,
                "spot" => LightKind.Spot,
                "sphere" => LightKind.Sphere,
                _ => LightKind.Directional,
            };
            SpectrumSpec spec;
            try { spec = SpectrumSpec.From(l); }
            catch (FormatException) { continue; }   // 読めない表の光源は光らない (Inspector の入力時に確かめる)
            lights.Add(new RenderLight(e.Id, kind, w.Position, w.Rotation.Rotate(new Vec3d(0, -1, 0)).Normalized(), Spectra.Rgb(spec),
                l.Irradiance, l.Power, l.Radiance, l.Radius, l.AngularRadiusDeg, l.InnerAngleDeg, l.OuterAngleDeg, spec));
        }
        bool anyEmitter = scene.Entities.Any(e => e.Components.ContainsKey(CommonComponents.Emission) && e.Components.ContainsKey(CommonComponents.Shape)
            && SceneGraph.IsVisible(scene, e) && (e.GetComponent<EmissionComponent>(CommonComponents.Emission)?.Radiance ?? 0) > 0);
        if (lights.Count == 0 && !anyEmitter && scene.Render.DefaultLight) lights.Add(RenderLight.Fallback);
        return new RenderEnvironment(lights, scene.Render, sceneDirectory);
    }
}
