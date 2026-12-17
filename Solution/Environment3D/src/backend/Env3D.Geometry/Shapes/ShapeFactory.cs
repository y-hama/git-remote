using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;

namespace Env3D.Geometry.Shapes;

/// <summary>シーンの Shape コンポーネントから形状を作る。</summary>
public static class ShapeFactory
{
    public static readonly string[] Kinds = ["sphere", "box", "cylinder", "capsule", "plane", "mesh"];

    public static IShape Create(ShapeComponent c, MeshLibrary? meshes = null) => c.Kind switch
    {
        "sphere" => new SphereShape(Positive(c.Radius, "半径")),
        "box" => new BoxShape(new(Positive(c.HalfExtents.X, "半辺長 x"), Positive(c.HalfExtents.Y, "半辺長 y"), Positive(c.HalfExtents.Z, "半辺長 z"))),
        "cylinder" => new CylinderShape(Positive(c.Radius, "半径"), Positive(c.HalfHeight, "半高さ")),
        "capsule" => new CapsuleShape(Positive(c.Radius, "半径"), NonNegative(c.HalfHeight, "半高さ")),
        "plane" => new PlaneShape(),
        "mesh" => meshes is null || string.IsNullOrEmpty(c.MeshPath)
            ? throw new ArgumentException("メッシュのパスがありません")
            : new TriangleMeshShape(meshes.Load(c.MeshPath)),
        _ => throw new ArgumentException($"未知の形状 {c.Kind}"),
    };

    private static double Positive(double v, string name) => v > 0 && double.IsFinite(v) ? v : throw new ArgumentException($"{name}は正の値にしてください ({v})");
    private static double NonNegative(double v, string name) => v >= 0 && double.IsFinite(v) ? v : throw new ArgumentException($"{name}は 0 以上にしてください ({v})");

    /// <summary>不均一な拡大を許す形状か (設計 03 §1: box と mesh のみ)。</summary>
    public static bool AllowsNonUniformScale(string kind) => kind is "box" or "mesh";
}
