using System.Text.Json;

namespace MulDimen.Core;

/// <summary>見る図形と、その動きと投影。</summary>
public sealed record Scene(Shape Shape, Motion Motion, Projection Projection)
{
    public static readonly Projection DefaultProjection = new(true, 2);

    public static Scene Default => new(Shapes.Create("hypercube", 4), new(4), DefaultProjection);
}

/// <summary>デモのファイル（*.muldimen.json）の読み込み。保存は M4 で作る。</summary>
public static class SceneFile
{
    private const int Version = 1;

    private sealed record Document(int Version, string Shape, int Dimension, ProjectionPart? Projection, TurnPart[]? Start, TurnPart[]? Spin);
    private sealed record ProjectionPart(bool Perspective, double Distance);
    /// <param name="Plane">回る平面。軸の名前を2つ並べる（"XW" は X から W へ）。</param>
    /// <param name="Degrees">角度。Spin では1秒あたり。</param>
    private sealed record TurnPart(string Plane, double Degrees);

    private static readonly JsonSerializerOptions Options = new(JsonSerializerDefaults.Web)
    {
        UnmappedMemberHandling = System.Text.Json.Serialization.JsonUnmappedMemberHandling.Disallow,
        ReadCommentHandling = JsonCommentHandling.Skip,
    };

    /// <exception cref="FormatException">読めない内容。理由は、そのまま画面に出せる文にする。</exception>
    public static Scene Parse(string json)
    {
        try
        {
            var d = JsonSerializer.Deserialize<Document>(json, Options) ?? throw new ArgumentException("中身が無い");
            if (d.Version != Version)
                throw new ArgumentException($"対応していない版（{d.Version}）");
            var shape = Shapes.Create(d.Shape ?? "", d.Dimension);
            var motion = new Motion(d.Dimension);
            foreach (var (a, b, radians) in Turns(d.Start))
                motion = motion.Turn(a, b, radians, 0);
            foreach (var (a, b, radians) in Turns(d.Spin))
                motion = motion.WithSpeed(a, b, radians, 0);
            var projection = d.Projection is { } p ? new Projection(p.Perspective, p.Distance) : Scene.DefaultProjection;
            if (projection.Distance is not (>= Projection.MinDistance and <= Projection.MaxDistance))
                throw new ArgumentException($"投影の視点の距離は {Projection.MinDistance} から {Projection.MaxDistance} まで");
            return new(shape, motion, projection);
        }
        catch (Exception e) when (e is JsonException or ArgumentException)
        {
            throw new FormatException($"デモのファイルを読めない: {e.Message}", e);
        }
    }

    private static IEnumerable<(int, int, double)> Turns(TurnPart[]? turns) =>
        (turns ?? []).Select(t => t.Plane is { Length: 2 } plane
            ? (Axes.Parse(plane[..1]), Axes.Parse(plane[1..]), t.Degrees * Math.PI / 180)
            : throw new ArgumentException($"回る平面「{t.Plane}」は、軸の名前を2つ並べて書く"));
}
