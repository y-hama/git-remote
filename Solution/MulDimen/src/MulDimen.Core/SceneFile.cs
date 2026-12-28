using System.Text.Json;

namespace MulDimen.Core;

/// <summary>見る図形と、その動きと投影。</summary>
/// <param name="Home">「姿勢を戻す」で戻る姿勢。</param>
/// <param name="FrontView">1、2番目の軸の平面を、真正面から遠近なしで見る。</param>
public sealed record Scene(Shape Shape, double[,] Home, Motion Motion, Projection Projection, bool FrontView)
{
    /// <summary>図形を選んだ時の始め方。4次元までは立体として、5次元以上は模様の見える向きを正面から見る。</summary>
    public static Scene For(Shape shape)
    {
        var flat = shape.Dimension > 4;
        var home = flat ? shape.Symmetric.Pose : Rotation.Identity(shape.Dimension);
        return new(shape, home, new(home), new(!flat, 2), flat);
    }

    public static Scene Default => For(Shapes.Create("hypercube", 4));
}

/// <summary>デモのファイル（*.muldimen.json）の読み込み。保存は M4 で作る。</summary>
public static class SceneFile
{
    private const int Version = 1;

    private sealed record Document(int Version, string Shape, int? Dimension, ProjectionPart? Projection, bool? FrontView, bool Symmetric, TurnPart[]? Start, TurnPart[]? Spin, GlidePart? Glide);
    /// <summary>始めの姿勢から、対称に見える姿勢へ動く時刻（秒）。</summary>
    private sealed record GlidePart(double Begin, double End);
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
            var scene = Scene.For(shape);
            var motion = new Motion(d.Symmetric ? shape.Symmetric.Pose : Rotation.Identity(shape.Dimension));
            foreach (var (a, b, radians) in Turns(d.Start))
                motion = motion.Turn(a, b, radians, 0);
            foreach (var (a, b, radians) in Turns(d.Spin))
                motion = motion.WithSpeed(a, b, radians, 0);
            var home = motion.At(0);
            if (d.Glide is { } glide)
            {
                if (d.Spin is { Length: > 0 })
                    throw new ArgumentException("spin と glide は、一緒に使えない");
                if (glide.Begin < 0 || glide.End > Clock.MaxTime)
                    throw new ArgumentException($"glide の時刻は 0 から {Clock.MaxTime} まで");
                motion = motion.GlideTo(shape.Symmetric.Pose, glide.Begin, glide.End);
            }
            var projection = d.Projection is { } p ? new Projection(p.Perspective, p.Distance) : scene.Projection;
            if (projection.Distance is not (>= Projection.MinDistance and <= Projection.MaxDistance))
                throw new ArgumentException($"投影の視点の距離は {Projection.MinDistance} から {Projection.MaxDistance} まで");
            return new(shape, home, motion, projection, d.FrontView ?? scene.FrontView);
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
