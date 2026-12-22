using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>シーンに置いた「場の断面」。面の上の点を選び、調べた場を色の濃さに直す。</summary>
public sealed class FieldSections
{
    /// <summary>自動の時、面の中でこの割合の点が、最も濃い色より弱くなる。磁石や導線のすぐそばだけが強いので、最大値は使わない。</summary>
    private const double share = 0.97;

    /// <summary>長い辺に並べる矢印の数。</summary>
    private const int arrows = 24;
    /// <summary>矢印を消す弱さ。最も濃い色の強さに対する、桁の数。</summary>
    private const double decades = 3;

    private static readonly SurfaceLayout none = new([], [], 0);

    private sealed class Section
    {
        public required Guid Id { get; init; }
        public required Pose Pose { get; init; }
        public required double Width { get; init; }
        public required double Height { get; init; }
        public required int X { get; init; }
        public required int Y { get; init; }
        public required bool Electric { get; init; }
        public required string Component { get; init; }
        public required bool Automatic { get; init; }
        public required Vector3D[] Points { get; init; }
        /// <summary>矢印の数と、その真ん中の点。矢印を出さなければ点は空。</summary>
        public required (int X, int Y, Vector3D[] Points) Arrows { get; init; }
        public double Full { get; set; }
    }

    private readonly Section[] sections;

    /// <param name="spacing">調べる点の間隔 [m]。0 なら、長い辺を most 等分する。</param>
    /// <param name="most">1つの辺に並べる点の、最大の数。</param>
    public FieldSections(Scene scene, double spacing = 0, int most = 128)
    {
        sections = [.. Nodes(scene).Select(node =>
        {
            var trait = node.Trait(TraitKeys.FieldSlice)!;
            var (pose, width, height, electric) = (scene.WorldPose(node.Id), trait.Real("width"), trait.Real("height"), trait.Text("quantity") == "electric");
            var step = Math.Max(spacing, Math.Max(width, height) / (most - 1));
            int Count(double length) => Math.Max(2, (int)Math.Ceiling(length / step - 1e-9) + 1);
            var (nx, ny) = (Count(width), Count(height));
            var full = trait.Real(electric ? "fullElectric" : "fullMagnetic");
            var gap = Math.Max(width, height) / arrows;
            var (ax, ay) = (Math.Max(1, (int)Math.Round(width / gap)), Math.Max(1, (int)Math.Round(height / gap)));
            return new Section
            {
                Id = node.Id, Pose = pose, Width = width, Height = height, X = nx, Y = ny, Electric = electric, Component = trait.Text("component"), Automatic = full == 0, Full = full,
                Points = [.. Enumerable.Range(0, nx * ny).Select(i => pose.Transform(new(width * ((double)(i % nx) / (nx - 1) - 0.5), height * ((double)(i / nx) / (ny - 1)- 0.5), 0)))],
                Arrows = (ax, ay, trait.Text("arrows") == "hide" ? [] : [.. Enumerable.Range(0, ax * ay).Select(i => pose.Transform(new(width * ((i % ax + 0.5) / ax - 0.5), height * ((i / ax + 0.5) / ay - 0.5), 0)))]),
            };
        })];
    }

    private static IEnumerable<SceneObject> Nodes(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.FieldSlice) is not null);

    public bool Any => sections.Length > 0;
    public bool AnyElectric => sections.Any(s => s.Electric);

    /// <summary>断面の四隅。</summary>
    public static IEnumerable<Vector3D> Corners(Scene scene) => Nodes(scene).SelectMany(n =>
    {
        var (pose, trait) = (scene.WorldPose(n.Id), n.Trait(TraitKeys.FieldSlice)!);
        return new[] { (-1, -1), (1, -1), (-1, 1), (1, 1) }.Select(c => pose.Transform(new(c.Item1 * trait.Real("width") / 2, c.Item2 * trait.Real("height") / 2, 0)));
    });

    /// <param name="field">点の並びと、電場かどうかから、場を返す。計算していない場では null。</param>
    public ImmutableDictionary<Guid, Surface> Look(Func<Vector3D[], bool, Vector3D[]?> field)
    {
        var looks = ImmutableDictionary.CreateBuilder<Guid, Surface>();
        foreach (var s in sections)
        {
            if (field(s.Points, s.Electric) is not { } found)
                continue;
            var axis = s.Component switch { "x" => Vector3D.UnitX, "y" => Vector3D.UnitY, "z" => Vector3D.UnitZ, _ => Vector3D.Zero };
            var signed = axis != Vector3D.Zero;
            axis = s.Pose.Rotation.Rotate(axis);
            // 電流の輪や点の電荷のちょうど上では、場の強さが決まらない。限りなく強いとみなす。
            var values = Array.ConvertAll(found, v => (signed ? Vector3D.Dot(v, axis) : v.Length) is var a && double.IsNaN(a) ? double.PositiveInfinity : a);
            if (s.Automatic)
            {
                // 時刻ごとに濃さの基準が変わると、強さの変化が見えない。今までの最大を使う。
                var order = values.Select(Math.Abs).Order().ToArray();
                s.Full = Math.Max(s.Full, order[(int)(share * (order.Length - 1))]);
            }
            looks[s.Id] = new(none, []) { Slice = new(s.Pose, s.Width, s.Height, s.X, s.Y, Array.ConvertAll(values, v => s.Full > 0 ? (float)Math.Clamp(v / s.Full, -1, 1) : 0f), s.Full, signed) { Arrows = Needles(s, field) } };
        }
        return looks.ToImmutable();
    }

    private static FieldArrows? Needles(Section s, Func<Vector3D[], bool, Vector3D[]?> field)
    {
        if (s.Arrows.Points.Length == 0 || field(s.Arrows.Points, s.Electric) is not { } found)
            return null;
        var (across, up) = (s.Pose.Rotation.Rotate(Vector3D.UnitX), s.Pose.Rotation.Rotate(Vector3D.UnitY));
        return new(s.Arrows.X, s.Arrows.Y, Array.ConvertAll(found, v =>
        {
            var strength = v.Length;
            if (!(strength > 0 && double.IsFinite(strength) && s.Full > 0))
                return (0f, 0f, 0f);
            return ((float)(Vector3D.Dot(v, across) / strength), (float)(Vector3D.Dot(v, up) / strength), (float)Math.Clamp(1 + Math.Log10(strength / s.Full) / decades, 0, 1));
        }));
    }
}
