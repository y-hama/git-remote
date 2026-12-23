namespace UniPhys.Core;

/// <summary>合体する2つのブラックホールの、始めの並び。長さは GM/c²、質量は全質量 M、時間は GM/c³ を1とする単位で表す。</summary>
/// <param name="Unit">GM/c² の長さ [m]。</param>
/// <param name="Momentum">1つめのブラックホールの運動量。2つめは逆向き。</param>
public sealed record Merger(double Mass, double Unit, MergerHole First, MergerHole Second, Vector3D Momentum, int Cells, double Range)
{
    private const int rows = 32, columns = 64;
    private static readonly Lazy<SurfaceLayout> one = new(() => Balls(1)), two = new(() => Balls(2));

    /// <summary>軌道の種類が円の時の、2つのブラックホールが互いのまわりを回る速さの向きは、上（Z 軸の正の側）から見て反時計回り。</summary>
    public static Merger Of(Trait trait)
    {
        double first = trait.Real("first"), second = trait.Real("second"), apart = trait.Real("apart");
        var (a, b) = (first / (first + second), second / (first + second));
        var push = Circle(a, b, apart);
        return new(first + second, (first + second) * Units.GravitationalRadius,
            new(a, new(b * apart, 0, 0), trait.Real("firstSpin")), new(b, new(-a * apart, 0, 0), trait.Real("secondSpin")),
            trait.Text("motion") == "orbit" ? new(0, push, 0) : Vector3D.Zero,
            trait.Text("grid") switch { "coarse" => 64, "fine" => 112, _ => 80 }, 20);
    }

    /// <summary>円に近い軌道を回る2つの、互いに逆向きの運動量。ポスト・ニュートン近似（3次。Healy ほか 2017、ADM の座標）。</summary>
    /// <param name="a">1つめの質量。2つの和を 1 とする。</param>
    /// <param name="apart">間隔 [GM/c²]。</param>
    public static double Circle(double a, double b, double apart)
    {
        var (q, turn) = (a / b, 163 * Math.PI * Math.PI);
        var square = (42 * q * q + 41 * q + 42) / (16 * Math.Pow(1 + q, 2));
        var cube = (480 * (Math.Pow(q, 4) + 1) + (turn - 2636) * (q * q * q + q) + (2 * turn - 6128) * q * q) / (128 * Math.Pow(1 + q, 4));
        return a * b * Math.Sqrt(1 / apart) * (1 + 2 / apart + square / (apart * apart) + cube / (apart * apart * apart));
    }

    /// <summary>まだ動かしていない時に描く、2つの地平面。離れて止まっている時の大きさにする。</summary>
    public static Surface Preview(SceneObject node, Pose pose)
    {
        var merger = Of(node.Trait(TraitKeys.Merger)!);
        return Draw(pose, merger.Unit, [(merger.First.Position, _ => merger.First.Mass / 2), (merger.Second.Position, _ => merger.Second.Mass / 2)]);
    }

    /// <summary>中心と、向きごとの半径で表した、1つか2つの地平面。</summary>
    public static Surface Draw(Pose pose, double unit, IReadOnlyList<(Vector3D Center, Func<Vector3D, double> Radius)> horizons) =>
        new(horizons.Count == 1 ? one.Value : two.Value, [.. horizons.SelectMany(h => Enumerable.Range(0, (rows + 1) * columns).AsParallel().AsOrdered().Select(i =>
        {
            var (up, flat) = Math.SinCos(Math.PI * (i / columns / (double)rows - 0.5));
            var (sin, cos) = Math.SinCos(2 * Math.PI * (i % columns) / columns);
            var n = new Vector3D(flat * cos, flat * sin, up);
            return pose.Transform((h.Center + n * h.Radius(n)) * unit);
        }))]);

    private static SurfaceLayout Balls(int count)
    {
        var triangles = new List<(int, int, int)>();
        for (var ball = 0; ball < count; ball++)
            for (var row = 0; row < rows; row++)
                for (var column = 0; column < columns; column++)
                {
                    int At(int r, int c) => (ball * (rows + 1) + r) * columns + c % columns;
                    triangles.Add((At(row, column), At(row, column + 1), At(row + 1, column + 1)));
                    triangles.Add((At(row, column), At(row + 1, column + 1), At(row + 1, column)));
                }
        return new([.. triangles], [.. triangles], count * (rows + 1) * columns);
    }
}

/// <summary>合体する前のブラックホール1つ。</summary>
/// <param name="Spin">自転の速さ。1 が限界で、負なら軌道と逆向き。</param>
public sealed record MergerHole(double Mass, Vector3D Position, double Spin);
