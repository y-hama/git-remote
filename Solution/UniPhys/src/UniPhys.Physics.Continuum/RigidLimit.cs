using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>物体を剛体（硬さ → ∞）とみなしてよいかを、見込まれる変形の大きさで決める。</summary>
public static class RigidLimit
{
    /// <summary>変形が物体の大きさのこの割合より小さければ、剛体とみなす。</summary>
    public const double Bound = 0.01;

    /// <summary>自分の重さによる変形 ÷ 物体の大きさ。</summary>
    /// <remarks>
    /// 平らな面に載った球のつぶれ（ヘルツの理論）(δ/R)^1.5 = πρgR/E* と、両端で支えた板のたわみ 5ρgL⁴/(32ET²) ÷ 長さ L の、大きい方。
    /// </remarks>
    public static double OfWeight(ContinuumBody body, BodyShape shape, double gravity)
    {
        var side = shape.Max - shape.Min;
        var (load, thick, length) = (body.Material.Density * gravity, 2 * shape.HalfThickness, Math.Max(side.X, Math.Max(side.Y, side.Z)));
        return Math.Max(Math.Pow(Math.PI * load * shape.HalfThickness / Stiffness(body), 2.0 / 3), 5.0 / 32 * load * length * length * length / (body.Material.Young * thick * thick));
    }

    /// <summary>自分の引力で縮む変形 ÷ 大きさ。同じ体積の球の、中心の圧力 (2π/3)Gρ²R² ÷ ヤング率。</summary>
    public static double OfOwnPull(ContinuumBody body, double mass)
    {
        return Newton.Squeeze(mass, body.Material.Density) / body.Material.Young;
    }

    /// <summary>平らな剛体に速さ speed でぶつかった球の、最も縮んだ時の変形 ÷ 半径（ヘルツの理論）: (δ/R)^2.5 = (5π/4)ρv²/E*。</summary>
    public static double OfImpact(ContinuumBody body, double speed) => Math.Pow(1.25 * Math.PI * body.Material.Density * speed * speed / Stiffness(body), 0.4);

    /// <summary>時刻0の配置と速度から、物体 index がぶつかりうる最大の速さを見積もる。大きめに見積もる。</summary>
    /// <remarks>一様な重力が無ければ、まっすぐ進んで近づく相手だけを数える。あれば、最も低い相手の上まで落ちる分も加える。物体どうしの引力は数えない。</remarks>
    public static double FastestImpact(IReadOnlyList<(ContinuumBody Body, BodyShape Shape)> all, int index, Vector3D gravity)
    {
        var (body, shape) = all[index];
        var (g, down) = (gravity.Length, gravity.Normalized());
        var fastest = 0.0;
        for (var i = 0; i < all.Count; i++)
        {
            if (i == index)
                continue;
            var (other, form) = all[i];
            var (apart, radius) = (shape.Center - form.Center, Radius(shape) + Radius(form));
            var speed = Drift(body, shape) - Drift(other, form);
            // 回っている物体は、角がさらに速くぶつかる。
            var turning = Turning(body, shape) + Turning(other, form);
            if (g == 0)
            {
                var time = speed == Vector3D.Zero ? 0 : Math.Max(0, -Vector3D.Dot(apart, speed) / Vector3D.Dot(speed, speed));
                if ((apart + speed * time).Length > radius)
                    continue;
                fastest = Math.Max(fastest, speed.Length + turning);
                continue;
            }
            var height = Math.Max(0, Lowest(form, -down) - Lowest(shape, down));
            fastest = Math.Max(fastest, Math.Sqrt(Vector3D.Dot(speed, speed) + 2 * g * height) + turning);
        }
        return fastest;

        // 向き way に最も進んだ点の、down 向きの座標。
        double Lowest(BodyShape s, Vector3D way)
        {
            var p = new Vector3D(way.X > 0 ? s.Max.X : s.Min.X, way.Y > 0 ? s.Max.Y : s.Min.Y, way.Z > 0 ? s.Max.Z : s.Min.Z);
            return Vector3D.Dot(p, down);
        }
    }

    /// <summary>引力と電気の力で引き合う物体が、触れ合うほど近づいた時の動きを追える時間刻み。落ちる時間 √(r³/GM) の 1/100。</summary>
    /// <remarks>重い物体では、弾性波が格子1つを進む間に落ちてしまうので、弾性波だけから刻みを決められない。</remarks>
    public static double LongestStep(IReadOnlyList<(ContinuumBody Body, BodyShape Shape)> all)
    {
        var sizes = all.Select(b =>
        {
            const int n = 16;
            var side = b.Shape.Max - b.Shape.Min;
            var filled = Enumerable.Range(0, n * n * n).Count(i => b.Shape.Contains(b.Shape.Min + new Vector3D(side.X * (i % n + 0.5) / n, side.Y * (i / n % n + 0.5) / n, side.Z * (i / (n * n) + 0.5) / n)));
            var volume = side.X * side.Y * side.Z * Math.Max(1, filled) / (n * n * n);
            return (Mass: volume * b.Body.Material.Density, Radius: Math.Cbrt(3 * volume / (4 * Math.PI)), b.Body.Charge, b.Body.Fixed);
        }).ToArray();
        var step = double.PositiveInfinity;
        for (var a = 0; a < sizes.Length; a++)
        for (var b = a + 1; b < sizes.Length; b++)
        {
            var (x, y) = (sizes[a], sizes[b]);
            var pull = (x.Fixed || y.Fixed ? 0 : Newton.Constant * (x.Mass + y.Mass))
                + Math.Abs(x.Charge * y.Charge) / (4 * Math.PI * Fields.Electromagnetism.Permittivity) * ((x.Fixed ? 0 : 1 / x.Mass) + (y.Fixed ? 0 : 1 / y.Mass));
            if (pull > 0)
                step = Math.Min(step, 0.01 * Math.Sqrt(Math.Pow(x.Radius + y.Radius, 3) / pull));
        }
        return step;
    }

    private static double Stiffness(ContinuumBody body) => body.Material.Young / (1 - body.Material.Poisson * body.Material.Poisson);
    private static double Radius(BodyShape s) => (s.Max - s.Min).Length / 2;
    private static Vector3D Drift(ContinuumBody body, BodyShape s) => body.Fixed ? Vector3D.Zero : body.Velocity(s.Center);

    private static double Turning(ContinuumBody body, BodyShape s)
    {
        if (body.Fixed || s.Exact?.Shape.Form.Kind == SolidKind.Sphere)
            return 0;
        var still = body.Velocity(s.Center);
        return new[] { Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ }.Max(a => (body.Velocity(s.Center + a * Radius(s)) - still).Length);
    }
}
