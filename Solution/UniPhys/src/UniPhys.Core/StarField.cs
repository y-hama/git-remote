namespace UniPhys.Core;

/// <summary>星の集まりの、時刻0での星の並び。画面の下見と、計算の始めの両方に使う。</summary>
public static class StarField
{
    /// <summary>太陽の質量 [kg]。</summary>
    public const double Sun = 1.98847e30;
    /// <summary>1光年 [m]。</summary>
    public const double LightYear = 9.4607304725808e15;
    /// <summary>Plummer 球の、半分の質量が入る半径 ÷ 式の中の大きさ。</summary>
    private const double plummerHalf = 1.3047660265;
    /// <summary>厚さの無い指数関数の円盤の、半分の質量が入る半径 ÷ 式の中の大きさ。</summary>
    private const double diskHalf = 1.6783469900;
    /// <summary>円盤の厚さと、暗黒物質の広がり。どちらも円盤の大きさを1とする。</summary>
    private const double thickness = 0.1, halo = 3;
    /// <summary>分布から除く、外側のごくわずかな質量。</summary>
    private const double kept = 0.999, keptHalo = 0.95;
    /// <summary>円盤が自分の重力で崩れないための、速さのばらつき（Toomre の Q）。1より大きければ、輪の形の崩れは起きない。</summary>
    private const double stability = 1.3;

    /// <summary>星の1つ。Dark は、光らない暗黒物質を表す点。</summary>
    public readonly record struct Point(double Mass, Vector3D Position, Vector3D Velocity, bool Dark);

    /// <summary>つり合った星団（Plummer 球）。重力定数、全質量、式の中の大きさを1とする。位置と速度を、分布の式から引く（Aarseth–Hénon–Wielen 1974）。</summary>
    public static Point[] Cluster(int count, int seed)
    {
        var dice = new Random(seed);
        var stars = new Point[count];
        for (var i = 0; i < count; i++)
        {
            // 内側にある質量の割合を等間隔に取り、星の数による偏りを減らす。
            var r = PlummerRadius((i + 0.5) / count * kept);
            double share;
            do
                share = dice.NextDouble();
            while (0.1 * dice.NextDouble() > share * share * Math.Pow(1 - share * share, 3.5));
            stars[i] = new(1.0 / count, Any(dice, r), Any(dice, share * Math.Sqrt(2) * Math.Pow(1 + r * r, -0.25)), false);
        }
        return Center(stars);
    }

    /// <summary>特性の値から作った、点の並び。SI 単位で、物体の中心を原点とし、物体の軸に沿う。</summary>
    /// <param name="moving">速度も求める。下見では要らない。</param>
    public static Point[] Of(SceneObject node, bool moving = true)
    {
        var trait = node.Trait(TraitKeys.Stars)!;
        var (count, seed) = (Count(trait).Seen, node.Id.GetHashCode());
        var (mass, radius) = (trait.Real("mass"), trait.Real("radius"));
        var (points, size) = trait.Text("kind") == "disk" ? (Disk(count, trait.Real("dark"), seed, moving), radius / diskHalf) : (Cluster(count, seed), radius / plummerHalf);
        var speed = Math.Sqrt(Gravity * mass / size);
        return [.. points.Select(p => new Point(p.Mass * mass, p.Position * size, p.Velocity * speed, p.Dark))];
    }

    /// <summary>重力定数 [m³/(kg·s²)]。</summary>
    public const double Gravity = 6.67430e-11;

    /// <summary>見える点と、暗黒物質を表す点の数。</summary>
    public static (int Seen, int Dark) Count(Trait stars)
    {
        var count = (int)Math.Round(stars.Real("count"));
        return (count, stars.Text("kind") == "disk" && stars.Real("dark") > 0 ? count : 0);
    }

    /// <summary>星がすれ違う時の力を丸める長さ。星の間隔より短く、強くはじき合わないだけ長くする。</summary>
    public static double Softening(Trait stars)
    {
        var count = stars.Real("count");
        return stars.Text("kind") == "disk" ? stars.Real("radius") / diskHalf * Math.Pow(count, -0.28) : stars.Real("radius") / plummerHalf / Math.Sqrt(count);
    }

    /// <summary>まだ動かしていないシーンに描く、星の集まり、宇宙の始まりの並び、合体するブラックホール、中性子星、ぶつかる中性子星、気体の星。どれも無ければ null。</summary>
    public static IReadOnlyDictionary<Guid, Surface>? Preview(Scene scene)
    {
        Dictionary<Guid, Surface>? result = null;
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Stars) is not null))
        {
            var pose = scene.WorldPose(node.Id);
            (result ??= [])[node.Id] = Draw(node, [.. Of(node, false).Where(p => !p.Dark).Select(p => pose.Transform(p.Position))]);
        }
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Universe) is not null))
            (result ??= [])[node.Id] = UniverseField.Preview(node, scene.WorldPose(node.Id));
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Merger) is not null))
            (result ??= [])[node.Id] = Merger.Preview(node, scene.WorldPose(node.Id));
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(n => n.Trait(TraitKeys.NeutronStar) is not null))
            (result ??= [])[node.Id] = NeutronStar.Preview(node, scene.WorldPose(node.Id));
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(n => n.Trait(TraitKeys.StarPair) is not null))
            (result ??= [])[node.Id] = StarPair.Preview(node, scene.WorldPose(node.Id));
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(n => n.Trait(TraitKeys.GasStar) is not null))
            (result ??= [])[node.Id] = GasStar.Preview(node, scene.WorldPose(node.Id));
        return result;
    }

    /// <summary>光る点の集まり。クリックで選べるよう、星の間隔くらいの球の当たり判定を付ける。</summary>
    public static Surface Draw(SceneObject node, Vector3D[] stars) =>
        new(empty, stars) { Balls = [new(stars.Length, node.Trait(TraitKeys.Stars)!.Real("radius") / Math.Sqrt(stars.Length))], Shines = true };

    private static readonly SurfaceLayout empty = new([], [], 0);

    private static double PlummerRadius(double inside) => 1 / Math.Sqrt(Math.Pow(inside, -2.0 / 3) - 1);

    private static Vector3D Any(Random dice, double length)
    {
        var (z, angle) = (2 * dice.NextDouble() - 1, 2 * Math.PI * dice.NextDouble());
        var side = Math.Sqrt(1 - z * z);
        return length * new Vector3D(side * Math.Cos(angle), side * Math.Sin(angle), z);
    }

    private static Point[] Center(Point[] stars)
    {
        var (center, drift) = (Vector3D.Zero, Vector3D.Zero);
        foreach (var s in stars)
            (center, drift) = (center + s.Position * s.Mass, drift + s.Velocity * s.Mass);
        return [.. stars.Select(s => s with { Position = s.Position - center, Velocity = s.Velocity - drift })];
    }

    /// <summary>
    /// 銀河の円盤。重力定数、暗黒物質も含めた全質量、円盤の式の中の大きさを1とする。星は指数関数の円盤、暗黒物質は Plummer 球に並べる。
    /// </summary>
    /// <remarks>速さのばらつきは、力のつり合いの式（Jeans の式）を満たす正規分布で近似する（Hernquist 1993）。</remarks>
    private static Point[] Disk(int count, double dark, int seed, bool moving)
    {
        var dice = new Random(seed);
        var share = 1 - dark;
        var places = new Vector3D[count];
        for (var i = 0; i < count; i++)
        {
            var (inside, low, high) = ((i + 0.5) / count * kept, 0.0, 20.0);
            for (var k = 0; k < 50; k++)
                if (Inside((low + high) / 2) < inside)
                    low = (low + high) / 2;
                else
                    high = (low + high) / 2;
            var angle = 2 * Math.PI * dice.NextDouble();
            places[i] = new(low * Math.Cos(angle), low * Math.Sin(angle), thickness * Math.Atanh(1.998 * dice.NextDouble() - 0.999));
        }
        var hidden = new Vector3D[dark > 0 ? count : 0];
        for (var i = 0; i < hidden.Length; i++)
            hidden[i] = Any(dice, halo * PlummerRadius((i + 0.5) / count * keptHalo));
        var points = new Point[count + hidden.Length];
        if (!moving)
        {
            for (var i = 0; i < points.Length; i++)
                points[i] = i < count ? new(share / count, places[i], default, false) : new(dark / count, hidden[i - count], default, true);
            return Center(points);
        }

        // 半径ごとの引力。円盤の分は、並べた星から直に足して、向きで平均する。
        const int rings = 200, sides = 12;
        const double step = 0.1, soft = 0.1;
        var pull = new double[rings + 1];
        Parallel.For(1, rings + 1, k =>
        {
            var (r, sum) = (k * step, 0.0);
            for (var s = 0; s < sides; s++)
            {
                var (y, x) = Math.SinCos(2 * Math.PI * s / sides);
                foreach (var p in places)
                {
                    var (dx, dy) = (p.X - r * x, p.Y - r * y);
                    var d2 = dx * dx + dy * dy + p.Z * p.Z + soft * soft;
                    sum -= (dx * x + dy * y) / (d2 * Math.Sqrt(d2));
                }
            }
            pull[k] = sum / sides * share / count + dark * Held(r) / (r * r);
        });
        double At(double[] table, double r)
        {
            var place = Math.Min(r / step, rings - 1e-9);
            var k = (int)place;
            return table[k] + (table[k + 1] - table[k]) * (place - k);
        }
        // 角速度の2乗と、円から少しずれた星が揺れる振動数の2乗。
        var turn = pull.Select((g, k) => k == 0 ? 0 : Math.Max(g, 1e-9) / (k * step)).ToArray();
        turn[0] = turn[1];
        var sway = turn.Select((w, k) => Math.Clamp(4 * w + k * step * (turn[Math.Min(k + 1, rings)] - turn[Math.Max(k - 1, 0)]) / (Math.Min(k + 1, rings) - Math.Max(k - 1, 0)) / step, w, 4 * w)).ToArray();

        double Gauss() => Math.Sqrt(-2 * Math.Log(1 - dice.NextDouble())) * Math.Cos(2 * Math.PI * dice.NextDouble());
        for (var i = 0; i < count; i++)
        {
            var p = places[i];
            var r = Math.Sqrt(p.X * p.X + p.Y * p.Y);
            var (w2, k2, dense) = (At(turn, r), At(sway, r), share * Math.Exp(-r) / (2 * Math.PI));
            var circle = r * Math.Sqrt(w2);
            var spread = Math.Min(stability * 3.36 * dense / Math.Sqrt(k2), 0.5 * Math.Sqrt(At(pull, Math.Max(r, 1)) * Math.Max(r, 1)));
            var around = Math.Sqrt(Math.Max(0, circle * circle + spread * spread * (1 - k2 / (4 * w2) - 2 * r)));
            var (vr, vt, vz) = (spread * Gauss(), around + spread * Math.Sqrt(k2 / (4 * w2)) * Gauss(), Math.Sqrt(Math.PI * dense * thickness) * Gauss());
            var (x, y) = r > 0 ? (p.X / r, p.Y / r) : (1, 0);
            points[i] = new(share / count, p, new(vr * x - vt * y, vr * y + vt * x, vz), false);
        }

        // 暗黒物質は、円盤の質量を球にならした引力とつり合う速さにする。
        const int shells = 2000;
        const double width = 0.05;
        var (warm, deep) = (new double[shells + 1], new double[shells + 1]);
        (warm[shells], deep[shells]) = (0, 1 / (shells * width));
        for (var k = shells - 1; k >= 0; k--)
        {
            var r = (k + 0.5) * width;
            var g = (dark * Held(r) + share * Inside(r)) / (r * r);
            (warm[k], deep[k]) = (warm[k + 1] + Thin(r) * g * width, deep[k + 1] + g * width);
        }
        for (var i = 0; i < hidden.Length; i++)
        {
            var r = hidden[i].Length;
            var k = Math.Min((int)(r / width), shells);
            var (spread, escape) = (Math.Sqrt(warm[k] / Thin(r)), Math.Sqrt(2 * deep[k]));
            Vector3D v;
            do
                v = new Vector3D(Gauss(), Gauss(), Gauss()) * spread;
            while (v.Length > 0.95 * escape);
            points[count + i] = new(dark / count, hidden[i], v, true);
        }
        return Center(points);

        static double Inside(double r) => 1 - (1 + r) * Math.Exp(-r);
        static double Held(double r) => Math.Pow(r * r / (r * r + halo * halo), 1.5) / keptHalo is var m && m < 1 ? m : 1;
        static double Thin(double r) => Math.Pow(1 + r * r / (halo * halo), -2.5);
    }
}
