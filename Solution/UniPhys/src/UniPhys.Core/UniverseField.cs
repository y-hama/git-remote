using System.Runtime.CompilerServices;

namespace UniPhys.Core;

/// <summary>膨張する宇宙から切り取った球の、始まりの物質の並び。密度のわずかなむらを、観測に合う強さで付ける。</summary>
/// <remarks>規則正しい格子の点を、むらに応じてずらす（Zel'dovich 近似）。むらの強さは、暗黒物質のある宇宙の式（Bardeen ほか 1986）で決める。</remarks>
public sealed class UniverseField
{
    private const double tilt = 0.965;
    private static readonly ConditionalWeakTable<Trait, UniverseField> made = [];

    private UniverseField(Trait trait)
    {
        Radius = trait.Real("radius");
        Space = new(trait.Real("hubble"), trait.Real("matter"), trait.Real("darkEnergy"));
        Start = 1 / (1 + trait.Real("redshift"));
        var side = Math.Max(4, (int)Math.Round(Math.Cbrt(trait.Real("count") * 6 / Math.PI)));
        Spacing = 2 * Radius / side;
        var shifts = trait.Real("lumps") > 0 ? Shifts(side, trait.Real("lumps")) : new Vector3D[side * side * side];
        var (places, moves) = (new List<Vector3D>(), new List<Vector3D>());
        for (var i = 0; i < shifts.Length; i++)
        {
            var p = (new Vector3D(i % side, i / side % side, i / side / side) + Vector3D.One * (0.5 - side / 2.0)) * Spacing;
            if (p.Length <= Radius)
            {
                places.Add(p);
                moves.Add(shifts[i]);
            }
        }
        // 全体がそろって動く分は除き、重心を球の中心に置く。
        var drift = moves.Aggregate(Vector3D.Zero, (sum, m) => sum + m) * (1.0 / moves.Count);
        (Places, Moves) = ([.. places], [.. moves.Select(m => m - drift)]);
        PointMass = Space.Density * Spacing * Spacing * Spacing;
    }

    /// <summary>特性の値から作る。同じ特性なら、前に作ったものを返す。</summary>
    public static UniverseField Of(Trait trait) => made.GetValue(trait, t => new(t));

    public Cosmology Space { get; }
    /// <summary>今の半径 [m]。</summary>
    public double Radius { get; }
    /// <summary>始まりの倍率。</summary>
    public double Start { get; }
    /// <summary>点の間隔の、今の値 [m]。</summary>
    public double Spacing { get; }
    public double PointMass { get; }
    /// <summary>むらの無い時の位置と、むらによるずれ。どちらも、膨張を除いた、今の大きさでの値 [m]。</summary>
    public Vector3D[] Places { get; }
    public Vector3D[] Moves { get; }

    /// <summary>倍率 a の時の位置（膨張を除いた値）。むらが小さい間だけ正しい。</summary>
    public Vector3D[] At(double a)
    {
        var grown = Space.Growth(a);
        return [.. Places.Select((p, i) => p + Moves[i] * grown)];
    }

    /// <summary>まだ動かしていないシーンに描く、始まりの並び。</summary>
    public static Surface Preview(SceneObject node, Pose pose)
    {
        var trait = node.Trait(TraitKeys.Universe)!;
        var field = Of(trait);
        var places = field.At(field.Start);
        return Draw(field, places, [.. places.Select(p => pose.Transform(p * (trait.Text("display") == "pattern" ? 1 : field.Start)))]);
    }

    /// <summary>物質が濃く集まった所ほど、明るく白い点で描く。</summary>
    /// <param name="spread">膨張を除いた位置。濃さを求めるのに使う。</param>
    /// <param name="shown">画面に出す位置（ワールド座標）。</param>
    public static Surface Draw(UniverseField field, Vector3D[] spread, Vector3D[] shown) => new(empty, shown)
    {
        Balls = [new(shown.Length, field.Spacing / 2)], Shines = true,
        Tints = [.. field.Densities(spread).Select(d =>
        {
            var bright = 0.35 * Math.Pow(Math.Max(d, 0.05), 0.5);
            var white = Math.Clamp(Math.Log10(Math.Max(d, 1)) / 1.7, 0, 1);
            return new Vector3D(1 + white, 1 + 0.5 * white, 1) * Math.Min(bright, 2.5);
        })],
    };

    /// <summary>点ごとの、まわりの物質の濃さ。平均を1とする。点を、点の間隔と同じ幅の升目に分けて数え、間を補う。</summary>
    private double[] Densities(Vector3D[] places)
    {
        var side = 2 * (int)Math.Ceiling(1.2 * Radius / Spacing) + 2;
        var cells = new float[side * side * side];
        double Walk(Vector3D p, bool add)
        {
            var (x, y, z) = (p.X / Spacing + side / 2.0 - 0.5, p.Y / Spacing + side / 2.0 - 0.5, p.Z / Spacing + side / 2.0 - 0.5);
            // 範囲の外へ出た点は、まわりに何も無いとみなす。
            if (!(x >= 0 && y >= 0 && z >= 0 && x < side - 1 && y < side - 1 && z < side - 1))
                return 0;
            var (i, j, k, sum) = ((int)x, (int)y, (int)z, 0.0);
            for (var c = 0; c < 8; c++)
            {
                var share = ((c & 1) == 0 ? 1 - x + i : x - i) * ((c & 2) == 0 ? 1 - y + j : y - j) * ((c & 4) == 0 ? 1 - z + k : z - k);
                ref var cell = ref cells[((k + (c >> 2)) * side + j + (c >> 1 & 1)) * side + i + (c & 1)];
                if (add)
                    cell += (float)share;
                sum += cell * share;
            }
            return sum;
        }
        foreach (var p in places)
            Walk(p, true);
        return [.. places.Select(p => Walk(p, false))];
    }

    private static readonly SurfaceLayout empty = new([], [], 0);

    /// <summary>むらの強さの2乗を、波の細かさ k [1/m] ごとに求める。倍率は後で合わせる。</summary>
    private double Power(double k)
    {
        // h は、ハッブル定数 ÷ 100 km/s/Mpc。
        var h = Space.Rate(1) * Cosmology.Megaparsec / 1e5;
        var q = k * Cosmology.Megaparsec / (Math.Max(Space.Matter, 0.01) * h * h);
        var passed = q < 1e-6 ? 1 : Math.Log(1 + 2.34 * q) / (2.34 * q) * Math.Pow(1 + 3.89 * q + Math.Pow(16.1 * q, 2) + Math.Pow(5.46 * q, 3) + Math.Pow(6.71 * q, 4), -0.25);
        return Math.Pow(k * Cosmology.Megaparsec, tilt) * passed * passed;
    }

    /// <summary>格子の点ごとの、今まで同じ割合で育った時のずれ。</summary>
    /// <param name="strength">半径 8 Mpc/h の球で平均した密度のむら σ8。</param>
    private Vector3D[] Shifts(int side, double strength)
    {
        var h = Space.Rate(1) * Cosmology.Megaparsec / 1e5;
        var ball = 8 / h * Cosmology.Megaparsec;
        var sum = 0.0;
        const int parts = 2000;
        for (var i = 0; i < parts; i++)
        {
            var k = Math.Exp(Math.Log(1e-4) + (i + 0.5) / parts * Math.Log(1e6)) / Cosmology.Megaparsec;
            var x = k * ball;
            var window = 3 * (Math.Sin(x) - x * Math.Cos(x)) / (x * x * x);
            sum += Power(k) * window * window * k * k * k / (2 * Math.PI * Math.PI) * Math.Log(1e6) / parts;
        }
        var scale = strength * strength / sum;

        var dice = new Random(7);
        var total = side * side * side;
        var noise = new (double Re, double Im)[total];
        for (var i = 0; i < total; i++)
            noise[i] = (Math.Sqrt(-2 * Math.Log(1 - dice.NextDouble())) * Math.Cos(2 * Math.PI * dice.NextDouble()), 0);
        Transform(noise, side, -1);
        var result = new Vector3D[total];
        var length = side * Spacing;
        for (var axis = 0; axis < 3; axis++)
        {
            var part = new (double Re, double Im)[total];
            for (var i = 0; i < total; i++)
            {
                double Wave(int n) => 2 * n == side ? double.NaN : 2 * Math.PI / length * (2 * n < side ? n : n - side);
                var (kx, ky, kz) = (Wave(i % side), Wave(i / side % side), Wave(i / side / side));
                var k2 = kx * kx + ky * ky + kz * kz;
                // 半波長が格子の間隔と同じ波は、向きが決まらないので省く。
                if (!(k2 > 0))
                    continue;
                var weight = Math.Sqrt(Power(Math.Sqrt(k2)) * scale / (Spacing * Spacing * Spacing)) * (axis == 0 ? kx : axis == 1 ? ky : kz) / k2 / total;
                part[i] = (-noise[i].Im * weight, noise[i].Re * weight);
            }
            Transform(part, side, 1);
            for (var i = 0; i < total; i++)
                result[i] += (axis == 0 ? Vector3D.UnitX : axis == 1 ? Vector3D.UnitY : Vector3D.UnitZ) * part[i].Re;
        }
        return result;
    }

    /// <summary>3方向のフーリエ変換。格子が小さいので、向きごとに式のとおりに足す。</summary>
    private static void Transform((double Re, double Im)[] values, int side, int sign)
    {
        var turns = Enumerable.Range(0, side).Select(i => Math.SinCos(sign * 2 * Math.PI * i / side)).ToArray();
        for (var axis = 0; axis < 3; axis++)
        {
            var step = axis == 0 ? 1 : axis == 1 ? side : side * side;
            Parallel.For(0, side * side, line =>
            {
                var first = axis == 0 ? line * side : axis == 1 ? line / side * side * side + line % side : line;
                var row = new (double Re, double Im)[side];
                for (var k = 0; k < side; k++)
                {
                    double re = 0, im = 0;
                    for (int x = 0, turn = 0; x < side; x++, turn = (turn + k) % side)
                    {
                        var v = values[first + x * step];
                        var (s, c) = turns[turn];
                        (re, im) = (re + v.Re * c - v.Im * s, im + v.Re * s + v.Im * c);
                    }
                    row[k] = (re, im);
                }
                for (var k = 0; k < side; k++)
                    values[first + k * step] = row[k];
            });
        }
    }
}
