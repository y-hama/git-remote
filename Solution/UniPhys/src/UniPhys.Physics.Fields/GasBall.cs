using System.Collections.Concurrent;
using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>自分の重力とつり合って止まっている、気体の球を表す粒の並び。球の質量、半径、重力定数を1とする。</summary>
/// <param name="Points">粒の位置。どの粒も同じ質量。</param>
/// <param name="Shape">気体の球の理論（ポリトロープ）。</param>
/// <param name="Softening">粒どうしの引力を丸める長さ。</param>
public sealed record GasBall(Vector3D[] Points, Polytrope Shape, double Softening)
{
    /// <summary>つり合いを探す間の、球の表面での重力の深さ。光速より十分遅ければ、値によらない。</summary>
    private const double depth = 1e-6;
    private static readonly ConcurrentDictionary<(double, int), GasBall> made = new();

    /// <summary>およそ count 個の粒の球。格子から始めて、揺れを止めながら動かし、粒がつり合う場所を探す。一度作ったものは使い回す。</summary>
    public static GasBall Of(double gamma, int count) => made.GetOrAdd((gamma, count), key =>
    {
        var shape = new Polytrope(key.Item1);
        var points = shape.Points(key.Item2);
        // 中心での粒の間隔の 0.8 倍。粒の広がりの中の引力を、粒の形に合わせて弱めたのに近い。
        var soft = 0.8 * Math.Cbrt(1 / (points.Length * shape.Center));
        // 圧力 = Stiffness × 密度^γ の係数は、質量と半径の比で決まる。
        var stiffness = shape.Stiffness * Math.Pow(depth, 2 - key.Item1);
        var solver = new GasBallSolver([.. points.Select(p => new GasGrain(depth / points.Length, p, Vector3D.Zero, stiffness))], key.Item1, soft);
        var time = 1 / Math.Sqrt(depth);
        for (var turn = 0; turn < 60; turn++)
        {
            solver.Advance(0.05 * time, frozen: true);
            solver.Calm(0.7);
        }
        var settled = solver.Read();
        var middle = settled.Aggregate(Vector3D.Zero, (sum, s) => sum + s.State.Position) * (1.0 / points.Length);
        return new(([.. settled.Select(s => s.State.Position - middle)]), shape, soft);
    });

    /// <summary>質量 mass、半径 radius の星を、全体が同じ速度で動くように置く。単位は GasGrain と同じ。</summary>
    /// <param name="center">Kerr–Schild 座標での中心。</param>
    /// <param name="flow">4元速度の、下付きの空間成分。</param>
    /// <param name="spin">自転の角速度。星と一緒に動く人が測る。</param>
    public IEnumerable<GasGrain> Place(double mass, double radius, Vector3D center, Vector3D flow, Vector3D spin, KerrSpace? space)
    {
        var (f, l) = space is { } hole ? hole.Pull(center, hole.Radius(center)) : (0, Vector3D.Zero);
        var ruler = GasBallSolver.Ruler(f, l, flow);
        var stiffness = Shape.Stiffness * Math.Pow(mass, 2 - Shape.Gamma) * Math.Pow(radius, 3 * Shape.Gamma - 4);
        foreach (var p in Points)
        {
            // 星と一緒に動く人の測る位置から、座標の位置を逆に解く。
            var z = p.Z * radius / ruler.ZZ;
            var y = (p.Y * radius - ruler.YZ * z) / ruler.YY;
            var x = (p.X * radius - ruler.XY * y - ruler.XZ * z) / ruler.XX;
            var turn = Vector3D.Cross(spin, p * radius);
            // 上付きの速度のずれは Lᵀ·turn で下付きになる。
            var move = new Vector3D(ruler.XX * turn.X, ruler.XY * turn.X + ruler.YY * turn.Y, ruler.XZ * turn.X + ruler.YZ * turn.Y + ruler.ZZ * turn.Z);
            yield return new(mass / Points.Length, center + new Vector3D(x, y, z), flow + move, stiffness);
        }
    }
}
