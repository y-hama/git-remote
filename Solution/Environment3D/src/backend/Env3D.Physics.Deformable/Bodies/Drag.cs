using System.Text.Json;
using Env3D.Core.Mathematics;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 引っ張り操作の状態 (設計 05 §3.4)。つかんだ点と、カメラに垂直な面上のマウスの位置 (目標) をばね拘束で結ぶ。
/// 剛体は物体に固定した点 (局所座標)、変形体は当たった三角形の 3 頂点 (重心座標の重み) をつかむ。
/// </summary>
public sealed class DragState
{
    public int Rigid = -1;
    public Vec3d Local;
    public int[] Nodes = [];
    public double[] Weights = [];
    public Vec3d PlanePoint, PlaneNormal, Target;
    /// <summary>ばね定数 (N/m)。</summary>
    public double Stiffness;

    public DragState Clone() => new()
    {
        Rigid = Rigid, Local = Local, Nodes = Nodes, Weights = Weights,
        PlanePoint = PlanePoint, PlaneNormal = PlaneNormal, Target = Target, Stiffness = Stiffness,
    };

    /// <summary>光線と、つかんだ点を通りカメラ向きに垂直な面の交点。面と平行なら目標を変えない。</summary>
    public void Aim(Vec3d origin, Vec3d dir)
    {
        double dn = Vec3d.Dot(dir, PlaneNormal);
        if (Math.Abs(dn) < 1e-9) return;
        double t = Vec3d.Dot(PlanePoint - origin, PlaneNormal) / dn;
        if (t > 0 && double.IsFinite(t)) Target = origin + dir * t;
    }

    public double[] ToArray() =>
    [
        Rigid, Local.X, Local.Y, Local.Z, PlanePoint.X, PlanePoint.Y, PlanePoint.Z, PlaneNormal.X, PlaneNormal.Y, PlaneNormal.Z,
        Target.X, Target.Y, Target.Z, Stiffness, Nodes.Length, .. Nodes.Select(n => (double)n), .. Weights,
    ];

    public static DragState FromArray(double[] a)
    {
        int k = (int)a[14];
        return new DragState
        {
            Rigid = (int)a[0], Local = new(a[1], a[2], a[3]), PlanePoint = new(a[4], a[5], a[6]), PlaneNormal = new(a[7], a[8], a[9]),
            Target = new(a[10], a[11], a[12]), Stiffness = a[13],
            Nodes = [.. a.Skip(15).Take(k).Select(v => (int)v)], Weights = [.. a.Skip(15 + k).Take(k)],
        };
    }
}

/// <summary>物体を光線で選ぶ (実行中の姿勢で)。剛体は符号付き距離をたどり、変形体は表面の三角形と交差させる。</summary>
internal static class BodyRay
{
    public static DragState? Pick(BodiesState b, Vec3d origin, Vec3d dir)
    {
        dir = dir.Normalized();
        double best = double.PositiveInfinity;
        DragState? hit = null;
        for (int i = 0; i < b.Count; i++)
        {
            var shape = b.Shapes[i];
            if (!ShapeSdf.HasSdf(shape) || shape.Kind == "plane" || b.InvMass[i] <= 0) continue;
            // 局所座標で球面追跡
            var q = b.Rotation[i];
            var lo = q.Conjugate.Rotate(origin - b.Position[i]); var ld = q.Conjugate.Rotate(dir);
            double t = 0, size = b.Size(i);
            for (int it = 0; it < 256 && t < best; it++)
            {
                double d = ShapeSdf.Distance(shape, lo + ld * t, out _);
                if (d < 1e-6 * Math.Max(size, 1e-3)) { best = t; hit = new DragState { Rigid = i, Local = lo + ld * t }; break; }
                t += d;
                if (t > 1e6) break;
            }
        }
        var soft = b.Soft;
        foreach (var body in soft.Bodies)
        {
            var s = body.Surface;
            for (int f = 0; f + 2 < s.Length; f += 3)
            {
                var a = soft.X[s[f]]; var e1 = soft.X[s[f + 1]] - a; var e2 = soft.X[s[f + 2]] - a;
                // Möller–Trumbore
                var p = Vec3d.Cross(dir, e2);
                double det = Vec3d.Dot(e1, p);
                if (Math.Abs(det) < 1e-300) continue;
                double inv = 1 / det;
                var tv = origin - a;
                double u = Vec3d.Dot(tv, p) * inv;
                if (u < 0 || u > 1) continue;
                var qv = Vec3d.Cross(tv, e1);
                double v = Vec3d.Dot(dir, qv) * inv;
                if (v < 0 || u + v > 1) continue;
                double t = Vec3d.Dot(e2, qv) * inv;
                if (t <= 0 || t >= best) continue;
                best = t;
                hit = new DragState { Nodes = [s[f], s[f + 1], s[f + 2]], Weights = [1 - u - v, u, v] };
            }
        }
        if (hit is null) return null;
        var point = origin + dir * best;
        hit.PlanePoint = point; hit.Target = point;
        return hit;
    }

    /// <summary>つかんだ物体の質量。</summary>
    public static double MassOf(BodiesState b, DragState d)
    {
        if (d.Rigid >= 0) return b.Mass[d.Rigid];
        foreach (var body in b.Soft.Bodies)
            if (d.Nodes[0] >= body.NodeStart && d.Nodes[0] < body.NodeStart + body.NodeCount) return body.Mass;
        return 1;
    }
}

/// <summary>
/// 引っ張り操作のコマンド (cmd.drag.begin / move / end)。光線をそのまま記録し、選択と目標の計算は物理スレッドで行うので、
/// 操作履歴の再生で同じ結果になる。
/// </summary>
public sealed class DragCommand(string phase, Vec3d origin, Vec3d direction, Vec3d forward, double stiffness = 0) : ISimCommand
{
    public const string Begin = "cmd.drag.begin", Move = "cmd.drag.move", End = "cmd.drag.end";
    /// <summary>ばね定数を指定しないときの固有振動数 (Hz)。k = m (2π f)²。</summary>
    public const double DefaultFrequency = 2;

    public string Type { get; } = phase switch
    {
        "begin" or Begin => Begin, "move" or Move => Move, "end" or End => End,
        _ => throw new ArgumentException($"引っ張りの段階が不正です ({phase})"),
    };
    public bool AffectsPhysics => true;
    public Vec3d Origin => origin;
    public Vec3d Direction => direction;

    public void Apply(SimulationState state, CommandContext ctx)
    {
        if (!state.Modules.TryGetValue(BodiesModule.ModuleIdValue, out var m) || m is not BodiesState b) return;
        switch (Type)
        {
            case Begin:
                var d = BodyRay.Pick(b, origin, direction);
                if (d is not null)
                {
                    d.PlaneNormal = forward.Normalized();
                    double f = 2 * Math.PI * DefaultFrequency;
                    d.Stiffness = stiffness > 0 ? stiffness : BodyRay.MassOf(b, d) * f * f;
                }
                b.Drag = d;
                break;
            case Move:
                b.Drag?.Aim(origin, direction.Normalized());
                break;
            default:
                b.Drag = null;
                break;
        }
    }

    public JsonElement SerializePayload() => JsonSerializer.SerializeToElement(new Payload(
        [origin.X, origin.Y, origin.Z], [direction.X, direction.Y, direction.Z], [forward.X, forward.Y, forward.Z], stiffness));

    public static DragCommand FromPayload(string type, JsonElement e)
    {
        var p = e.Deserialize<Payload>() ?? throw new InvalidDataException("引っ張りの記録が読めません");
        static Vec3d V(double[] a) => a.Length == 3 ? new(a[0], a[1], a[2]) : throw new InvalidDataException("ベクトルが不正です");
        return new DragCommand(type, V(p.Origin), V(p.Direction), V(p.Forward), p.Stiffness);
    }

    private sealed record Payload(double[] Origin, double[] Direction, double[] Forward, double Stiffness);

    internal sealed class Handler(string type) : ICommandHandler
    {
        public string CommandType => type;
        public ISimCommand Create(JsonElement payload) => FromPayload(type, payload);
    }
}

/// <summary>引っ張りのばね拘束 (XPBD、サブステップごとに λ を 0 から)。</summary>
internal static class DragSolver
{
    public static void Solve(BodiesState b, double h, bool[] corrected)
    {
        var d = b.Drag;
        if (d is null || !(d.Stiffness > 0)) return;
        double alpha = 1 / (d.Stiffness * h * h);
        if (d.Rigid >= 0)
        {
            int i = d.Rigid;
            var p = ContactSolver.FromBody(b, i, d.Local);
            var delta = d.Target - p;
            double len = delta.Length;
            if (len < 1e-300) return;
            var n = delta * (1 / len);
            var r = p - b.Position[i];
            double w = ContactSolver.W(b, i, r, n);
            double dl = len / (w + alpha);
            ContactSolver.ApplyPositional(b, i, r, n * dl);
            corrected[i] = true;
        }
        else
        {
            var soft = b.Soft;
            var p = Vec3d.Zero; double w = 0;
            for (int k = 0; k < d.Nodes.Length; k++)
            {
                p += soft.X[d.Nodes[k]] * d.Weights[k];
                w += d.Weights[k] * d.Weights[k] * soft.InvMass[d.Nodes[k]];
            }
            var delta = d.Target - p;
            double len = delta.Length;
            if (len < 1e-300 || w <= 0) return;
            var dl = delta * (1 / (w + alpha));
            for (int k = 0; k < d.Nodes.Length; k++)
                soft.X[d.Nodes[k]] += dl * (d.Weights[k] * soft.InvMass[d.Nodes[k]]);
        }
    }

    /// <summary>
    /// つかんだ点の速度を減衰させる (臨界減衰、ω = √(k/m))。ばねだけだと手を止めても揺れ続けて扱いにくいため。
    /// 速度の更新の後に、つかんだ点の速度 v を exp(−2ωh) 倍にする力積をかける。
    /// </summary>
    public static void Damp(BodiesState b, double h)
    {
        var d = b.Drag;
        if (d is null || !(d.Stiffness > 0)) return;
        double omega = Math.Sqrt(d.Stiffness / BodyRay.MassOf(b, d));
        double keep = 1 - Math.Exp(-2 * omega * h);
        if (d.Rigid >= 0)
        {
            int i = d.Rigid;
            var r = ContactSolver.FromBody(b, i, d.Local) - b.Position[i];
            var dv = (b.Velocity[i] + Vec3d.Cross(b.AngularVelocity[i], r)) * keep;
            double len = dv.Length;
            if (len < 1e-300) return;
            var t = dv * (1 / len);
            double w = ContactSolver.W(b, i, r, t);
            if (w > 0) ContactSolver.ApplyImpulse(b, i, r, t * (-len / w));
        }
        else
        {
            var soft = b.Soft;
            var v = Vec3d.Zero; double w = 0;
            for (int k = 0; k < d.Nodes.Length; k++)
            {
                v += soft.V[d.Nodes[k]] * d.Weights[k];
                w += d.Weights[k] * d.Weights[k] * soft.InvMass[d.Nodes[k]];
            }
            if (w <= 0) return;
            var p = v * (-keep / w);
            for (int k = 0; k < d.Nodes.Length; k++)
                soft.V[d.Nodes[k]] += p * (d.Weights[k] * soft.InvMass[d.Nodes[k]]);
        }
    }
}
