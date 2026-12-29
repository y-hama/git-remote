using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>水の中の網目の弾性体。要素を小さな一片に分けて、相手との作用の窓口（<see cref="IMatter"/>）に見せる。</summary>
public sealed partial class FemSolver<T, TReal> : IMatter
{
    /// <summary>相手ごとの、一片に加える加速度。</summary>
    private readonly Dictionary<object, Func<Vector3D, double, Vector3D>> pushed = [];
    private readonly List<(int Element, double[] Weights, double Volume)> pieces = [];
    private double pieceSize = double.PositiveInfinity;

    /// <summary>一片の1辺の上限 [m]。水の格子の幅以下にすると、隙間ができない。</summary>
    public double PieceSize
    {
        get => pieceSize;
        set
        {
            pieceSize = value;
            pieces.Clear();
        }
    }

    void IMatter.Advance(double time) => RunUntil(Time + time);

    IReadOnlyList<MatterPiece> IMatter.Read()
    {
        if (pieces.Count == 0)
            Split();
        var (positions, velocities) = (Positions(), Velocities());
        var cells = views.Nodes.GetAsArray();
        var result = new MatterPiece[pieces.Count];
        for (var i = 0; i < pieces.Count; i++)
        {
            var (e, weights, volume) = pieces[i];
            Vector3D at = default, moving = default;
            for (var a = 0; a < 8; a++)
            {
                at += positions[cells[8 * e + a]] * weights[a];
                moving += velocities[cells[8 * e + a]] * weights[a];
            }
            // 体積は変形していない時の値を使う。ほとんど縮まない材料では、差は圧力 ÷ 体積弾性率 の分である。
            result[i] = new(at, Math.Cbrt(volume), volume, density, moving);
        }
        return result;
    }

    void IMatter.Kick(IReadOnlyList<Vector3D> changes)
    {
        var sum = Scatter(changes);
        var mass = views.Mass.GetAsArray();
        var values = velocity.GetAsArray1D();
        for (var n = 0; n < nodes; n++)
        {
            var add = sum[n] * (1 / (TReal.ToDouble(mass[n]) * speed));
            values[n] += new Vec3<T>(TReal.From(add.X), TReal.From(add.Y), TReal.From(add.Z));
        }
        velocity.CopyFromCPU(values);
    }

    void IMatter.Press(object from, Func<Vector3D, double, Vector3D> acceleration)
    {
        pushed[from] = acceleration;
        var read = ((IMatter)this).Read();
        var sum = Scatter([.. read.Select(p => pushed.Values.Aggregate(Vector3D.Zero, (a, f) => a + f(p.Position, p.Density)))]);
        // 力を、計算の中の単位（質量 × 加速度）にする。
        var unit = length / (speed * speed);
        external.CopyFromCPU([.. sum.Select(f => f * unit).Select(f => new Vec3<T>(TReal.From(f.X), TReal.From(f.Y), TReal.From(f.Z)))]);
    }

    /// <summary>節点の位置 [m]。</summary>
    public Vector3D[] Positions()
    {
        var u = displacement.GetAsArray1D();
        var x = views.Origin.GetAsArray();
        return [.. u.Select((d, n) => domainLow + new Vector3D(TReal.ToDouble(x[n].X + d.X), TReal.ToDouble(x[n].Y + d.Y), TReal.ToDouble(x[n].Z + d.Z)) * length)];
    }

    /// <summary>一片の量（質量の単位 × value）を、形の関数の重みで節点へ集める。</summary>
    private Vector3D[] Scatter(IReadOnlyList<Vector3D> values)
    {
        var cells = views.Nodes.GetAsArray();
        var sum = new Vector3D[nodes];
        var unit = 1 / (length * length * length);
        for (var i = 0; i < pieces.Count; i++)
        {
            var (e, weights, volume) = pieces[i];
            // 計算の中の質量の単位（密度 1 × 長さ³）。
            var mass = volume * unit;
            for (var a = 0; a < 8; a++)
                sum[cells[8 * e + a]] += values[i] * (mass * weights[a]);
        }
        return sum;
    }

    /// <summary>要素を、1辺が <see cref="PieceSize"/> 以下になるまで各方向に等分する。</summary>
    private void Split()
    {
        var weight = views.Weight.GetAsArray();
        var rest = views.Rest.GetAsArray();
        for (var e = 0; e < elements; e++)
        {
            var volume = TReal.ToDouble(rest[e]) * length * length * length;
            var parts = double.IsFinite(pieceSize) ? Math.Clamp((int)Math.Ceiling(Math.Cbrt(volume) / pieceSize - 1e-9), 1, 4) : 1;
            var share = new double[parts * parts * parts];
            var total = 0.0;
            for (var k = 0; k < share.Length; k++)
            {
                var at = new Vector3D((k % parts + 0.5) / parts * 2 - 1, (k / parts % parts + 0.5) / parts * 2 - 1, (k / (parts * parts) + 0.5) / parts * 2 - 1);
                var weights = new double[8];
                for (var a = 0; a < 8; a++)
                {
                    var s = Corner(a);
                    weights[a] = (1 + s.X * at.X) * (1 + s.Y * at.Y) * (1 + s.Z * at.Z) / 8;
                }
                // 体積の割り振りは、積分点の値を補間して決める。
                for (var g = 0; g < 8; g++)
                {
                    var q = Corner(g) * Math.Sqrt(3);
                    share[k] += TReal.ToDouble(weight[e * 8 + g]) * (1 + q.X * at.X) * (1 + q.Y * at.Y) * (1 + q.Z * at.Z) / 8;
                }
                total += share[k];
                pieces.Add((e, weights, share[k]));
            }
            for (var k = 0; k < share.Length; k++)
            {
                var i = pieces.Count - share.Length + k;
                pieces[i] = pieces[i] with { Volume = volume * share[k] / total };
            }
        }
    }
}
