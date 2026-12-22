using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>シーンの中の水。水と、触れる剛体を含む領域を1つの格子で覆い、剛体と一緒に進める。</summary>
public sealed class WaterField : IDisposable
{
    private const int parts = 4;
    private readonly WaterSolver<float, Fp32> solver;
    private readonly RigidWaterBodies? bodies;
    private readonly FluidGrid grid;
    private readonly Vector3D origin, gravity;
    private readonly RigidSolver? solids;
    private readonly double density;

    /// <param name="shape">時刻0に水が占める所。剛体と重なる所は除く。</param>
    /// <param name="boxes">剛体ごとの、時刻0に物体を囲む直方体と、動かないか。</param>
    /// <param name="wholes">まとまって動く剛体の番号。</param>
    /// <param name="maxCells">格子の数の目安。</param>
    /// <param name="step">Run に渡す時間。</param>
    public WaterField(Accelerator accelerator, FluidMaterial material, BodyShape shape, Vector3D velocity, Vector3D gravity, RigidSolver? solids, IReadOnlyList<(Vector3D Min, Vector3D Max, bool Fixed)> boxes, IReadOnlyList<int[]> wholes, long maxCells, double step)
    {
        (this.gravity, this.solids, density) = (gravity, solids, material.Density);
        double Outside(Vector3D p) => Enumerable.Range(0, boxes.Count).Select(b => solids!.Distance(b, p)).DefaultIfEmpty(1).Min();
        var (low, high) = Domain(shape, boxes);
        CellSize = Math.Cbrt((high.X - low.X) * (high.Y - low.Y) * (high.Z - low.Z) / maxCells);
        // 固体だけの層を外側から除く。除いた分だけ、格子を細かくできる。
        for (var k = 0; k < 2; k++)
        {
            (low, high) = Trim(low, high, CellSize, p => Outside(p) < 0);
            CellSize = Math.Cbrt((high.X - low.X) * (high.Y - low.Y) * (high.Z - low.Z) / maxCells);
        }
        int Count(double length) => Math.Max(4, (int)Math.Round(length / CellSize));
        grid = new(Count(high.X - low.X), Count(high.Y - low.Y), Count(high.Z - low.Z), CellSize, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall);
        Size = new Vector3D(grid.X, grid.Y, grid.Z) * CellSize;
        // 端数は、底を合わせて、上と左右に分ける。
        origin = new((low.X + high.X - Size.X) / 2, (low.Y + high.Y - Size.Y) / 2, low.Z);
        if (solids is not null)
            bodies = new(solids, wholes, [.. boxes.Select(b => (b.Min, b.Max))], gravity, origin, Size);

        double Fill(Vector3D center)
        {
            var (wet, open, within) = (0, 0, 0);
            for (var k = 0; k < parts * parts * parts; k++)
            {
                var p = origin + center + (new Vector3D(k % parts, k / parts % parts, k / (parts * parts)) + new Vector3D(0.5, 0.5, 0.5) - new Vector3D(parts, parts, parts) * 0.5) * (CellSize / parts);
                var inside = shape.Contains(p) ? 1 : 0;
                within += inside;
                if (Outside(p) <= 0)
                    continue;
                open++;
                wet += inside;
            }
            // 触れ合う固体の間のわずかなすき間も、初めから水に浸かっているとみなす。
            return open > 0 ? (double)wet / open : (double)within / (parts * parts * parts);
        }
        solver = new(accelerator, grid, material, Fill, _ => velocity, gravity, bodies, longest: step);
        initial = Totals();
    }

    private readonly ConservedTotals initial;
    public double CellSize { get; }
    public long Cells => grid.Cells;
    /// <summary>計算する領域の大きさ。端は、動かない壁とみなす。</summary>
    public Vector3D Size { get; }
    /// <summary>計算が壊れて、値が有限でなくなったか、時間刻みが極端に短くなったか。</summary>
    public bool Failed { get; private set; }
    /// <summary>水が、固体の接触のほかから受けた、運動量と原点のまわりの角運動量。固体に渡した分も、水から見て外からの分に数える。</summary>
    public (Vector3D Momentum, Vector3D Angular) Outside
    {
        get
        {
            var (now, given) = (Totals(), bodies?.Given ?? default);
            return (now.Momentum - initial.Momentum + given.Momentum, now.AngularMomentum - initial.AngularMomentum + given.Angular);
        }
    }

    /// <summary>剛体も一緒に time だけ進める。</summary>
    public void Run(double time)
    {
        var goal = solver.Time + time;
        for (var n = 0; goal - solver.Time > 1e-9 * time; n++)
        {
            // 残りを等しく分け、最後だけ極端に短い刻みになるのを避ける。
            var rest = goal - solver.Time;
            solver.RunUntil(solver.Time + rest / Math.Max(1, Math.Ceiling(rest / solver.TimeStep - 1e-6)));
            if (n > 2000 || !double.IsFinite(solver.TimeStep))
            {
                Failed = true;
                return;
            }
        }
    }

    /// <summary>最後に Totals を呼んだ時の、水の最大の速さ。飛び散ったわずかな水は数えない。</summary>
    public double Fastest { get; private set; }

    public ConservedTotals Totals()
    {
        // 半分に満たない格子の水は、動きを正しく計算できないため（仕様07）、速さの目安に使わない。
        var enough = 0.5 * density * CellSize * CellSize * CellSize;
        Fastest = 0;
        var (mass, momentum, angular, kinetic, potential) = (0.0, Vector3D.Zero, Vector3D.Zero, 0.0, 0.0);
        foreach (var s in solver.Samples())
        {
            var p = origin + s.Position;
            mass += s.Mass;
            if (s.Mass > enough)
                Fastest = Math.Max(Fastest, s.Velocity.Length);
            momentum += s.Velocity * s.Mass;
            angular += Vector3D.Cross(p, s.Velocity) * s.Mass;
            kinetic += Vector3D.Dot(s.Velocity, s.Velocity) * s.Mass / 2;
            potential -= Vector3D.Dot(gravity, p) * s.Mass;
        }
        return new(mass, momentum, angular, kinetic, 0) { Potential = potential };
    }

    public Surface? Surface() => WaterSurface.Of(solver.Fill(), grid.X, grid.Y, grid.Z, origin, CellSize);

    public void Dispose() => solver.Dispose();

    /// <summary>水と、水に触れうる動かない物体を含む領域。上は、水が跳ねる分だけ空ける。</summary>
    private static (Vector3D Low, Vector3D High) Domain(BodyShape shape, IReadOnlyList<(Vector3D Min, Vector3D Max, bool Fixed)> boxes)
    {
        var side = shape.Max - shape.Min;
        var reach = Math.Max(side.X, Math.Max(side.Y, side.Z));
        // 容器が無い時も、少し広がれるようにする。大きな床は、水の大きさの範囲だけを含める。
        var (low, high) = (shape.Min, shape.Max);
        var (least, most) = (shape.Min - new Vector3D(1, 1, 1) * reach * 2, shape.Max + new Vector3D(1, 1, 1) * reach * 2);
        for (var changed = true; changed;)
        {
            changed = false;
            foreach (var (min, max, still) in boxes)
            {
                var gap = 0.02 * reach;
                if (!still || min.X > high.X + gap || min.Y > high.Y + gap || min.Z > high.Z + gap || max.X < low.X - gap || max.Y < low.Y - gap || max.Z < low.Z - gap)
                    continue;
                var (a, b) = (Least(low, Most(min, least)), Most(high, Least(max, most)));
                changed |= a != low || b != high;
                (low, high) = (a, b);
            }
        }
        return (low, high with { Z = Math.Max(high.Z, shape.Max.Z + 0.25 * side.Z) });
    }

    private static (Vector3D Low, Vector3D High) Trim(Vector3D low, Vector3D high, double size, Func<Vector3D, bool> solid)
    {
        for (var face = 0; face < 6; face++)
        {
            var axis = face / 2;
            double Along(Vector3D v) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
            Vector3D Set(Vector3D v, double a) => axis == 0 ? v with { X = a } : axis == 1 ? v with { Y = a } : v with { Z = a };
            // 2層続けて固体だけなら、外側の1層を除く。
            while (Along(high) - Along(low) > 6 * size && Only(face % 2 == 0 ? Along(low) + 0.5 * size : Along(high) - 0.5 * size) && Only(face % 2 == 0 ? Along(low) + 1.5 * size : Along(high) - 1.5 * size))
                (low, high) = face % 2 == 0 ? (Set(low, Along(low) + size), high) : (low, Set(high, Along(high) - size));

            bool Only(double at)
            {
                var (a, b) = (Set(low, at), Set(high, at));
                int nx = Points(b.X - a.X), ny = Points(b.Y - a.Y), nz = Points(b.Z - a.Z);
                for (var k = 0; k < nx * ny * nz; k++)
                    if (!solid(a + new Vector3D((k % nx + 0.5) / nx * (b.X - a.X), (k / nx % ny + 0.5) / ny * (b.Y - a.Y), (k / (nx * ny) + 0.5) / nz * (b.Z - a.Z))))
                        return false;
                return true;
            }

            int Points(double length) => Math.Max(1, (int)Math.Ceiling(length / size));
        }
        return (low, high);
    }

    private static Vector3D Least(Vector3D a, Vector3D b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    private static Vector3D Most(Vector3D a, Vector3D b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
}
