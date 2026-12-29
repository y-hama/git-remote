using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>水の中の弾性体。物体を占める格子の1つを、1つの一片として水に見せる。</summary>
public sealed partial class ElasticField : IElasticMatter
{
    /// <summary>水の中にあるか。あれば、どの物体も常に格子で解く。</summary>
    private bool wetted;
    /// <summary>まわりの相手が加える圧力の加速度。相手ごとに1つ。引数は位置と密度。</summary>
    private readonly Dictionary<object, Func<Vector3D, double, Vector3D>> pressed = [];
    /// <summary>水が進めてほしい時刻。</summary>
    private double due;
    /// <summary>直前に読んだ一片の、領域ごとの状態と、状態の中の番号。</summary>
    private List<(Region Region, GprState<float>[] Cells, List<int> Pieces)> held = [];

    /// <summary>水の中に置く。</summary>
    public void Wet()
    {
        wetted = true;
        for (var k = 0; k < regions.Count; k++)
            if (regions[k].Solver is null && !Idle(regions[k]))
                regions[k] = Build(regions[k].Members, []);
    }

    void IMatter.Advance(double time)
    {
        due += time;
        while (!Failed && Time + TimeStep / 2 < due)
            Step();
    }

    IReadOnlyList<MatterPiece> IMatter.Read()
    {
        held = [];
        var pieces = new List<MatterPiece>();
        foreach (var r in regions.Where(r => r.Solver is not null))
        {
            var cells = r.Solver!.Read();
            var (n, found) = ((int)Count(r.Area), new List<int>());
            for (var k = 0; k < r.Members.Length; k++)
            {
                var body = bodies[r.Members[k]];
                if (!body.Present)
                    continue;
                var density = body.Shape.Material.Density;
                for (var i = k * n; i < (k + 1) * n; i++)
                {
                    var q = cells[i];
                    if (!(q.Mass > 0))
                        continue;
                    found.Add(i);
                    pieces.Add(new(At(r.Area, i - k * n), units.Length, q.Mass * units.Mass / density, density,
                        new Vector3D(q.Momentum.X, q.Momentum.Y, q.Momentum.Z) * (units.Speed / q.Mass)));
                }
            }
            held.Add((r, cells, found));
        }
        return pieces;
    }

    void IMatter.Kick(IReadOnlyList<Vector3D> changes)
    {
        var at = 0;
        foreach (var (region, cells, pieces) in held)
        {
            foreach (var i in pieces)
            {
                var (q, change) = (cells[i], changes[at++] * (1 / units.Speed));
                var momentum = new Vector3D(q.Momentum.X, q.Momentum.Y, q.Momentum.Z);
                var added = change * q.Mass;
                q.Momentum = new(q.Momentum.X + (float)added.X, q.Momentum.Y + (float)added.Y, q.Momentum.Z + (float)added.Z);
                q.Energy += (float)(Vector3D.Dot(momentum, change) + q.Mass * Vector3D.Dot(change, change) / 2);
                cells[i] = q;
            }
            region.Solver!.Write(cells);
        }
    }

    void IMatter.Press(object from, Func<Vector3D, double, Vector3D> acceleration)
    {
        pressed[from] = acceleration;
        foreach (var r in regions)
            Shove(r);
    }

    private void Shove(Region r)
    {
        if (pressed.Count == 0 || r.Solver is null)
            return;
        var n = (int)Count(r.Area);
        var values = new Vec3<float>[n * r.Members.Length];
        var scale = units.Time / units.Speed;
        Parallel.For(0, n, i =>
        {
            // 加速度は密度に反比例するので、密度 1 の値を1回だけ求める。
            var at = At(r.Area, i);
            var unit = Vector3D.Zero;
            foreach (var press in pressed.Values)
                unit += press(at, 1);
            for (var k = 0; k < r.Members.Length; k++)
            {
                var a = unit * (scale / bodies[r.Members[k]].Shape.Material.Density);
                values[k * n + i] = new((float)a.X, (float)a.Y, (float)a.Z);
            }
        });
        r.Solver.Shove(values);
    }
}
