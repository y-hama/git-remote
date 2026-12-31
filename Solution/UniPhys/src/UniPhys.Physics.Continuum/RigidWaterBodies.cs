using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>剛体のソルバの物体を、水の中の固体として見せる。「一体」グループは1つの固体になる。</summary>
public sealed class RigidWaterBodies : IWaterBodies
{
    private readonly IRigidBodies solids;
    private readonly Vector3D gravity, origin;
    private readonly int[] first;
    private readonly WaterBody[] bodies;

    /// <param name="held">条件で置き場所や有無が決まり、押されても動かない物体の番号。</param>
    /// <param name="wholes">まとまりごとの、物体の番号。</param>
    /// <param name="boxes">物体ごとの、時刻0に物体を囲む直方体（ワールド座標）。</param>
    /// <param name="origin">水の領域の角のワールド座標。</param>
    /// <param name="extent">水の領域の大きさ。動かない固体は、この外では形を調べない。</param>
    public RigidWaterBodies(IRigidBodies solids, IReadOnlyList<int[]> wholes, IReadOnlyList<(Vector3D Min, Vector3D Max)> boxes, Vector3D gravity, Vector3D origin, Vector3D extent, IReadOnlySet<int>? held = null)
    {
        (this.solids, this.gravity, this.origin) = (solids, gravity, origin);
        first = [.. wholes.Select(w => w[0])];
        bodies = [.. wholes.Select(members =>
        {
            var hold = solids.Wet(members[0]);
            var low = members.Select(m => boxes[m].Min).Aggregate(Least) - hold.Center;
            var high = members.Select(m => boxes[m].Max).Aggregate(Most) - hold.Center;
            if (!solids.Movable(members[0]))
                (low, high) = (Most(low, origin - hold.Center), Least(high, origin + extent - hold.Center));
            // 押されても動かないように重くした物は、水からは動かせない固体とする。
            var fixture = held is not null && members.Any(held.Contains);
            return new WaterBody(p => members.Min(m => solids.Distance(m, solids.Placement(m).Transform(p + hold.Center))), low, Most(low, high),
                fixture ? 0 : hold.Lightness, fixture ? default : hold.Turning) { Held = fixture };
        })];
        Read(0);
    }

    public IReadOnlyList<WaterBody> Bodies => bodies;
    /// <summary>水が剛体に与えた、運動量と原点のまわりの角運動量の合計。</summary>
    public (Vector3D Momentum, Vector3D Angular) Given { get; private set; }

    public void Push(int index, Vector3D impulse, Vector3D turn)
    {
        var at = bodies[index].Position + origin;
        Given = (Given.Momentum + impulse, Given.Angular + Vector3D.Cross(at, impulse) + turn);
        solids.Push(first[index], impulse, at, turn);
        // 関節があると、つながったほかの固体の速さも変わる。
        if (Linked)
            for (var i = 0; i < bodies.Length; i++)
                (bodies[i].Velocity, bodies[i].Angular) = Speed(i);
        else
            (bodies[index].Velocity, bodies[index].Angular) = Speed(index);
    }

    /// <summary>関節か支点でつながった固体があるか。</summary>
    public bool Linked => solids.Linked;

    public void Respond(ReadOnlySpan<Vector3D> impulses, ReadOnlySpan<Vector3D> turns, Span<Vector3D> velocity, Span<Vector3D> angular, double time) =>
        solids.Respond(first, impulses, turns, velocity, angular, time);

    /// <summary>剛体を、水の中の弾性体が進めるか。そうなら、ここでは進めずに読むだけにする。</summary>
    public bool DrivenElsewhere { get; init; }

    /// <summary>水の領域を広げる前の固体。水に与えた分と、支えられている固体の加速度を引き継ぐ。</summary>
    public RigidWaterBodies? Previous
    {
        init
        {
            if (value is null)
                return;
            Given = value.Given;
            for (var i = 0; i < bodies.Length; i++)
                (bodies[i].Velocity, bodies[i].Angular, bodies[i].Acceleration) = (value.bodies[i].Velocity, value.bodies[i].Angular, value.bodies[i].Acceleration);
        }
    }

    public void Advance(double time)
    {
        if (!DrivenElsewhere)
            solids.Run(time);
        Read(time);
    }

    private (Vector3D Velocity, Vector3D Angular) Speed(int index) =>
        (solids.VelocityAt(first[index], bodies[index].Position + origin), solids.Speed(first[index]).Angular);

    /// <summary>剛体を、水の外で動かした後に呼ぶ。</summary>
    public void Refresh() => Read(0);

    /// <param name="time">前に読んでからの時間。</param>
    private void Read(double time)
    {
        for (var i = 0; i < bodies.Length; i++)
        {
            var b = bodies[i];
            var hold = solids.Wet(first[i]);
            var pose = solids.Placement(first[i]);
            // 今は無い固体は、水に届かない遠くに置く。
            (b.Position, b.Orientation) = (solids.Present(first[i]) ? pose.Transform(hold.Center) - origin : away, pose.Rotation);
            var (before, (velocity, angular)) = (b.Velocity, Speed(i));
            (b.Velocity, b.Angular) = solids.Present(first[i]) ? (velocity, angular) : default;
            var free = b.Lightness > 0 && solids.Present(first[i]) ? gravity : Vector3D.Zero;
            // 床などに支えられている間は、支える力の分も含めた加速度が、次も続くとみなす。ぶつかった時の急な変化は続かない。
            var felt = time > 0 ? (velocity - before) * (1 / time) : free;
            b.Acceleration = b.Lightness > 0 && felt.Length <= 2 * gravity.Length ? felt : free;
        }
    }

    private static readonly Vector3D away = new(0, 0, -1e6);

    private static Vector3D Least(Vector3D a, Vector3D b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    private static Vector3D Most(Vector3D a, Vector3D b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
}
