using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>水の中の、変形しない固体（SI 単位）。座標の原点は、動きの中心（重心、または支点）とする。</summary>
/// <param name="distance">表面からの符号付きの距離（外側が正）。引数は物体の座標。</param>
/// <param name="min">形を囲む直方体の角（物体の座標）。</param>
/// <param name="max">その反対側の角。</param>
/// <param name="lightness">質量の逆数。中心が動かなければ 0。</param>
/// <param name="turning">中心のまわりの慣性モーメントの逆行列（物体の座標）。回らなければ 0。</param>
public sealed class WaterBody(Func<Vector3D, double> distance, Vector3D min, Vector3D max, double lightness, Matrix turning)
{
    public Func<Vector3D, double> Distance { get; } = distance;
    public Vector3D Min { get; } = min;
    public Vector3D Max { get; } = max;
    public double Lightness { get; } = lightness;
    /// <summary>
    /// 水に押されても動かず、条件で置き場所や有無が変わる固体（消える仕切り、決まった動きの扉など）。
    /// 形は毎回調べ直すが、動かない固体との継ぎ目は、固定の固体と同じく閉じる。
    /// </summary>
    public bool Held { get; init; }
    public Vector3D Position { get; set; }
    public QuaternionD Orientation { get; set; } = QuaternionD.Identity;
    public Vector3D Velocity { get; set; }
    public Vector3D Angular { get; set; }
    /// <summary>水のほかから受けている加速度。次の半ステップの速度を見積もるのに使う。</summary>
    public Vector3D Acceleration { get; set; }

    /// <summary>角力積を角速度の変化に直す行列（ワールドの向き）。</summary>
    public Matrix Softness => turning.Turned(Orientation);
}

/// <summary>水の中の固体の集まり。水から受けた力積を渡し、時間を進めてもらう。</summary>
public interface IWaterBodies
{
    IReadOnlyList<WaterBody> Bodies { get; }
    /// <summary>中心に働く力積と、中心のまわりの角力積を加える。</summary>
    void Push(int index, Vector3D impulse, Vector3D turn);
    /// <summary>固体を time だけ進め、Bodies の位置と動きを今の値にする。</summary>
    void Advance(double time);
    /// <summary>固体どうしがつながっていて、1つに加えた力積で、ほかも動くか。</summary>
    bool Linked => false;
    /// <summary>
    /// つながった固体の中心に、力積と角力積を同時に加えた時の、固体ごとの速度と角速度の変化を求める。固体は動かさない。
    /// </summary>
    /// <param name="time">この応答を使う時間刻み。抵抗やモーターの効き方を決める。</param>
    void Respond(ReadOnlySpan<Vector3D> impulses, ReadOnlySpan<Vector3D> turns, Span<Vector3D> velocity, Span<Vector3D> angular, double time) =>
        throw new NotSupportedException();
}

/// <summary>互いに触れず、一様な重力と水だけを受けて動く固体。水のソルバの確認に使う。</summary>
public sealed class FreeBodies : IWaterBodies
{
    private readonly Body[] all;
    private readonly WaterBody[] bodies;

    /// <param name="Inertia">重心のまわりの慣性モーメント（物体の座標）。</param>
    /// <param name="Force">重力と水のほかに、重心に働く力。</param>
    public sealed record Body(WaterBody Shape, double Mass, Matrix Inertia, Vector3D Force = default);

    public FreeBodies(Vector3D gravity, params Body[] all)
    {
        this.all = all;
        bodies = [.. all.Select(b => b.Shape)];
        foreach (var b in all)
            b.Shape.Acceleration = b.Shape.Lightness > 0 ? gravity + b.Force * b.Shape.Lightness : Vector3D.Zero;
    }

    public IReadOnlyList<WaterBody> Bodies => bodies;
    public Vector3D Momentum => all.Aggregate(Vector3D.Zero, (sum, b) => sum + b.Shape.Velocity * b.Mass);
    public double KineticEnergy => all.Sum(b =>
    {
        var spin = b.Shape.Orientation.Conjugate().Rotate(b.Shape.Angular);
        return (b.Mass * Vector3D.Dot(b.Shape.Velocity, b.Shape.Velocity) + Vector3D.Dot(spin, b.Inertia * spin)) / 2;
    });

    public void Push(int index, Vector3D impulse, Vector3D turn)
    {
        var b = bodies[index];
        b.Velocity += impulse * b.Lightness;
        b.Angular += b.Softness * turn;
    }

    public void Advance(double time)
    {
        foreach (var b in bodies)
        {
            b.Position += (b.Velocity + b.Acceleration * (time / 2)) * time;
            b.Velocity += b.Acceleration * time;
            b.Orientation = (QuaternionD.FromAxisAngle(b.Angular, b.Angular.Length * time) * b.Orientation).Normalized();
        }
    }

    /// <summary>球。</summary>
    public static Body Ball(double radius, double density, Vector3D position, Vector3D force = default)
    {
        var mass = density * 4 / 3 * Math.PI * radius * radius * radius;
        return Make(p => p.Length - radius, new(radius, radius, radius), mass, new Matrix(1, 1, 1, 0, 0, 0) * (0.4 * mass * radius * radius), position, force);
    }

    /// <summary>直方体。</summary>
    /// <param name="half">辺の長さの半分。</param>
    public static Body Box(Vector3D half, double density, Vector3D position)
    {
        var mass = density * 8 * half.X * half.Y * half.Z;
        var (a, b, c) = (half.X * half.X, half.Y * half.Y, half.Z * half.Z);
        double Distance(Vector3D p)
        {
            var q = new Vector3D(Math.Abs(p.X) - half.X, Math.Abs(p.Y) - half.Y, Math.Abs(p.Z) - half.Z);
            var outside = new Vector3D(Math.Max(q.X, 0), Math.Max(q.Y, 0), Math.Max(q.Z, 0)).Length;
            return outside + Math.Min(Math.Max(q.X, Math.Max(q.Y, q.Z)), 0);
        }
        return Make(Distance, half, mass, new Matrix(b + c, c + a, a + b, 0, 0, 0) * (mass / 3), position, default);
    }

    private static Body Make(Func<Vector3D, double> distance, Vector3D half, double mass, Matrix inertia, Vector3D position, Vector3D force) =>
        new(new(distance, -half, half, 1 / mass, inertia.Inverse()) { Position = position }, mass, inertia, force);
}
