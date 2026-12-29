using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>電気と磁気の力を受ける物体。剛体の後に、弾性体を続けて番号を付ける。どちらにも同じ力が働く。</summary>
/// <param name="solids">剛体。剛体が無いシーンでも、時間を進めるために使う。</param>
/// <param name="rigid">剛体の数。</param>
public sealed class RemoteBodies(IRigidBodies solids, int rigid)
{
    private sealed class Soft
    {
        public required Attractor Start;
        public required Attractor Now;
        public Vector3D Force, Moment;
        public bool Absent;
        /// <summary>1つ前のステップの力から、これからの1ステップの真ん中まで延ばした力。</summary>
        public (Vector3D Force, Vector3D Moment) Next;
    }

    private Soft[] softs = [];

    public int Count => rigid + softs.Length;
    /// <summary>電気か磁気の力が働くシーンか。</summary>
    public bool Any { get; private set; }

    /// <param name="states">時刻0の弾性体。</param>
    public void Start(IEnumerable<Attractor> states) => softs = [.. states.Select(s => new Soft { Start = s, Now = s })];

    /// <summary>時刻0からの移動と回転。</summary>
    public Pose Placement(int body)
    {
        if (body < rigid)
            return solids.Placement(body);
        var s = softs[body - rigid];
        return new(s.Now.Center - s.Now.Turn.Rotate(s.Start.Center), s.Now.Turn);
    }

    /// <summary>今あるか。無い物は、電気や磁気の力を受けず、場も作らない。</summary>
    public bool Present(int body) => body < rigid ? solids.Present(body) : !softs[body - rigid].Absent;

    public void SetPresent(int soft, bool present) => softs[soft].Absent = !present;

    public Vector3D VelocityAt(int body, Vector3D p) => body < rigid ? solids.VelocityAt(body, p)
        : softs[body - rigid].Now.Velocity + Vector3D.Cross(softs[body - rigid].Now.Angular, p - softs[body - rigid].Now.Center);

    public bool Moves(int body) => body >= rigid || solids.Hold(body).Moves;
    public double Lightness(int body) => body < rigid ? solids.Hold(body).Lightness : 1 / softs[body - rigid].Start.Mass;
    public bool Together(int a, int b) => a < rigid && b < rigid && solids.Together(a, b);

    /// <summary>今の位置、向き、慣性モーメント。</summary>
    public Attractor Look(int body)
    {
        if (body < rigid)
            return solids.Member(body);
        var s = softs[body - rigid];
        return s.Now with { Inertia = s.Start.Inertia.Turned(s.Now.Turn) };
    }

    public void Add(IRemoteForces forces)
    {
        Any = true;
        var own = new Split(this, forces);
        solids.Remote = solids.Remote is { } other ? new RemoteForces(other, own) : own;
        Predict([.. softs.Select(s => (s.Force, s.Moment))]);
    }

    /// <summary>弾性体の、次に力を求める時の置き方と動き。</summary>
    public void Place(int soft, Vector3D center, QuaternionD turn, Vector3D velocity, Vector3D angular) =>
        softs[soft].Now = softs[soft].Now with { Center = center, Turn = turn, Velocity = velocity, Angular = angular };

    public (Vector3D Force, Vector3D Moment) Next(int soft) => Any ? softs[soft].Next : default;

    /// <summary>剛体を time だけ進め、その間に変わった力から、次のステップの力を見積もる。</summary>
    public void Advance(double time)
    {
        var before = softs.Select(s => (s.Force, s.Moment)).ToArray();
        solids.Run(time);
        Predict(before);
    }

    private void Predict((Vector3D Force, Vector3D Moment)[] before)
    {
        foreach (var (s, old) in softs.Zip(before))
            s.Next = (s.Force + (s.Force - old.Force) * 0.5, s.Moment + (s.Moment - old.Moment) * 0.5);
    }

    /// <summary>力のうち、弾性体の分を取り分け、残りを剛体のソルバに渡す。</summary>
    private sealed class Split(RemoteBodies bodies, IRemoteForces forces) : IRemoteForces
    {
        private readonly (Vector3D Force, Vector3D Moment)[] last = new (Vector3D, Vector3D)[bodies.softs.Length];

        public double LongestStep => forces.LongestStep;

        public IReadOnlyList<(int Body, Vector3D Force, Vector3D At, Vector3D Moment)> Act(double time)
        {
            var all = forces.Act(time);
            var now = new (Vector3D Force, Vector3D Moment)[last.Length];
            foreach (var (body, force, at, moment) in all.Where(f => f.Body >= bodies.Count - now.Length))
            {
                ref var sum = ref now[body - (bodies.Count - now.Length)];
                sum = (sum.Force + force, sum.Moment + moment + Vector3D.Cross(at - bodies.softs[body - (bodies.Count - now.Length)].Now.Center, force));
            }
            for (var i = 0; i < now.Length; i++)
            {
                var s = bodies.softs[i];
                (s.Force, s.Moment) = (s.Force + now[i].Force - last[i].Force, s.Moment + now[i].Moment - last[i].Moment);
                last[i] = now[i];
            }
            return [.. all.Where(f => f.Body < bodies.Count - now.Length)];
        }
    }
}
