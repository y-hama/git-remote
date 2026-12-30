using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>画面の剛体を動かす計算。<see cref="RigidSolver"/> と <see cref="ScreenBatch"/> が持つ。</summary>
public interface IRigidMotion : IDisposable
{
    double NaturalTime { get; }
    double Attraction { get; }
    double DeepestPotential { get; }
    double Heat { get; }
    double Work { get; }
    /// <summary>重力と、動かない物や支点を通して、系の外から受けた運動量と原点のまわりの角運動量。測れない時は、非数。</summary>
    (Vector3D Momentum, Vector3D Angular) Outside { get; }
    /// <summary>この計算の中で、条件が出入りさせた量（Entered）と、置き直して加えた量（Driven）。外で条件を判定する計算では 0。</summary>
    (ConservedTotals Entered, ConservedTotals Driven) Exchanged => default;
    /// <summary>解き切れないまま進んだ接触の回数と残った速さの誤りの最大 [m/s]、回数の上限で打ち切った衝突の数。</summary>
    (long Unsettled, double Worst, long Cut) Unfinished => default;
    void Run(double time);
    void SetMotor(int joint, JointMotor? motor, double brake);
    /// <summary>力を受ければ動く物体か。</summary>
    bool Movable(int body);
    /// <summary>物体（の属するまとまり）に、外から働かせ続ける力（重心にかかる）とトルクを決める。</summary>
    void SetLoad(int body, Vector3D push, Vector3D torque);
    /// <summary>他のソルバが求めた力積と、点 at のまわりの角力積を加える。</summary>
    void Push(int body, Vector3D impulse, Vector3D at, Vector3D turn);
    bool Present(int body);
    /// <summary>物体に固定した、ワールドの点 point にある所の速度。</summary>
    Vector3D VelocityAt(int body, Vector3D point);
    /// <summary>動けるまとまりの、引力の源としての今の状態。Body は、まとまりの中の物体の1つ。</summary>
    IReadOnlyList<Attractor> Attractors();
    Pose Placement(int body);
    /// <summary>物体1つの重心の、今の位置。</summary>
    Vector3D MassCenter(int body);
    (Vector3D Velocity, Vector3D Angular) Speed(int body);
    JointState JointAt(int joint);
    double StrongestImpact(int body);
    ConservedTotals[] Totals();
}

/// <summary>電気、磁気、気体など、剛体に離れた所から働く力を計算するソルバが、剛体に求めること。</summary>
public interface IRigidBodies : IRigidMotion
{
    /// <summary>触れ合いと引力のほかに働く力。決めると、今の配置の力をすぐに求める。</summary>
    IRemoteForces? Remote { get; set; }
    /// <summary>物体が属するまとまりの、動きの中心（重心、または支点。初めの位置）と、力を受けた時の動きやすさ。</summary>
    (Vector3D Center, double Lightness, Matrix Turning, bool Moves) Hold(int body);
    /// <summary>物体1つの、今の状態。Body は物体の番号。</summary>
    Attractor Member(int body);
    /// <summary>2つの物体が、同じまとまりとして動くか。</summary>
    bool Together(int a, int b);
    /// <summary>点 p から物体の表面までの距離。中では負。</summary>
    /// <summary>物体を囲む球。</summary>
    (Vector3D Center, double Radius) Bounds(int body);
    /// <summary>触れた所で熱が出た場所を覚えておくか。覚えた分は TakeHeat で受け取る。</summary>
    bool KeepsHeat { get; set; }
    /// <summary>前に呼んだ後に、2つの物体が触れた所で出た熱。</summary>
    IReadOnlyList<(int First, int Second, Vector3D Point, double Heat)> TakeHeat();
    /// <summary>
    /// 水から見た <see cref="Hold"/>。支点の物も、重心を中心にする。支点が受ける力は <see cref="Respond"/> で伝える。
    /// 支点を中心にすると、中心が形から離れて水の計算が発散する。
    /// </summary>
    (Vector3D Center, double Lightness, Matrix Turning, bool Moves) Wet(int body);
    /// <summary>関節か支点でつながった物があるか。あれば、力積への応答は Respond で求める。</summary>
    bool Linked { get; }
    /// <summary>まとまりの重心に力積と角力積を同時に加えた時の、速度と角速度の変化を、関節で伝わる分まで含めて求める。物は動かさない。</summary>
    void Respond(IReadOnlyList<int> bodies, ReadOnlySpan<Vector3D> impulses, ReadOnlySpan<Vector3D> turns, Span<Vector3D> velocity, Span<Vector3D> angular, double time);
    double Distance(int body, Vector3D p);
}
