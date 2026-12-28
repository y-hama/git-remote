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
    Pose Placement(int body);
    (Vector3D Velocity, Vector3D Angular) Speed(int body);
    JointState JointAt(int joint);
    double StrongestImpact(int body);
    ConservedTotals[] Totals();
}
