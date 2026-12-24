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
    (Vector3D Momentum, Vector3D Angular) Outside { get; }
    void Run(double time);
    void SetMotor(int joint, JointMotor? motor, double brake);
    Pose Placement(int body);
    (Vector3D Velocity, Vector3D Angular) Speed(int body);
    JointState JointAt(int joint);
    double StrongestImpact(int body);
    ConservedTotals[] Totals();
}
