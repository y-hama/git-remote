using Env3D.Core.Ids;
using Env3D.Core.Scene;

namespace Env3D.Simulation.Modules;

/// <summary>
/// 組み込みの環境モジュール (設計 01 §4)。シーン設定の一様重力と計算領域の境界を扱う。
/// 一様重力は状態 (IEnvironmentState) として公開し、積分を担当するモジュールが StepContext.Environment から読む (S13-T07)。
/// </summary>
public sealed class EnvironmentModule : IPhysicsModule
{
    public static readonly ModuleId ModuleIdValue = new("environment");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "環境";
    public IReadOnlyList<IComponentSchema> Components => [];
    public IReadOnlyList<ModuleId> DependsOn => [];
    /// <summary>
    /// 物理定数の整合 (S13-T07): シーンごとに変えられる c・ε0・μ0 が c² ε0 μ0 = 1 を満たさないとき、一覧に出して警告する
    /// (満たしているシーンでは一覧に載せない)。
    /// </summary>
    public IReadOnlyList<ApproximationDescriptor> Approximations { get; } =
    [
        new("environment.constants", "物理定数の不整合", "シーン設定の光速 c・真空の誘電率 ε0・透磁率 μ0 が c² ε0 μ0 = 1 を満たしていない。電磁気の計算はそれぞれの値を別々に使う",
            "|c² ε0 μ0 − 1| < 1e-9",
            s => s is State st && Math.Abs(st.Mismatch) >= ConstantsTolerance
                ? ValidityResult.Out($"c² ε0 μ0 − 1 = {st.Mismatch:E2}") : ValidityResult.Ok,
            s => s is State st && Math.Abs(st.Mismatch) >= ConstantsTolerance),
    ];

    public const double ConstantsTolerance = 1e-9;
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx)
    {
        var k = scene.Settings.Constants;
        return new State { Gravity = scene.Settings.Gravity, Mismatch = k.C * k.C * k.Epsilon0 * k.Mu0 - 1 };
    }
    public IModuleStepper CreateStepper(ModuleContext ctx) => new Stepper();
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];

    private sealed class State : IModuleState, IEnvironmentState
    {
        public ModuleId Module => ModuleIdValue;
        public Core.Mathematics.Vec3d Gravity { get; init; }
        /// <summary>c² ε0 μ0 − 1。</summary>
        public double Mismatch { get; init; }
        public IReadOnlyList<EntityId> Entities => [];
        public void CopyTo(IModuleState destination) { }
        public IModuleState CreateEmptyLike() => new State { Gravity = Gravity, Mismatch = Mismatch };
        public void WriteSnapshot(ISnapshotWriter writer) { }
        public void ReadSnapshot(ISnapshotReader reader) { }
        public void Dispose() { }
    }

    private sealed class Stepper : IModuleStepper
    {
        public double MaxStableDt(IModuleState s) => double.PositiveInfinity;
        public void Step(IModuleState s, StepContext ctx) { }
    }
}
