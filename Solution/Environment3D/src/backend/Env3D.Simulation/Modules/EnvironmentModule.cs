using Env3D.Core.Ids;
using Env3D.Core.Scene;

namespace Env3D.Simulation.Modules;

/// <summary>
/// 組み込みの環境モジュール (設計 01 §4)。シーン設定の一様重力と計算領域の境界を扱う。
/// 一様重力の力の寄与は S05 で実装する。ここでは常に存在する土台だけを用意する。
/// </summary>
public sealed class EnvironmentModule : IPhysicsModule
{
    public static readonly ModuleId ModuleIdValue = new("environment");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "環境";
    public IReadOnlyList<IComponentSchema> Components => [];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => [];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => new State();
    public IModuleStepper CreateStepper(ModuleContext ctx) => new Stepper();
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];

    private sealed class State : IModuleState
    {
        public ModuleId Module => ModuleIdValue;
        public IReadOnlyList<EntityId> Entities => [];
        public void CopyTo(IModuleState destination) { }
        public IModuleState CreateEmptyLike() => new State();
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
