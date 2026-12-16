using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Tests;

public sealed class LinearMotionComponent
{
    public Vec3d Velocity { get; set; }
}

/// <summary>テスト用のダミーモジュール: 等速直線運動 (問い合わせ型の力も足す)。</summary>
public sealed class LinearMotionModule(string id = "linear", double maxDt = double.PositiveInfinity, params string[] dependsOn) : IPhysicsModule
{
    public ModuleId Id { get; } = new(id);
    public double MaxDt { get; } = maxDt;
    public string DisplayName => "等速直線運動 (テスト)";
    public IReadOnlyList<IComponentSchema> Components => [];
    public IReadOnlyList<ModuleId> DependsOn { get; } = dependsOn.Select(d => new ModuleId(d)).ToArray();
    /// <summary>毎ステップ速度に掛ける (1 + Drift)。エネルギーをわざとずらすため。</summary>
    public double Drift { get; set; }
    /// <summary>この速さを超えたら近似の範囲外 (テスト用)。</summary>
    public double SpeedLimit { get; set; } = double.PositiveInfinity;
    public IReadOnlyList<ApproximationDescriptor> Approximations => [new("test.slow", "低速近似 (テスト)", "テスト用", $"|v| < {SpeedLimit}",
        st => ((State)st!).Vel.Select((v, i) => (v, i)).FirstOrDefault(p => p.v.Length >= SpeedLimit) is var hit && hit.v.Length >= SpeedLimit
            ? ValidityResult.Out("速すぎる", ((State)st!).Ids[hit.i]) : ValidityResult.Ok)];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];
    public Action<StepContext>? OnStep { get; set; }
    public bool IntegrateNothing { get; set; }

    public IModuleState Compile(SceneDocument scene, ModuleContext ctx)
    {
        var s = new State(Id) { IntegrateNothing = IntegrateNothing };
        foreach (var e in scene.Entities)
        {
            var c = e.GetComponent<LinearMotionComponent>("LinearMotion");
            if (c is null) continue;
            s.Ids.Add(e.Id); s.Pos.Add(e.Transform.Position); s.Vel.Add(c.Velocity);
        }
        return s;
    }

    public IModuleStepper CreateStepper(ModuleContext ctx) => new Stepper(this);
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [new Energy()];

    private sealed class Energy : IInvariant
    {
        public string Key => "linear.energy";
        public string DisplayName => "運動エネルギー";
        public InvariantKind Kind => InvariantKind.Conserved;
        public double Scale(IModuleState s) => 0;
        public double Evaluate(IModuleState s) => ((State)s).Vel.Sum(v => 0.5 * Vec3d.Dot(v, v));
    }

    public sealed class State(ModuleId id) : IModuleState, IIntegratingState
    {
        public List<EntityId> Ids { get; } = [];
        public List<Vec3d> Pos { get; } = [];
        public List<Vec3d> Vel { get; } = [];
        public bool IntegrateNothing { get; set; }
        public ModuleId Module { get; } = id;
        public IReadOnlyList<EntityId> Entities => Ids;
        public IEnumerable<EntityId> IntegratedEntities => IntegrateNothing ? [] : Ids;
        public void CopyTo(IModuleState d) { var t = (State)d; t.Ids.Clear(); t.Ids.AddRange(Ids); t.Pos.Clear(); t.Pos.AddRange(Pos); t.Vel.Clear(); t.Vel.AddRange(Vel); }
        public IModuleState CreateEmptyLike() => new State(Module);
        public void WriteSnapshot(ISnapshotWriter w) { }
        public void ReadSnapshot(ISnapshotReader r) { }
        public void Dispose() { }
    }

    private sealed class Stepper(LinearMotionModule m) : IModuleStepper
    {
        public double MaxStableDt(IModuleState s) => m.MaxDt;
        public void Step(IModuleState st, StepContext ctx)
        {
            m.OnStep?.Invoke(ctx);
            var s = (State)st;
            for (int i = 0; i < s.Ids.Count; i++)
            {
                var f = ctx.Forces.Evaluate(s.Ids[i], s.Pos[i], s.Vel[i], ctx.Time, 1.0) + ctx.Accumulated.Current(s.Ids[i]);
                s.Vel[i] = (s.Vel[i] + f * ctx.Dt) * (1 + m.Drift);
                s.Pos[i] += s.Vel[i] * ctx.Dt;
                if (double.IsNaN(s.Pos[i].X)) throw new Env3D.Simulation.Control.SimulationFaultException("発散");
            }
        }
    }
}

/// <summary>一定の力を与える提供元。</summary>
public sealed class ConstantForceModule(string id, Vec3d force) : IPhysicsModule, IForceProvider
{
    public ModuleId Id { get; } = new(id);
    public string DisplayName => id;
    public IReadOnlyList<IComponentSchema> Components => [];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => [];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];
    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => new LinearMotionModule.State(Id) { IntegrateNothing = true };
    public IModuleStepper CreateStepper(ModuleContext ctx) => new NoStep();
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];
    public void AddForces(ForceQuery q) => q.Force += force;
    private sealed class NoStep : IModuleStepper
    {
        public double MaxStableDt(IModuleState s) => double.PositiveInfinity;
        public void Step(IModuleState s, StepContext ctx) { }
    }
}
