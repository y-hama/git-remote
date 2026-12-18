using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Tests;

public sealed class LinearMotionComponent
{
    public Vec3d Velocity { get; set; }
}

/// <summary>テスト用のダミーモジュール: 等速直線運動 (一定の力を公開する状態 IConstantForceState の力も足す)。</summary>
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
        public void WriteSnapshot(ISnapshotWriter w)
        {
            w.Write("ids", Ids.Select(e => e.Value).ToArray());
            w.Write("pos", Pos.SelectMany(v => new[] { v.X, v.Y, v.Z }).ToArray());
            w.Write("vel", Vel.SelectMany(v => new[] { v.X, v.Y, v.Z }).ToArray());
        }
        public void ReadSnapshot(ISnapshotReader r)
        {
            var ids = r.ReadLongs("ids"); var p = r.ReadDoubles("pos"); var v = r.ReadDoubles("vel");
            Ids.Clear(); Pos.Clear(); Vel.Clear();
            for (int i = 0; i < ids.Length; i++)
            {
                Ids.Add(new EntityId(ids[i]));
                Pos.Add(new Vec3d(p[3 * i], p[3 * i + 1], p[3 * i + 2]));
                Vel.Add(new Vec3d(v[3 * i], v[3 * i + 1], v[3 * i + 2]));
            }
        }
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
                var f = ctx.Accumulated.Current(s.Ids[i]);
                foreach (var m2 in ctx.State.Modules.Values) if (m2 is IConstantForceState cf) f += cf.Force;   // ModuleId の順 (決定的)
                s.Vel[i] = (s.Vel[i] + f * ctx.Dt) * (1 + m.Drift);
                s.Pos[i] += s.Vel[i] * ctx.Dt;
                if (double.IsNaN(s.Pos[i].X)) throw new Env3D.Simulation.Control.SimulationFaultException("発散");
            }
        }
    }
}

/// <summary>一定の力を公開する状態 (状態の窓口による連成のテスト用、S13-T07)。</summary>
public interface IConstantForceState
{
    Vec3d Force { get; }
}

/// <summary>一定の力を与える提供元 (状態に力を公開する)。</summary>
public sealed class ConstantForceModule(string id, Vec3d force) : IPhysicsModule
{
    public ModuleId Id { get; } = new(id);
    public string DisplayName => id;
    public IReadOnlyList<IComponentSchema> Components => [];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => [];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];
    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => new State(Id, force);
    public IModuleStepper CreateStepper(ModuleContext ctx) => new NoStep();
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];

    public sealed class State(ModuleId id, Vec3d force) : IModuleState, IConstantForceState
    {
        public ModuleId Module { get; } = id;
        public Vec3d Force { get; } = force;
        public IReadOnlyList<EntityId> Entities => [];
        public void CopyTo(IModuleState d) { }
        public IModuleState CreateEmptyLike() => new State(Module, Force);
        public void WriteSnapshot(ISnapshotWriter w) { }
        public void ReadSnapshot(ISnapshotReader r) { }
        public void Dispose() { }
    }

    private sealed class NoStep : IModuleStepper
    {
        public double MaxStableDt(IModuleState s) => double.PositiveInfinity;
        public void Step(IModuleState s, StepContext ctx) { }
    }
}

/// <summary>速度を瞬間的に変えるコマンド (操作履歴のテスト用)。</summary>
public sealed class ImpulseCommand(EntityId target, Vec3d dv) : Env3D.Simulation.Control.ISimCommand
{
    public const string TypeName = "test.impulse";
    public string Type => TypeName;
    public bool AffectsPhysics => true;
    public EntityId Target { get; } = target;
    public Vec3d Dv { get; } = dv;

    public void Apply(SimulationState state, Env3D.Simulation.Control.CommandContext ctx)
    {
        var s = (LinearMotionModule.State)state.Modules[new ModuleId("linear")];
        int i = s.Ids.IndexOf(Target);
        s.Vel[i] += Dv;
    }

    public System.Text.Json.JsonElement SerializePayload()
        => System.Text.Json.JsonSerializer.SerializeToElement(new { target = Target.Value, dv = new[] { Dv.X, Dv.Y, Dv.Z } });

    public static ImpulseCommand Parse(System.Text.Json.JsonElement e)
    {
        var dv = e.GetProperty("dv");
        return new ImpulseCommand(new EntityId(e.GetProperty("target").GetInt64()),
            new Vec3d(dv[0].GetDouble(), dv[1].GetDouble(), dv[2].GetDouble()));
    }
}

/// <summary>
/// 点電荷 1 個のダミーモジュール (S13-T08 の連成の順序のテスト用)。ほかのモジュールの電荷の写し (ステップの初め) を読んで進む。
/// </summary>
public sealed class ChargePointModule(string id, Vec3d x0, double charge, double mass) : IPhysicsModule
{
    public ModuleId Id { get; } = new(id);
    public string DisplayName => id;
    public IReadOnlyList<IComponentSchema> Components => [];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => [];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];
    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => new State(Id) { X = x0, Q = charge, M = mass };
    public IModuleStepper CreateStepper(ModuleContext ctx) => new Stepper();
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];

    public sealed class State(ModuleId id) : IModuleState, IChargeSource
    {
        public Vec3d X, V;
        public double Q, M;
        public ModuleId Module { get; } = id;
        public IReadOnlyList<EntityId> Entities => [];
        public bool HasCharges => Q != 0;
        public ChargeSnapshot Coupling { get; } = new();
        public void ReadCharges(Action<EntityId, Vec3d, double> sink) => sink(new EntityId(0), X, Q);
        public void CopyTo(IModuleState d) { }
        public IModuleState CreateEmptyLike() => new State(Module);
        public void WriteSnapshot(ISnapshotWriter w) { }
        public void ReadSnapshot(ISnapshotReader r) { }
        public void Dispose() { }
    }

    private sealed class Stepper : IModuleStepper
    {
        public double MaxStableDt(IModuleState s) => double.PositiveInfinity;
        public void PrepareCoupling(IModuleState st, StepContext ctx)
        {
            var s = (State)st;
            s.Coupling.Begin(ctx.Time);
            s.Coupling.Add(s.X, s.V, s.Q);
        }
        public void Step(IModuleState st, StepContext ctx)
        {
            var s = (State)st;
            var e = Vec3d.Zero;
            foreach (var m in ctx.State.Modules.Values)
                if (!ReferenceEquals(m, s) && m is IChargeSource cs) e += cs.Coupling.FieldAt(s.X, ctx.Time, 1.0);
            s.V += e * (s.Q / s.M * ctx.Dt);
            s.X += s.V * ctx.Dt;
        }
    }
}
