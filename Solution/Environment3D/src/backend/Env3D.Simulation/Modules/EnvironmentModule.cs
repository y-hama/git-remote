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
        return new State { Gravity = scene.Settings.Gravity, Mismatch = k.C * k.C * k.Epsilon0 * k.Mu0 - 1, CoulombK = 1 / (4 * Math.PI * k.Epsilon0) };
    }
    public IModuleStepper CreateStepper(ModuleContext ctx) => new Stepper();
    /// <summary>全体の収支は、モジュールをまたぐ連成があるシーンだけに載せる (ほかのシーンでは各モジュールの収支と同じなので)。</summary>
    public IReadOnlyList<IInvariant> Invariants(IModuleState s)
    {
        var inv = new SystemEnergyBalance();
        return inv.IsApplicable(s) ? [inv] : [];
    }

    /// <summary>コンパイルの後に、全体の状態を環境の状態へつなぐ (全体の監視量の評価に使う)。</summary>
    internal static void Attach(IModuleState environment, SimulationState world)
    {
        if (environment is State st) st.World = world;
    }

    /// <summary>
    /// system.energyBalance (S13-T08): 全体のエネルギーの収支。Σ (各モジュールの力学的エネルギー − 系の外から受けた仕事) + モジュールをまたぐ
    /// 電荷どうしの静電エネルギー が一定。連成でやり取りした仕事は、片方の増えた分ともう片方の減った分 (と静電エネルギーの変化) が打ち消す。
    /// 連成がある間 (エネルギーを持つモジュールが 2 つ以上、電荷を持つモジュールが 2 つ以上か、流体が剛体と連成する) だけ対象にする。
    /// </summary>
    internal sealed class SystemEnergyBalance : IInvariant
    {
        public string Key => "system.energyBalance";
        public string DisplayName => "エネルギー収支 (全体)";
        public InvariantKind Kind => InvariantKind.Balance;

        public bool IsApplicable(IModuleState s)
        {
            if (s is not State { World: { } w }) return false;
            int accounts = 0, charges = 0;
            bool rigidFluid = false;
            foreach (var m in w.Modules.Values)
            {
                if (m is IEnergyAccount { HasEnergy: true }) accounts++;
                if (m is IChargeSource { HasCharges: true }) charges++;
                if (m is IRigidCouplingSink { CoupledBodies: > 0 }) rigidFluid = true;   // 流体と剛体の連成 (S09-T03)
            }
            return accounts >= 2 && (charges >= 2 || rigidFluid);
        }

        public double Evaluate(IModuleState s)
        {
            if (s is not State { World: { } w } st) return 0;
            double sum = 0;
            foreach (var m in w.Modules.Values)   // ModuleId の順 (決定的)
                if (m is IEnergyAccount { HasEnergy: true } a) sum += a.Energy - a.ExternalInput;
            return sum + CrossCoulombEnergy(w, st.CoulombK);
        }

        public double Scale(IModuleState s)
        {
            if (s is not State { World: { } w } st) return 1e-30;
            double sum = Math.Abs(CrossCoulombEnergy(w, st.CoulombK));
            foreach (var m in w.Modules.Values)
                if (m is IEnergyAccount { HasEnergy: true } a) sum += Math.Abs(a.Energy);
            return sum > 0 ? sum : 1e-30;
        }

        /// <summary>異なるモジュールの電荷どうしの静電エネルギー k Σ qi qj / r (今の位置、直接総和)。</summary>
        internal static double CrossCoulombEnergy(SimulationState w, double k)
        {
            var sets = new List<List<(Core.Mathematics.Vec3d X, double Q)>>();
            foreach (var m in w.Modules.Values)
                if (m is IChargeSource { HasCharges: true } cs)
                {
                    var list = new List<(Core.Mathematics.Vec3d, double)>();
                    cs.ReadCharges((_, x, q) => { if (q != 0) list.Add((x, q)); });
                    sets.Add(list);
                }
            double u = 0;
            for (int a = 0; a < sets.Count; a++)
                for (int b = a + 1; b < sets.Count; b++)
                    foreach (var (xa, qa) in sets[a])
                        foreach (var (xb, qb) in sets[b])
                        {
                            double r = (xa - xb).Length;
                            if (r > 0) u += k * qa * qb / r;
                        }
            return u;
        }
    }

    internal sealed class State : IModuleState, IEnvironmentState
    {
        public ModuleId Module => ModuleIdValue;
        public Core.Mathematics.Vec3d Gravity { get; init; }
        /// <summary>c² ε0 μ0 − 1。</summary>
        public double Mismatch { get; init; }
        /// <summary>1/(4πε0) (シーン設定)。</summary>
        public double CoulombK { get; init; }
        /// <summary>全体の状態 (コンパイルの後にホストがつなぐ。全体の監視量に使う)。</summary>
        public SimulationState? World { get; set; }
        public IReadOnlyList<EntityId> Entities => [];
        public void CopyTo(IModuleState destination) { }
        public IModuleState CreateEmptyLike() => new State { Gravity = Gravity, Mismatch = Mismatch, CoulombK = CoulombK, World = World };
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
