using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Fluid.Sph;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Fluid;

/// <summary>流体力学 (設計 09)。S09-T02: DFSPH の液体と、固定物 (PhysicalMaterial.fixed の box・sphere と plane) の境界粒子。S09-T04: 圧縮性 SPH の気体。</summary>
/// <param name="stableDtScale">安定な刻みに掛ける倍率 (精密再計算で 1/TimeFactor、S09-T08)。</param>
public sealed class FluidModule(double stableDtScale = 1) : IPhysicsModule, IRefinable
{
    /// <summary>精密再計算 (S09-T08): 刻みを 1/TimeFactor (液体の CFL・気体の CFL も)、空間の倍率 2 なら粒子の間隔を半分に。</summary>
    public IPhysicsModule Refined(Refinement r) => new FluidModule(stableDtScale / r.TimeFactor);
    public void RefineScene(SceneDocument scene, Refinement r)
    {
        if (r.SpaceFactor == 1) return;
        foreach (var e in scene.Entities)
            if (e.GetComponent<FluidVolumeComponent>(FluidVolumeComponent.Name) is { } fv)
            {
                fv.Spacing /= r.SpaceFactor;
                e.SetComponent(FluidVolumeComponent.Name, fv);
            }
    }

    public static readonly ModuleId ModuleIdValue = new("fluid");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "流体力学";
    public IReadOnlyList<IComponentSchema> Components => [FluidVolumeComponent.Schema, FluidSinkComponent.Schema];
    public IReadOnlyList<ModuleId> DependsOn => [];
    /// <summary>流体の近似 (S13-T07。S09-T08 で監視量とあわせて見直す)。液体のあるシーンでだけ一覧に出る。</summary>
    public IReadOnlyList<ApproximationDescriptor> Approximations { get; } =
    [
        new("fluid.weakCompressibility", "液体の圧縮 (DFSPH)", "非圧縮の液体を、密度の誤差が許容値以下になるまでの反復で近似する",
            "平均の密度誤差 ≤ 0.1%、発散の誤差 ≤ 0.1%",
            null, s => s is FluidState { Solver: not null }),
        new("fluid.noMovingSolids", "流体と連成しない動く物体", "液体は剛体・変形体の箱・球と力をやり取りする (S09-T03・T10)。それ以外の動く物体 (ほかの形の物体) とはやり取りせず、気体は動く物体とやり取りしない",
            "液体のあるシーンの動く物体が箱・球だけ",
            s => s is FluidState { MovingBodies: > 0 } f ? ValidityResult.Out($"動く物体 {f.MovingBodies} 個は流体と力をやり取りしません") : ValidityResult.Ok,
            s => s is FluidState { Solver: not null }),
        new("fluid.explicitCoupling", "流体と剛体の陽的な連成 (1 ステップ遅れ)",
            "流体が剛体に及ぼした力積と角力積を、次のステップの間一定の外力・トルクとして使う。剛体の位置・速度はステップの初めの写しを外挿して境界粒子を動かす。全体の刻みは流体の CFL の刻みにする",
            "1 ステップでの剛体の速さの変化が小さい (付加質量が物体の質量に比べて大きすぎない)",
            null, s => s is FluidState { CoupledBodies: > 0 }),
        new("fluid.boussinesq", "自然対流のブシネスク近似",
            "温度による密度の変化を、重力の倍率 1 − β (T − T0) (T0 は初めの液体の平均の温度) だけで表す (質量・体積は変えない)。"
            + "自由表面のない閉じた容器では一様な重力を除いて浮力だけを与える (静水圧は表示の圧力に足す)",
            "温度差による密度の変化が小さい (β ΔT ≪ 1)",
            s => s is FluidState f && f.Expansion > 0 && f.Temperature.Length > 0 && f.Expansion * (f.Temperature.Max() - f.Temperature.Min()) > 0.1
                ? ValidityResult.Out($"β ΔT = {f.Expansion * (f.Temperature.Max() - f.Temperature.Min()):F2} (0.1 を超える)") : ValidityResult.Ok,
            s => s is FluidState { Solver: not null } f && f.Expansion > 0),
        new("fluid.softModes", "変形体との連成の変形の空間",
            "液体と変形体は、頂点ごとではなく基準形状の座標の 2 次までの多項式の動き (剛体の動き・一様な伸び縮みとずれ・曲げ) で力と動きをやり取りする。"
            + "物体が硬く変形の振動が刻みで解けないときは剛体の動きだけ。頂点 1 つの細かさの変形 (局所のへこみ) と、解けない振動の変形は液体へ返さない",
            "液体による変形が物体全体の滑らかな変形 (または無視できる大きさ p/E)",
            null, s => s is FluidState f && f.Coupled.Any(c => c.Soft)),
        new("fluid.sph", "SPH による離散化", "流体を粒子の集まりで表し、量を核関数 (半径 H = 2 × 間隔、気体は粒子ごと) で平均する",
            "流れの構造の大きさ > 粒子の間隔の 4 倍 (それより細かい渦・波・境界層は表せない)",
            null, s => s is FluidState f && (f.Solver is not null || f.Gas is not null)),
        new("fluid.artificialViscosity", "人工粘性 (気体)", "衝撃波を数粒子の幅に広げる人工の粘性 (Monaghan 1992) と人工の熱伝導 (Price 2008)。重力源があるときはずれの流れで弱める (Balsara 1995)",
            "衝撃波の近く以外で粘性の寄与が小さいこと",
            null, s => s is FluidState { Gas: not null }),
        new("fluid.alphaViscosity", "α 粘性 (降着円盤)", "円盤の乱流による角運動量の外向きの輸送を、ずれの粘性 ν = α c_s² / Ω (シャクラ・スニヤエフ 1973) で表す",
            "円盤が薄い (音速が回転の速さより十分小さい)",
            null, s => s is FluidState f && f.GasAlpha.Any(a => a > 0)),
        new("fluid.selfGravity", "気体の自己重力の軟化", "気体の粒子どうしの重力を軟化長 ε (粒子の間隔) のプラマーの形 G m r/(r² + ε²)^(3/2) で数える。粒子が 1 万個より多ければ Barnes-Hut (θ = 0.3)",
            "重力でまとまる構造 (ジーンズ長・円盤の厚さ) が軟化長の数倍より大きい",
            null, s => s is FluidState { Gas.SelfG: > 0 }),
        new("fluid.opticallyThinCooling", "光学的に薄い放射冷却 (気体)", "気体の粒子ごとに 4 κ σ (T⁴ − T_env⁴) を放射で失う (放射は吸われずに外へ出る。プランク平均の不透明度 κ)",
            "気体の光学的厚さ τ ≈ κ Σm / (π R²) < 1",
            s => s is FluidState f && f.GasOpticalDepth() is var tau && tau >= 1 ? ValidityResult.Out($"光学的厚さ {tau:G3} (1 以上)") : ValidityResult.Ok,
            s => s is FluidState { Gas.Opacity: not null }),
    ];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];
    public IModuleState Compile(SceneDocument scene, ModuleContext ctx)
    {
        var st = FluidState.Build(scene);
        // 物体モジュールの Body のうち液体と連成しないもの (S13-T07、近似の表示用。S09-T03 で剛体の箱・球は連成する)
        st.MovingBodies = scene.Entities.Count(e => e.Components.ContainsKey("Body")) - st.CoupledBodies;
        return st;
    }
    public IModuleStepper CreateStepper(ModuleContext ctx) => new FluidStepper(ctx.Scene.Settings.Gravity, stableDtScale);
    public IReadOnlyList<IInvariant> Invariants(IModuleState s)
    {
        if (s is not FluidState f || (f.Solver is null && f.Gas is null)) return [];
        var list = new List<IInvariant> { new MassInvariant(), new MomentumInvariant(), new EnergyBalanceInvariant() };
        if (f.Solver is not null) { list.Add(new DensityErrorInvariant()); list.Add(new HeatBalanceInvariant(Math.Max(f.ThermalEnergy(), 1e-12))); }
        return list;
    }

    /// <summary>fluid.mass (S09-T08): 液体と気体の粒子の質量 + 吸い込んだ質量。粒子の数で管理するので誤差 0。</summary>
    internal sealed class MassInvariant : IInvariant
    {
        public string Key => "fluid.mass";
        public string DisplayName => "質量 (流体)";
        public InvariantKind Kind => InvariantKind.Conserved;
        public double Scale(IModuleState s) => Evaluate(s);
        public double Evaluate(IModuleState s) => s is FluidState f ? f.TotalMass() : 0;
    }

    /// <summary>fluid.momentum (S09-T08): 外力も壁もないとき (重力 0、境界粒子・重力源・連成なし)、運動量 (+ 吸い込んだ分) が初めのまま。</summary>
    internal sealed class MomentumInvariant : IInvariant
    {
        public string Key => "fluid.momentum";
        public string DisplayName => "運動量 (流体)";
        public InvariantKind Kind => InvariantKind.Constraint;
        public bool IsApplicable(IModuleState s) => s is FluidState f && f.Isolated;
        public double Scale(IModuleState s) => s is FluidState f ? Math.Max(f.MomentumScale, 1e-3 * f.TotalMass()) : 1;
        public double Evaluate(IModuleState s) => s is FluidState f ? (f.TotalMomentum() - f.MomentumRef).Length : 0;
    }

    /// <summary>
    /// fluid.energyBalance (S09-T08): 液体の力学的エネルギー + 散逸 − 剛体がした仕事、と気体の運動 + 内部 + 位置 (一様重力・固定の重力源) + 吸い込んだ分。
    /// 液体の散逸はつめ車式なので、エネルギーが増える誤差だけを示す。気体は保存系なので増減どちらも示す。気体の重力源に動く剛体があるときは対象外 (全体の収支で見る)。
    /// </summary>
    internal sealed class EnergyBalanceInvariant : IInvariant
    {
        public string Key => "fluid.energyBalance";
        public string DisplayName => "エネルギー収支 (流体)";
        public InvariantKind Kind => InvariantKind.Balance;
        public bool IsApplicable(IModuleState s) => s is FluidState f && f.BodySourceIds.Count == 0;
        public double Scale(IModuleState s) => s is FluidState f ? Math.Max(f.EnergyScale(), 1e-30) : 1;
        public double Evaluate(IModuleState s) => s is FluidState f ? f.EnergyBalance() : 0;
    }

    /// <summary>fluid.densityError (S09-T08): 液体の粒子の圧縮の最大 (ρ − ρ0) / ρ0。目標 0.1%、1% で警告 (誤差 = 値 / 10 を共通の閾値 1e-3 と比べる)。</summary>
    internal sealed class DensityErrorInvariant : IInvariant
    {
        public string Key => "fluid.densityError";
        public string DisplayName => "液体の密度の誤差 (最大の圧縮)";
        public InvariantKind Kind => InvariantKind.Constraint;
        public double Scale(IModuleState s) => 10;
        public double Evaluate(IModuleState s)
        {
            if (s is not FluidState { Solver: { } sol }) return 0;
            double m = 0;
            foreach (var r in sol.Rho) m = Math.Max(m, r / sol.Rho0 - 1);
            return m;
        }
    }

    /// <summary>液体の熱の収支 (S09-T05): Σ m c T + 固定物へ出た熱 + 剛体へ渡した熱 が一定。</summary>
    internal sealed class HeatBalanceInvariant(double scale) : IInvariant
    {
        public string Key => "fluid.heatBalance";
        public string DisplayName => "熱の収支 (液体)";
        public InvariantKind Kind => InvariantKind.Balance;
        public double Scale(IModuleState s) => scale;
        public double Evaluate(IModuleState s) => s is FluidState f ? f.ThermalEnergy() + f.HeatOut + f.HeatSent : 0;
    }
}

public sealed class FluidState : IModuleState, IParticleState, IIntegratingState, IQuantityState, IParticleQuantityState, ISurfaceState, IRigidCouplingSink, IEnergyAccount
{
    // ---- 剛体との連成 (S09-T03) ----
    /// <summary>液体と連成する剛体 (箱・球)。Local は形状の局所座標 (拡大を含む) の境界粒子、Start は Solver.BX の中の位置。</summary>
    /// <summary>Soft: 変形体 (S09-T10)。境界粒子は四面体の重心座標で頂点に結びつける (Local は初めの配置の形状の局所座標)。</summary>
    public sealed record CoupledBody(EntityId Id, string Kind, Vec3d Half, Vec3d[] Local, int Start, double Conductivity = 0, double InitialTemperature = 0, bool Soft = false);

    /// <summary>
    /// 変形体の境界粒子と四面体の結びつき (S09-T10)。粒子 p は四面体 Tet[p] の頂点 (物体の中の番号) Node[4p..4p+3] の重み W[4p..4p+3] (和は 1) の和。
    /// 位置・速度を頂点の 1 次の補間にし、力積・熱を同じ重みで頂点へ配る (Σw = 1 と Σ w x_a = x_p なので運動量・角運動量・熱がちょうど渡る)。
    /// </summary>
    internal sealed record SoftBind(int[] Node, double[] W, int[] Tet, double[] RestVolume);

    // ---- 監視 (S09-T08) ----
    public Vec3d MomentumRef;
    public double MomentumScale;
    /// <summary>外力も壁もない (運動量が保たれるはず): 一様重力 0、境界粒子なし、重力源なし、連成なし。</summary>
    public bool Isolated =>
        Gravity == Vec3d.Zero && GasGravity == Vec3d.Zero && (Solver is null || Solver.BX.Length == 0) && (Gas is null || (Gas.BX.Length == 0 && Gas.SourceGM.Length == 0))
        && Solids.Length == 0 && Coupled.Length == 0 && !(MutualGravity && FixedSources.Length > 0);
    public Vec3d GasGravity;
    internal void InitMonitoring()
    {
        MomentumRef = TotalMomentum();
        MomentumScale = 0;
        if (Solver is { } s) foreach (var v in s.V) MomentumScale += s.Mass * v.Length;
        if (Gas is { } g) for (int i = 0; i < g.Count; i++) MomentumScale += g.M[i] * g.V[i].Length;
    }
    public double TotalMass()
    {
        double m = AccretedMass + (Solver is { } s ? s.Count * s.Mass : 0);
        if (Gas is { } g) foreach (var x in g.M) m += x;
        return m;
    }
    public Vec3d TotalMomentum()
    {
        var p = AccretedMomentum;
        if (Solver is { } s) foreach (var v in s.V) p += s.Mass * v;
        if (Gas is { } g) p += g.Momentum();
        return p;
    }
    /// <summary>自己重力の軟化長と粒子の間隔の比。</summary>
    public static double SelfGravitySoftening = 2;
    /// <summary>気体の位置エネルギー (一様重力・固定の重力源・自己重力)。</summary>
    public double GasPotential()
    {
        if (Gas is not { } g) return 0;
        double e = 0;
        for (int i = 0; i < g.Count; i++)
        {
            e -= g.M[i] * Vec3d.Dot(GasGravity, g.X[i]);
            if (MutualGravity) foreach (var (p, gm) in FixedSources) { double r = (g.X[i] - p).Length; if (r > 0) e -= g.M[i] * gm / r; }
        }
        return e + g.SelfPotential();
    }
    public double EnergyBalance()
    {
        double e = 0;
        if (Solver is not null) e += MechanicalEnergy() + Dissipated - CouplingWork - BuoyancyWork;
        if (Gas is { } g) e += g.KineticEnergy() + g.InternalEnergy() + GasPotential() + AccretedEnergy + g.Radiated;
        return e;
    }
    public double EnergyScale()
    {
        double e = 0;
        if (Solver is { } s) e += s.KineticEnergy() + Math.Abs(MechanicalEnergy() - s.KineticEnergy()) + Dissipated;
        if (Gas is { } g) e += g.KineticEnergy() + g.InternalEnergy() + Math.Abs(GasPotential()) + Math.Abs(AccretedEnergy) + Math.Abs(g.Radiated);
        return e;
    }

    // ---- 熱 (S09-T05) ----
    /// <summary>液体の粒子の温度 (K)。比熱 (J/(kg·K)) と熱伝導率 (W/(m·K))。</summary>
    public double[] Temperature = [];
    public double SpecificHeat, Conductivity;
    /// <summary>境界粒子の温度 (K) と熱伝導率 (0 は断熱: 平面)。固定物は初めの温度のままの熱の溜め、動く剛体はステップの初めの温度。</summary>
    public double[] BoundaryT = [], BoundaryK = [];
    /// <summary>固定物へ出た熱 (J、通算)。剛体へ渡した熱 (J、通算。受け渡し型で次のステップに剛体が受け取る)。</summary>
    public double HeatOut, HeatSent;
    private double[] _bHeat = [];
    /// <summary>直近のステップで境界粒子ごとに液体から受け取った熱 (J。負なら液体へ渡した)。</summary>
    public ReadOnlySpan<double> BoundaryHeat => _bHeat;
    /// <summary>液体の熱エネルギー Σ m c T (J)。</summary>
    public double ThermalEnergy()
    {
        if (Solver is not { } s) return 0;
        double e = 0;
        foreach (var t in Temperature) e += t;
        return s.Mass * SpecificHeat * e;
    }

    /// <summary>熱伝導を dt だけ進め、剛体ごとに受け取った熱を返す (固定物へ出た熱は HeatOut へ)。</summary>
    internal double[] ConductHeat(double dt)
    {
        var heat = new double[Coupled.Length];
        if (Solver is not { } s || Temperature.Length == 0) return heat;
        for (int k = 0; k < Coupled.Length; k++)
        {
            var c = Coupled[k];
            if (c.Soft)
            {
                // 変形体: 頂点の温度の補間 (S09-T10)
                if (SoftReady(k, out var ss, out var bind, out int i0))
                    for (int j = 0; j < c.Local.Length; j++)
                    {
                        double t = 0;
                        for (int a = 0; a < 4; a++) t += bind.W[4 * j + a] * ss.T[i0 + bind.Node[4 * j + a]];
                        BoundaryT[c.Start + j] = t;
                    }
                continue;
            }
            double tr = Snapshot is { } sn && SnapIndex.Length > k && SnapIndex[k] >= 0 ? sn.T[SnapIndex[k]] : c.InitialTemperature;
            for (int j = 0; j < c.Local.Length; j++) BoundaryT[c.Start + j] = tr;
        }
        if (_bHeat.Length != s.BX.Length) _bHeat = new double[s.BX.Length];
        s.ConductHeat(Temperature, SpecificHeat, Conductivity, dt, BoundaryT, BoundaryK, _bHeat);
        int m0 = Math.Min(s.MovingStart, s.BX.Length);
        double outFixed = 0;
        for (int b = 0; b < m0; b++) outFixed += _bHeat[b];
        HeatOut += outFixed;
        for (int k = 0; k < Coupled.Length; k++)
        {
            var c = Coupled[k];
            double q = 0;
            for (int j = 0; j < c.Local.Length; j++) q += _bHeat[c.Start + j];
            heat[k] = q;
            if (c.Soft && SoftReady(k, out _, out var bind, out _))
                for (int j = 0; j < c.Local.Length; j++)
                    for (int a = 0; a < 4; a++) NodeBuf[k][4 * bind.Node[4 * j + a] + 3] += bind.W[4 * j + a] * _bHeat[c.Start + j];
        }
        return heat;
    }
    public CoupledBody[] Coupled = [];
    public int CoupledBodies => Solver is null ? 0 : Coupled.Length;
    /// <summary>剛体が液体にした仕事の累計 (J)。全体の収支では内部のやり取り。</summary>
    public double CouplingWork;
    /// <summary>体膨張係数 β (1/K) と基準の温度 T0 (K)。重力の倍率 1 − β (T − T0) (ブシネスク近似、自然対流)。</summary>
    public double Expansion, ReferenceTemperature;
    /// <summary>
    /// 自由表面のない閉じた容器 (すべての粒子の核関数の台が液体と壁で埋まっている・周期境界なし・連成する物体なし) で自然対流を扱うか。
    /// このとき一様な重力は静水圧とちょうど釣り合うだけなので、運動の式から除き浮力 −β (T − T0) g だけを与える。
    /// 静水圧 (ρ g の勾配) を SPH の圧力勾配で釣り合わせると、その離散化の誤差 (並びが乱れると ρ g の 1% ほど) が小さな浮力 (β ΔT g) を埋もれさせ、
    /// 立方体の容器のヌセルト数が 10% 小さくなった。圧力の表示には静水圧 ρ0 |g| (液体の上端 − 高さ) を足す。
    /// </summary>
    public bool Enclosed;
    public double EnclosedTop;
    /// <summary>浮力 (重力の倍率の 1 からの差の分の力) が液体にした仕事の累計 (J)。熱から運動へ移ったエネルギーで、収支では外からの仕事に数える。</summary>
    public double BuoyancyWork;
    private Vec3d[] _vBefore = [];

    /// <summary>閉じた容器で運動の式から除いた静水圧 (Pa、表示用)。それ以外は 0。</summary>
    internal double HydrostaticPressure(Vec3d x)
    {
        if (!Enclosed || Solver is not { } s) return 0;
        double g = Gravity.Length;
        return g > 0 ? s.Rho0 * g * (EnclosedTop - Vec3d.Dot(x, -Gravity / g)) : 0;
    }

    /// <summary>温度から重力の倍率を決める (温度が一様でなければ)。使ったら true。</summary>
    internal bool SetBuoyancy(DfsphSolver s)
    {
        if (!(Expansion > 0) || Temperature.Length != s.Count) { s.GravityScale = []; return false; }
        if (s.GravityScale.Length != s.Count) s.GravityScale = new double[s.Count];
        double one = Enclosed ? 0 : 1;
        for (int i = 0; i < s.Count; i++) s.GravityScale[i] = one - Expansion * (Temperature[i] - ReferenceTemperature);
        if (_vBefore.Length != s.Count) _vBefore = new Vec3d[s.Count];
        Array.Copy(s.V, _vBefore, s.Count);
        return true;
    }

    /// <summary>浮力の仕事 Σ m (倍率 − 1) g · (v の初めと終わりの平均) Δt を足す。</summary>
    internal void AddBuoyancyWork(DfsphSolver s, double dt)
    {
        double w = 0;
        double one = Enclosed ? 0 : 1;
        for (int i = 0; i < s.Count; i++) w += (s.GravityScale[i] - one) * Vec3d.Dot(s.Gravity, 0.5 * (_vBefore[i] + s.V[i]));
        BuoyancyWork += s.Mass * w * dt;
    }
    /// <summary>液体の散逸の累計 (J、つめ車式: 初めの力学的エネルギー − (今 − 連成の仕事) の最大)。</summary>
    public double Dissipated;
    public double InitialEnergy;
    public Vec3d Gravity;
    /// <summary>液体の力学的エネルギー (運動 + 一様重力の位置エネルギー)。</summary>
    public double MechanicalEnergy()
    {
        if (Solver is not { } s) return 0;
        double e = 0;
        var g = Enclosed ? Vec3d.Zero : Gravity;   // 閉じた容器では一様な重力を除くので位置エネルギーも数えない
        for (int i = 0; i < s.Count; i++) e += s.Mass * (0.5 * s.V[i].LengthSquared - Vec3d.Dot(g, s.X[i]));
        return e;
    }
    bool IEnergyAccount.HasEnergy => CoupledBodies > 0;
    double IEnergyAccount.Energy => MechanicalEnergy() + Dissipated;
    double IEnergyAccount.ExternalInput => BuoyancyWork;

    // ステップ中の連成の作業領域
    internal RigidSnapshot? Snapshot;
    internal int[] SnapIndex = [];
    // 変形体 (S09-T10): 写し、物体の番号、結びつき (初めて写しを見たときに作る)、頂点ごとの力積と熱の作業領域 (4 つずつ)
    internal SoftSnapshot? SoftSnap;
    internal int[] SoftIndex = [];
    internal SoftBind?[] Binds = [];
    internal double[][] NodeBuf = [];

    /// <summary>変形体 k の写しと結びつきがあるか (なければ初めの配置のまま動かない)。i0 は写しの頂点の通し番号の始まり。</summary>
    internal bool SoftReady(int k, out SoftSnapshot snap, out SoftBind bind, out int i0)
    {
        snap = SoftSnap!; bind = null!; i0 = 0;
        if (SoftSnap is null || SoftIndex.Length <= k || SoftIndex[k] < 0 || Binds.Length <= k || Binds[k] is null) return false;
        bind = Binds[k]!; i0 = SoftSnap.NodeStart[SoftIndex[k]];
        return true;
    }

    /// <summary>
    /// 変形体の境界粒子を基準形状の四面体に結びつける。初めの配置の位置を含む四面体 (重心座標が最も負でないもの) を選び、
    /// 外にわずかに出た粒子 (球の表面の多面体の近似の外) はその四面体の重心座標の外挿のまま (重みの和は 1)。
    /// </summary>
    internal static SoftBind Bind(SoftSnapshot s, int body, Vec3d[] points)
    {
        int n0 = s.NodeStart[body], t0 = s.TetStart[body], tn = s.TetCount[body];
        var node = new int[4 * points.Length]; var w = new double[4 * points.Length]; var tet = new int[points.Length]; var rv = new double[points.Length];
        Span<double> bw = stackalloc double[4];
        for (int p = 0; p < points.Length; p++)
        {
            double best = double.NegativeInfinity; int bt = -1;
            for (int t = t0; t < t0 + tn; t++)
            {
                var x0 = s.Rest[s.Tets[4 * t]];
                var e1 = s.Rest[s.Tets[4 * t + 1]] - x0; var e2 = s.Rest[s.Tets[4 * t + 2]] - x0; var e3 = s.Rest[s.Tets[4 * t + 3]] - x0;
                var m = new Mat3d(e1.X, e2.X, e3.X, e1.Y, e2.Y, e3.Y, e1.Z, e2.Z, e3.Z);
                if (Math.Abs(m.Determinant) < 1e-300) continue;
                var l = m.Inverse() * (points[p] - x0);
                double w0 = 1 - l.X - l.Y - l.Z;
                double mn = Math.Min(Math.Min(w0, l.X), Math.Min(l.Y, l.Z));
                if (mn > best) { best = mn; bt = t; bw[0] = w0; bw[1] = l.X; bw[2] = l.Y; bw[3] = l.Z; }
                if (best >= 0) break;
            }
            if (bt < 0) throw new InvalidOperationException("変形体の四面体が見つかりません");
            tet[p] = bt;
            for (int a = 0; a < 4; a++) { node[4 * p + a] = s.Tets[4 * bt + a] - n0; w[4 * p + a] = bw[a]; }
            rv[p] = TetVolume(s.Rest, s.Tets, bt);
        }
        return new SoftBind(node, w, tet, rv);
    }

    internal static double TetVolume(Vec3d[] x, int[] tets, int t)
    {
        var x0 = x[tets[4 * t]];
        return Vec3d.Dot(x[tets[4 * t + 1]] - x0, Vec3d.Cross(x[tets[4 * t + 2]] - x0, x[tets[4 * t + 3]] - x0)) / 6;
    }
    internal Vec3d[] ImpulseSum = [], AngularImpulseSum = [];
    internal double BoundaryTime;
    /// <summary>動く物体の形 (液体の粒子を中へ入れない。物体の速度との相対の法線速度を消す)。</summary>
    public SolidShape[] MovingSolids = [];

    /// <summary>剛体 k の、時刻 t の重心と形状の向き (写しがなければ初めの配置)。</summary>
    internal (Vec3d X, Quatd Q, Vec3d Com, Vec3d V, Vec3d W) BodyAt(int k, double t, Transform initial)
    {
        if (Snapshot is { } sn && SnapIndex[k] >= 0)
        {
            int i = SnapIndex[k];
            var (x, q) = sn.PoseAt(i, t);
            return (x, q, sn.Com[i], sn.V[i], sn.W[i]);
        }
        return (initial.Position, initial.Rotation, Vec3d.Zero, Vec3d.Zero, Vec3d.Zero);
    }
    internal Transform[] InitialPose = [];

    /// <summary>動く境界粒子を時刻 t の位置・速度にする (S09-T03)。</summary>
    internal void PlaceBoundary(double t)
    {
        if (Solver is not { } s || Coupled.Length == 0) return;
        if (MovingSolids.Length != Coupled.Length) MovingSolids = new SolidShape[Coupled.Length];
        for (int k = 0; k < Coupled.Length; k++)
        {
            var c = Coupled[k];
            if (c.Soft) { PlaceSoft(s, k, t); continue; }
            var (x, q, com, v, w) = BodyAt(k, t, InitialPose[k]);
            for (int j = 0; j < c.Local.Length; j++)
            {
                var r = q.Rotate(c.Local[j] - com);
                s.BX[c.Start + j] = x + r;
                s.BV[c.Start + j] = v + Vec3d.Cross(w, r);
            }
            MovingSolids[k] = new SolidShape(c.Kind, x - q.Rotate(com), q, c.Half, v, w, x);
        }
        BoundaryTime = t;
    }

    /// <summary>
    /// 変形体 k の境界粒子を時刻 t の位置・速度にする (S09-T10): 頂点の位置 (写しを速度で外挿) と速度の重心座標の補間。
    /// 粒子の体積 ψ は四面体の体積の比 (det F) で変える。写しがなければ初めの配置のまま。押し出しの形は持たない (境界粒子の圧力だけで押し返す)。
    /// </summary>
    private void PlaceSoft(DfsphSolver s, int k, double t)
    {
        var c = Coupled[k];
        MovingSolids[k] = new SolidShape("none", Vec3d.Zero, Quatd.Identity, Vec3d.Zero);
        if (!SoftReady(k, out var ss, out var bind, out int i0)) return;
        double tau = t - ss.Time;
        if (_softX.Length < ss.X.Length) _softX = new Vec3d[ss.X.Length];
        int nn = ss.NodeCount[SoftIndex[k]];
        for (int a = i0; a < i0 + nn; a++) _softX[a] = ss.X[a] + tau * ss.V[a];
        bool psi = s.Psi.Length == s.BX.Length;
        for (int j = 0; j < c.Local.Length; j++)
        {
            Vec3d x = Vec3d.Zero, v = Vec3d.Zero;
            for (int a = 0; a < 4; a++)
            {
                int i = i0 + bind.Node[4 * j + a]; double w = bind.W[4 * j + a];
                x += w * _softX[i]; v += w * ss.V[i];
            }
            s.BX[c.Start + j] = x; s.BV[c.Start + j] = v;
            if (!psi) continue;
            double vol = TetVolume(_softX, ss.Tets, bind.Tet[j]);
            s.Psi[c.Start + j] = s.Mass * (bind.RestVolume[j] > 0 && vol > 0 ? vol / bind.RestVolume[j] : 1);
        }
    }
    private Vec3d[] _softX = [];

    /// <summary>境界粒子の力積を剛体ごとの力積・角力積 (重心の周り) に足し、液体が受けた仕事 (−J·v_b) を数える。</summary>
    internal void AddImpulses(Vec3d[] imp)
    {
        if (Solver is not { } s) return;
        for (int k = 0; k < Coupled.Length; k++)
        {
            var c = Coupled[k];
            int off = c.Start - s.MovingStart;
            if (c.Soft)
            {
                // 変形体 (S09-T10): 粒子の力積を同じ重みで頂点へ
                bool ready = SoftReady(k, out _, out var bind, out _);
                for (int p = 0; p < c.Local.Length; p++)
                {
                    var jb = imp[off + p];
                    CouplingWork -= Vec3d.Dot(jb, s.BV[c.Start + p]);
                    ImpulseSum[k] += jb;
                    if (!ready) continue;
                    var buf = NodeBuf[k];
                    for (int a = 0; a < 4; a++)
                    {
                        int nd = 4 * bind.Node[4 * p + a]; double w = bind.W[4 * p + a];
                        buf[nd] += w * jb.X; buf[nd + 1] += w * jb.Y; buf[nd + 2] += w * jb.Z;
                    }
                }
                continue;
            }
            var (x, _, _, _, _) = BodyAt(k, BoundaryTime, InitialPose[k]);
            var j = Vec3d.Zero; var l = Vec3d.Zero;
            for (int p = 0; p < c.Local.Length; p++)
            {
                var jb = imp[off + p];
                j += jb;
                l += Vec3d.Cross(s.BX[c.Start + p] - x, jb);
                CouplingWork -= Vec3d.Dot(jb, s.BV[c.Start + p]);
            }
            ImpulseSum[k] += j; AngularImpulseSum[k] += l;
        }
    }

    /// <summary>Surface: 表面のメッシュで描く液体 (S09-T06)。</summary>
    public sealed record Volume(EntityId Entity, int Start, int Count, bool Surface = false);
    public ModuleId Module => FluidModule.ModuleIdValue;
    public Volume[] Volumes = [];
    /// <summary>液体がなければ null。</summary>
    public DfsphSolver? Solver;
    /// <summary>気体の体積 (Start・Count は Gas の粒子の番号)。</summary>
    public Volume[] GasVolumes = [];
    /// <summary>気体がなければ null (S09-T04)。</summary>
    public CompressibleSphSolver? Gas;

    // ---- 降着円盤 (S09-T07) ----
    /// <summary>気体の粒子ごとの体積の番号 (吸い込みで粒子が減っても、体積ごとの範囲を作り直せるように)。体積ごとの α。</summary>
    public int[] GasOwner = [];
    public double[] GasAlpha = [];
    /// <summary>体積ごとの放射の不透明度 κ (m²/kg) と定積比熱 c_v = R / ((γ − 1) M)。</summary>
    public double[] GasOpacity = [], GasCv = [];
    public const double GasConstant = 8.314462618;

    /// <summary>粒子ごとの不透明度と比熱を体積の値から作る (放射しないなら Opacity = null)。</summary>
    internal void ApplyGasRadiation()
    {
        if (Gas is not { } g) return;
        if (!GasOpacity.Any(k => k > 0)) { g.Opacity = null; return; }
        g.Opacity = [.. GasOwner.Select(o => GasOpacity[o])];
        g.SpecificHeatV = [.. GasOwner.Select(o => GasCv[o])];
    }

    /// <summary>気体の光学的厚さの見積もり κ_max Σm / (π R²) (R は重心から最も遠い粒子までの距離)。</summary>
    public double GasOpticalDepth()
    {
        if (Gas is not { Count: > 0 } g || g.Opacity is null) return 0;
        double m = 0; var c = Vec3d.Zero;
        for (int i = 0; i < g.Count; i++) { m += g.M[i]; c += g.M[i] * g.X[i]; }
        c /= m;
        double r2 = 0; for (int i = 0; i < g.Count; i++) r2 = Math.Max(r2, (g.X[i] - c).LengthSquared);
        return r2 > 0 ? g.Opacity.Max() * m / (Math.PI * r2) : 0;
    }
    /// <summary>重力源 (シーン設定の万有引力が有効なとき): 質量のある固定物 (位置と G M)。剛体はステップごとに物体モジュールの写しから。</summary>
    public (Vec3d X, double GM)[] FixedSources = [];
    public bool MutualGravity;
    public double G;
    /// <summary>吸い込み (FluidSink) の形。</summary>
    public SolidShape[] Sinks = [];
    /// <summary>吸い込んだ質量 (kg)・運動量 (kg m/s)・エネルギー (運動 + 内部、J)。</summary>
    public double AccretedMass, AccretedEnergy;
    public Vec3d AccretedMomentum, AccretedAngularMomentum;
    // ステップごとの剛体の重力源 (写しの番号)
    internal List<EntityId> BodySourceIds = [];

    /// <summary>気体に重力源を設定する (固定物 + 物体モジュールの剛体の写し)。</summary>
    internal void SetGasSources(CompressibleSphSolver gas, StepContext ctx)
    {
        BodySourceIds.Clear();
        if (!MutualGravity || !(G > 0)) { gas.SourceX = []; gas.SourceV = []; gas.SourceGM = []; return; }
        var x = new List<Vec3d>(); var v = new List<Vec3d>(); var gm = new List<double>();
        foreach (var (p, m) in FixedSources) { x.Add(p); v.Add(Vec3d.Zero); gm.Add(m); }
        foreach (var m in ctx.State.Modules.Values)
            if (m is IRigidCouplingSource src)
            {
                var sn = src.RigidCoupling;
                for (int i = 0; i < sn.Count; i++)
                {
                    if (!(sn.Mass[i] > 0)) continue;
                    x.Add(sn.X[i] + (ctx.Time - sn.Time) * sn.V[i]); v.Add(sn.V[i]); gm.Add(G * sn.Mass[i]);
                    BodySourceIds.Add(sn.Ids[i]);
                }
                break;
            }
        gas.SourceX = [.. x]; gas.SourceV = [.. v]; gas.SourceGM = [.. gm];
    }

    /// <summary>α 粘性: ν_i = α c_s² / Ω_i、Ω_i² = Σ G M / r³ (重力源のまわりのケプラーの角速度)。</summary>
    internal void SetDiskViscosity(CompressibleSphSolver gas)
    {
        if (!GasAlpha.Any(a => a > 0) || gas.SourceGM.Length == 0) { gas.Nu = null; return; }
        if (gas.Nu is null || gas.Nu.Length != gas.Count) gas.Nu = new double[gas.Count];
        var nu = gas.Nu;
        for (int i = 0; i < gas.Count; i++)
        {
            double a = GasAlpha[GasOwner[i]], w2 = 0;
            if (a > 0)
                for (int k = 0; k < gas.SourceGM.Length; k++)
                {
                    double r2 = (gas.X[i] - gas.SourceX[k]).LengthSquared;
                    if (r2 > 0) w2 += gas.SourceGM[k] / (r2 * Math.Sqrt(r2));
                }
            nu[i] = a > 0 && w2 > 0 ? a * gas.SoundSpeed[i] * gas.SoundSpeed[i] / Math.Sqrt(w2) : 0;
        }
    }

    /// <summary>吸い込み: 吸い込みの形の中の気体の粒子を取り除き、質量・運動量・エネルギーを数える。体積ごとの範囲を作り直す。</summary>
    internal void Accrete(CompressibleSphSolver gas)
    {
        if (Sinks.Length == 0) return;
        var remove = new bool[gas.Count];
        bool any = false;
        for (int i = 0; i < gas.Count; i++)
            foreach (var s in Sinks)
                if (Inside(s, gas.X[i]))
                {
                    remove[i] = true; any = true;
                    AccretedMass += gas.M[i]; AccretedMomentum += gas.M[i] * gas.V[i]; AccretedAngularMomentum += gas.M[i] * Vec3d.Cross(gas.X[i], gas.V[i]);
                    AccretedEnergy += gas.M[i] * (0.5 * gas.V[i].LengthSquared + gas.U[i] - Vec3d.Dot(GasGravity, gas.X[i]));
                    if (MutualGravity) foreach (var (p, gm) in FixedSources) { double r = (gas.X[i] - p).Length; if (r > 0) AccretedEnergy -= gas.M[i] * gm / r; }
                    break;
                }
        if (!any) return;
        // 自己重力: 取り除く粒子が持っていた位置エネルギー (残りとの対と、取り除く粒子どうしの対) も吸い込んだ分に数える
        double selfBefore = gas.SelfG > 0 ? gas.SelfPotential() : 0;
        int m = 0;
        for (int i = 0; i < GasOwner.Length; i++) if (!remove[i]) GasOwner[m++] = GasOwner[i];
        GasOwner = GasOwner[..m];
        gas.Remove(remove);
        if (gas.SelfG > 0) AccretedEnergy += selfBefore - gas.SelfPotential();
        RebuildGasVolumes();
    }

    internal void RebuildGasVolumes()
    {
        var v = new Volume[GasVolumes.Length];
        int start = 0;
        for (int k = 0; k < GasVolumes.Length; k++)
        {
            int c = 0;
            while (start + c < GasOwner.Length && GasOwner[start + c] == k) c++;
            v[k] = GasVolumes[k] with { Start = start, Count = c };
            start += c;
        }
        GasVolumes = v;
    }

    private static bool Inside(SolidShape s, Vec3d x)
    {
        var r = s.Rotation.Conjugate.Rotate(x - s.Center);
        return s.Kind switch
        {
            "sphere" => r.Length < s.Half.X,
            "cylinder" => r.X * r.X + r.Z * r.Z < s.Half.X * s.Half.X && Math.Abs(r.Y) < s.Half.Y,
            _ => Math.Abs(r.X) < s.Half.X && Math.Abs(r.Y) < s.Half.Y && Math.Abs(r.Z) < s.Half.Z,
        };
    }
    public double Time;
    /// <summary>シーンの動く物体の数 (まだ流体と連成しないことの表示用、S13-T07)。</summary>
    public int MovingBodies;
    /// <summary>固定物の形 (粒子を中へ入れない)。</summary>
    public SolidShape[] Solids = [];

    /// <summary>Center は形状の中心 (エンティティの原点)。動く物体は速度 V・角速度 W と重心 Com (相対の速度に使う)。</summary>
    public readonly record struct SolidShape(string Kind, Vec3d Center, Quatd Rotation, Vec3d Half, Vec3d V = default, Vec3d W = default, Vec3d Com = default);

    private static SolidShape[] SolidsOf(SceneDocument scene)
    {
        var list = new List<SolidShape>();
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<ShapeComponent>(CommonComponents.Shape) is not { } shape) continue;
            var pm = e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial);
            if (shape.Kind != "plane" && pm is not { Fixed: true }) continue;
            var w = SceneGraph.WorldTransform(scene, e);
            switch (shape.Kind)
            {
                case "plane": list.Add(new("plane", w.Position, w.Rotation, Vec3d.Zero)); break;
                case "box": list.Add(new("box", w.Position, w.Rotation, new Vec3d(shape.HalfExtents.X * Math.Abs(w.Scale.X), shape.HalfExtents.Y * Math.Abs(w.Scale.Y), shape.HalfExtents.Z * Math.Abs(w.Scale.Z)))); break;
                case "sphere": list.Add(new("sphere", w.Position, w.Rotation, new Vec3d(1, 1, 1) * shape.Radius * Math.Abs(w.Scale.X))); break;
            }
        }
        return [.. list];
    }

    /// <summary>固体の中の粒子を一番近い表面へ戻し、内向きの速度を消す。</summary>
    public void KeepOutOfSolids(Vec3d[] x, Vec3d[] v) { PushOut(x, v, false, Solids); PushOutOfMoving(x, v); PushOutOfSoft(x, v); }

    /// <summary>
    /// 変形体 (S09-T10) の中に入った液体の粒子を表面へ戻す。今の形の四面体で粒子を含むものを探し、重心座標で基準形状へ戻して
    /// 形状 (箱・球) の一番近い面までの深さと法線を求め、その四面体の変形勾配 F で今の形へ写して動かす (法線は F⁻ᵀ n)。
    /// 物体の面との相対の内向きの速度を消し、消した運動量の反作用を同じ重心座標の重みで四面体の頂点へ渡す (運動量を保つ)。
    /// </summary>
    private static Vec3d Min3(Vec3d a, Vec3d b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    private static Vec3d Max3(Vec3d a, Vec3d b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));

    private void PushOutOfSoft(Vec3d[] x, Vec3d[] v)
    {
        if (Solver is not { } sol || SoftSnap is not { } ss) return;
        for (int k = 0; k < Coupled.Length; k++)
        {
            var c = Coupled[k];
            if (!c.Soft || !SoftReady(k, out _, out _, out int i0)) continue;
            int bi = SoftIndex[k], nn = ss.NodeCount[bi], t0 = ss.TetStart[bi], tn = ss.TetCount[bi];
            var lo = _softX[i0]; var hi = lo;
            for (int a = i0; a < i0 + nn; a++) { lo = Min3(lo, _softX[a]); hi = Max3(hi, _softX[a]); }
            // 四面体の格子 (箱の大きさで升目を作り、四面体の外接箱が重なる升目に登録)
            double cell = Math.Max(Math.Max(hi.X - lo.X, hi.Y - lo.Y), hi.Z - lo.Z) / Math.Max(1, Math.Cbrt(tn));
            if (!(cell > 0)) continue;
            var grid = new Dictionary<(int, int, int), List<int>>();
            (int, int, int) Key(Vec3d p) => ((int)Math.Floor((p.X - lo.X) / cell), (int)Math.Floor((p.Y - lo.Y) / cell), (int)Math.Floor((p.Z - lo.Z) / cell));
            for (int t = t0; t < t0 + tn; t++)
            {
                var a0 = _softX[ss.Tets[4 * t]]; var tl = a0; var th = a0;
                for (int q = 1; q < 4; q++) { var p = _softX[ss.Tets[4 * t + q]]; tl = Min3(tl, p); th = Max3(th, p); }
                var (lx, ly, lz) = Key(tl); var (hx, hy, hz) = Key(th);
                for (int ix = lx; ix <= hx; ix++) for (int iy = ly; iy <= hy; iy++) for (int iz = lz; iz <= hz; iz++)
                {
                    if (!grid.TryGetValue((ix, iy, iz), out var list)) grid[(ix, iy, iz)] = list = [];
                    list.Add(t);
                }
            }
            var pose = InitialPose[k];
            var buf = NodeBuf[k];
            for (int i = 0; i < x.Length; i++)
            {
                var p = x[i];
                if (p.X < lo.X || p.Y < lo.Y || p.Z < lo.Z || p.X > hi.X || p.Y > hi.Y || p.Z > hi.Z) continue;
                if (!grid.TryGetValue(Key(p), out var cand)) continue;
                foreach (int t in cand)
                {
                    int n0 = ss.Tets[4 * t], n1 = ss.Tets[4 * t + 1], n2 = ss.Tets[4 * t + 2], n3 = ss.Tets[4 * t + 3];
                    var x0 = _softX[n0];
                    var e1 = _softX[n1] - x0; var e2 = _softX[n2] - x0; var e3 = _softX[n3] - x0;
                    var ds = new Mat3d(e1.X, e2.X, e3.X, e1.Y, e2.Y, e3.Y, e1.Z, e2.Z, e3.Z);
                    if (!(Math.Abs(ds.Determinant) > 1e-300)) continue;
                    var l = ds.Inverse() * (p - x0);
                    double w0 = 1 - l.X - l.Y - l.Z;
                    if (w0 < 0 || l.X < 0 || l.Y < 0 || l.Z < 0) continue;
                    // 基準形状の局所座標
                    var r0 = ss.Rest[n0];
                    var f1 = ss.Rest[n1] - r0; var f2 = ss.Rest[n2] - r0; var f3 = ss.Rest[n3] - r0;
                    var rest = r0 + l.X * f1 + l.Y * f2 + l.Z * f3;
                    var loc = pose.Rotation.Conjugate.Rotate(rest - pose.Position);
                    Vec3d nl; double depth;
                    if (c.Kind == "sphere")
                    {
                        double len = loc.Length;
                        if (len >= c.Half.X || len == 0) break;
                        depth = c.Half.X - len; nl = loc / len;
                    }
                    else
                    {
                        double dx = c.Half.X - Math.Abs(loc.X), dy = c.Half.Y - Math.Abs(loc.Y), dz = c.Half.Z - Math.Abs(loc.Z);
                        if (dx <= 0 || dy <= 0 || dz <= 0) break;
                        if (dx <= dy && dx <= dz) { depth = dx; nl = new Vec3d(Math.Sign(loc.X), 0, 0); }
                        else if (dy <= dz) { depth = dy; nl = new Vec3d(0, Math.Sign(loc.Y), 0); }
                        else { depth = dz; nl = new Vec3d(0, 0, Math.Sign(loc.Z)); }
                    }
                    // 変形勾配 F = Ds Dm⁻¹ で今の形へ (変位は F δ、法線は F⁻ᵀ n)
                    var dm = new Mat3d(f1.X, f2.X, f3.X, f1.Y, f2.Y, f3.Y, f1.Z, f2.Z, f3.Z);
                    var fm = ds * dm.Inverse();
                    var nr = pose.Rotation.Rotate(nl);
                    x[i] += fm * (depth * nr);
                    var nw = fm.Inverse().Transpose * nr;
                    nw *= 1 / nw.Length;
                    var vs = w0 * ss.V[n0] + l.X * ss.V[n1] + l.Y * ss.V[n2] + l.Z * ss.V[n3];
                    double vn = Vec3d.Dot(v[i] - vs, nw);
                    if (vn < 0)
                    {
                        v[i] -= vn * nw;
                        var j = (sol.Mass * vn) * nw;   // 物体が受ける力積
                        CouplingWork -= Vec3d.Dot(j, vs);
                        if (ImpulseSum.Length == Coupled.Length) ImpulseSum[k] += j;
                        Span<int> nodes = [n0 - i0, n1 - i0, n2 - i0, n3 - i0];
                        Span<double> ws = [w0, l.X, l.Y, l.Z];
                        for (int a = 0; a < 4; a++) { buf[4 * nodes[a]] += ws[a] * j.X; buf[4 * nodes[a] + 1] += ws[a] * j.Y; buf[4 * nodes[a] + 2] += ws[a] * j.Z; }
                    }
                    break;
                }
            }
        }
    }

    /// <summary>
    /// 動く物体 (S09-T03) の中に入った液体の粒子を表面へ戻し、物体の面との相対の内向きの速度を消す。消した運動量 m Δv の反作用を
    /// 物体の力積に足す (運動量を保つ。失った相対の運動エネルギーは散逸)。粒子が入るのは速い衝突の最初の数ステップだけ。
    /// </summary>
    private void PushOutOfMoving(Vec3d[] x, Vec3d[] v)
    {
        if (MovingSolids.Length == 0 || Solver is not { } sol) return;
        bool record = ImpulseSum.Length == MovingSolids.Length;
        for (int i = 0; i < x.Length; i++)
            for (int k = 0; k < MovingSolids.Length; k++)
            {
                var s = MovingSolids[k];
                if (s.Kind == "none") continue;   // 変形体 (S09-T10)
                var r = s.Rotation.Conjugate.Rotate(x[i] - s.Center);
                Vec3d n; double depth;
                if (s.Kind == "sphere")
                {
                    double l = r.Length;
                    if (l >= s.Half.X || l == 0) continue;
                    depth = s.Half.X - l; n = r / l;
                }
                else
                {
                    double dx = s.Half.X - Math.Abs(r.X), dy = s.Half.Y - Math.Abs(r.Y), dz = s.Half.Z - Math.Abs(r.Z);
                    if (dx <= 0 || dy <= 0 || dz <= 0) continue;
                    if (dx <= dy && dx <= dz) { depth = dx; n = new Vec3d(Math.Sign(r.X), 0, 0); }
                    else if (dy <= dz) { depth = dy; n = new Vec3d(0, Math.Sign(r.Y), 0); }
                    else { depth = dz; n = new Vec3d(0, 0, Math.Sign(r.Z)); }
                }
                var nw = s.Rotation.Rotate(n);
                x[i] += depth * nw;
                var vs = s.V + Vec3d.Cross(s.W, x[i] - s.Com);
                double vn = Vec3d.Dot(v[i] - vs, nw);
                if (vn >= 0) continue;
                v[i] -= vn * nw;
                if (!record) continue;
                var j = (sol.Mass * vn) * nw;   // 物体が受ける力積 (粒子の運動量の変化の反作用)
                ImpulseSum[k] += j;
                AngularImpulseSum[k] += Vec3d.Cross(x[i] - s.Com, j);
                CouplingWork -= Vec3d.Dot(j, vs);
            }
    }

    /// <summary>気体用: 固体の中の粒子を表面へ戻し、内向きの速度を鏡のように反射する (運動エネルギーを保つ)。</summary>
    public void ReflectOffSolids(Vec3d[] x, Vec3d[] v) => PushOut(x, v, true, Solids);

    private static void PushOut(Vec3d[] x, Vec3d[] v, bool reflect, SolidShape[] solids)
    {
        if (solids.Length == 0) return;
        var Solids = solids;
        Parallel.For(0, x.Length, i =>
        {
            foreach (var s in Solids)
            {
                Vec3d n; double depth;
                var r = s.Rotation.Conjugate.Rotate(x[i] - s.Center);
                switch (s.Kind)
                {
                    case "plane":
                        if (r.Y >= 0) continue;
                        depth = -r.Y; n = new Vec3d(0, 1, 0); break;
                    case "sphere":
                        double l = r.Length;
                        if (l >= s.Half.X || l == 0) continue;
                        depth = s.Half.X - l; n = r / l; break;
                    default:
                        double dx = s.Half.X - Math.Abs(r.X), dy = s.Half.Y - Math.Abs(r.Y), dz = s.Half.Z - Math.Abs(r.Z);
                        if (dx <= 0 || dy <= 0 || dz <= 0) continue;
                        if (dx <= dy && dx <= dz) { depth = dx; n = new Vec3d(Math.Sign(r.X), 0, 0); }
                        else if (dy <= dz) { depth = dy; n = new Vec3d(0, Math.Sign(r.Y), 0); }
                        else { depth = dz; n = new Vec3d(0, 0, Math.Sign(r.Z)); }
                        break;
                }
                var nw = s.Rotation.Rotate(n);
                x[i] += depth * nw;
                var vs = s.V + Vec3d.Cross(s.W, x[i] - s.Com);   // 面の速度 (固定物は 0)
                double vn = Vec3d.Dot(v[i] - vs, nw);
                if (vn < 0) v[i] -= (reflect ? 2 : 1) * vn * nw;
            }
        });
    }

    public IReadOnlyList<EntityId> Entities => [.. Volumes.Select(v => v.Entity), .. GasVolumes.Select(v => v.Entity)];
    public IEnumerable<EntityId> IntegratedEntities => Volumes.Concat(GasVolumes).Select(v => v.Entity);

    public static readonly IReadOnlyList<QuantityInfo> QuantityList = [new("speed", "速さ", "m/s"), new("fluid.pressure", "圧力", "Pa"), new("temperature", "温度", "K")];
    public static readonly IReadOnlyList<QuantityInfo> GasQuantityList = [new("fluid.density", "密度", "kg/m³"), new("fluid.temperature", "温度", "K")];
    public IReadOnlyList<QuantityInfo> Quantities => Solver is null && Gas is null ? [] : Gas is null ? QuantityList : [.. QuantityList, .. GasQuantityList];
    /// <summary>気体の温度の換算に使う平均の分子量 (kg/mol、空気)。</summary>
    public const double MolarMass = 0.02897;
    public void ReadQuantity(string key, Action<EntityId, double> perBody, Action<EntityId, double[]> perSurfaceVertex) { }
    public void ReadParticleQuantity(string key, Action<EntityId, double[]> perParticle)
    {
        if (Solver is { } s && key is "speed" or "fluid.pressure" or "temperature")
            foreach (var v in Volumes)
            {
                var a = new double[v.Count];
                for (int k = 0; k < v.Count; k++)
                    a[k] = key switch { "speed" => s.V[v.Start + k].Length, "fluid.pressure" => s.Pressure[v.Start + k] + HydrostaticPressure(s.X[v.Start + k]), _ => Temperature[v.Start + k] };
                perParticle(v.Entity, a);
            }
        if (Gas is { } g && key is "speed" or "fluid.pressure" or "fluid.density" or "fluid.temperature")
            foreach (var v in GasVolumes)
            {
                var a = new double[v.Count];
                for (int k = 0; k < v.Count; k++)
                {
                    int i = v.Start + k;
                    a[k] = key switch
                    {
                        "speed" => g.V[i].Length,
                        "fluid.pressure" => g.Pressure[i],
                        "fluid.density" => g.Rho[i],
                        // 理想気体: p = ρ R T / M
                        _ => g.Pressure[i] * MolarMass / (g.Rho[i] * PhysicalConstantsR),
                    };
                }
                perParticle(v.Entity, a);
            }
    }

    public void ReadParticles(Action<EntityId, Vec3d[], double> sink)
    {
        if (Solver is { } s)
            foreach (var v in Volumes)
                if (!v.Surface) sink(v.Entity, s.X.AsSpan(v.Start, v.Count).ToArray(), 0.5 * s.Spacing);
        if (Gas is { } g)
            foreach (var v in GasVolumes) sink(v.Entity, g.X.AsSpan(v.Start, v.Count).ToArray(), 0.5 * GasSpacing);
    }

    /// <summary>表面の作り方 (S09-T06)。null なら粒子の間隔から既定。</summary>
    public FluidSurface.Options? SurfaceOptions;
    private (double Time, Vec3d[] V, int[] I)? _surface;

    /// <summary>
    /// 液体の表面 (S09-T06): 表面で描く液体の粒子をまとめて 1 つのメッシュにし、そのうち最初の体積のエンティティに渡す
    /// (液体は混ざるので体積ごとに分けない。他の体積は空のメッシュ)。粒子で描く液体・気体のエンティティにも空のメッシュを渡し、
    /// 置いたときの形状 (箱・球) が描かれないようにする。メッシュは時刻が変わったときだけ作り直す。
    /// </summary>
    public void ReadSurfaces(Action<EntityId, Vec3d[], int[]> sink)
    {
        bool first = true;
        foreach (var v in Volumes)
        {
            if (v.Surface && first && Solver is { } s)
            {
                first = false;
                if (_surface is not { } c || c.Time != Time)
                {
                    var pts = new List<Vec3d>();
                    foreach (var w in Volumes) if (w.Surface) pts.AddRange(s.X.AsSpan(w.Start, w.Count));
                    var (vv, ii) = FluidSurface.Extract(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(pts), SurfaceOptions ?? new FluidSurface.Options(s.Spacing));
                    _surface = c = (Time, vv, ii);
                }
                sink(v.Entity, c.V, c.I);
            }
            else sink(v.Entity, [], []);
        }
        foreach (var v in GasVolumes) sink(v.Entity, [], []);
    }

    /// <summary>気体の気体定数 R (J/(mol K))。</summary>
    public const double PhysicalConstantsR = 8.314462618;
    /// <summary>気体の粒子の間隔 (表示の半径用)。</summary>
    public double GasSpacing;

    /// <summary>形状の内側の格子点 (局所の座標で間隔 d、面から d/2 内側から)。filter は局所の座標の点を残すか。</summary>
    internal static IEnumerable<Vec3d> FillShape(ShapeComponent shape, Transform w, double d, Func<Vec3d, Vec3d, bool>? keep = null)
    {
        var half = shape.Kind switch
        {
            "box" => new Vec3d(shape.HalfExtents.X * Math.Abs(w.Scale.X), shape.HalfExtents.Y * Math.Abs(w.Scale.Y), shape.HalfExtents.Z * Math.Abs(w.Scale.Z)),
            "sphere" => new Vec3d(1, 1, 1) * shape.Radius * Math.Abs(w.Scale.X),
            "cylinder" => new Vec3d(shape.Radius * Math.Abs(w.Scale.X), shape.HalfHeight * Math.Abs(w.Scale.Y), shape.Radius * Math.Abs(w.Scale.X)),
            _ => throw new InvalidOperationException($"流体・境界の形状は box・sphere・cylinder です ({shape.Kind})"),
        };
        int nx = Math.Max(1, (int)Math.Floor(2 * half.X / d)), ny = Math.Max(1, (int)Math.Floor(2 * half.Y / d)), nz = Math.Max(1, (int)Math.Floor(2 * half.Z / d));
        var o = new Vec3d(-nx * d / 2, -ny * d / 2, -nz * d / 2);
        for (int k = 0; k < nz; k++)
            for (int j = 0; j < ny; j++)
                for (int i = 0; i < nx; i++)
                {
                    var p = o + new Vec3d((i + 0.5) * d, (j + 0.5) * d, (k + 0.5) * d);
                    if (shape.Kind == "sphere" && p.Length > half.X - 0.5 * d + 1e-12) continue;
                    if (shape.Kind == "cylinder" && Math.Sqrt(p.X * p.X + p.Z * p.Z) > half.X - 0.5 * d + 1e-12) continue;   // 軸は局所 y
                    if (keep is not null && !keep(p, half)) continue;
                    yield return w.Position + w.Rotation.Rotate(p);
                }
    }

    public static FluidState Build(SceneDocument scene)
    {
        var st = new FluidState();
        var xs = new List<Vec3d>(); var vols = new List<Volume>(); var vel = new List<Vec3d>(); var temp = new List<double>();
        double? spacing = null, rho = null, nu = null, cp = null, kt = null, beta = null;
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<FluidVolumeComponent>(FluidVolumeComponent.Name) is not { } fv || fv.IsGas) continue;
            var shape = e.GetComponent<ShapeComponent>(CommonComponents.Shape) ?? throw new InvalidOperationException($"液体 \"{e.Name}\" に形状 (box・sphere) がありません");
            if (!(fv.Spacing > 0)) throw new InvalidOperationException($"液体 \"{e.Name}\" の粒子の間隔が正しくありません");
            var (r, n) = fv.Properties();
            var (c0, k0) = fv.ThermalProperties();
            if (spacing is { } s0 && (Math.Abs(s0 - fv.Spacing) > 1e-12 * s0 || rho != r || nu != n || cp != c0 || kt != k0 || beta != fv.Expansion()))
                throw new InvalidOperationException($"液体 \"{e.Name}\": シーンの液体はすべて同じ種類・同じ粒子の間隔にしてください (S09-T02)");
            if (!(fv.Temperature >= 0) || !(c0 > 0) || !(k0 >= 0)) throw new InvalidOperationException($"液体 \"{e.Name}\" の温度・比熱・熱伝導率が正しくありません");
            if (!(fv.Expansion() >= 0)) throw new InvalidOperationException($"液体 \"{e.Name}\" の体膨張係数が正しくありません");
            spacing = fv.Spacing; rho = r; nu = n; cp = c0; kt = k0; beta = fv.Expansion();
            int start = xs.Count;
            xs.AddRange(FillShape(shape, SceneGraph.WorldTransform(scene, e), fv.Spacing));
            for (int k = start; k < xs.Count; k++) { vel.Add(fv.Velocity); temp.Add(fv.Temperature); }
            vols.Add(new Volume(e.Id, start, xs.Count - start, fv.ShowsSurface));
        }
        st.Volumes = [.. vols];
        BuildGas(scene, st);
        st.GasGravity = scene.Settings.Gravity;
        if (spacing is not { } d || xs.Count == 0) { st.InitMonitoring(); return st; }
        var bT = new List<double>(); var bK = new List<double>();
        var bx = Boundary(scene, d, xs, bT, bK);
        // 液体と連成する剛体 (S09-T03): Body を持ち固定していない箱・球の表面から内側へ 2 層の境界粒子 (形状の局所座標)
        var coupled = new List<CoupledBody>(); var poses = new List<Transform>();
        int mstart = bx.Length;
        foreach (var e in scene.Entities)
        {
            if (!e.Components.TryGetValue("Body", out var body)) continue;
            // 剛体と変形体 (S09-T10。変形体は四面体の重心座標で頂点に結びつける)
            bool soft = false;
            if (body.ValueKind == System.Text.Json.JsonValueKind.Object && body.TryGetProperty("kind", out var kind))
            {
                if (kind.GetString() == "deformable") soft = true;
                else if (kind.GetString() != "rigid") continue;
            }
            if (e.GetComponent<ShapeComponent>(CommonComponents.Shape) is not { Kind: "box" or "sphere" } shape) continue;
            if (e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial) is { Fixed: true }) continue;
            var w = SceneGraph.WorldTransform(scene, e);
            var local = FillShape(shape, new Transform(Vec3d.Zero, Quatd.Identity, w.Scale), d, (p, half) => shape.Kind == "sphere"
                ? half.X - p.Length < 2 * d
                : Math.Min(Math.Min(half.X - Math.Abs(p.X), half.Y - Math.Abs(p.Y)), half.Z - Math.Abs(p.Z)) < 2 * d).ToArray();
            var halfW = shape.Kind == "box"
                ? new Vec3d(shape.HalfExtents.X * Math.Abs(w.Scale.X), shape.HalfExtents.Y * Math.Abs(w.Scale.Y), shape.HalfExtents.Z * Math.Abs(w.Scale.Z))
                : new Vec3d(1, 1, 1) * shape.Radius * Math.Abs(w.Scale.X);
            var pmB = e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial) ?? new PhysicalMaterialComponent();
            coupled.Add(new CoupledBody(e.Id, shape.Kind, halfW, local, mstart, pmB.ThermalConductivity, pmB.InitialTemperature, soft));
            for (int j = 0; j < local.Length; j++) { bT.Add(pmB.InitialTemperature); bK.Add(pmB.ThermalConductivity); }
            poses.Add(new Transform(w.Position, w.Rotation, new Vec3d(1, 1, 1)));
            mstart += local.Length;
        }
        var all = bx.Concat(coupled.SelectMany((c, k) => c.Local.Select(p => poses[k].Position + poses[k].Rotation.Rotate(p)))).ToArray();
        st.Solver = DfsphSolver.Create([.. xs], d, rho!.Value, nu!.Value, scene.Settings.Gravity, all);
        st.Solids = SolidsOf(scene);
        st.Solver.Constrain = st.KeepOutOfSolids;
        for (int i = 0; i < vel.Count; i++) st.Solver.V[i] = vel[i];
        st.Coupled = [.. coupled]; st.InitialPose = [.. poses];
        st.Temperature = [.. temp]; st.SpecificHeat = cp!.Value; st.Conductivity = kt!.Value;
        // 自然対流 (ブシネスク近似): 基準の温度は初めの液体の平均の温度
        st.Expansion = beta!.Value; st.ReferenceTemperature = temp.Average();
        st.BoundaryT = [.. bT]; st.BoundaryK = [.. bK];
        // 熱拡散の安定条件: 境界との K は流体どうしの 2 倍まで (4 k k_b / (k + k_b) ≤ 4k)
        st.Solver.MaxDiffusivity = 2 * kt.Value / (rho.Value * cp.Value);
        st.Gravity = scene.Settings.Gravity;
        if (coupled.Count > 0)
        {
            st.Solver.MovingStart = bx.Length;
            st.PlaceBoundary(0);
            st.Solver.UpdateNeighbors();
        }
        // 自然対流の閉じた容器 (Enclosed): 初めの配置で密度の最小が ρ0 の 97% 以上 (自由表面の粒子は核関数の台が欠けて小さい)
        if (st.Expansion > 0 && coupled.Count == 0 && st.Solver.Periodic is null && st.Solver.Rho.Length > 0 && st.Solver.Rho.Min() >= 0.97 * rho.Value)
        {
            st.Enclosed = true;
            var up = -scene.Settings.Gravity;
            st.EnclosedTop = up.LengthSquared > 0 ? xs.Max(p => Vec3d.Dot(p, up / up.Length)) + 0.5 * d : 0;
        }
        st.InitialEnergy = st.MechanicalEnergy();
        st.InitMonitoring();
        return st;
    }

    /// <summary>
    /// 気体 (S09-T04): 形状の内側を格子で満たし、粒子の質量 m = ρ d³、内部エネルギー u = p / ((γ − 1) ρ)。
    /// 固定物・平面は液体と同じ作り方の境界粒子 (体積 d³) で表し、圧力を鏡映して押し返す。
    /// </summary>
    private static void BuildGas(SceneDocument scene, FluidState st)
    {
        var xs = new List<Vec3d>(); var m = new List<double>(); var u = new List<double>(); var vel = new List<Vec3d>(); var vols = new List<Volume>();
        var owner = new List<int>(); var alpha = new List<double>(); bool selfGravity = false; var opacity = new List<double>(); var cv = new List<double>();
        double? spacing = null, gamma = null;
        // 重力源 (S09-T07): シーン設定の万有引力が有効なら、質量のある固定物と剛体 (初めの位置。初めの回転の計算にも使う)
        st.MutualGravity = scene.Settings.MutualGravity; st.G = scene.Settings.GravitationalConstant;
        var fixedSrc = new List<(Vec3d, double)>(); var allSrc = new List<(Vec3d X, double GM)>();
        var sinks = new List<SolidShape>();
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<ShapeComponent>(CommonComponents.Shape) is not { } sh) continue;
            var w = SceneGraph.WorldTransform(scene, e);
            if (e.GetComponent<FluidSinkComponent>(FluidSinkComponent.Name) is { Enabled: true })
                sinks.Add(new SolidShape(sh.Kind, w.Position, w.Rotation, sh.Kind switch
                {
                    "box" => new Vec3d(sh.HalfExtents.X * Math.Abs(w.Scale.X), sh.HalfExtents.Y * Math.Abs(w.Scale.Y), sh.HalfExtents.Z * Math.Abs(w.Scale.Z)),
                    "cylinder" => new Vec3d(sh.Radius * Math.Abs(w.Scale.X), sh.HalfHeight * Math.Abs(w.Scale.Y), sh.Radius * Math.Abs(w.Scale.X)),
                    _ => new Vec3d(1, 1, 1) * sh.Radius * Math.Abs(w.Scale.X),
                }));
            if (!st.MutualGravity || sh.Kind == "plane") continue;
            if (e.GetComponent<FluidVolumeComponent>(FluidVolumeComponent.Name) is not null) continue;
            var pm = e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial);
            bool body = e.Components.ContainsKey("Body");
            if (!body && pm is not { Fixed: true }) continue;
            double mass = MassProperties.Mass(sh, pm ?? new PhysicalMaterialComponent(), Math.Abs(w.Scale.X));
            if (!(mass > 0) || !double.IsFinite(mass)) continue;
            allSrc.Add((w.Position, st.G * mass));
            if (!body) fixedSrc.Add((w.Position, st.G * mass));
        }
        st.FixedSources = [.. fixedSrc]; st.Sinks = [.. sinks];
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<FluidVolumeComponent>(FluidVolumeComponent.Name) is not { IsGas: true } fv) continue;
            var shape = e.GetComponent<ShapeComponent>(CommonComponents.Shape) ?? throw new InvalidOperationException($"気体 \"{e.Name}\" に形状 (box・sphere) がありません");
            if (!(fv.Spacing > 0)) throw new InvalidOperationException($"気体 \"{e.Name}\" の粒子の間隔が正しくありません");
            var (rho, p, g) = fv.GasProperties();
            if (!(rho > 0) || !(p >= 0) || !(g > 1)) throw new InvalidOperationException($"気体 \"{e.Name}\" の密度・圧力・比熱比が正しくありません");
            if (spacing is { } s0 && (Math.Abs(s0 - fv.Spacing) > 1e-12 * s0 || gamma != g))
                throw new InvalidOperationException($"気体 \"{e.Name}\": シーンの気体はすべて同じ粒子の間隔・同じ比熱比にしてください (S09-T04)");
            spacing = fv.Spacing; gamma = g;
            int start = xs.Count;
            var wt = SceneGraph.WorldTransform(scene, e);
            xs.AddRange(FillShape(shape, wt, fv.Spacing));
            var up = wt.Rotation.Rotate(new Vec3d(0, 1, 0));
            for (int k = start; k < xs.Count; k++)
            {
                m.Add(rho * Math.Pow(fv.Spacing, 3)); u.Add(p / ((g - 1) * rho)); owner.Add(vols.Count);
                vel.Add(fv.Orbit == "kepler" ? fv.Velocity + KeplerVelocity(xs[k], up, allSrc) : fv.Velocity);
            }
            vols.Add(new Volume(e.Id, start, xs.Count - start));
            alpha.Add(fv.Alpha);
            selfGravity |= fv.SelfGravity;
            if (fv.Opacity < 0 || !(fv.GasMolarMass() > 0)) throw new InvalidOperationException($"気体 \"{e.Name}\" の不透明度・モル質量が正しくありません");
            opacity.Add(fv.Opacity); cv.Add(GasConstant / ((g - 1) * fv.GasMolarMass()));
        }
        st.GasVolumes = [.. vols]; st.GasOwner = [.. owner]; st.GasAlpha = [.. alpha]; st.GasOpacity = [.. opacity]; st.GasCv = [.. cv];
        if (spacing is not { } d || xs.Count == 0) return;
        var bx = Boundary(scene, d, xs);
        st.GasSpacing = d;
        if (st.Solids.Length == 0) st.Solids = SolidsOf(scene);
        st.Gas = CompressibleSphSolver.Create([.. xs], [.. m], [.. u], gamma!.Value, scene.Settings.Gravity, boundary: bx, boundaryVolume: d * d * d,
            initialH: 3.2 * d);
        st.Gas.Constrain = st.ReflectOffSolids;
        if (selfGravity && scene.Settings.GravitationalConstant > 0)
        {
            // 軟化の半径は粒子の間隔の 2 倍 (3 次のスプライン。核関数の半径 3.2 間隔より小さく、ポリトロープの星の重力の誤差 0.3%)
            st.Gas.SelfG = scene.Settings.GravitationalConstant; st.Gas.SelfSoftening = SelfGravitySoftening * d;
        }
        for (int i = 0; i < vel.Count; i++) st.Gas.V[i] = vel[i];
        st.ApplyGasRadiation();
        st.Accrete(st.Gas);   // 初めから吸い込みの中にある粒子 (中心天体のまわりの穴)
    }

    /// <summary>
    /// 円軌道の速度 (S09-T07): 最も重い源を中心に、軸 up のまわりの向きに、重力の軸に垂直な成分とつり合う速さ v² = Σ G M R_k² / r_k³
    /// (R は軸からの距離。源が 1 つなら √(G M R² / r³)、円盤の面の上では √(G M / R))。源がなければ 0。
    /// </summary>
    internal static Vec3d KeplerVelocity(Vec3d x, Vec3d up, IReadOnlyList<(Vec3d X, double GM)> sources)
    {
        if (sources.Count == 0) return Vec3d.Zero;
        var c = sources.MaxBy(s => s.GM).X;
        var rv = x - c; var rp = rv - Vec3d.Dot(rv, up) * up;   // 軸から粒子への向き
        double R = rp.Length;
        if (R == 0) return Vec3d.Zero;
        var er = rp / R;
        double a = 0;   // 軸へ向かう加速度
        foreach (var (p, gm) in sources)
        {
            var r = x - p; double r3 = Math.Pow(r.LengthSquared, 1.5);
            if (r3 > 0) a += gm * Vec3d.Dot(r, er) / r3;
        }
        return a > 0 ? Math.Sqrt(a * R) * Vec3d.Cross(up, er) : Vec3d.Zero;
    }

    /// <summary>
    /// 固定物の境界粒子 (流体と同じ間隔で、表面から内側へ 2 層: 核関数の半径 2d に届く)。
    /// box・sphere は形状の内側の格子点のうち表面から 2d 以内。plane は液体の範囲 (核関数の半径の 4 倍だけ広げる) を覆う正方形の 2 層。
    /// </summary>
    private static Vec3d[] Boundary(SceneDocument scene, double d, List<Vec3d> fluid, List<double>? temperature = null, List<double>? conductivity = null)
    {
        var b = new List<Vec3d>();
        var min = fluid.Aggregate((a, c) => new Vec3d(Math.Min(a.X, c.X), Math.Min(a.Y, c.Y), Math.Min(a.Z, c.Z)));
        var max = fluid.Aggregate((a, c) => new Vec3d(Math.Max(a.X, c.X), Math.Max(a.Y, c.Y), Math.Max(a.Z, c.Z)));
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<ShapeComponent>(CommonComponents.Shape) is not { } shape) continue;
            var pm = e.GetComponent<PhysicalMaterialComponent>(CommonComponents.PhysicalMaterial);
            if (shape.Kind != "plane" && pm is not { Fixed: true }) continue;
            var w = SceneGraph.WorldTransform(scene, e);
            if (shape.Kind == "plane")
            {
                var nrm = w.Rotation.Rotate(new Vec3d(0, 1, 0));
                var t1 = Math.Abs(nrm.X) < 0.9 ? Vec3d.Cross(nrm, new Vec3d(1, 0, 0)).Normalized() : Vec3d.Cross(nrm, new Vec3d(0, 0, 1)).Normalized();
                var t2 = Vec3d.Cross(nrm, t1);
                var c = 0.5 * (min + max);
                double ext = 0.5 * (max - min).Length + 8 * d;
                // 平面上の格子の原点は平面の位置に合わせる (決定的)
                var c0 = c - Vec3d.Dot(c - w.Position, nrm) * nrm;
                double a0 = Math.Round(Vec3d.Dot(c0 - w.Position, t1) / d) * d, b0 = Math.Round(Vec3d.Dot(c0 - w.Position, t2) / d) * d;
                int m = (int)Math.Ceiling(ext / d);
                for (int layer = 0; layer < 2; layer++)
                    for (int i = -m; i <= m; i++)
                        for (int j = -m; j <= m; j++)
                            b.Add(w.Position + (a0 + i * d) * t1 + (b0 + j * d) * t2 - (layer + 0.5) * d * nrm);
                // 平面は物性を持たないので断熱
                while (temperature is not null && temperature.Count < b.Count) { temperature.Add(0); conductivity!.Add(0); }
                continue;
            }
            if (shape.Kind is not ("box" or "sphere")) continue;
            b.AddRange(FillShape(shape, w, d, (p, half) => shape.Kind == "sphere"
                ? half.X - p.Length < 2 * d
                : Math.Min(Math.Min(half.X - Math.Abs(p.X), half.Y - Math.Abs(p.Y)), half.Z - Math.Abs(p.Z)) < 2 * d));
            // 固定物は初めの温度のままの熱の溜め (S09-T05)
            while (temperature is not null && temperature.Count < b.Count) { temperature.Add(pm!.InitialTemperature); conductivity!.Add(pm.ThermalConductivity); }
        }
        return [.. b];
    }

    public void CopyTo(IModuleState destination)
    {
        var d = (FluidState)destination;
        d.Temperature = (double[])Temperature.Clone(); d.SpecificHeat = SpecificHeat; d.Conductivity = Conductivity; d.BoundaryT = (double[])BoundaryT.Clone(); d.BoundaryK = BoundaryK;
        d.HeatOut = HeatOut; d.HeatSent = HeatSent;
        d.Coupled = Coupled; d.InitialPose = InitialPose; d.CouplingWork = CouplingWork; d.BuoyancyWork = BuoyancyWork; d.Enclosed = Enclosed; d.EnclosedTop = EnclosedTop; d.Expansion = Expansion; d.ReferenceTemperature = ReferenceTemperature; d.Dissipated = Dissipated; d.InitialEnergy = InitialEnergy; d.Gravity = Gravity;
        d.MomentumRef = MomentumRef; d.MomentumScale = MomentumScale; d.GasGravity = GasGravity;
        d.GasOwner = (int[])GasOwner.Clone(); d.GasAlpha = GasAlpha; d.GasOpacity = GasOpacity; d.GasCv = GasCv; d.FixedSources = FixedSources; d.MutualGravity = MutualGravity; d.G = G; d.Sinks = Sinks;
        d.AccretedMass = AccretedMass; d.AccretedEnergy = AccretedEnergy; d.AccretedMomentum = AccretedMomentum; d.AccretedAngularMomentum = AccretedAngularMomentum;
        d.Volumes = Volumes; d.Time = Time; d.MovingBodies = MovingBodies; d.GasVolumes = GasVolumes; d.GasSpacing = GasSpacing; d.Solids = Solids; d.SurfaceOptions = SurfaceOptions;
        if (Gas is null) d.Gas = null;
        else
        {
            if (d.Gas is not null && d.Gas.Count != Gas.Count) d.Gas = null;
            d.Gas ??= CompressibleSphSolver.Create((Vec3d[])Gas.X.Clone(), (double[])Gas.M.Clone(), (double[])Gas.U.Clone(), Gas.Gamma, Gas.Gravity,
                Gas.Periodic, Gas.BX, Gas.BoundaryVolume, eta: Gas.Eta);
            Gas.CopyTo(d.Gas);
            d.Gas.Constrain = d.ReflectOffSolids;
        }
        if (Solver is null) { d.Solver = null; return; }
        d.Solver ??= new DfsphSolver();
        d.Solver.X = (Vec3d[])Solver.X.Clone(); d.Solver.V = (Vec3d[])Solver.V.Clone();
        d.Solver.Pressure = (double[])Solver.Pressure.Clone(); d.Solver.Spacing = Solver.Spacing;
        if (Coupled.Length > 0) { d.Solver.BX = (Vec3d[])Solver.BX.Clone(); d.Solver.BV = (Vec3d[])Solver.BV.Clone(); d.MovingSolids = (SolidShape[])MovingSolids.Clone(); }
        d.Binds = (SoftBind?[])Binds.Clone();
        if (Coupled.Any(c => c.Soft)) d.Solver.Psi = (double[])Solver.Psi.Clone();
    }

    public IModuleState CreateEmptyLike() => new FluidState();

    public void WriteSnapshot(ISnapshotWriter w)
    {
        if (Gas is { } g)
        {
            var b = g.Save();
            w.Write("fluid.gas", b);
            // 降着円盤 (S09-T07): 粒子の質量と体積 (吸い込みで減る)、源の力と重力の大きさ (続きがビット一致するよう)、吸い込んだ量
            w.Write("fluid.gas.mass", g.M);
            w.Write("fluid.gas.owner", [.. GasOwner.Select(o => (double)o)]);
            w.Write("fluid.gas.src", [.. g.SourceForce.SelectMany(p => new[] { p.X, p.Y, p.Z }), .. g.SourceGravity]);
            w.Write("fluid.gas.accreted", [AccretedMass, AccretedMomentum.X, AccretedMomentum.Y, AccretedMomentum.Z, AccretedEnergy,
                AccretedAngularMomentum.X, AccretedAngularMomentum.Y, AccretedAngularMomentum.Z]);
            if (g.Opacity is not null) w.Write("fluid.gas.radiation", [g.Radiated, .. g.Cooling]);
            if (Solver is null) w.Write("fluid.time", [Time]);
        }
        if (Solver is not { } s) return;
        var a = new double[s.Count * 6];
        for (int i = 0; i < s.Count; i++)
        {
            a[6 * i] = s.X[i].X; a[6 * i + 1] = s.X[i].Y; a[6 * i + 2] = s.X[i].Z;
            a[6 * i + 3] = s.V[i].X; a[6 * i + 4] = s.V[i].Y; a[6 * i + 5] = s.V[i].Z;
        }
        w.Write("fluid", a);
        w.Write("fluid.time", [Time]);
        w.Write("fluid.heat", [HeatOut, HeatSent, .. Temperature]);
        w.Write("fluid.dissipated", [Dissipated, BuoyancyWork]);   // 監視用 (S09-T08)
        if (Coupled.Length > 0)
        {
            // 連成 (S09-T03): 動く境界粒子の位置・速度と、連成の仕事・散逸
            int m0 = s.MovingStart, nb = s.BX.Length - m0;
            var b = new double[6 * nb + 3];
            for (int i = 0; i < nb; i++)
            {
                var x = s.BX[m0 + i]; var v = s.BV[m0 + i];
                b[6 * i] = x.X; b[6 * i + 1] = x.Y; b[6 * i + 2] = x.Z; b[6 * i + 3] = v.X; b[6 * i + 4] = v.Y; b[6 * i + 5] = v.Z;
            }
            b[6 * nb] = CouplingWork; b[6 * nb + 1] = Dissipated; b[6 * nb + 2] = InitialEnergy;
            w.Write("fluid.coupling", b);
            // 変形体の境界粒子の体積 ψ (S09-T10: 四面体の体積の比で変わる。ステップの終わりの密度の計算に使った値)
            if (Coupled.Any(c => c.Soft)) w.Write("fluid.coupling.psi", s.Psi.AsSpan(m0, nb));
        }
    }

    public void ReadSnapshot(ISnapshotReader r)
    {
        if (Gas is { } g)
        {
            double[]? mass = null;
            try { mass = r.ReadDoubles("fluid.gas.mass"); } catch (Exception e) when (e is InvalidDataException or KeyNotFoundException) { }   // S09-T07 より前のスナップショット
            g.Load(r.ReadDoubles("fluid.gas"), mass);
            if (mass is not null)
            {
                GasOwner = [.. r.ReadDoubles("fluid.gas.owner").Select(o => (int)o)];
                RebuildGasVolumes();
                var src = r.ReadDoubles("fluid.gas.src");
                int ns = (src.Length - g.Count) / 3;
                g.SourceForce = [.. Enumerable.Range(0, ns).Select(k => new Vec3d(src[3 * k], src[3 * k + 1], src[3 * k + 2]))];
                g.SourceGravity = src[(3 * ns)..];
                var ac = r.ReadDoubles("fluid.gas.accreted");
                AccretedMass = ac[0]; AccretedMomentum = new Vec3d(ac[1], ac[2], ac[3]); AccretedEnergy = ac[4]; AccretedAngularMomentum = new Vec3d(ac[5], ac[6], ac[7]);
            }
            ApplyGasRadiation();
            if (g.Opacity is not null)
            {
                var rad = r.ReadDoubles("fluid.gas.radiation");
                g.Radiated = rad[0]; g.Cooling = rad[1..];
            }
            if (Solver is null) Time = r.ReadDoubles("fluid.time")[0];
        }
        if (Solver is not { } s) return;
        var a = r.ReadDoubles("fluid");
        if (a.Length != s.Count * 6) throw new InvalidDataException("液体の粒子の数がシーンと合いません");
        for (int i = 0; i < s.Count; i++)
        {
            s.X[i] = new Vec3d(a[6 * i], a[6 * i + 1], a[6 * i + 2]);
            s.V[i] = new Vec3d(a[6 * i + 3], a[6 * i + 4], a[6 * i + 5]);
        }
        Time = r.ReadDoubles("fluid.time")[0];
        try { var dw = r.ReadDoubles("fluid.dissipated"); Dissipated = dw[0]; BuoyancyWork = dw.Length > 1 ? dw[1] : 0; } catch (Exception e) when (e is InvalidDataException or KeyNotFoundException) { }
        double[]? heat = null;
        try { heat = r.ReadDoubles("fluid.heat"); } catch (InvalidDataException) { }   // 温度を持つ前のスナップショットは初めの温度のまま
        if (heat is not null)
        {
            if (heat.Length != 2 + s.Count) throw new InvalidDataException("液体の温度の数がシーンと合いません");
            HeatOut = heat[0]; HeatSent = heat[1];
            heat.AsSpan(2).CopyTo(Temperature);
        }
        if (Coupled.Length > 0)
        {
            var b = r.ReadDoubles("fluid.coupling");
            int m0 = s.MovingStart, nb = s.BX.Length - m0;
            if (b.Length != 6 * nb + 3) throw new InvalidDataException("液体と連成する物体の境界粒子の数がシーンと合いません");
            for (int i = 0; i < nb; i++)
            {
                s.BX[m0 + i] = new Vec3d(b[6 * i], b[6 * i + 1], b[6 * i + 2]);
                s.BV[m0 + i] = new Vec3d(b[6 * i + 3], b[6 * i + 4], b[6 * i + 5]);
            }
            CouplingWork = b[6 * nb]; Dissipated = b[6 * nb + 1]; InitialEnergy = b[6 * nb + 2];
            if (Coupled.Any(c => c.Soft))
            {
                var psi = r.ReadDoubles("fluid.coupling.psi");
                if (psi.Length != nb) throw new InvalidDataException("変形体の境界粒子の体積の数が合いません");
                psi.CopyTo(s.Psi, m0);
            }
            // 物体の形 (粒子を押し出す) は境界粒子の位置からではなく次のステップの初めの写しで作り直す。それまでは初めの配置
        }
        s.UpdateNeighbors();
    }

    public void Dispose() { }
}

internal sealed class FluidStepper(Vec3d gravity, double stableDtScale = 1) : IModuleStepper
{
    public double MaxStableDt(IModuleState s)
    {
        var f = (FluidState)s;
        return stableDtScale * Math.Min(f.Solver?.MaxStableDt() ?? double.PositiveInfinity, f.Gas?.MaxStableDt() ?? double.PositiveInfinity);
    }

    public void Step(IModuleState s, StepContext ctx)
    {
        var f = (FluidState)s;
        if (f.Solver is null && f.Gas is null) return;
        var g = ctx.Environment?.Gravity ?? gravity;
        if (f.Solver is { } sol)
        {
            sol.Gravity = g; f.Gravity = g;
            bool buoyant = f.SetBuoyancy(sol);   // 自然対流: 温度による浮力
            if (f.Coupled.Length > 0) StepCoupled(f, sol, ctx);
            else sol.Step(ctx.Dt);
            // 散逸 (つめ車式、S09-T08 で連成のないときも): 初めの力学的エネルギー + 剛体がした仕事 − 今の力学的エネルギー の最大
            if (buoyant) f.AddBuoyancyWork(sol, ctx.Dt);
            f.Dissipated = Math.Max(f.Dissipated, f.InitialEnergy + f.CouplingWork + f.BuoyancyWork - f.MechanicalEnergy());
            // 熱伝導 (S09-T05): ステップの終わりの位置で。剛体が受け取る熱は受け渡し型で次のステップに渡す
            var heat = f.ConductHeat(ctx.Dt);
            for (int k = 0; k < heat.Length; k++)
            {
                if (f.Coupled[k].Soft)
                {
                    // 変形体 (S09-T10): 頂点ごとの力積と熱をまとめて渡す (熱は ConductHeat が NodeBuf に配った)
                    if (!f.SoftReady(k, out _, out _, out _)) { f.HeatOut += heat[k]; continue; }
                    ctx.Accumulated.AddNextNodes(f.Coupled[k].Id, f.NodeBuf[k]);
                    f.HeatSent += heat[k];
                    continue;
                }
                if (f.SnapIndex.Length <= k || f.SnapIndex[k] < 0) { f.HeatOut += heat[k]; continue; }   // 物体モジュールが動かしていない物体は熱の溜め
                ctx.Accumulated.AddNextHeat(f.Coupled[k].Id, heat[k]);
                f.HeatSent += heat[k];
            }
        }
        if (f.Gas is { } gas)
        {
            gas.Gravity = g; f.GasGravity = g;
            // 降着円盤 (S09-T07): 重力源と α 粘性、吸い込み。剛体の源へは気体の重力の反作用を受け渡し型で返す
            f.SetGasSources(gas, ctx);
            gas.Balsara = gas.SourceGM.Length > 0;   // 円盤のずれの流れで人工粘性が温め続けないように
            f.SetDiskViscosity(gas);
            if (gas.Opacity is not null)
            {
                double te = ctx.State.Modules.Values.OfType<IThermalEnvironment>().FirstOrDefault()?.RadiationEnvironmentTemperature ?? 0;
                gas.EnvironmentTemperature = te;   // 変化率は次の計算から (作り直すとスナップショットからの続きが変わる)
            }
            gas.Step(ctx.Dt);
            int nf = f.FixedSources.Length;
            for (int k = 0; k < f.BodySourceIds.Count; k++) ctx.Accumulated.AddNextImpulse(f.BodySourceIds[k], gas.SourceImpulse[nf + k]);
            f.Accrete(gas);
        }
        f.Time += ctx.Dt;
    }

    /// <summary>
    /// 剛体と連成する液体の 1 ステップ (S09-T03)。物体モジュールがステップの初めに写した剛体の位置・速度を外挿して境界粒子を動かし、
    /// 境界粒子が受けた力積と角力積 (重心の周り) の和を次のステップに渡す (受け渡し型、1 ステップ遅れ。剛体は自分の刻みで割って一定の力・トルクにする)。
    /// 全体の刻みは液体の CFL の刻み (MaxStableDt) なので、液体はこの刻みで 1 回進める。
    /// </summary>
    private static void StepCoupled(FluidState f, DfsphSolver sol, StepContext ctx)
    {
        int nc = f.Coupled.Length;
        f.Snapshot = null;
        foreach (var m in ctx.State.Modules.Values)
            if (m is IRigidCouplingSource src) { f.Snapshot = src.RigidCoupling; break; }
        if (f.SnapIndex.Length != nc) f.SnapIndex = new int[nc];
        for (int k = 0; k < nc; k++) f.SnapIndex[k] = f.Coupled[k].Soft ? -1 : f.Snapshot?.IndexOf(f.Coupled[k].Id) ?? -1;
        // 変形体 (S09-T10): 写しを探し、初めて見た物体は境界粒子を四面体に結びつける
        f.SoftSnap = null;
        foreach (var m in ctx.State.Modules.Values)
            if (m is ISoftCouplingSource src) { f.SoftSnap = src.SoftCoupling; break; }
        if (f.SoftIndex.Length != nc) { f.SoftIndex = new int[nc]; f.Binds = new FluidState.SoftBind?[nc]; f.NodeBuf = new double[nc][]; }
        for (int k = 0; k < nc; k++)
        {
            var c = f.Coupled[k];
            f.SoftIndex[k] = c.Soft && f.SoftSnap is { } ss ? ss.IndexOf(c.Id) : -1;
            if (f.SoftIndex[k] < 0) continue;
            int bi = f.SoftIndex[k];
            if (f.Binds[k] is null)
            {
                var pose = f.InitialPose[k];
                f.Binds[k] = FluidState.Bind(f.SoftSnap!, bi, [.. c.Local.Select(p => pose.Position + pose.Rotation.Rotate(p))]);
            }
            int len = 4 * f.SoftSnap!.NodeCount[bi];
            if (f.NodeBuf[k]?.Length != len) f.NodeBuf[k] = new double[len]; else Array.Clear(f.NodeBuf[k]);
        }
        if (f.ImpulseSum.Length != nc) { f.ImpulseSum = new Vec3d[nc]; f.AngularImpulseSum = new Vec3d[nc]; }
        Array.Clear(f.ImpulseSum); Array.Clear(f.AngularImpulseSum);
        // ステップの初めの物体の位置・速度 (前のステップの終わりの外挿との差は O(dt²) なので近傍は作り直さない)
        f.PlaceBoundary(ctx.Time);
        double t0 = ctx.Time;
        sol.MoveBoundary = h => f.PlaceBoundary(t0 + h);
        sol.BoundaryImpulses = f.AddImpulses;
        try { sol.Step(ctx.Dt); }
        finally { sol.MoveBoundary = null; sol.BoundaryImpulses = null; }
        for (int k = 0; k < nc; k++)
        {
            if (f.SnapIndex[k] < 0) continue;   // 物体モジュールが動かしていない (固定・未登録) なら力を渡さない。変形体は頂点ごとに (Step で熱と一緒に)
            ctx.Accumulated.AddNextImpulse(f.Coupled[k].Id, f.ImpulseSum[k], f.AngularImpulseSum[k]);
        }
    }
}
