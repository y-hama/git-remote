using Env3D.Core.Mathematics;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Electromagnetism;

/// <summary>電磁気学の監視量 (設計 07 §6)。</summary>
public static class EmMonitoring
{
    /// <summary>相対論的な運動エネルギー Σ (γ − 1) m c² (低速での桁落ちを避けて u²/(γ + 1) で求める)。</summary>
    public static double KineticEnergy(EmState s)
    {
        double e = 0;
        foreach (var set in s.Sets.Items)
            for (int i = set.Start; i < set.Start + set.Count; i++)
            {
                var u = s.Sets.U[i];
                e += set.Mass * u.LengthSquared / (ParticleSets.Gamma(u, s.C) + 1);
            }
        return e;
    }

    /// <summary>場を作る粒子どうしの静電エネルギー (今の位置で木を作って数える)。</summary>
    public static double CoulombEnergy(EmState s)
    {
        int n = s.SrcIndex.Length;
        if (n < 2) return 0;
        var x = new Vec3d[n];
        for (int k = 0; k < n; k++) x[k] = s.Sets.X[s.SrcIndex[k]];
        var t = new CoulombTree(s.CoulombK, CoulombTree.ThetaFor(n), s.Softening);
        t.Build(x, s.SrcQ, n);
        return t.Energy();
    }

    public static double TotalCharge(EmState s) => s.Sets.Items.Sum(set => set.Charge * set.Count);

    /// <summary>γ − 1 (u²/c² / (γ + 1))。</summary>
    public static double GammaMinusOne(Vec3d u, double c) => u.LengthSquared / (c * c) / (ParticleSets.Gamma(u, c) + 1);
}

/// <summary>
/// em.energy: 相対論的な運動エネルギー + 粒子どうしの静電エネルギー − 外からの場 (外部の電場・重力・熱浴など) とほかのモジュールの電荷 (物体の電荷) がした仕事。
/// 外からの場がなければ保存量、あれば収支 (仕事を含めて保存)。磁場は仕事をしない。
/// </summary>
internal sealed class EmEnergyInvariant(double scale, bool external) : IInvariant
{
    public string Key => "em.energy";
    public string DisplayName => "エネルギー (電磁気)";
    public InvariantKind Kind => external ? InvariantKind.Balance : InvariantKind.Conserved;
    public double Scale(IModuleState s) => scale;
    public double Evaluate(IModuleState s)
    {
        var e = (EmState)s;
        return EmMonitoring.KineticEnergy(e) + EmMonitoring.CoulombEnergy(e) - e.FieldWork - e.CouplingWork;
    }
    public bool IsApplicable(IModuleState s) => ((EmState)s).Sets.Count > 0;
}

/// <summary>em.charge: 全電荷 (粒子を吸収するようになったら、吸収した分も含める)。</summary>
internal sealed class EmChargeInvariant(double scale) : IInvariant
{
    public string Key => "em.charge";
    public string DisplayName => "全電荷";
    public InvariantKind Kind => InvariantKind.Conserved;
    public double Scale(IModuleState s) => scale;
    public double Evaluate(IModuleState s) => EmMonitoring.TotalCharge((EmState)s);
    public bool IsApplicable(IModuleState s) => ((EmState)s).Sets.Count > 0;
}

/// <summary>電磁気学の近似 (設計 07 §6、01 §7.2)。</summary>
internal static class EmApproximations
{
    private static bool AnyCharged(IModuleState? s) => s is EmState e && e.Sets.Items.Any(x => x.Charge != 0);

    public static readonly IReadOnlyList<ApproximationDescriptor> All =
    [
        new("em.electrostatic", "静電近似",
            "粒子どうし・物体とのクーロン力は、電荷の今の位置の静電気力として瞬時に働くとする。運動する電荷が作る磁場、場が光速で伝わる遅れ、電磁波は扱わない (場の理論 S11 で扱う)。",
            "場を作る粒子の速さ v/c < 0.1", CheckElectrostatic,
            s => s is EmState e && e.SrcIndex.Length > 0),
        new("em.noRadiationReaction", "放射反作用なし",
            "加速された電荷が電磁波を出して失うエネルギーと、その反作用の力を扱わない。失う量はラーモアの式 (相対論的な形) で見積もって監視する。",
            "放射で失うエネルギーの見積もり / 運動エネルギー < 1e-6", CheckRadiation, AnyCharged),
        new("em.barnesHut", "Barnes-Hut 木 (クーロン力)",
            $"場を作る粒子が {CoulombTree.DefaultDirectThreshold} 個を超えると、クーロン力を Barnes-Hut 木 (開き角 θ = 0.25、{CoulombTree.LargeThreshold} 個を超えると 0.5。|q| で重み付けした中心のまわりの単極・双極子・四重極) で求める。GPU があれば木を GPU で辿る。",
            "力の誤差の見積もり (電場の二乗平均に対する比): θ = 0.25 で < 1e-4 (6,000 個の乱雑な配置の中央値 5e-5〜8e-5)、θ = 0.5 で中央値 1e-3〜2e-3",
            InUse: s => s is EmState e && e.SrcIndex.Length > CoulombTree.DefaultDirectThreshold),
        new("em.testParticles", "試験粒子",
            "「粒子どうしの力」を切った粒子群は、外部の場と他の電荷の場を受けるが、自分では場を作らない (粒子が少なく密度が低い束など)。",
            "その粒子群の電荷が作る場が、受ける場に比べて無視できる",
            InUse: s => s is EmState e && e.Sets.Items.Any(x => !x.Interacting && x.Charge != 0)),
        new("em.softening", "軟化したクーロン力",
            "軟化長 ε を与えた粒子群では、粒子どうしのクーロン力を r/(r² + ε²)^{3/2} に和らげる (少数の粒子で多数の粒子を表すときの近接遭遇を抑える)。",
            "ε が粒子の間隔の目安と同程度で、着目する構造 (デバイ長など) が ε より十分大きい",
            InUse: s => s is EmState e && e.SrcIndex.Length > 0 && e.Softening > 0),
        new("em.bodyCoupling", "物体との陽的連成",
            "電荷を持つ剛体と粒子は、それぞれのモジュールが相手のステップの初めの電荷を、その速度で必要な時刻へ外挿した位置の場で進める (S13-T08。モジュールの順に依らない)。作用・反作用のずれと全体のエネルギーの誤差は刻みの 2 乗に比例する (全体の収支は system.energyBalance で監視)。",
            "1 ステップの間の加速による位置のずれ (a dt²/2) が物体と粒子の距離に比べて十分小さい",
            InUse: s => s is EmState { CoupledBodies: true }),
    ];

    private static ValidityResult CheckElectrostatic(IModuleState? s)
    {
        if (s is not EmState e) return ValidityResult.Ok;
        var fast = new List<Core.Ids.EntityId>();
        double worst = 0;
        foreach (var set in e.Sets.Items)
        {
            if (!set.Interacting || set.Charge == 0) continue;
            double b = 0;
            for (int i = set.Start; i < set.Start + set.Count; i++)
            {
                var u = e.Sets.U[i];
                b = Math.Max(b, u.Length / ParticleSets.Gamma(u, e.C) / e.C);
            }
            worst = Math.Max(worst, b);
            if (b >= 0.1) fast.Add(set.Entity);
        }
        return fast.Count == 0 ? ValidityResult.Ok : ValidityResult.Out($"速い粒子があります (v/c = {worst:G3})。クーロン力の静電近似が正しくありません", [.. fast]);
    }

    private static ValidityResult CheckRadiation(IModuleState? s)
    {
        if (s is not EmState e || e.Radiated <= 0) return ValidityResult.Ok;
        double ke = EmMonitoring.KineticEnergy(e);
        double ratio = ke > 0 ? e.Radiated / ke : double.PositiveInfinity;
        return ratio < 1e-6 ? ValidityResult.Ok
            : ValidityResult.Out($"放射で失うエネルギーの見積もりが運動エネルギーの {ratio:G3} 倍です (放射反作用が無視できません)", [.. e.Sets.Items.Select(x => x.Entity)]);
    }
}
