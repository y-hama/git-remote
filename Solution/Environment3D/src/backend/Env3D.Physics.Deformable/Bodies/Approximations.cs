using Env3D.Simulation.Modules;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>物体モジュールの近似 (設計 05 §5、01 §7.2)。</summary>
internal static class BodiesApproximations
{
    /// <summary>変形体 1 つあたりの四面体がこれより少ないと、粗すぎる分割として範囲外にする。</summary>
    public const int MinTets = 100;

    private static bool AnyBody(IModuleState? s) => s is BodiesState b && (b.Count > 0 || b.Soft.Bodies.Length > 0 || b.Clouds.Count > 0);
    private static bool AnySoft(IModuleState? s) => s is BodiesState { Soft.Bodies.Length: > 0 };
    private static bool AnyRigid(IModuleState? s) => s is BodiesState { Count: > 0 };

    public static readonly IReadOnlyList<ApproximationDescriptor> All =
    [
        new("deformable.xpbd", "XPBD (位置ベースの拘束)",
            "接触・弾性を位置の拘束として解く (Müller ら 2020)。サブステップの刻みは安定条件 (弾性波が四面体の辺の 1/4 を渡る時間) 以下に自動で抑える。",
            "サブステップの刻みが安定条件内 (自動で満たす)", InUse: AnyBody),
        new("deformable.tetDiscretization", "四面体による離散化",
            "変形体を 1 次の四面体で分割する。分割が粗いと実際より硬くなる (ロッキング)。",
            $"変形体 1 つあたり四面体 {MinTets} 個以上 (Body の分割数を上げる)",
            s =>
            {
                if (s is not BodiesState b) return ValidityResult.Ok;
                var coarse = b.Soft.Bodies.Where(x => x.TetCount < MinTets).Select(x => x.Entity).ToArray();
                return coarse.Length == 0 ? ValidityResult.Ok : ValidityResult.Out("分割が粗い変形体があります (実際より硬く振る舞います)", coarse);
            }, AnySoft),
        new("bodies.contactFeatures", "接触の特徴点",
            "剛体の接触は特徴点 (球・カプセルの中心、箱の頂点、円柱の縁の点、メッシュの頂点) を相手の符号付き距離で調べる。箱どうしの辺と辺の接触は拾わない。",
            "箱の辺どうしがぶつからない", InUse: AnyRigid),
        new("deformable.noSelfContact", "自己接触なし",
            "変形体どうしの接触は表面の頂点と三角形で扱うが、同じ物体の表面どうし (強く折れ曲がったときの自己接触) は扱わない。表面の厚み (表面の辺の長さ) より深く 1 サブステップで入り込んだ頂点は見逃す。",
            "物体が自分に折り重なるほど曲がらない", InUse: AnySoft),
        new("bodies.noRollingResistance", "転がり抵抗なし",
            "転がり抵抗は扱わない。形の偏りでわずかに転がり続けることがある。",
            "転がりが主題でない", InUse: AnyBody),
        new("gravity.uniform", "一様重力",
            "シーンに置いていない天体の重力を、一定の加速度 g で代わりに表す (設計 06 §1.1)。高さによる変化 (1/r²) と向きの変化を省く。" +
            "地球のように天体をシーンに置くなら、万有引力を有効にして g を 0 にする。",
            "物体の広がりが天体の半径に比べて小さい (相対誤差の見積もり 2·広がり/半径 が警告の閾値未満)", CheckUniform,
            s => s is BodiesState b && b.Gravity.LengthSquared > 0 && AnyBody(s)),
        new("gravity.fixedSource", "固定した重力源",
            "質量のある固定物は、動かない重力源として引く。固定物が引き返される動きを省く。",
            "動く物体の質量の合計 / 固定物の質量 < 1e-6", CheckFixedSource,
            s => s is BodiesState b && b.MutualGravity && b.StaticMass.Any(m => m > 0)),
        new("gravity.pointMass", "質点近似 (重力)",
            "万有引力では、物体を重心に質量が集まった点として扱う (球対称なら厳密)。潮汐トルクは扱わない。",
            "球でない物体どうしの距離が大きさの 10 倍より大きい", CheckPointMass,
            s => s is BodiesState b && b.MutualGravity && AnyBody(s)),
        new("gravity.barnesHut", "Barnes-Hut 木 (重力)",
            $"質点が {Gravitation.DirectLimit} 個を超えると、万有引力を Barnes-Hut 木 (開き角 θ = 0.3、四重極まで) で求める。遠くの塊をまとめて数える。",
            "力の相対誤差の見積もり < 1e-4 (θ = 0.3 で 1 万体のプラマー球の中央値 6e-5)",
            InUse: s => s is BodiesState b && b.MutualGravity && b.Count + b.Soft.NodeCount + b.Clouds.Count + b.StaticMass.Length > Gravitation.DirectLimit),
        new("gravity.softening", "軟化した重力",
            "粒子群があるとき、万有引力を 1/(r² + ε²) に和らげる (ε は粒子群の軟化長)。粒子群は星の集まりを少数の質点で表したものなので、質点どうしの近接遭遇を抑える。",
            "質点どうしの間隔の目安より ε が小さく、着目する構造 (銀河の腕など) が ε より十分大きい",
            InUse: s => s is BodiesState b && b.MutualGravity && b.Clouds.Count > 0),
        new("cloud.noCollision", "粒子群は衝突しない",
            "粒子群の質点は互いにも物体ともぶつからず、重力だけで動く (無衝突系)。",
            "星どうしの直接の衝突が無視できる (銀河・星団)", InUse: s => s is BodiesState b && b.Clouds.Count > 0),
        new("em.pointCharge", "点電荷近似 (剛体の電荷)",
            "電荷を持つ剛体は、重心にある点電荷として力を受け、場を作る (設計 07 §2)。電荷の分布、導体の誘導電荷、電荷が受けるトルクは扱わない。",
            "電荷を持つ剛体どうしの距離が大きさの 10 倍より大きい", CheckPointCharge,
            s => s is BodiesState b && b.Charge.Any(q => q != 0)),
        new("thermal.lumped", "集中定数モデル (剛体の温度)",
            "剛体は物体全体で 1 つの温度を持つ (設計 08 §4)。物体の中の温度差を省く。ビオ数 Bi = h L / k (h は表面積あたりの熱の出入りの係数、L = 体積 / 表面積、k は熱伝導率) が小さいほど正しい。",
            "ビオ数 < 0.1", CheckBiot, s => s is BodiesState b && b.Thermal.RigidConductance.Any(g => g > 0)),
        new("thermal.contactArea", "接触面の面積の見積もり",
            $"剛体の接触の熱の流れ q = h_c A (T1 − T2) の面積 A は、接触点を接触面へ写した凸包の面積とする (箱の面どうしなら重なりの面積)。点や線で接するときは、小さい方の物体の大きさの {BodyThermal.PointContactRadius} 倍を半径とする円とする (実際の面積は押し付ける力と表面の粗さで決まる)。変形体は接している表面の頂点の受け持ち面積。",
            "面で接している、または接触の熱の流れが主題でない", InUse: s => s is BodiesState b && b.Thermal.RigidConductance.Any(g => g > 0)),
        new("thermal.radiationViewFactor", "放射の形態係数",
            $"熱放射 (設計 08 §5) の物体どうしのやり取りの割合 (形態係数) を、表面から最大 {BodyRadiation.RaysPerBody} 本 (物体が多いときは減らし、最少 {BodyRadiation.MinRaysPerBody} 本) の光線を飛ばして見積もり、{BodyRadiation.UpdateInterval} ステップに 1 回だけ更新する。灰色体の多重反射を省き q = σ ε₁ ε₂ A F (T₁⁴ − T₂⁴) とする。変形体は環境だけへ放射し、遮りにも数えない。",
            "物体の放射率が高い (反射が少ない)、更新の間の移動が物体の大きさの 10% 未満", InUse: s => s is BodiesState b && b.Thermal.RadiationActive && b.Count + b.Soft.Bodies.Length > 0),
        new("thermal.linearExpansion", "線形の熱膨張",
            "変形体の静止形状を四面体ごとに (1 + α ΔT) 倍にする (設計 08 §6。α は一定で等方、ΔT は初期温度からの差、四面体の温度は 4 頂点の平均)。剛体は膨張しない。",
            "α ΔT ≪ 1 (温度で α が変わらない範囲)", InUse: s => s is BodiesState b && BodyThermal.Expands(b)),
        new("thermal.nonRelativisticTemperature", "非相対論的な温度の定義",
            "温度を古典的な運動エネルギー (kT = m⟨v²⟩/3) と一定の熱容量 (E = C T) で定める (設計 08 §7)。相対論的な速度分布 (ユトナー分布)・量子効果 (低温での比熱の減少) を扱わない。",
            "kT ≪ m c²、温度がデバイ温度より十分高い", InUse: s => s is BodiesState b && b.Thermal.Unknowns > 0),
        new("environment.noAir", "空気なし",
            "空気抵抗・浮力を扱わない (真空)。流体は S09 で扱う。",
            "物体が重く遅く、空気の影響が小さい", InUse: AnyBody),
        new("environment.inertialFrame", "慣性系",
            "座標は慣性系 (回転していない)。自転する天体の上の遠心力・コリオリの力は、その天体を自転する物体として置くと現れる。",
            "地面の自転の効果が主題でない", InUse: AnyBody),
    ];

    /// <summary>物体の広がり (剛体の重心・変形体の頂点を囲む箱の対角線)。</summary>
    private static double Extent(BodiesState b)
    {
        var pts = b.Position.Concat(b.Soft.X).ToArray();
        if (pts.Length < 2) return pts.Length == 1 ? b.Count > 0 ? b.Size(0) : 0 : 0;
        var lo = pts[0]; var hi = lo;
        foreach (var x in pts)
        {
            lo = new(Math.Min(lo.X, x.X), Math.Min(lo.Y, x.Y), Math.Min(lo.Z, x.Z));
            hi = new(Math.Max(hi.X, x.X), Math.Max(hi.Y, x.Y), Math.Max(hi.Z, x.Z));
        }
        return (hi - lo).Length;
    }

    private static ValidityResult CheckUniform(IModuleState? s)
    {
        if (s is not BodiesState b) return ValidityResult.Ok;
        if (b.MutualGravity)
        {
            // 天体 (質量の 99% 以上) を置いたうえで一様重力も使うと二重に数える
            double total = b.Mass.Sum() + b.StaticMass.Sum() + b.Soft.Bodies.Sum(x => x.Mass);
            double big = Math.Max(b.Mass.DefaultIfEmpty(0).Max(), b.StaticMass.DefaultIfEmpty(0).Max());
            if (total > 0 && big >= 0.99 * total)
                return ValidityResult.Out("天体を置いたうえで一様重力も使っています (重力を二重に数えます)。一様重力を 0 にしてください");
        }
        double err = 2 * Extent(b) / b.UniformGravityRadius;
        return err < b.WarningThreshold ? ValidityResult.Ok
            : ValidityResult.Out($"物体の広がりが天体の半径に比べて大きい (一様重力の相対誤差の見積もり {err:G2})");
    }

    private static ValidityResult CheckFixedSource(IModuleState? s)
    {
        if (s is not BodiesState b) return ValidityResult.Ok;
        double moving = b.Mass.Sum() + b.Soft.Bodies.Sum(x => x.Mass), fixedM = b.StaticMass.Sum();
        return fixedM > 0 && moving / fixedM < 1e-6 ? ValidityResult.Ok
            : ValidityResult.Out($"固定物に比べて動く物体が重い (質量の比 {moving / fixedM:G2})。重力源も動く物体にしてください");
    }

    public const double BiotLimit = 0.1;

    /// <summary>剛体ごとのビオ数 Bi = (G / A) (V / A) / k。G は直近のステップの熱の出入りのコンダクタンスの合計。</summary>
    public static double Biot(BodiesState b, int i)
    {
        var t = b.Thermal;
        if (!(t.RigidConductance[i] > 0) || !(t.RigidArea[i] > 0)) return 0;
        return t.RigidK[i] > 0 ? t.RigidConductance[i] / t.RigidArea[i] * t.RigidLength[i] / t.RigidK[i] : double.PositiveInfinity;
    }

    private static ValidityResult CheckBiot(IModuleState? s)
    {
        if (s is not BodiesState b) return ValidityResult.Ok;
        var bad = Enumerable.Range(0, b.Count).Where(i => Biot(b, i) >= BiotLimit).ToArray();
        if (bad.Length == 0) return ValidityResult.Ok;
        double max = bad.Max(i => Biot(b, i));
        return ValidityResult.Out($"物体の中の温度差が無視できない剛体があります (ビオ数 最大 {max:G2})。変形体にすると中の温度を解きます", [.. bad.Select(i => b.Ids[i])]);
    }

    private static ValidityResult CheckPointCharge(IModuleState? s)
    {
        if (s is not BodiesState b) return ValidityResult.Ok;
        var bad = new List<Core.Ids.EntityId>();
        for (int i = 0; i < b.Count; i++)
        {
            if (b.Charge[i] == 0) continue;
            for (int j = 0; j < b.Count; j++)
            {
                if (j == i || b.Charge[j] == 0) continue;
                if ((b.Position[i] - b.Position[j]).Length < 10 * Math.Max(b.Size(i), b.Size(j))) { bad.Add(b.Ids[i]); break; }
            }
        }
        return bad.Count == 0 ? ValidityResult.Ok : ValidityResult.Out("電荷を持つ物体どうしが近くにあります (点電荷として扱う誤差)", [.. bad]);
    }

    private static ValidityResult CheckPointMass(IModuleState? s)
    {
        if (s is not BodiesState b) return ValidityResult.Ok;
        var bad = new List<Core.Ids.EntityId>();
        for (int i = 0; i < b.Count; i++)
        {
            if (b.Shapes[i].Kind == "sphere") continue;
            for (int j = 0; j < b.Count; j++)
            {
                if (j == i) continue;
                double size = Math.Max(b.Size(i), b.Size(j));
                if ((b.Position[i] - b.Position[j]).Length < 10 * size) { bad.Add(b.Ids[i]); break; }
            }
        }
        return bad.Count == 0 ? ValidityResult.Ok : ValidityResult.Out("球でない物体が他の物体の近くにあります (重力を質点として扱う誤差)", [.. bad]);
    }
}
