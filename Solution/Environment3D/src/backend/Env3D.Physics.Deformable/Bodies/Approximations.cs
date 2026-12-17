using Env3D.Simulation.Modules;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>物体モジュールの近似 (設計 05 §5、01 §7.2)。</summary>
internal static class BodiesApproximations
{
    /// <summary>変形体 1 つあたりの四面体がこれより少ないと、粗すぎる分割として範囲外にする。</summary>
    public const int MinTets = 100;

    private static bool AnyBody(IModuleState? s) => s is BodiesState b && (b.Count > 0 || b.Soft.Bodies.Length > 0);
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
        new("deformable.noSoftSoftContact", "変形体どうしの接触なし",
            "変形体どうしはすり抜ける (固定物・剛体とは接触する)。対応は S05-T10 の予定。",
            "変形体が 1 つ以下",
            s => s is BodiesState { Soft.Bodies.Length: > 1 } b
                ? ValidityResult.Out("変形体が 2 つ以上あり、互いにはぶつかりません", [.. b.Soft.Bodies.Select(x => x.Entity)])
                : ValidityResult.Ok, AnySoft),
        new("bodies.noRollingResistance", "転がり抵抗なし",
            "転がり抵抗は扱わない。形の偏りでわずかに転がり続けることがある。",
            "転がりが主題でない", InUse: AnyBody),
    ];
}
