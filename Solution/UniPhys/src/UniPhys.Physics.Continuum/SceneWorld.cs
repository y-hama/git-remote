using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Common;

namespace UniPhys.Physics.Continuum;

/// <summary>格子の細かさ。</summary>
/// <param name="CellsAcross">最も薄い弾性体の、厚さの半分あたりの格子の数。</param>
/// <param name="MaxCells">弾性体を囲む格子の数の上限。超える時は格子を粗くする。</param>
/// <param name="WaterCells">水を解く格子の数。</param>
/// <param name="HeatCells">熱を解く格子の数。</param>
public sealed record WorldDetail(int CellsAcross, long MaxCells, long WaterCells = 20_000, long HeatCells = 20_000)
{
    /// <summary>格子の数の基準にする、GPU のメモリ量（8 GB。Project.md D-09）。</summary>
    private const double baseMemory = 8.0 * (1L << 30);

    /// <summary>剛体の、厚さの半分あたりの格子の数。</summary>
    public int RigidCells { get; init; } = 8;
    /// <summary>格子の無い計算の刻みを、この数で割る。刻みによる差を測る時だけ 1 より大きくする。</summary>
    public double TimeRefine { get; init; } = 1;
    /// <summary>1つの剛体の表面の、格子の数の上限。</summary>
    public double SurfaceCells { get; init; } = 60_000;

    /// <summary>
    /// デバイスの能力に合わせた標準。GPU の格子の数の上限は、基準より多いメモリに比例して増やす。
    /// 少ないメモリや遅いデバイスでは減らさない（精度を自動で下げない。D-295）。CPU は、テストと代替のための固定の値。
    /// </summary>
    public static WorldDetail For(Accelerator accelerator)
    {
        if (accelerator.AcceleratorType == AcceleratorType.CPU)
            return new(6, 60_000);
        var more = Math.Max(1, accelerator.MemorySize / baseMemory);
        return new(16, (long)(2_000_000 * more), (long)(1_000_000 * more), (long)(500_000 * more));
    }

    /// <summary>細かさの段階（<see cref="Core.Detail"/>）に合わせて、すべての格子の幅を同じ比で変える。</summary>
    public WorldDetail At(int level)
    {
        if (level == 0)
            return this;
        var width = Core.Detail.Width(level);
        long Count(long cells) => (long)Math.Round(cells / (width * width * width));
        // 弾性体は、厚さの半分に格子が 3 つより多く要る。
        return new(Math.Max(4, (int)Math.Round(CellsAcross / width)), Count(MaxCells), Count(WaterCells), Count(HeatCells))
        {
            RigidCells = Math.Max(2, (int)Math.Round(RigidCells / width)),
            SurfaceCells = SurfaceCells / (width * width),
        };
    }
}

/// <summary>
/// シーンの物体を物理で動かす。形状と力学の両方の特性を持つ物体が対象で、他の物体は動かず、当たりもしない。
/// </summary>
/// <remarks>
/// 弾性体は GPR、剛体と「一体」グループは GPR の剛体極限で解く。
/// 剛体と弾性体は、1ステップごとに位置と力積をやり取りして、触れて押し合う。
/// </remarks>
public sealed class SceneWorld : IWorld
{

    internal sealed record Item(SceneObject Node, BodyShape Shape, ContinuumBody Body, bool Spins, Guid? Group)
    {
        public string Model => Node.Trait(TraitKeys.Dynamics)!.Text("model");
        /// <summary>剛体としたら見込まれる変形 ÷ 大きさ。「自動」では、時刻0の配置から見積もった衝突も含める。</summary>
        public double Deformation { get; init; }
    }

    private readonly Item[] elastic, rigid;
    private readonly Item? fluid;
    /// <summary>2つ目より後の流体。水は1つにまとめて計算し、状態と表面は <see cref="fluid"/> が持つ。</summary>
    private readonly Item[] others = [];
    private readonly WaterField? water;
    /// <summary>水と、水の中で動く物体のうち、表面張力が最も効きやすいもの。</summary>
    private readonly (string Name, double Tension) finest;
    /// <summary>水の中で動く、最も薄い物体。</summary>
    private readonly Item? thinnest;

    /// <summary>水が砕けたり混ざったりして失い、熱になったとみなすエネルギー。</summary>
    private double churned;
    private readonly IElasticField? field;
    private CordField? cords;
    private (SceneObject Node, Vector3D Center)[] cordNodes = [];
    /// <summary>ひもが触れる、式で表せない形の剛体の、距離を持つ格子の間隔 [m]。</summary>
    private const double cordSpacing = 0.005;
    private readonly RigidSolver? solids;
    /// <summary>剛体の動き。関節のある水などの、移していない組み合わせが無いシーンでは、学習と同じ <see cref="ScreenBatch"/>、ほかは <see cref="solids"/>。</summary>
    private readonly IRigidMotion? motion;
    private readonly (SceneObject Node, RigidJoint Joint, Pose Start)[] joints = [];
    /// <summary>関節の特性の、今の値。モーターの項目は、再生中にも変わる。</summary>
    private Trait[] drives = [];
    /// <summary>画面からの操作と、それを少しずつ追う、関節に伝える操作。</summary>
    private Controls wanted, acting;
    /// <summary>関節ごとの、最も外側のグループ。操作するグループの切り替えに使う。</summary>
    private readonly Guid?[] owners = [];
    /// <summary>操作を 0 から 1 まで変えるのにかかる時間 [s]。ペダルやハンドルを、瞬間に動かせないのと同じ。</summary>
    private const double reaction = 0.2;
    private readonly HeatField? heat;
    private readonly MagnetField? magnets;
    private readonly ChargeField? charges;
    private readonly double[] volumes = [];
    /// <summary>電気と磁気の力を受ける物体。番号は、rigid の後に elastic を続ける。</summary>
    private readonly RemoteBodies? remote;
    private readonly FieldSections sections;
    private readonly GasField? gases;
    private readonly SceneObject[] filled;
    /// <summary>温度を計算する剛体の番号と、計算できない物体の名前。</summary>
    private readonly int[] heated = [];
    private readonly Vector3D gravity;
    private readonly Medium surrounding;
    private readonly Pose[] elasticPoses;
    /// <summary>「一体」グループの中に置いた関節。</summary>
    private readonly HashSet<Guid> grouped;
    private readonly (Guid Id, Pose Pose, int[] Members)[] movers;
    private readonly ConservedTotals[] first;
    /// <summary>
    /// 系の外との出入りの帳簿。条件や「時間」の特性で現れた分から消えた分を引いたもの（entered）と、条件が置き直して加えた分（driven）。
    /// 弾性体の中と <see cref="ScreenBatch"/> の中で起きた分は、それぞれが数える。
    /// </summary>
    private ConservedTotals entered, driven;
    /// <summary>時刻0までに、弾性体の中で数えた分。</summary>
    private readonly ConservedTotals settled;
    private double firstPotential;
    /// <summary>物体ごとの運動量と角運動量の大きさの和の、今までの最大。</summary>
    private (double Momentum, double Angular) largest;
    /// <summary>動く物が占める範囲の半分の大きさ。角運動量の基準の腕の長さに使う。</summary>
    private readonly double reach;
    /// <summary>運動、変形、位置、熱の間でやり取りされたエネルギーの、今までの最大。揺れが初めの位置に戻った時も、基準が 0 に戻らないようにする。</summary>
    private double exchanged;
    /// <summary>格子で表した弾性体の、時刻0の重心。</summary>
    private readonly Vector3D[] centers;
    /// <summary>弾性体が、自分の引力で縮むはずの変形 ÷ 大きさ。</summary>
    private readonly double[] pressed;
    /// <summary>剛体、弾性体、流体が、「時間」の特性で、ある時刻の範囲。</summary>
    private readonly Lifetime[] lifetimes = [], softLives = [];
    private readonly Lifetime fluidLife = Lifetime.Always;
    /// <summary>条件で現れる・動く物。Index は計算の物体の番号。力学の無い物（Ghost）は、rigid の後に足す。Held は、条件が置き直し続ける物。</summary>
    private (Guid Id, int Index, bool Ghost, bool Held)[] ruled = [];
    private readonly Scene initial;
    /// <summary>条件で現れる・動く物を、ほかの物理と組み合わせる時の判定。剛体だけのシーンでは使わない（<see cref="ScreenBatch"/> が解く）。</summary>
    private readonly RuleDriver? driver;
    /// <summary>rules が扱う物。</summary>
    private readonly Thing[] things = [];
    /// <summary>条件で今は無い剛体と弾性体。流体は <see cref="hiddenFluid"/>。</summary>
    private bool[] hidden = [], hiddenSoft = [];
    private bool hiddenFluid;
    /// <summary>弾性体が、今の計算に加わっているか。</summary>
    private bool[] softPresent = [];

    /// <summary>きまりの判定が扱う物1つと、それを解く計算。Rigid は「一体」グループの剛体の番号、Soft は弾性体の番号。どれでもない物は、力学の無い物か流体。</summary>
    private sealed record Thing(Guid Id, int[] Rigid, int Soft, bool Fluid)
    {
        /// <summary>時刻0の重心。</summary>
        public Vector3D Center { get; set; }
    }
    private long steps;
    private (long Step, WorldView View)? seen;

    /// <param name="meshes">メッシュのファイル名から、読み込み済みのメッシュを返す。</param>
    /// <param name="createField">弾性体の解き方。省くと、形が戻る物は網目（<see cref="FemField"/>）で、他は格子（GPR）で解く。</param>
    /// <exception cref="WorldException">物体の大きさや配置が、計算できる範囲にない。</exception>
    public SceneWorld(Scene scene, Accelerator accelerator, Func<string, Mesh?> meshes, WorldDetail? detail = null, ElasticFieldFactory? createField = null)
    {
        detail ??= WorldDetail.For(accelerator).At(scene.Detail);
        initial = scene;
        var items = scene.InTreeOrder().OfType<SceneObject>().Select(n => Read(scene, n, meshes)).OfType<Item>().ToArray();
        var liquids = items.Where(i => i.Model == "fluid").ToArray();
        fluid = liquids.FirstOrDefault();
        // 水はいくつでも置ける。同じ性質の液体は、触れると混ざって1つになる。性質の違う液体の混ざり方は、まだ計算できない。
        others = [.. liquids.Skip(1)];
        foreach (var other in others)
        {
            if (!Alike(fluid!.Node, other.Node))
                throw Fail(other, $"を計算できません。「{fluid.Node.Name}」と性質（密度、粘性率、熱）が違う液体は、まだ一緒に計算できません。性質をそろえてください", $"cannot be computed; liquids with properties different from \"{fluid.Node.Name}\" (density, viscosity, heat) cannot be combined yet");
            foreach (var liquid in liquids)
                if (liquid.Node.Trait(TraitKeys.Lifetime) is not null || SceneRules.Ruled(liquid.Node))
                    throw Fail(liquid, "を計算できません。流体を2つ以上置く時は、流体に「時間」と条件の指定は使えません", "cannot be computed; with two or more fluids, lifetime and rules cannot be used on fluids");
        }
        items = [.. items.Except(liquids)];
        var joined = SceneJoints.Joined(scene);
        CheckOverlap(items, Passing(scene));
        CheckLifetimes(scene, items);
        gravity = scene.Gravity;
        surrounding = scene.Nodes.Values.OfType<SceneObject>().Any(n => n.Trait(TraitKeys.Gas) is not null) ? Medium.Vacuum : scene.Medium;
        var all = items.Select(i => (i.Body, i.Shape)).ToArray();
        items = [.. items.Select((i, k) => i.Body.Fixed ? i : i with
        {
            Deformation = Math.Max(RigidLimit.OfWeight(i.Body, i.Shape, gravity.Length), i.Model == "auto" ? RigidLimit.OfImpact(i.Body, RigidLimit.FastestImpact(all, k, gravity)) : 0),
        })];
        elastic = [.. items.Where(i => i.Group is null && (i.Model == "elastic" || i.Model == "auto" && !SceneRules.Ruled(i.Node) && i.Body.Pivot is null && !joined.Contains(i.Node.Id) && !SceneMagnets.Is(i.Node) && i.Deformation >= RigidLimit.Bound))];
        rigid = [.. items.Except(elastic)];
        joints = [.. SceneJoints.Read(scene, [.. rigid.Select(i => (i.Node.Id, i.Group))]).Select(j => (j.Node, j.Joint, scene.WorldPose(j.Node.Id)))];
        drives = [.. joints.Select(j => j.Node.Trait(TraitKeys.Joint)!)];
        owners = [.. joints.Select(j => scene.TopGroup(j.Node.Id))];
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(SceneMagnets.Is))
        {
            if (items.FirstOrDefault(i => i.Node.Id == node.Id) is not { } item)
                throw new WorldException(new(node.Id, null, new($"「{node.Name}」に「力学」の特性を付け、「変形」を「流体」以外にしてください。磁石とコイルは、質量を持つ物体として計算します", $"\"{node.Name}\" needs the Dynamics trait and must not be a fluid; magnets and coils are bodies with mass")));
            SceneMagnets.Check(node, item.Body.Exact is not null);
        }

        CheckJointTimes(scene);
        softLives = [.. elastic.Select(i => Lifetime.Of(i.Node))];
        hiddenSoft = new bool[elastic.Length];
        softPresent = [.. elastic.Select(_ => true)];
        if (fluid is not null)
            fluidLife = Lifetime.Of(fluid.Node);
        var hasRules = SceneRules.Has(scene);
        BodyRule[]? directed = null;
        if (rigid.Length + elastic.Length > 0 || hasRules)
        {
            var sizes = rigid.Select(i =>
            {
                var side = i.Shape.Max - i.Shape.Min;
                // 式で表せる形は格子を使わない。ただし極端に薄い物体は、時間刻みが短くなりすぎる。
                if (i.Body.Exact is { } exact && (i.Body.Fixed || exact.Shape.Scale > 0.0003 * exact.Shape.Radius))
                    return exact.Shape.Scale;
                var size = Math.Max(i.Shape.HalfThickness / detail.RigidCells, Math.Sqrt(2 * (side.X * side.Y + side.Y * side.Z + side.Z * side.X) / detail.SurfaceCells));
                return i.Body.Exact is null && i.Shape.HalfThickness >= 1.5 * size ? size
                    : throw Fail(i, "は、大きさの割に薄すぎるため計算できません", "is too thin for its size to be computed");
            }).ToArray();
            // 「一体」グループごとに番号を付ける。グループに入っていない剛体は、それぞれ別にする。
            var keys = rigid.Select(i => i.Group ?? i.Node.Id).ToList();
            var order = keys.Distinct().ToList();
            ContinuumBody[] own = [.. rigid.Select(i => i.Body)];
            int[] group = [.. keys.Select(k => order.IndexOf(k))];
            var combined = hasRules && Combined(scene);
            if (combined)
                (directed, things, own) = Direct(scene, own, keys);
            motion = !hasRules ? Alone(scene, own, sizes, group, gravity) : combined ? null : Scripted(scene, own, keys, gravity);
            if (motion is null)
            {
                solids = new(own, sizes, group, gravity, joints: [.. joints.Select(j => j.Joint)]);
                // 気体を計算しているシーンでは、気体が媒質の代わりになる。流体の中の分は、流体の計算が力を働かせる。
                solids.Surround(surrounding, fluid?.Shape.Min ?? default, fluid?.Shape.Max ?? default);
                motion = solids;
            }
            remote = new((IRigidBodies)motion, rigid.Length);
            movers = [.. order.Where(id => !ruled.Any(r => r.Ghost && r.Id == id)).Select(id => (id, scene.WorldPose(id), Enumerable.Range(0, rigid.Length).Where(k => keys[k] == id).ToArray()))];
        }
        else
            movers = [];
        if (elastic.Length > 0)
        {
            var size = elastic.Min(i => i.Shape.HalfThickness) / detail.CellsAcross;
            size = Math.Max(size, Math.Cbrt(elastic.Sum(i => Volume(i.Shape)) / detail.MaxCells));
            foreach (var i in elastic)
                if (i.Shape.HalfThickness < 3 * size)
                    throw Fail(i, "は、他の弾性体に比べて小さいか薄すぎるため、同じ細かさの格子で計算できません", "is too small or thin compared with the other elastic bodies to be computed on the same grid");
            foreach (var i in rigid)
                if (i.Shape.HalfThickness < size)
                    throw Fail(i, "は、弾性体の格子に比べて小さいか薄すぎるため、弾性体と触れる計算ができません", "is too small or thin compared with the grid of the elastic bodies to compute contact with them");
            // 描画のための表面。
            Surface[] outlines = [.. elastic.Select(i => BodySurface.Of(i.Node, scene.WorldPose(i.Node.Id), meshes, size))];
            var obstacles = motion is null ? null : new RigidObstacles(motion, [.. rigid.Select(i => i.Body)], size, remote, RigidLimit.LongestStep(all));
            // 網目で解けるのは、まだ、すべての弾性体の形が戻り、熱、電気と磁気、出入り、条件の動きが無いシーンである。物どうしの引力が効く、重力の無い宇宙のシーンは格子で解く。
            var shaped = createField is null && gravity != Vector3D.Zero && elastic.All(i => !SceneRules.Ruled(i.Node) && Lifetime.Of(i.Node) == Lifetime.Always && !SceneMagnets.Is(i.Node) && i.Body.Charge == 0)
                && rigid.Concat(elastic).All(i => i.Node.Trait(TraitKeys.Heat) is null)
                && rigid.All(i => i.Shape.HalfThickness >= size);
            field = shaped && FemField.TryCreate(accelerator, [.. elastic.Select(i => i.Body)], size, outlines, gravity, obstacles) is { } meshed
                ? meshed
                : (createField ?? ((a, bodies, spins, h, surfaces, g, solid) => new ElasticField(a, bodies, spins, h, surfaces, g, solid)))(accelerator, [.. elastic.Select(i => i.Body)], [.. elastic.Select(i => i.Spins)], size, outlines, gravity, obstacles);
            field.Surround(surrounding, fluid?.Shape.Min ?? default, fluid?.Shape.Max ?? default);
            remote?.Start(field.Look().Select(s => new Attractor(0, s.Totals.Mass, s.Center, s.Totals.Momentum * (1 / s.Totals.Mass), s.Inertia, 0) { Angular = s.AngularVelocity }));
            // 比べるための別の解き方は、物の出入りと条件の動きを持たない。
            if (field is not IElasticMatter && elastic.FirstOrDefault(i => SceneRules.Ruled(i.Node) || Lifetime.Of(i.Node) != Lifetime.Always) is { } unsupported)
                throw Fail(unsupported, "を計算できません。MPM（比べるための解き方）の弾性体は、現れたり消えたり、条件で動いたりできません。解き方を GPR にしてください", "cannot be computed; elastic bodies solved by MPM cannot appear, disappear or be moved by rules. Use GPR");
            if (fluid is not null && field is not IElasticMatter)
                throw Fail(elastic[0], "を計算できません。MPM（比べるための解き方）の弾性体は、流体と一緒に計算できません。解き方を GPR にしてください", "cannot be computed; elastic bodies solved by MPM cannot be combined with a fluid. Use GPR");
        }
        if (directed is not null)
        {
            foreach (var t in things)
                t.Center = t.Rigid.Length > 0 ? solids!.Hold(t.Rigid[0]).Center : t.Soft >= 0 ? field!.Place(t.Soft).Center : scene.WorldPose(t.Id).Position;
            driver = new([.. things.Select(t => t.Center)], directed);
        }
        Vector3D[] corners = [.. rigid.Concat(elastic).Where(i => !i.Body.Fixed).SelectMany(i => new[] { i.Shape.Min, i.Shape.Max })];
        if (corners.Length > 0)
            reach = (new Vector3D(corners.Max(c => c.X), corners.Max(c => c.Y), corners.Max(c => c.Z)) - new Vector3D(corners.Min(c => c.X), corners.Min(c => c.Y), corners.Min(c => c.Z))).Length / 2;
        hidden = new bool[rigid.Length];
        lifetimes = [.. rigid.Select(i => Lifetime.Of(i.Node))];
        // 弾性体の描画の基準は、条件でどける前の重心。
        Vector3D[] placed = [.. field?.Look().Select(s => s.Center) ?? []];
        // 水と気体を作る前に、初めから無い物をどける。
        Rule(0);
        Appear(0);
        var idle = motion is { NaturalTime: < double.PositiveInfinity and var natural } ? Math.Max(SimulationSession.IdleTimeStep, 0.01 * natural) : SimulationSession.IdleTimeStep;
        idle /= detail.TimeRefine;
        if (fluid is not null)
        {
            var trait = fluid.Node.Trait(TraitKeys.Dynamics)!;
            var material = FluidMaterial.Water with { Density = trait.Real("density"), Viscosity = trait.Real("viscosity"), SurfaceTension = trait.Real("surfaceTension") };
            // 条件で置き直す物と、出入りする動かない物は、水の固体の形を毎回調べ直す。
            var held = Enumerable.Range(0, rigid.Length).Where(k => ruled.Any(r => !r.Ghost && r.Held && r.Id == (rigid[k].Group ?? rigid[k].Node.Id))
                || rigid[k].Body.Fixed && lifetimes[k] != Lifetime.Always).ToHashSet();
            var wet = field as IElasticMatter;
            wet?.Wet();
            water = new(accelerator, material, [.. others.Prepend(fluid).Select(i => (i.Shape, i.Node.Trait(TraitKeys.Dynamics)!.Vector("velocity")))], gravity, motion as IRigidBodies, [.. rigid.Select(i => (i.Shape.Min, i.Shape.Max, i.Body.Fixed))], [.. movers.Select(m => m.Members)], detail.WaterCells, idle,
                fluid.Node.Trait(TraitKeys.Heat) is not { } warm ? null : new(warm.Real("conductivity"), warm.Real("capacity"), trait.Real("expansion"), _ => warm.Real("temperature"))
                {
                    Emissivity = warm.Real("emissivity"), Outside = new(warm.Real("surroundings"), warm.Real("transfer")),
                    Thickening = trait.Real("thickening") is > 0 and var tenfold ? (tenfold, warm.Real("temperature")) : null,
                    Curves = WaterCurvesOf(scene, fluid.Node, trait, warm),
                }, held: held, soft: wet, softBodies: [.. elastic.Where((_, k) => softPresent[k]).Select(i => i.Body)]);
            // 同じ「一体」の直方体の内側にある部品は、水に触れないので、厚さの制限も表面張力の注意も要らない。
            var buried = rigid.Where(i => i.Group is { } whole && rigid.Any(o => o != i && o.Group == whole && o.Body.Encloses(i.Body))).ToHashSet();
            foreach (var i in rigid.Concat(elastic))
                if (i.Shape.HalfThickness < water.CellSize * (i.Body.Fixed ? 0.75 : 1.5) && !buried.Contains(i))
                {
                    var thin = new LocalizedText($"{2 * i.Shape.HalfThickness:G2}", $"{2 * i.Shape.HalfThickness:G2}");
                    var least = $"{water.CellSize * (i.Body.Fixed ? 1.5 : 3):G2}";
                    water.Dispose();
                    throw Fail(i, $"（厚さ {thin.Ja} m）は、流体の格子に比べて薄すぎるため計算できません。厚さを {least} m より大きくするか、容器を小さくしてください", $"(thickness {thin.En} m) is too thin for the grid of the fluid. Make it thicker than {least} m or use a smaller container");
                }
            var moving = rigid.Concat(elastic).Where(i => !i.Body.Fixed && !buried.Contains(i)).ToArray();
            thinnest = moving.MinBy(i => i.Shape.HalfThickness);
            finest = moving.Prepend(fluid)
                .Select(i => (i.Node.Name, WaterLimit.OfTension(2 * i.Shape.HalfThickness, material.Density, gravity.Length, trait.Vector("velocity").Length)))
                .MaxBy(x => x.Item2);
        }
        var matter = rigid.Concat(elastic).ToArray();
        heated = [.. matter.Index().Where(r => r.Item.Node.Trait(TraitKeys.Heat) is not null).Select(r => r.Index)];
        if (heated.Length > 0)
            heat = new(accelerator, [.. heated.Select(k =>
            {
                var (node, trait) = (matter[k].Node, matter[k].Node.Trait(TraitKeys.Heat)!);
                return new HeatedBody(k, BodyShape.Of(node, Pose.Identity, meshes)!, scene.WorldPose(node.Id), new(matter[k].Body.Material.Density, trait.Real("conductivity"), trait.Real("capacity"), trait.Real("emissivity")) { Latent = trait.Real("latent"), Melting = trait.Real("melting"), Expansion = trait.Real("linearExpansion") },
                    trait.Real("temperature"), new(trait.Real("surroundings"), trait.Real("transfer")), matter[k].Body.Material) { Curves = HeatCurvesOf(scene, node, trait) };
            })], Bodies, detail.HeatCells, water, field, rigid.Length);
        // 熱の計算より前に決まった、今は無い物。
        for (var i = 0; heat is not null && i < rigid.Length + elastic.Length; i++)
            if (i < rigid.Length ? !Bodies.Present(i) : !softPresent[i - rigid.Length])
                heat.Show(i, false);
        sections = new(scene);
        var bodies = rigid.Concat(elastic).ToArray();
        var magnetic = bodies.Index().Where(r => SceneMagnets.Is(r.Item.Node)).ToArray();
        if (magnetic.Length > 0)
            magnets = new([.. magnetic.Select(r => SceneMagnets.Body(r.Index, r.Item.Node, scene.WorldPose(r.Item.Node.Id)))], remote!);
        var charged = bodies.Index().Where(r => r.Item.Body.Charge != 0).ToArray();
        if (charged.Length > 0)
        {
            charges = new([.. charged.Select(r => (r.Index, r.Item.Body.Charge))], remote!);
            volumes = [.. charged.Select(r => remote!.Look(r.Index).Mass / r.Item.Body.Material.Density)];
        }
        filled = [.. scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Gas) is not null)];
        var regions = filled.Select(n => Region(scene, n, meshes)).ToArray();
        if (filled.FirstOrDefault(n => Lifetime.Of(n) != Lifetime.Always) is { } passingGas)
            throw new WorldException(new(passingGas.Id, null, new($"「{passingGas.Name}」は気体の領域なので、現れる時刻や消える時刻を決められません。気体だけが突然現れたり消えたりすることは、現実に無いためです", $"\"{passingGas.Name}\" is a gas region and cannot appear or disappear; gas does not come from nowhere")));
        if (regions.Length > 0 && elastic.Length > 0 && field is not IElasticMatter)
            throw new WorldException(new(filled[0].Id, null, new($"「{filled[0].Name}」を計算できません。気体のあるシーンでは、MPM で解く弾性体はまだ動かせません", $"\"{filled[0].Name}\" cannot be computed; a gas cannot be combined yet with elastic bodies solved by MPM")));
        if (regions.Length > 0 && motion is IRigidBodies gasBodies)
        {
            gases = new(regions, [.. rigid.Select(i => i.Shape)], gasBodies);
            if (water is not null)
            {
                gases.Submerged = true;
                var (parts, width) = water.Wetness();
                gases.Flood(parts, width, start: true);
                var cell = water.CellSize;
                water.Air = at => gases.Gauge(at, cell);
                water.AirBase = () => gases.Base;
            }
            if (field is IElasticMatter soft)
            {
                // 表面に圧力を受けるので、どの弾性体も常に格子で解く。
                soft.Wet();
                flooding = water?.Filled();
                Squeeze(0);
                // 水の中では、水が自分の刻みの中で弾性体を何度も進める。表面が動くたびに力を求め直す。
                soft.Stepped = elapsed =>
                {
                    squeezed = (squeezed.Momentum + gases.Given.Force * elapsed, squeezed.Angular + gases.Given.Moment * elapsed);
                    Squeeze(elapsed);
                };
            }
        }
        BuildCords(scene, () => motion is null || rigid.Length == 0 ? null : new RigidObstacles(motion, [.. rigid.Select(i => i.Body)], cordSpacing, null, double.PositiveInfinity));
        grouped = [.. joints.Select(j => j.Node.Id).Where(id => scene.UnifiedRoot(id) is not null)];
        elasticPoses = [.. elastic.Select(i => scene.WorldPose(i.Node.Id))];
        // 太陽系のように遅い動きだけのシーンでは、長い刻みで進める。
        // 水の中の弾性体は、水が自分の刻みで進める。
        TimeStep = water is null ? field?.TimeStep ?? idle : idle;
        var states = field?.Look() ?? [];
        pressed = [.. states.Select((s, i) => RigidLimit.OfOwnPull(elastic[i].Body, s.Totals.Mass))];
        centers = placed;
        Rule(0);
        Appear(0);
        // ここまでは時刻0の状態を作る分なので、帳簿は空から始める。
        first = Now(field?.Look() ?? []);
        firstPotential = first.Sum(t => t.Potential) + FieldEnergy;
        (entered, driven, settled) = (default, default, field?.Driven ?? default);
    }

    /// <summary>物体どうしと、場が持つ位置エネルギー（一様な重力の分は、物体ごとの値に含む）。</summary>
    private double FieldEnergy => PullEnergy + (charges?.Energy ?? 0) + (magnets?.Energy ?? 0) + (gases?.Energy ?? 0);

    /// <summary>今ある物の保存量。順は、弾性体、剛体（か <see cref="ScreenBatch"/> の物）、流体。今は無い物は 0。</summary>
    private ConservedTotals[] Now(ElasticBodyState[] states) =>
    [
        .. states.Select((s, i) => softPresent[i] ? s.Totals : default),
        .. motion?.Totals() ?? [],
        .. water is null ? Array.Empty<ConservedTotals>() : [water.Absent ? default : water.Totals()],
        .. Enumerable.Range(0, cords?.Count ?? 0).Select(i => cords!.Totals(i)),
    ];

    /// <summary>剛体のほかの物理があるか。あれば、条件の判定だけを別に行い、それぞれの計算に伝える。</summary>
    private bool Combined(Scene scene) => fluid is not null || elastic.Length > 0 || scene.Nodes.Values.OfType<SceneObject>().Any(n => SceneMagnets.Is(n) || n.Trait(TraitKeys.Lifetime) is not null
        || n.Trait(TraitKeys.Gas) is not null || n.Trait(TraitKeys.Heat) is not null || n.Trait(TraitKeys.Dynamics) is { } d && d.Real("charge") != 0);

    /// <summary>きまりを読み、判定に使う物に分ける。own は剛体で、条件で動かす物を書き換えて返す。</summary>
    private (BodyRule[], Thing[], ContinuumBody[]) Direct(Scene scene, ContinuumBody[] own, List<Guid> keys)
    {
        foreach (var node in scene.Nodes.Values.OfType<SceneObject>().Where(SceneRules.Ruled))
            if (node.Trait(TraitKeys.Gas) is not null)
                throw new WorldException(new(node.Id, null, new($"「{node.Name}」は気体の領域なので、条件を付けられません", $"\"{node.Name}\" is a gas region and cannot be ruled")));
            else if (node.Id == fluid?.Node.Id && node.Trait(TraitKeys.Motion) is not null)
                throw new WorldException(new(node.Id, null, new($"「{node.Name}」は流体なので、「条件で動く」は使えません。「条件で現れる・消える」は使えます", $"\"{node.Name}\" is a fluid and cannot be moved by rules; it can appear or disappear")));
        List<ContinuumBody> bodies = [.. own, .. elastic.Select(i => i.Body)];
        List<Guid> all = [.. keys, .. elastic.Select(i => i.Node.Id)];
        var read = SceneRules.Read(scene, [.. rigid.Concat(elastic).Select(i => i.Node.Id)], all, bodies);
        var order = all.Distinct().ToList();
        Thing[] made = [.. order.Select(id => new Thing(id, [.. Enumerable.Range(0, rigid.Length).Where(i => keys[i] == id)],
            Array.FindIndex(elastic, i => i.Node.Id == id), fluid?.Node.Id == id))];
        int Of(int body) => body < 0 ? body : order.IndexOf(all[body]);
        RuleCondition To(RuleCondition c) => c with { Target = Of(c.Target) };
        BodyRule[] mapped = [.. read.Select(r => r with
        {
            Body = Of(r.Body), Ghost = false,
            Presence = r.Presence is { } p ? p with { Condition = To(p.Condition) } : null,
            Motion = r.Motion is { } m ? m with { Condition = To(m.Condition) } : null,
        })];
        ruled = [.. read.Select(r => (all[r.Body], Of(r.Body), r.Ghost, r.Hold))];
        return (mapped, made, [.. bodies.Take(own.Length)]);
    }

    /// <summary>物体どうしの引力の位置エネルギー。</summary>
    private double PullEnergy => (motion?.Attraction ?? 0) + (this.field?.Attraction.Energy ?? 0);

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose()
    {
        driver?.Dispose();
        field?.Dispose();
        water?.Dispose();
        heat?.Dispose();
        motion?.Dispose();
    }

    public void Adapt(Scene scene)
    {
        drives = [.. joints.Select((j, k) => (scene.Nodes.GetValueOrDefault(j.Node.Id) as SceneObject)?.Trait(TraitKeys.Joint) ?? drives[k])];
        DriveJoints();
    }

    public void Operate(Controls controls) => wanted = controls;

    public IReadOnlyList<GridUse> Grids
    {
        get
        {
            List<GridUse> grids = [];
            if (this.field is not null)
                grids.Add(new(new("弾性体", "Elastic bodies"), this.field.Cells, this.field.CellSize));
            if (water is not null)
                grids.Add(new(new("流体", "Fluid"), water.Cells, water.CellSize));
            if (heat is not null)
                grids.Add(new(new("熱", "Heat"), heat.Cells, heat.CellSize));
            return grids;
        }
    }

    /// <summary>剛体か「一体」グループの、動きの中心の位置と速度、時刻0からの回転、角速度。学習結果を流体の中で動かす時に使う。</summary>
    public (Vector3D Center, QuaternionD Turn, Vector3D Velocity, Vector3D Angular) Motion(Guid id)
    {
        var member = movers.First(m => m.Id == id).Members[0];
        var (pose, hold) = (Bodies.Placement(member), Bodies.Hold(member));
        var center = pose.Transform(hold.Center);
        return (center, pose.Rotation, Bodies.VelocityAt(member, center), Bodies.Speed(member).Angular);
    }

    /// <summary>
    /// 剛体か「一体」グループに、外から働かせ続ける力（重心にかかる、世界の向き）とトルクを決める。次に決め直すまで働き、水などほかの物理と一緒に解く。
    /// 剛体のソルバで解くシーン（流体など、ほかの物理があるか、関節が無いシーン）で使える。
    /// </summary>
    /// <exception cref="InvalidOperationException">この解き方では使えないか、動かない物を指している。</exception>
    public void Load(Guid id, Vector3D force, Vector3D torque)
    {
        if (!Loadable(id))
            throw new InvalidOperationException("力を加えられるのは、剛体のソルバで解く、動く物だけです");
        motion!.SetLoad(movers.First(m => m.Id == id).Members[0], force, torque);
    }

    /// <summary>物に <see cref="Load"/> で力を加えられるか。</summary>
    public bool Loadable(Guid id) => motion is not null && movers.FirstOrDefault(m => m.Id == id).Members is [var member, ..] && motion.Movable(member);

    /// <summary>関節の、今の状態。</summary>
    public JointState Joint(Guid id) => motion!.JointAt(Array.FindIndex(joints, j => j.Node.Id == id));

    /// <summary>関節のモーターを変える。画面からの操作が変わるまで有効。</summary>
    public void Drive(Guid joint, JointMotor? motor) => motion!.SetMotor(Array.FindIndex(joints, j => j.Node.Id == joint), motor, 0);

    /// <summary>関節に伝える操作を、画面からの操作へ、time の間に動ける分だけ近づける。</summary>
    internal static Controls Follow(Controls acting, Controls wanted, double time)
    {
        // 操作するグループが替わったら、前のグループに向けた量は引き継がない。
        if (acting.Target != wanted.Target)
            acting = default;
        var most = time / reaction;
        double Near(double from, double to) => from + Math.Clamp(to - from, -most, most);
        return new(Near(acting.Drive, wanted.Drive), Near(acting.Steer, wanted.Steer), Near(acting.Brake, wanted.Brake), wanted.Target);
    }

    /// <summary>剛体のほかの物理が、弾性体、磁石、電荷、気体、熱、水なら、たくさんの世界（学習）と同じ計算で動かす。扱えなければ null。</summary>
    /// <remarks>弾性体とは力積をやり取りし（<see cref="RigidObstacles"/>）、磁石、電荷、気体の力は <see cref="ScreenBatch.Remote"/> で受ける。</remarks>
    private ScreenBatch? Alone(Scene scene, ContinuumBody[] bodies, IReadOnlyList<double> sizes, int[] group, Vector3D gravity)
    {
        // 水の中の固体は力積をやり取りし、関節で伝わる分は Respond で求める。周りの媒質の力は、水の格子の外だけに働かせる。
        if (bodies.Length == 0 || scene.Nodes.Values.OfType<SceneObject>().Any(n =>
            Lifetime.Of(n) != Lifetime.Always))
            return null;
        try
        {
            SceneBatch.CheckPull(bodies, group);
            // 重力も関節も無いシーンは、最も速い動きから時間の進め方を決める。
            var natural = double.PositiveInfinity;
            if (joints.Length == 0 && gravity == default)
            {
                using var motions = new RigidSolver(bodies, sizes, group, gravity);
                natural = motions.NaturalTime;
            }
            // 電気の力は、弾性体と同じ所（ChargeWorld）で求めるので、カーネルには電荷を渡さない。
            var shared = new ScreenBatch(Array.ConvertAll(bodies, b => b with { Charge = 0 }), group, gravity, [.. joints.Select(j => j.Joint)], medium: surrounding, cellSizes: sizes, naturalTime: natural,
                gridded: (fluid?.Shape.Min ?? default, fluid?.Shape.Max ?? default),
                heated: scene.Nodes.Values.OfType<SceneObject>().Any(n => n.Trait(TraitKeys.Heat) is not null));
            // 形を格子で持つ物どうしの引力は CheckPull では分からないので、質量と位置でもう一度確かめる。
            if (!SceneBatch.Pulls(shared.Attractors()))
                return shared;
            shared.Dispose();
            return null;
        }
        catch (BatchException)
        {
            return null;
        }
    }

    /// <summary>条件で現れる・動く物があるシーンは、たくさんの世界と同じ計算で動かす。keys には、力学の無い物を足す。</summary>
    private ScreenBatch Scripted(Scene scene, ContinuumBody[] own, List<Guid> keys, Vector3D gravity)
    {
        var first = scene.Nodes.Values.OfType<SceneObject>().First(SceneRules.Ruled);
        WorldException Cannot(string ja, string en) => new(new(first.Id, null, new($"「{first.Name}」の条件の動きは、{ja}", $"\"{first.Name}\": {en}")));
        List<ContinuumBody> bodies = [.. own];
        var rules = SceneRules.Read(scene, [.. rigid.Select(i => i.Node.Id)], keys, bodies);
        ruled = [.. rules.Select(r => (keys[r.Body], r.Body, r.Ghost, r.Hold))];
        var order = keys.Distinct().ToList();
        try
        {
            return new(bodies, [.. keys.Select(k => order.IndexOf(k))], gravity, [.. joints.Select(j => j.Joint)], rules, surrounding);
        }
        catch (BatchException e)
        {
            throw Cannot(e.Message, e.Message);
        }
    }

    private void DriveJoints()
    {
        for (var k = 0; k < drives.Length; k++)
        {
            var mine = acting.For(owners[k]);
            motion!.SetMotor(k, SceneJoints.Motor(drives[k], mine), SceneJoints.Brake(drives[k], mine));
        }
    }

    public void Step()
    {
        if (Halt is not null)
            return;
        Rule(TimeStep);
        Appear(steps * TimeStep);
        if (acting != wanted)
        {
            acting = Follow(acting, wanted, TimeStep);
            DriveJoints();
        }
        if (gases is not null && field is IElasticMatter)
            flooding = water?.Filled();
        // 弾性体があれば、剛体も一緒に進む。
        // ひもは、剛体との力のやり取りを先に済ませる。ほかの物理が無ければ、ひもの刻みに合わせて剛体も進める。
        if (water is not null || field is not null)
            cords?.Advance(TimeStep, null);
        if (water is not null)
            water.Run(TimeStep);
        else if (field is not null)
            field.Step();
        else if (cords is not null)
            cords.Advance(TimeStep, motion is null ? null : motion.Run);
        else
            motion?.Run(TimeStep);
        if (gases is { Submerged: true })
        {
            var (parts, width) = water!.Wetness();
            gases.Flood(parts, width);
        }
        gases?.Flow(TimeStep);
        heat?.Run(TimeStep);
        steps++;
        if (field?.Crushed == true || field?.Failed == true && pressed.Max() > RigidLimit.Bound)
        {
            var (name, firm) = Softest();
            Halt = new($"「{name}」が、重さの割に柔らかすぎる状態でぶつかりました。この先の変形は計算できません。ヤング率を {firm:G2} Pa 以上にするか、「変形」を「剛体」にしてください",
                $"\"{name}\" collided while too soft for its mass, and its further deformation cannot be computed. Raise its Young's modulus to {firm:G2} Pa or more, or set its deformation to Rigid");
        }
        else if (motion is ScreenBatch { Failure: not BatchFailure.None } screen)
            Halt = screen.Failure.HasFlag(BatchFailure.TooManyContacts)
                ? new("同時に触れる点が多すぎて、計算を続けられません", "Too many simultaneous contact points; the computation cannot continue")
                : new("計算が不安定になり、続けられません", "The computation became unstable and cannot continue");
        else if (field?.Failed == true || water?.Failed == true || cords?.Failed == true)
            Halt = new("計算が不安定になり、続けられません。速さや硬さの違いが大きすぎる可能性があります", "The computation became unstable and cannot continue; speeds or stiffnesses may differ too much");
    }

    /// <summary>気体が弾性体に与えた、運動量と原点のまわりの角運動量。</summary>
    private (Vector3D Momentum, Vector3D Angular) squeezed;

    /// <summary>水のある升の中か。今のステップの初めの水の姿。</summary>
    private Func<Vector3D, bool>? flooding;

    /// <summary>気体の圧力を、弾性体の表面に加える。</summary>
    private void Squeeze(double elapsed)
    {
        IMatter matter = (IElasticMatter)field!;
        // 水に接する面の圧力は、水の圧力の計算が伝える。気体は、剛体にも水にも覆われていない面に加える。
        matter.Press(gases!, gases!.Press(matter.Read(), p => Enumerable.Range(0, rigid.Length).Any(i => Present(i) && Bodies.Distance(i, p) < 0), elapsed, flooding));
    }

    /// <summary>条件の判定に今の状態を知らせ、決まった出入りと動きを、それぞれの計算に伝える。time だけ進む前に呼ぶ。</summary>
    private void Rule(double time)
    {
        if (driver is null)
            return;
        foreach (var (k, t) in things.Index())
            if (t.Rigid.Length > 0)
            {
                var member = t.Rigid[0];
                var pose = solids!.Placement(member);
                driver.Observe(k, pose, solids.VelocityAt(member, pose.Transform(t.Center)));
            }
            else if (t.Soft >= 0)
            {
                var (center, turn) = field!.Place(t.Soft);
                driver.Observe(k, new(center - turn.Rotate(t.Center), turn), field.Velocity(t.Soft));
            }
        var were = things.Index().Select(t => driver.Present(t.Index)).ToArray();
        driver.Step(time);
        // 消える物は置き直す前に、現れる物は置き直した後に帳簿につける。
        foreach (var (k, t) in things.Index())
            if (!driver.Present(k))
                Hide(t, true);
        Appear(steps * TimeStep);
        foreach (var (k, t) in things.Index())
        {
            var (present, pinned, placed, velocity) = (driver.Present(k), driver.Pinned(k), driver.Placement(k), driver.Velocity(k));
            if (pinned)
            {
                foreach (var member in t.Rigid)
                    Set(member, placed, velocity);
                if (t.Soft >= 0 && present && were[k])
                    field!.Steer(t.Soft, placed.Transform(t.Center), velocity);
                else if (t.Soft >= 0)
                    field!.Put(t.Soft, placed.Transform(t.Center), present ? velocity : Vector3D.Zero);
            }
            if (present)
                Hide(t, false);
        }
        Appear(steps * TimeStep);
    }

    /// <summary>きまりが決めた、物の有無を覚える。実際に出し入れするのは <see cref="Appear"/>。</summary>
    private void Hide(Thing t, bool hide)
    {
        foreach (var member in t.Rigid)
            hidden[member] = hide;
        if (t.Soft >= 0)
            hiddenSoft[t.Soft] = hide;
        if (t.Fluid)
            hiddenFluid = hide;
    }

    /// <summary>剛体を条件の位置へ置き直し、ある物なら、前後の差を帳簿につける。</summary>
    private void Set(int body, Pose placement, Vector3D velocity)
    {
        if (first is null || !Present(body))
        {
            solids!.Set(body, placement, velocity);
            return;
        }
        var before = Sum(solids!.Totals());
        solids.Set(body, placement, velocity);
        driven += Sum(solids.Totals()) - before;
    }

    private static ConservedTotals Sum(ConservedTotals[] all) => all.Aggregate(default(ConservedTotals), (sum, t) => sum + t);

    /// <summary>物 id が現れた（now）か消えた（was）分を、帳簿につける。置き直し続ける物の分は、条件が加えた分に含める。</summary>
    private void Book(Guid id, ConservedTotals now, ConservedTotals was)
    {
        if (ruled.Any(r => r.Id == id && r.Held))
            driven += now - was;
        else
            entered += now - was;
    }

    /// <summary>押されても動きが変わらないように、計算の上で重くした剛体か。表示する量は、元の重さで数える。</summary>
    private bool Weighted(int body) => ruled.Any(r => !r.Ghost && r.Held && r.Id == (rigid[body].Group ?? rigid[body].Node.Id));

    /// <summary>力学の特性を持つひもを集める。touched は、触れたり端を留めたりする剛体を作る。形の距離の格子を作るので、ひもが無ければ呼ばない。</summary>
    private void BuildCords(Scene scene, Func<RigidObstacles?> touched)
    {
        var made = new List<Cord>();
        var nodes = new List<(SceneObject, Vector3D)>();
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            if (node.Trait(TraitKeys.Shape) is not { } shape || shape.Text("kind") != "cord" || node.Trait(TraitKeys.Dynamics) is not { } dynamics)
                continue;
            if (dynamics.Text("model") == "fluid" || node.Trait(TraitKeys.Lifetime) is not null || SceneRules.Ruled(node))
                throw new WorldException(new(node.Id, null, new($"「{node.Name}」はひもなので、流体、「時間」、条件の指定は使えません", $"\"{node.Name}\" is a cord; fluid, lifetime and rules are not supported")));
            var radius = shape.Real("radius") * node.Scale.Y;
            var line = CordGeometry.Line(shape.Real("length") * node.Scale.X, radius, scene.WorldPose(node.Id));
            made.Add(new(line, radius, dynamics.Real("density"), dynamics.Real("young"), dynamics.Vector("velocity"), dynamics.Real("friction")));
            nodes.Add((node, line.Aggregate(Vector3D.Zero, (a, b) => a + b) * (1.0 / line.Length)));
        }
        if (made.Count == 0)
            return;
        var obstacles = touched();
        var air = surrounding.Kind switch
        {
            MediumKind.Vacuum => 0,
            MediumKind.Air => Aerodynamics<double, Fp64>.At(AirShape.Data(surrounding), 0).Density,
            _ => surrounding.Density,
        };
        cords = new(made, gravity, air, surrounding.Flow, obstacles, [.. rigid.Select(i => i.Body.Fixed)], obstacles is null ? null : [.. motion!.Totals().Select(t => t.Mass)]);
        cordNodes = [.. nodes];
    }

    /// <summary>条件が置き直し続ける物か。動きが外から決まるので、ずれの基準の大きさには数えない。index は <see cref="Now"/> の順の番号。</summary>
    private bool Prescribed(int index)
    {
        if (ruled.Length == 0 || index >= elastic.Length + rigid.Length + (fluid is null ? 0 : 1) && cords is not null)
            return false;
        if (index >= elastic.Length + rigid.Length && fluid is null)
            return true;
        var id = index < elastic.Length ? elastic[index].Node.Id : index - elastic.Length < rigid.Length ? rigid[index - elastic.Length].Group ?? rigid[index - elastic.Length].Node.Id : fluid!.Node.Id;
        return ruled.Any(r => r.Id == id && r.Held);
    }

    /// <summary>
    /// time の時に無い物を除き、現れた物を加える。「時間」の特性と条件のどちらで出入りしても、剛体、弾性体、流体、熱、電気と磁気の
    /// すべての計算に、同じようにここで伝える。出入りした分は、帳簿につける。
    /// </summary>
    private void Appear(double time)
    {
        var changed = false;
        // 剛体のほかの物理が無い、きまりのあるシーンでは、出入りは ScreenBatch の中で決まる。
        for (var i = 0; solids is not null && i < lifetimes.Length; i++)
        {
            var present = lifetimes[i].Contains(time) && !hidden[i];
            if (present == Present(i))
                continue;
            var (before, energy) = (Sum(solids.Totals()), Stored);
            solids.SetPresent(i, present);
            heat?.Show(i, present);
            magnets?.Refresh();
            changed = true;
            if (first is null)
                continue;
            var after = Sum(solids.Totals());
            after = after with { Potential = after.Potential + Stored - energy };
            Book(rigid[i].Group ?? rigid[i].Node.Id, after, before);
        }
        for (var i = 0; field is not null && i < elastic.Length; i++)
        {
            var present = softLives[i].Contains(time) && !hiddenSoft[i];
            if (present == softPresent[i])
                continue;
            var (totals, energy) = (field.Look()[i].Totals, Stored);
            softPresent[i] = present;
            field.SetPresent(i, present);
            remote!.SetPresent(i, present);
            heat?.Show(rigid.Length + i, present);
            magnets?.Refresh();
            changed = true;
            if (first is null)
                continue;
            var change = new ConservedTotals { Potential = Stored - energy };
            Book(elastic[i].Node.Id, present ? totals + change : change, present ? default : totals);
        }
        // 水は剛体と弾性体の後に作るので、今の状態と比べて切り替える。
        if (water is not null && water.Absent == (fluidLife.Contains(time) && !hiddenFluid))
        {
            var (now, present) = (water.Totals(), water.Absent);
            Book(fluid!.Node.Id, present ? now : default, present ? default : now);
            water.Absent = !present;
            changed = true;
        }
        // 表示する状態を、読み直す。
        if (changed)
            seen = null;
    }

    /// <summary>2つの液体の性質が同じで、混ざっても1つの液体として扱えるか。速度と温度の初めの値のほかを比べる。</summary>
    private static bool Alike(SceneObject a, SceneObject b)
    {
        var (first, second) = (a.Trait(TraitKeys.Dynamics)!, b.Trait(TraitKeys.Dynamics)!);
        bool Same(Trait x, Trait y, params string[] keys) => keys.All(k => x.Real(k) == y.Real(k));
        return Same(first, second, "density", "viscosity", "surfaceTension", "expansion", "thickening")
            && (a.Trait(TraitKeys.Heat), b.Trait(TraitKeys.Heat)) switch
            {
                (null, null) => true,
                ({ } x, { } y) => Same(x, y, "conductivity", "capacity", "temperature", "emissivity", "surroundings", "transfer"),
                _ => false,
            };
    }

    /// <summary>出入りで変わる、場が持つ位置エネルギー。弾性体どうしと、弾性体と剛体の引力は、調べ直すまで前の値を持つ。</summary>
    private double Stored => (motion?.Attraction ?? 0) + (charges?.Energy ?? 0) + (magnets?.Energy ?? 0);

    /// <summary>剛体が、今の計算に加わっているか。</summary>
    private bool Present(int body) => motion!.Present(body);
    /// <summary>剛体を動かす計算。<see cref="RigidSolver"/> か <see cref="ScreenBatch"/>。</summary>
    private IRigidBodies Bodies => (IRigidBodies)motion!;

    private static void CheckLifetimes(Scene scene, Item[] items)
    {
        foreach (var group in items.Where(i => i.Group is not null).GroupBy(i => i.Group))
            if (group.Select(i => Lifetime.Of(i.Node)).Distinct().Count() > 1)
                throw Fail(group.First(), "を計算できません。「一体」グループの中の物は、現れる時刻と消える時刻を同じにしてください", "cannot be computed; bodies in a unified group must appear and disappear at the same times");
    }

    /// <summary>
    /// 関節でつなぐ物が後から現れる時は、相手も同じ時刻に現れるか、動かない物でなければならない。
    /// そうでなければ、現れた時には相手が動いていて、つなぎ目が合わず、直すと現実に無い力が働く。
    /// </summary>
    private void CheckJointTimes(Scene scene)
    {
        foreach (var (node, joint, _) in joints)
        {
            if (joint.First == RigidJoint.Space || joint.Second == RigidJoint.Space)
                continue;
            var (a, b) = (rigid[joint.First], rigid[joint.Second]);
            var (first, second) = (Lifetime.Of(a.Node).Appears, Lifetime.Of(b.Node).Appears);
            if (first == second)
                continue;
            var (late, other) = first > second ? (a, b) : (b, a);
            if (!other.Body.Fixed)
                throw Fail(late, $"は、関節「{node.Name}」でつないだ相手の「{other.Node.Name}」より後に現れます。現れる時には相手が動いていて、つなぎ目が合いません。現れる時刻を同じにするか、相手を固定してください",
                    $"appears after \"{other.Node.Name}\", which it is joined to; the joint would not meet. Give both the same appearing time, or fix the other one");
        }
    }

    public IReadOnlyList<string> Examine() => water?.Examine() ?? [];

    public WorldView Look()
    {
        // 計算が壊れた後は、最後に読んだ、壊れる前の状態を返す。速すぎて止めた時は壊れていないので、止まった時の状態を読む。
        if (seen is { } s && (s.Step == steps || field is { Failed: true, Rushed: false }))
            return s.View;
        var poses = ImmutableDictionary.CreateBuilder<Guid, Pose>();
        var bodies = ImmutableDictionary.CreateBuilder<Guid, BodyReport>();
        var states = field?.Look() ?? [];
        var circuits = magnets?.States.ToDictionary(c => c.Index, c => (c.Current, c.Voltage)) ?? [];
        var absent = things.Index().Where(t => !driver!.Present(t.Index)).Select(t => t.Item.Id)
            .Concat(elastic.Index().Where(e => !softPresent[e.Index]).Select(e => e.Item.Node.Id)).ToHashSet();
        for (var i = 0; i < elastic.Length; i++)
        {
            var (state, t) = (states[i], states[i].Totals);
            var from = elasticPoses[i];
            var h = Array.IndexOf(heated, rigid.Length + i);
            // 重心の動きだけを足し、格子で表した時の重心のずれを位置に出さない。
            poses[elastic[i].Node.Id] = new(state.Center + state.Turn.Rotate(from.Position - centers[i]), (state.Turn * from.Rotation).Normalized());
            if (absent.Contains(elastic[i].Node.Id))
                continue;
            bodies[elastic[i].Node.Id] = new(t.Momentum * (1 / t.Mass), state.AngularVelocity, t.Mass, t.KineticEnergy, t.ElasticEnergy) { Temperature = h >= 0 ? heat!.States[h] : null, Melted = h >= 0 ? heat!.Melted[h] : null, Strain = h >= 0 ? heat!.Strains[h] : null, Circuit = circuits.TryGetValue(rigid.Length + i, out var c) ? c : null, Center = state.Center };
        }
        var liquid = water?.Totals() ?? default;
        var surfaces = Enumerable.Range(0, elastic.Length).Where(i => states[i].Surface is not null && !absent.Contains(elastic[i].Node.Id)).ToImmutableDictionary(i => elastic[i].Node.Id, i => states[i].Surface!);
        if (fluid is not null && !water!.Absent)
        {
            if (water.Surface() is { } top)
                surfaces = surfaces.Add(fluid.Node.Id, top);
            bodies[fluid.Node.Id] = new(liquid.Momentum * (1 / liquid.Mass), Vector3D.Zero, liquid.Mass, liquid.KineticEnergy, 0) { Temperature = water.Heat is null ? null : water.Temperature };
        }
        var parts = motion?.Totals() ?? [];
        for (var i = 0; i < rigid.Length; i++)
        {
            // 今は無い物体の状態は出さない。
            if (solids is not null && !Present(i) || motion is ScreenBatch hiding && !hiding.Present(i))
                continue;
            var (velocity, angular) = motion!.Speed(i);
            var h = Array.IndexOf(heated, i);
            // 押されても動きが変わらないように重くした物は、元の重さで示す。
            var scale = Weighted(i) ? 1 / SceneRules.Heavy : 1;
            bodies[rigid[i].Node.Id] = new(velocity, angular, parts[i].Mass * scale, parts[i].KineticEnergy * scale, 0) { Ground = motion is ScreenBatch counted ? counted.Tally(i) : solids?.Tally(i), Temperature = h >= 0 ? heat!.States[h] : null, Melted = h >= 0 ? heat!.Melted[h] : null, Strain = h >= 0 ? heat!.Strains[h] : null, Circuit = circuits.TryGetValue(i, out var c) ? c : null, Center = motion.MassCenter(i) };
        }
        for (var i = 0; i < (cords?.Count ?? 0); i++)
        {
            var (node, center) = cordNodes[i];
            var totals = cords!.Totals(i);
            var points = cords.Nodes(i);
            var from = initial.WorldPose(node.Id);
            var middle = points.Aggregate(Vector3D.Zero, (a, b) => a + b) * (1.0 / points.Count);
            poses[node.Id] = new(from.Position + (middle - center), from.Rotation);
            surfaces = surfaces.SetItem(node.Id, CordGeometry.Tube(points, cords.Radius(i)));
            bodies[node.Id] = new(totals.Momentum * (1 / totals.Mass), Vector3D.Zero, totals.Mass, totals.KineticEnergy, totals.ElasticEnergy) { Center = middle };
        }
        for (var g = 0; g < (gases?.Count ?? 0); g++)
            bodies[filled[g].Id] = new(Vector3D.Zero, Vector3D.Zero, 0, 0, 0) { Temperature = (gases!.Temperature(g), gases.Temperature(g)), Gas = (gases.Pressure(g), gases.Volumes[g]) };
        foreach (var (id, from, members) in movers)
        {
            poses[id] = motion!.Placement(members[0]) * from;
            if (bodies.ContainsKey(id))
                continue;
            if (solids is not null && !Present(members[0]))
                continue;
            if (ruled.Any(r => r.Id == id))
                continue;
            var sum = members.Select(m => parts[m]).Aggregate((a, b) => a + b);
            bodies[id] = new(sum.Momentum * (1 / sum.Mass), motion.Speed(members[0]).Angular, sum.Mass, sum.KineticEnergy, 0);
        }
        foreach (var (id, index, ghost, _) in ruled)
            if (ghost)
                poses[id] = (driver?.Placement(index) ?? motion!.Placement(index)) * initial.WorldPose(id);
        for (var k = 0; k < joints.Length; k++)
        {
            var (node, joint, start) = joints[k];
            var state = motion!.JointAt(k);
            bodies[node.Id] = new(Vector3D.Zero, Vector3D.Zero, 0, 0, 0) { Joint = new(state.Value, state.Force, state.Torque) { Effort = state.Effort, Speed = state.Speed } };
            // 「一体」グループの中に置いた関節は、グループと一緒に動く。
            if (!grouped.Contains(node.Id))
                poses[node.Id] = joint.First == RigidJoint.Space ? start : motion.Placement(joint.First) * start;
        }
        var gone = absent.Concat(Enumerable.Range(0, rigid.Length).Where(i => !bodies.ContainsKey(rigid[i].Node.Id)).Select(i => rigid[i].Node.Id));
        if (fluid is not null && water!.Absent)
            gone = gone.Append(fluid.Node.Id);
        // ほかの流体の水は、最初の流体の表面に含まれるので、元の形は描かない。水がすべて出た後の最初の流体も同じ。
        gone = gone.Concat(others.Select(i => i.Node.Id));
        var unshaped = others.Select(i => i.Node.Id);
        if (fluid is not null && !water!.Absent && !surfaces.ContainsKey(fluid.Node.Id))
            unshaped = unshaped.Append(fluid.Node.Id);
        // 「一体」グループは、まとめた行を持つ。
        gone = gone.Concat(movers.Where(m => !bodies.ContainsKey(m.Id) && solids is not null && !Present(m.Members[0])).Select(m => m.Id));
        var total = Report(Now(states));
        var view = new WorldView(poses.ToImmutable(), bodies.ToImmutable(), total with { Temperature = Warmth()?.Mean, HighestTemperature = Warmth()?.Highest })
        {
            Absent = [.. gone.Distinct()],
            Unshaped = [.. unshaped],
            Surfaces = surfaces.AddRange(sections.Look((at, electric) => electric ? charges?.Field(at, volumes) : magnets?.Field(at) ?? new Vector3D[at.Length])),
            Heat = Map(),
            Approximations = [.. Approximations(bodies.Values.Select(b => b.Velocity.Length).DefaultIfEmpty(0).Max()), .. ContactLoss(total.EnergyError)],
        };
        seen = (steps, view);
        return view;
    }

    /// <summary>温度を計算する、剛体と弾性体を通した番号の物体。</summary>
    private SceneObject Warmed(int index) => (index < rigid.Length ? rigid[index] : elastic[index - rigid.Length]).Node;

    /// <summary>温度を計算する物すべての、熱容量で重みを付けた平均と、最高の温度 [K]。</summary>
    private (double Mean, double Highest)? Warmth()
    {
        var liquid = water?.Heat is { } w ? (Capacity: water.Warmth.Sum(c => c.Mass) * w.Capacity, water.Temperature.Mean, water.Temperature.Highest) : default;
        var solid = heat is null ? default : (heat.Capacity, Mean: heat.MeanTemperature, Highest: heat.States.Max(t => t.Highest));
        return liquid.Capacity + solid.Capacity is > 0 and var all ? ((liquid.Capacity * liquid.Mean + solid.Capacity * solid.Mean) / all, Math.Max(liquid.Highest, solid.Highest)) : null;
    }

    private HeatMap? Map()
    {
        var bodies = heat is null ? ImmutableDictionary<Guid, TemperatureGrid>.Empty : heated.Index().ToImmutableDictionary(h => Warmed(h.Item).Id, h => heat.Maps[h.Index]);
        if (water is { Heat: not null, Absent: false })
            bodies = bodies.Add(fluid!.Node.Id, water.Map());
        return bodies.IsEmpty ? null : new(Math.Min(heat?.Low ?? double.PositiveInfinity, water?.Range.Low ?? double.PositiveInfinity), Math.Max(heat?.High ?? double.NegativeInfinity, water?.Range.High ?? double.NegativeInfinity), bodies);
    }

    /// <summary>付加質量を省いた大きさ。最も軽い（密度の小さい）動く物で決まる。</summary>
    private double AddedMass()
    {
        var around = surrounding.Kind == MediumKind.Air ? Aerodynamics<double, Fp64>.At(AirShape.Data(surrounding), 0).Density : surrounding.Density;
        return 0.5 * around / rigid.Where(i => !i.Body.Fixed).Select(i => i.Body.Material.Density).DefaultIfEmpty(double.PositiveInfinity).Min();
    }

    /// <summary>媒質の中を回りながら進む球の、表面の速さ ÷ 進む速さ の最大。回る球が無ければ null。</summary>
    private double? SpinRatio()
    {
        if (motion is null)
            return null;
        double? most = null;
        foreach (var (i, item) in rigid.Index())
        {
            if (item.Body.Fixed || item.Body.Exact is not var (solid, _) || solid.Form.Kind != SolidKind.Sphere)
                continue;
            var (velocity, angular) = motion.Speed(i);
            var relative = velocity - surrounding.Flow;
            // ほぼ止まっている物と、回っていない物は数えない。
            if (relative.Length < 1 || angular.Length * solid.Form.Size.X < 0.01 * relative.Length)
                continue;
            most = Math.Max(most ?? 0, solid.Form.Size.X * Vector3D.Cross(angular, relative).Length / (relative.Length * relative.Length));
        }
        return most;
    }

    /// <summary>網目の弾性体の接触で生じる、エネルギーの誤差。水や気体の無いシーンでは、シーン全体の誤差がほぼこれになる。</summary>
    private IEnumerable<Approximation> ContactLoss(double error)
    {
        if (field is not FemField || water is not null || gases is not null)
            yield break;
        yield return new(new("網目の弾性体の接触", "Contact of meshed elastic bodies"), new("節点ごとに触れる（要素の幅の精度）", "Contact node by node (accurate to the element width)"),
            new("エネルギーの誤差（今の値）", "Current energy error"), Math.Abs(error), 0.02)
        {
            Advice = new("跳ね返るたびにエネルギーが数 % ずれ、跳ねる高さが少し変わります。計算の細かさを上げると小さくなります（2倍でおよそ半分）",
                "Each bounce shifts the energy by a few percent and so the rebound height. A finer detail level reduces it (about half at twice the resolution)"),
        };
    }

    private IEnumerable<Approximation> Approximations(double fastest)
    {
        const double light = 299_792_458;
        if (ruled.Length > 0)
            yield return new(new("条件で出入りし、動く物", "Bodies ruled by conditions"), new("条件が決めた位置と速度にそのまま置く（力は無限に強い）。弾性体は、全体を同じだけ加速して向かわせる。向きは、弾性体では変えない", "Placed where the rule says (unlimited force); elastic bodies are accelerated uniformly towards it and keep their orientation"),
                new("保存則は、出入りした分と条件が加えた分を差し引いて確かめる", "Conservation is checked after subtracting what entered, left, and was applied by the rules"));
        if (field is not null)
            yield return new(new($"弾性体（{elastic.Length}個）", $"Elastic bodies ({elastic.Length})"), field.Method,
                new("最も速い物体の速さ ÷ 光速", "Fastest body ÷ speed of light"), fastest / light, 0.01);
        if (rigid.Length > 0)
            yield return new(new($"剛体（{rigid.Length}個）", $"Rigid bodies ({rigid.Length})"), new("剛体極限（硬さ → ∞）", "Rigid limit (stiffness → ∞)"),
                new("最も速い物体の速さ ÷ 光速", "Fastest body ÷ speed of light"), fastest / light, 0.01);
        if (rigid.Length + elastic.Length > 1)
            yield return new(new("触れ合う物の摩擦と反発", "Friction and restitution between bodies"), new("材質の組に値があればその値、無ければ2つの物の摩擦係数の相乗平均（掛けて平方根）。静止している点には静止摩擦係数を使う", "Friction uses the value of the material pair, or the geometric mean of the two bodies; resting points use static friction"),
                new("本来は面の状態や滑る速さでも変わる。弾性体の計算は静止摩擦を使わず、滑る時の値を使う", "Real values also depend on the surfaces and speed. Elastic solvers use sliding friction only"));
        var bending = rigid.Index().Where(r => !r.Item.Body.Fixed).Select(r => (r.Item, Ratio: Math.Max(r.Item.Deformation, RigidLimit.OfImpact(r.Item.Body, motion!.StrongestImpact(r.Index))))).ToArray();
        if (bending.Length > 0)
        {
            var (worst, ratio) = bending.MaxBy(r => r.Ratio);
            yield return new(new("剛体の、省いた変形", "Neglected deformation of rigid bodies"), new("変形しない（硬さ → ∞）", "No deformation (stiffness → ∞)"),
                new($"ヤング率、重さ、ぶつかった速さから見積もった変形 ÷ 大きさ（重さの分は、両端で支えた時のたわみ。宙を飛ぶ物には大きめ）。最大は「{worst.Node.Name}」", $"Deformation ÷ size estimated from Young's modulus, weight and impact speed (the weight part assumes support at both ends, which overstates it for a body in flight); largest for \"{worst.Node.Name}\""), ratio, RigidLimit.Bound)
            {
                Advice = new($"「{worst.Node.Name}」は剛体とみなすには柔らかすぎます。「変形」を「弾性体」にするか、ヤング率を見直してください", $"\"{worst.Node.Name}\" is too soft to be treated as rigid. Set its deformation to Elastic, or its Young's modulus to that of the real material"),
            };
        }
        // 見積もった変形 × ヤング率が降伏応力を超える剛体は、実際にはへこむか曲がる。
        var denting = bending.Where(r => r.Item.Body.Material.Plasticity is not null)
            .Select(r => (r.Item, Ratio: r.Ratio * r.Item.Body.Material.Young / r.Item.Body.Material.Plasticity!.Yield)).Where(r => r.Ratio > 1).ToArray();
        if (denting.Length > 0)
        {
            var (worst, ratio) = denting.MaxBy(r => r.Ratio);
            yield return new(new("剛体の、省いた塑性変形", "Neglected yielding of rigid bodies"), new("へこまない、曲がらない（硬さ → ∞）", "No dents or bends (stiffness → ∞)"),
                new($"見積もった応力 ÷ 降伏応力。最大は「{worst.Node.Name}」", $"Estimated stress ÷ yield strength; largest for \"{worst.Node.Name}\""), ratio, 1)
            {
                Advice = new($"「{worst.Node.Name}」は、ぶつかるとへこむか曲がる見込みですが、剛体では出ません。「変形」を「弾性体」にしてください（計算は遅くなります）", $"\"{worst.Node.Name}\" is expected to dent or bend, which a rigid body cannot. Set its deformation to Elastic (slower)"),
            };
        }
        if (cords is not null)
            yield return new(new($"ひも（{cords.Count}本）", $"Cords ({cords.Count})"), new("伸びと曲げだけを持つ節点の並び", "A chain of nodes with stretching and bending only"),
                new("区間の長さ ÷ ひもの長さ（最大）。ねじりと、ひもどうし・弾性体・流体との接触は無い", "Segment length ÷ cord length (largest). No twisting, and no contact between cords or with elastic bodies and fluids"),
                Enumerable.Range(0, cords.Count).Max(i => 1.0 / (cords.Nodes(i).Count - 1)), 0.1);
        if (elastic.FirstOrDefault(i => i.Body.Material.Plasticity is not null) is { } yielding)
            yield return new(new("降伏して戻らない変形", "Permanent (plastic) deformation"), new("ミーゼスの降伏条件と等方硬化。速さや温度で降伏応力は変わらない", "Von Mises yield with isotropic hardening; the yield strength does not depend on rate or temperature"),
                new($"降伏応力 ÷ ヤング率（「{yielding.Node.Name}」）。塑性の流れの向きの近似の相対誤差は、この程度。失う弾性エネルギーは全部熱にする（実際は約1割が材料の中の欠陥に残る）", $"Yield strength ÷ Young's modulus (\"{yielding.Node.Name}\"), the order of the relative error of the flow direction. All lost elastic energy becomes heat (in reality about a tenth stays in defects)"),
                yielding.Body.Material.Plasticity!.Yield / yielding.Body.Material.Young, 0.05);
        var cracking = bending.Where(r => r.Item.Body.Material.Fracture is not null)
            .Select(r => (r.Item, Ratio: r.Ratio * r.Item.Body.Material.Young / r.Item.Body.Material.Fracture!.Strength)).Where(r => r.Ratio > 1).ToArray();
        if (cracking.Length > 0)
        {
            var (worst, ratio) = cracking.MaxBy(r => r.Ratio);
            yield return new(new("剛体の、省いた破壊", "Neglected breaking of rigid bodies"), new("割れない（硬さ → ∞）", "No breaking (stiffness → ∞)"),
                new($"見積もった応力 ÷ 引張強さ。最大は「{worst.Node.Name}」", $"Estimated stress ÷ tensile strength; largest for \"{worst.Node.Name}\""), ratio, 1)
            {
                Advice = new($"「{worst.Node.Name}」は、ぶつかると割れる見込みですが、剛体では割れません。「変形」を「弾性体」にしてください（計算は遅くなります）", $"\"{worst.Node.Name}\" is expected to break, which a rigid body cannot. Set its deformation to Elastic (slower)"),
            };
        }
        if (field is not null && elastic.Where(i => i.Body.Material.Fracture is not null).ToArray() is { Length: > 0 } brittle)
        {
            // 格子が粗いと強さを下げて割れ方を表すので、下げた割合が最も大きい物を示す。
            var (weakened, lost) = brittle.Select(i => (i.Node.Name, Lost: 1 - GprSolver<float, Fp32>.Strength(i.Body.Material, i.Body.Material.Fracture!, GprSolver<float, Fp32>.CrackWidth * field.CellSize) / i.Body.Material.Fracture!.Strength)).MaxBy(x => x.Lost);
            yield return new(new("ひびと割れ方", "Cracks and breaking"), new($"ひびは格子{GprSolver<float, Fp32>.CrackWidth}個分の幅の帯とし、割るのに要るエネルギーを保つ。割れた面は格子の細かさで描き、同じ物体のかけらどうしは、触れるとくっついて動く", $"A crack is a band {GprSolver<float, Fp32>.CrackWidth} cells wide that keeps the fracture energy. Broken surfaces are drawn at grid resolution, and pieces of one body move together where they touch"),
                new($"格子が粗いために下げた引張強さの割合（「{weakened}」）", $"Fraction by which the tensile strength is lowered because the grid is coarse (\"{weakened}\")"), lost, 0.05)
            {
                Advice = lost > 0.05 ? new($"「{weakened}」は、実物より弱い力で割れます。細かさを上げるか、物体を小さくしてください", $"\"{weakened}\" breaks at a lower load than the real material. Use a finer grid or a smaller body") : null,
            };
        }
        var chosen = elastic.Concat(rigid).Where(i => i.Model == "auto").ToArray();
        if (chosen.Length > 0)
        {
            var soft = chosen.Count(i => elastic.Contains(i));
            yield return new(new($"変形を「自動」とした物体（{chosen.Length}個）", $"Bodies with automatic deformation ({chosen.Length})"), new($"弾性体 {soft}個、剛体 {chosen.Length - soft}個", $"{soft} elastic, {chosen.Length - soft} rigid"),
                new($"見込まれる変形 ÷ 大きさ が {RigidLimit.Bound} 以上なら弾性体。「一体」グループの中と、支点や関節で留めた物体は剛体", $"Elastic if the expected deformation ÷ size is {RigidLimit.Bound} or more; rigid inside unified groups, on pivots and at joints"));
        }
        if ((water?.Unfinished ?? 0) + (heat?.Unfinished ?? 0) is > 0 and var unfinished)
            yield return new(new("解き切れなかった計算", "Unfinished solves"), new("連立方程式を、反復の上限で打ち切った", "Linear solves stopped at the iteration limit"),
                new("打ち切った回数（水の圧力と粘性、温度、熱による変形）", "Number of solves cut off (water pressure and viscosity, temperature, thermal deformation)"), unfinished, 1)
            {
                Advice = new("結果に解き残しの誤差があります。格子の細かさ、物の大きさや材質の極端な差を見直してください", "The result contains unsolved error. Check the detail level and extreme differences in size or material"),
            };
        if (water is not null && churned > 0)
            yield return new(new("水で失われたエネルギー", "Energy lost in the water"),
                new($"全エネルギーの収支から消えた {churned:G3} J を、熱になったとみなした", $"{churned:G3} J missing from the energy budget is counted as heat"),
                new("水がぶつかる瞬間の損失は実際のもので、平らな衝突では理論と 2% 以内で合う。飛び散って何度もぶつかる間は、格子の数値の損失が加わる（水の塊の幅が8格子で、運動エネルギーの1割ほど。細かくすると減る）", "The loss at the moment water hits is real and matches impact theory within 2% for a flat impact. While splashes keep hitting, the grid adds numerical loss (about a tenth of the kinetic energy when the water is 8 cells wide; less on finer grids)"));
        if (motion?.Unfinished is { } short_ && (short_.Unsettled > 0 || short_.Cut > 0))
        {
            // 重力が1刻みで変える速さに比べた大きさ。解けたとみなす大きさを超える解き残しは、誤りとして知らせる。
            var step = Math.Max(gravity.Length * TimeStep, double.Epsilon);
            yield return new(new("解き切れなかった接触", "Contacts left unsolved"),
                new($"解き切れないまま進んだ回数 {short_.Unsettled}、上限で打ち切った衝突 {short_.Cut}", $"{short_.Unsettled} solves left unfinished, {short_.Cut} impacts cut at the limit"),
                new($"残った速さの誤りの最大 {short_.Worst:G2} m/s ÷ 重力が1刻みで変える速さ", $"Largest remaining velocity error {short_.Worst:G2} m/s ÷ the change gravity makes in one step"),
                short_.Cut > 0 ? Math.Max(1, short_.Worst / step) : short_.Worst / step, BatchSize.Exact)
            {
                Advice = new("接触の力を解き切れていません。エネルギーや運動量が、この誤りの分だけずれます", "Contact forces are not fully solved; energy and momentum drift by this error"),
            };
        }
        if (water is not null && elastic.Length > 0)
        {
            var softest = elastic.MinBy(i => i.Body.Material.Lambda + i.Body.Material.Shear * 2 / 3)!;
            var pressure = fluid!.Node.Trait(TraitKeys.Dynamics)!.Real("density") * gravity.Length * (others.Prepend(fluid).Max(i => i.Shape.Max.Z) - others.Prepend(fluid).Min(i => i.Shape.Min.Z)) + (gases?.Furthest ?? 0);
            yield return new(new("水と弾性体", "Fluid and elastic bodies"), new("水の圧力の式に弾性体の重さと動きを入れて、同時に解く。水圧と、水面の上の気体の圧力で弾性体の体積が縮む分は数えない。弾性体の表面で、水は滑る", "Solved together: the pressure equation of the water includes the mass and motion of the elastic bodies. Compression of the bodies by the water pressure and by the gas above the water is neglected; water slips on their surfaces"),
                new($"(水の深さの圧力 + 気体と外の圧力の差) ÷ 体積弾性率。最も柔らかいのは「{softest.Node.Name}」。表面は格子1つ分ほどぼやけ、水の半分の密度の球の動き始めは理論より 4〜15% 速い", $"(Pressure at the depth of the water + gas pressure above the outside one) ÷ bulk modulus; softest is \"{softest.Node.Name}\". Surfaces blur over about one cell: a sphere of half the density of water starts 4–15% faster than theory"),
                pressure / (softest.Body.Material.Lambda + softest.Body.Material.Shear * 2 / 3), 0.01)
            {
                Advice = new($"「{softest.Node.Name}」は柔らかいので、水や気体の圧力で実際には縮みます。その縮みは計算していません", $"\"{softest.Node.Name}\" is soft enough to be squeezed by the water or gas pressure, which is not computed"),
            };
        }
        if (water is not null)
        {
            yield return new(new("流体", "Fluid"), new("縮まない極限（音速 → ∞）", "Incompressible limit (speed of sound → ∞)"),
                new("最も速い水か物体の速さ ÷ 水の音速", "Fastest water or body ÷ speed of sound in water"), WaterLimit.OfSpeed(Math.Max(fastest, water.Fastest)), WaterLimit.SpeedBound)
            {
                Advice = new("流れが速すぎて、水の縮みや衝撃波を無視できません。結果は実際と異なります", "The flow is too fast to neglect compression and shock waves; the result differs from reality"),
            };
            if (water.Tension == 0)
                yield return new(new("流体の表面張力", "Surface tension of the fluid"), new("無し", "None"),
                new($"水の表面張力の圧力 ÷ 重さと流れの圧力。最も効きやすいのは「{finest.Name}」", $"Pressure of the surface tension of water ÷ pressure of weight and flow; strongest for \"{finest.Name}\""), finest.Tension, WaterLimit.TensionBound)
            {
                Advice = new($"「{finest.Name}」は小さすぎるか重力が弱すぎて、水の表面張力を無視できません。流体の「表面張力」を 0 より大きくしてください", $"\"{finest.Name}\" is too small, or gravity too weak, to neglect the surface tension of water; set the surface tension of the fluid above 0"),
            };
            if (water.Thickness is > 0 and var thick)
                yield return new(new("冷えると粘る流体", "Fluid that thickens as it cools"), new("粘性率は、温度が決めた分だけ下がるたびに10倍になる。固まる時に出る熱と、固体としての硬さは含まない", "Tenfold viscosity for each given drop in temperature; no heat of solidification and no stiffness of the solid"),
                    new("最も冷えた所の粘性率 ÷ 計算で表せる最も大きい粘性率", "Viscosity at the coldest point ÷ largest that can be computed"), thick, 1)
                {
                    Advice = new("最も冷えた所の粘りは、計算できる上限を超えています。固まったはずの所も、実際より速く流れます", "The coldest part is thicker than can be computed and creeps faster than in reality"),
                };
            if (water.Heat is { } warm)
                yield return new(new("流体の温度", "Temperature of the fluid"), new((warm.Curves?.Density is null ? "膨張率は温度で変わらない。" : "密度は温度の表から読む。") + "体積の変化は浮き沈みにだけ効くとみなし（ブシネスク近似）、比熱は温度で変えない。蒸発、沸騰、凍結は扱わない",
                        (warm.Curves?.Density is null ? "Constant expansion. " : "Density follows the temperature table. ") + "Volume change acts only through buoyancy (Boussinesq) and specific heat is constant; no evaporation, boiling or freezing"),
                    new("今までの温度の幅で体積が変わる割合", "Change of volume over the temperature range so far"), Swelled(warm, water.Range.Low, water.Range.High), WaterLimit.SwellingBound)
                {
                    Advice = new("温度の差が大きすぎて、水が膨らんで体積が増える動きを無視できません", "The temperature range is too large to neglect the growth in volume of the fluid"),
                };
            if (thinnest is { } thin)
                yield return new(new("物体のまわりの流れ", "Flow around bodies"), new($"幅 {water.CellSize:G2} m の格子で計算", $"Computed on cells of {water.CellSize:G2} m"),
                    new($"格子の幅 ÷ 物体の厚さの半分。最大は「{thin.Node.Name}」", $"Cell size ÷ half the thickness of a body; largest for \"{thin.Node.Name}\""), water.CellSize / thin.Shape.HalfThickness, WaterLimit.CellBound)
                {
                    Advice = new($"「{thin.Node.Name}」が水から受ける力は、格子が粗いため 8% 以上ずれるおそれがあります（容器を小さくすると細かくなります）", $"The cells around \"{thin.Node.Name}\" are coarse and the force from the water may be off by more than 8%. A smaller container or a GPU gives finer cells"),
                };
            yield return new(new("流体を計算する領域", "Region of the fluid"), new($"{water.Size.X:G3} × {water.Size.Y:G3} × {water.Size.Z:G3} m。水が端に近づくと広がる", $"{water.Size.X:G3} × {water.Size.Y:G3} × {water.Size.Z:G3} m; grows as the fluid approaches its boundary"),
                new($"格子の幅は {water.CellSize:G2} m（{water.Cells:N0} 格子）。これより細かい渦が失うエネルギーは、熱とみなす", $"Cell size {water.CellSize:G2} m ({water.Cells:N0} cells); energy lost to smaller eddies counts as heat"))
            {
                Advice = water.Capped ? new("水を計算する格子の数が上限に達しました。これより先は、領域の端で水が壁のように止まります", "The number of cells for the fluid reached its limit; the fluid now stops at the boundary as if at a wall") : null,
                Value = water.Capped ? 1 : null, Bound = water.Capped ? 0 : null,
            };
            if (water.Tension > 0)
                yield return new(new("表面張力", "Surface tension"), new($"格子の幅 {water.CellSize:G2} m より薄い水と、半径が格子4個（{4 * water.CellSize:G2} m）より小さい滴は、曲がりが不正確。固体と壁には直角に接する", $"Inaccurate for water thinner than a cell ({water.CellSize:G2} m) and drops smaller than 4 cells in radius ({4 * water.CellSize:G2} m). Water meets solids and walls at a right angle"),
                    new("半径8〜12格子の球の水滴の内側の圧力は理論と約1%、半径8格子の滴の揺れの周期は約4%の差", "Pressure inside spherical drops of 8–12 cells radius is within about 1% of theory; the oscillation period at 8 cells within about 4%"));
            if (water.Spilled > 0)
                yield return new(new("場面の外へ出た水", "Fluid that left the scene"), new($"{water.Spilled:G3} kg。下や横に何も無い所まで落ちた水は、計算をやめる", $"{water.Spilled:G3} kg; fluid that fell to where nothing is below is no longer computed"),
                    new("水の量と運動量は、出た時の値のまま合計に残す", "Its mass and momentum stay in the totals with the values at exit"));
        }
        if (heat is not null)
        {
            yield return new(new($"熱（{heated.Length}個）", $"Heat ({heated.Length})"), new("熱がすぐに流れ始める極限（フーリエの法則）。温度で変わる大きさは、動きや触れ方に影響させない", "Limit of heat that starts to flow at once (Fourier's law); thermal growth does not affect motion or contact"),
                new("固体の中で熱の流れが整う時間（約 10 ピコ秒）÷ 格子1つに熱が広がる時間", "Time for heat flow to settle in a solid (about 10 ps) ÷ time for heat to cross a cell"), 1e-11 / heat.FastestSpread, 0.01);
            if (heat.Slowness is > 0 and var slow)
                yield return new(new("熱による変形と応力", "Thermal deformation and stress"), new("力がいつもつり合う極限（弾性波がすぐに横切る）。小さい変形。どこも留められず、他の物からの力は含まない。画面の形には出さない", "Forces always balance (elastic waves cross at once); small strain; unconstrained and without contact forces; not drawn"),
                    new("弾性波が物体を横切る時間 ÷ 熱が格子1つに広がる時間", "Time for elastic waves to cross a body ÷ time for heat to cross a cell"), slow, 0.1)
                {
                    Advice = new("熱が速く広がりすぎて、力がつり合う前に温度が変わります。熱による応力は実際と異なります", "Heat spreads too fast for forces to balance; the thermal stress differs from reality"),
                };
            if (heat.Melted.Index().MaxBy(m => m.Item ?? -1) is { Item: { } part } most)
            {
                var name = Warmed(heated[most.Index]).Name;
                yield return new(new("融けた物の形", "Shape of melted bodies"), new("融けた所も流れ落ちず、固体と同じ形のまま動くとみなす。密度、比熱、熱伝導率は、固体と液体で同じ", "Melted parts do not flow and move with the solid; density, specific heat and conductivity stay those of the solid"),
                    new($"融けた割合。最大は「{name}」", $"Melted share; largest for \"{name}\""), part, 0.1)
                {
                    Advice = new($"「{name}」は実際には融けて流れ、形が変わります。温度と、融けるのにかかる時間の目安だけを見てください", $"In reality \"{name}\" would flow and change shape; only its temperature and melting time are meaningful"),
                };
            }
            if (heated.Any(k => k >= rigid.Length))
                yield return new(new("弾性体の温度", "Temperature of elastic bodies"), new("熱は、変形していない形の中を伝わるとみなす。触れる広さも、変形していない形の重なりから求める。ひずみや振動が熱に変わる分は含まない", "Heat is conducted through the undeformed shape, whose overlap also gives the contact area; heat from strain and damped vibration is left out"),
                    new("変形が大きいほど、実際と異なる", "Less accurate for larger deformation"));
            yield return new(new("触れ合う物の間の熱", "Heat between touching bodies"), new("すき間なく触れるとみなす。点や線で触れる所は、格子1つほどの広さで触れるとみなす", "Perfect contact; point and line contacts are as wide as about one cell"),
                new("実際の面はざらついていて、これより伝わりにくい", "Real surfaces are rough and conduct less"));
        }
        if (sections.AnyElectric && charges is null)
            yield return SceneMagnets.NoElectric;
        if (gases is not null)
        {
            var sound = Enumerable.Range(0, gases.Count).Min(g => Math.Sqrt(gases.Ratio(g) * GasAdiabat.Air * gases.Temperature(g)));
            yield return new(new($"気体（{gases.Count}個）", $"Gas ({gases.Count})"), new("圧力がどこでも同じになる極限（音速 → ∞）。理想気体で、熱の出入りは無い（断熱）", "Uniform pressure (speed of sound → ∞); ideal gas without heat exchange (adiabatic)"),
                new("最も速いピストンの速さ ÷ 音速（空気の仲間とみなした目安）", "Fastest piston ÷ speed of sound (taking the gas to be as heavy as air)"), gases.Fastest / sound, 0.1)
            {
                Advice = new("ピストンが速すぎて、気体の中の音波や衝撃波を無視できません", "The piston is too fast to neglect sound and shock waves in the gas"),
            };
            for (var g = 0; g < gases.Count; g++)
                yield return new(new($"「{filled[g].Name}」の密閉", $"Seal of \"{filled[g].Name}\""), new("領域の端と、端を横切る物体との間から、気体は漏れない。物体が外へ抜けた面は口になり、損失の無い流れ（気体定数は空気）で出入りする", "No gas leaks between the edge of the region and the bodies that cross it. A face a body has left becomes a mouth with loss-free flow (gas constant of air)"),
                    new("開いた口があれば 1", "1 when a mouth is open"), gases.Mouth(g) > 0 ? 1 : 0, 0.5)
                {
                    Advice = new($"「{filled[g].Name}」に口が開いています。出入りの速さは損失の無いノズルとして求め、実際より数割速いことがあります", $"\"{filled[g].Name}\" has an open mouth; the flow is that of a loss-free nozzle and can be tens of percent faster than real"),
                };
        }
        if (magnets is not null)
        {
            yield return new(new($"磁石（{magnets.Magnets}個）とコイル（{magnets.Coils}個）", $"Magnets ({magnets.Magnets}) and coils ({magnets.Coils})"), new("準静的極限（光がすぐに届く）。電波は出さず、磁化は変わらない", "Quasi-static limit (light arrives at once); no radio waves, magnetization is fixed"),
                new("最も速い物体の速さ ÷ 光速", "Fastest body ÷ speed of light"), fastest / light, 0.01);
            if (magnets.Coils > 0)
            {
                yield return new(new("導線の中の電流", "Current inside the wire"), new("断面に一様に流れるとみなす", "Uniform over the cross-section"),
                    new("導線の半径 ÷ 電流が染み込む深さ。今までの最大", "Wire radius ÷ skin depth; largest so far"), magnets.Skin, 1)
                {
                    Advice = new("磁場の変化が速すぎて、電流が導線の表面に集まります。輪の抵抗は実際より小さく計算されます", "The field changes too fast and the current crowds at the surface; the resistance is underestimated"),
                };
                yield return new(new("コイルの太さ", "Thickness of the coils"), new("細い輪とみなして、磁束と力を求める", "Flux and force are those of a thin ring"),
                    new("断面の半径 ÷ 輪の半径", "Radius of the cross-section ÷ radius of the ring"), magnets.Thickness, 0.3)
                {
                    Advice = new("輪が太すぎて、流れる電流と力がずれるおそれがあります。小半径を小さくすると正確になります", "The ring is too thick for its current and force to be accurate; reduce its minor radius"),
                };
            }
            if (elastic.Any(i => SceneMagnets.Is(i.Node)))
                yield return new(new("変形する磁石とコイル", "Magnets and coils that deform"), new("磁場は、変形する前の形で求める。力は、合計とモーメントを保って物体の各部に分ける", "The field is that of the undeformed shape; the force is spread over the body, keeping its sum and moment"),
                    new("物体の設定", "Object settings"));
            yield return new(new("磁石に引かれる物", "Bodies attracted by magnets"), new("鉄の板や、輪でない金属に流れる渦電流は扱わない", "Iron and eddy currents in metal other than rings are left out"), new("磁石とコイルどうしの間だけに力が働く", "Forces act only among magnets and coils"));
        }
        if (charges is not null)
            yield return new(new($"帯電した物体（{charges.Count}個）", $"Charged bodies ({charges.Count})"), new("クーロンの法則（光がすぐに届く）と四重極まで。電荷は物体の中に一様に分布して動かない（絶縁体）。動く電荷が作る磁場と、磁石から受ける力は扱わない", "Coulomb's law (light arrives at once) up to the quadrupole; charge is uniform and fixed in the body (insulator); magnetic effects of moving charges are left out"),
                new("(最も速い物体の速さ ÷ 光速)²", "(Fastest body ÷ speed of light)²"), fastest * fastest / (light * light), 1e-4);
        if (surrounding.Kind != MediumKind.Vacuum && rigid.Length + elastic.Length > 0)
        {
            var plates = rigid.Any(i => !i.Body.Fixed && i.Body.Exact is var (solid, _) && solid.Form.Kind == SolidKind.Box
                && Aerodynamics<double, Fp64>.IsPlate(new() { Kind = (int)SolidKind.Box, Size = new(solid.Form.Size.X, solid.Form.Size.Y, solid.Form.Size.Z) }));
            yield return new(new("周りの媒質の力", "Forces from the surrounding medium"),
                new("流れは解かず、物ごとの式で求める。球の抗力は Clift–Gauvin と Morrison の式（測定との差は数 %、Re 10⁵ 以上は 10～25 %）。ほかの形は、面にまっすぐ当たる時が Hoerner の測定値、斜めの時は推定で 30 % ほどの差がありうる。物の後ろの風よけ、地面の近くの効果、表面の粗さ（球の縫い目やくぼみ）、渦による揺れは無い。弾性体には、変形していない形の式を重心に働かせ、風圧による変形は表さない。媒質は物に押しのけられても動かない",
                    "Flow is not solved; per-body formulas. Sphere drag: Clift–Gauvin and Morrison (a few % from measurements, 10–25% above Re 1e5). Other shapes: Hoerner's values for flow square on a face; about 30% possible at other angles (estimate). No shielding by other bodies, ground effect, surface roughness (seams, dimples) or vortex shedding. Elastic bodies get the formulas of their undeformed shape at the center of mass; wind pressure does not deform them. The medium does not move when pushed"),
                new("測定にもとづく式", "Formulas from measurements"));
            yield return new(new("付加質量（加速する時に周りを動かす分）", "Added mass (the medium dragged along when accelerating)"), new("薄い板だけ入れ、ほかは省く", "Included for thin plates only; left out otherwise"),
                new("0.5 × 媒質の密度 ÷ 物の密度（球の値）の最大", "Largest 0.5 × medium density ÷ body density (value for a sphere)"), AddedMass(), 0.05)
            {
                Advice = new("軽い物や水の中では、加速の速さが実際より大きくなります", "For light bodies or in water, accelerations come out larger than in reality"),
            };
            if (plates)
                yield return new(new("薄い板の舞い方", "How thin plates fall and flutter"),
                    new("落ちる板の研究の式（Andersen, Pesavento & Wang (2005)）を3次元に広げ、付加質量を含む。水中の板3枚と空気中のカード1枚の測定と、揺れる・回るの別は合う。速さは約 3 割以内、回る速さは約 4 割以内の差。空気中のカードの落ちる向きは、計算が鉛直から約 57°、測定が約 54°（水平から 36±3°）。水中の回る板は、測定より約 7〜11° 横に寝る。正方形に近い板は、測定と比べていない。板が何かに触れている間と、つないだ板は、付加質量を省く",
                        "Falling-plate model (Andersen, Pesavento & Wang 2005) extended to 3D, with added mass. Matches flutter vs. tumble for three plates in water and one card in air; speeds within about 30%, rotation rates within about 40%. In air the card glides flatter (about 57 deg from vertical) than measured (36 deg). Not compared for near-square plates. Added mass is left out while a plate touches something or is joined"),
                    new("測定にもとづく式", "Formulas from measurements"));
            if (SpinRatio() is { } spin)
                yield return new(new("回る球の曲がる力", "Force curving a spinning ball"),
                    new("回る球技の球の測定式（Sawicki ほか (2003)）。今の投球の追跡測定（Nathan (2008)）とは、回転の比 0.3 以下でよく合う。風洞の古い測定（Briggs (1959)）の元の値より、曲がりは約 5 割大きい。縫い目の向きの違いと、滑らかな球で向きが逆になる現象は表さない",
                        "Measured fit for spinning sports balls (Sawicki et al. 2003). Agrees well with modern pitch tracking (Nathan 2008) for spin ratios up to 0.3. Curves about 50% more than the original 1959 wind-tunnel values (Briggs). Seam orientation and the reversed force on smooth spheres are not represented"),
                    new("回る球の、表面の速さ ÷ 進む速さ の最大", "Largest surface speed ÷ flight speed of a spinning ball"), spin, 0.3)
                {
                    Advice = new("回転が速く、測定で確かめた範囲の外です。曲がる力の誤差は大きくなりえます", "The spin is faster than the range checked against measurements; the error of the curving force may be larger"),
                };
        }
        if (gravity != Vector3D.Zero)
            yield return new(new("一様な重力", "Uniform gravity"), new("遠くの大きな天体の引力を一様とみなす", "Pull of a large distant body taken as uniform"), new("シーンの設定", "Scene setting"));
        if (Math.Max(motion?.DeepestPotential ?? 0, field?.Attraction.Depth ?? 0) is > 0 and var depth)
            yield return new(new("物体どうしの引力", "Attraction between bodies"), new("ニュートンの万有引力（弱い重力、低速）と四重極まで", "Newtonian gravity (weak field, low speed) up to the quadrupole"),
                new("重力の深さ Φ ÷ c²", "Potential Φ ÷ c²"), depth / (light * light), 1e-5);
        if (rigid.Length > 0)
            yield return new(new("剛体どうしの接触", "Contacts between rigid bodies"), new("クーロンの摩擦と、反発係数で表した衝突", "Coulomb friction and impacts with a restitution coefficient"), new("物体の設定", "Object settings"));
        if (joints.Length > 0)
        {
            yield return new(new($"関節（{joints.Length}個）", $"Joints ({joints.Length})"), new("遊びもたわみも無く、壊れない。範囲の端では跳ね返らずに止まる", "No play or bending, and never breaks; stops at the end of its range without bouncing"), new("物体の設定", "Object settings"));
            if (joints.Any(j => !j.Joint.Collides))
                yield return new(new("関節でつないだ物どうしの接触", "Contact between joined bodies"), new("すり抜ける。互いの引力も省く", "They pass through each other, and their mutual attraction is left out"), new("関節の設定。ほかの物とはぶつかる", "Joint settings; both still collide with everything else"));
        }
        if (field is not null)
        {
            var (most, (name, firm)) = (pressed.Max(), Softest());
            yield return new(new("弾性体の、自分の引力による変形", "Deformation of elastic bodies by their own gravity"), new("無し", "None"),
                new($"自分の引力による中心の圧力 ÷ ヤング率。最大は「{name}」", $"Central pressure of its own gravity ÷ Young's modulus; largest for \"{name}\""), most, RigidLimit.Bound)
            {
                Advice = new($"「{name}」は重さの割に柔らかすぎて、実際には自分の引力でつぶれます。引力で近づく動きは正しく計算しますが、形は保たれるとみなします。ぶつかる所まで見るには、ヤング率を {firm:G2} Pa 以上にしてください", $"\"{name}\" is too soft for its mass and would collapse under its own gravity. Its fall towards other bodies is correct, but its shape is assumed to hold. For collisions, raise its Young's modulus to {firm:G2} Pa or more"),
            };
        }
        if (fluid is not null)
            yield return new(new("流体と物体の間の引力", "Attraction between the fluid and bodies"), new("無し", "None"), new("日常の大きさでは、重さよりずっと小さい", "Far weaker than weight at everyday sizes"));
    }

    /// <summary>重さの割に最も柔らかい弾性体の名前と、自分の引力に耐えるのに要るヤング率 [Pa]。</summary>
    private (string Name, double Young) Softest()
    {
        var i = Array.IndexOf(pressed, pressed.Max());
        return (elastic[i].Node.Name, elastic[i].Body.Material.Young * pressed[i] / RigidLimit.Bound);
    }

    /// <summary>
    /// 保存則の破れ。系の量の変化から、系の外との出入り（重力と固定した物、条件で現れた・消えた分、条件が加えた分）を引いた残りを、ずれとする。
    /// 運動量などは合計が 0 になることもあるので、物体ごとの大きさの和を基準にする。
    /// </summary>
    private WorldReport Report(ConservedTotals[] now)
    {
        var cells = field?.Cells ?? water?.Cells ?? 0;
        if (first.Length == 0)
            return new(0, 0, 0, 0, 0, 0, cells);
        ConservedTotals a = Sum(first), b = Sum(now);
        // 基準の大きさは、置き直し続ける物を除いて測る。
        ConservedTotals[] freeFirst = [.. first.Where((_, i) => !Prescribed(i))], freeNow = [.. now.Where((_, i) => !Prescribed(i))];
        ConservedTotals c = Sum(freeFirst), d = Sum(freeNow);
        var (within, pushing) = motion?.Exchanged ?? default;
        var appeared = entered + within;
        var applied = driven + pushing + ((field?.Driven ?? default) - settled);
        var flows = appeared + applied;
        var (pushed, turned) = motion?.Outside ?? default;
        // 弾性体と水の両方があれば、外から受ける分は両方にある（水と弾性体の間のやり取りは、打ち消し合う）。
        var (fallen, swept) = field?.Outside ?? default;
        var (poured, spun) = water?.Outside ?? default;
        (fallen, swept) = (fallen + poured + squeezed.Momentum, swept + spun + squeezed.Angular);
        (fallen, swept) = (fallen + (cords?.Outside.Momentum ?? Vector3D.Zero), swept + (cords?.Outside.Angular ?? Vector3D.Zero));
        var (outMomentum, outAngular) = (pushed + fallen, turned + swept);
        var (heat, potential) = ((motion?.Heat ?? 0) + (field?.Heat ?? 0) + (magnets?.Heat ?? 0) + (cords?.Heat ?? 0), b.Potential + FieldEnergy);
        var work = (magnets?.Work ?? 0) + (motion?.Work ?? 0);
        if (water is not null)
        {
            // 失われたエネルギーは戻らない。増えた分は、誤差として残る。
            churned = Math.Max(churned, a.KineticEnergy + a.ElasticEnergy + firstPotential + flows.Energy + work - b.KineticEnergy - b.ElasticEnergy - potential - heat);
            heat += churned;
        }
        // 外から自由な物が受けた分。置き直し続ける物の中で打ち消し合う分は、除く。
        ConservedTotals held = (a - c), holding = (b - d);
        var given = holding - held;
        var (inMomentum, inAngular) = (outMomentum + applied.Momentum - given.Momentum, outAngular + applied.AngularMomentum - given.AngularMomentum);
        var inEnergy = applied.Energy + work - given.Energy;
        // 静止したシーンでは、基準の大きさが丸めの大きさになる。倍精度の丸めが積もりうる大きさ（ε × 刻みの数 × 元の量）より小さい差は 0 とし、
        // 基準は、外とやりとりした大きさ（重力の力積と、その腕の長さ）より小さくしない。
        static double Ratio(double change, double scale, double noise) => double.IsNaN(change) ? double.NaN : Math.Abs(change) <= noise ? 0 : change / Math.Max(scale, noise);
        var rounding = (double.BitIncrement(1) - 1) * Math.Max(1, steps);
        var falling = d.Mass * gravity.Length * steps * TimeStep;
        var moving = d.Mass * reach / TimeStep;
        // 時刻0で止まっていた物体は、動き出した後の大きさを基準にする。また止まった時に基準が 0 に戻らないよう、今までで最も大きかった値を使う。
        largest = (Math.Max(largest.Momentum, Math.Max(freeFirst.Sum(t => t.Momentum.Length), freeNow.Sum(t => t.Momentum.Length))),
            Math.Max(largest.Angular, Math.Max(freeFirst.Sum(t => t.AngularMomentum.Length), freeNow.Sum(t => t.AngularMomentum.Length))));
        exchanged = Math.Max(exchanged, Math.Max(Math.Max(c.KineticEnergy + c.ElasticEnergy, d.KineticEnergy + d.ElasticEnergy),
            Math.Max(heat, Math.Max(Math.Abs(inEnergy), Math.Abs(potential - firstPotential - given.Potential)))));
        var change = b.KineticEnergy + b.ElasticEnergy + potential + heat - a.KineticEnergy - a.ElasticEnergy - firstPotential - flows.Energy - work;
        var mass = c.Mass + (entered + within).Mass;
        // 条件で止めている物は重くして計算するので、表示する運動エネルギーと位置エネルギーは、元の重さに戻す。
        var (kinetic, lifted) = (b.KineticEnergy, potential);
        for (var i = 0; i < rigid.Length; i++)
            if (Weighted(i))
            {
                var excess = 1 - 1 / SceneRules.Heavy;
                (kinetic, lifted) = (kinetic - now[elastic.Length + i].KineticEnergy * excess, lifted - now[elastic.Length + i].Potential * excess);
            }
        var stored = Math.Abs(b.KineticEnergy) + Math.Abs(b.ElasticEnergy) + Math.Abs(potential) + Math.Abs(firstPotential) + Math.Abs(heat);
        return new(kinetic, b.ElasticEnergy, Ratio(b.Mass - a.Mass - flows.Mass, mass, rounding * mass),
            Ratio((b.Momentum - a.Momentum - flows.Momentum - outMomentum).Length, Math.Max(largest.Momentum, falling), rounding * moving),
            Ratio((b.AngularMomentum - a.AngularMomentum - flows.AngularMomentum - outAngular).Length, Math.Max(largest.Angular, falling * reach), rounding * moving * reach),
            Ratio(change, exchanged, rounding * stored), cells, field?.Particles ?? 0, lifted, heat)
        {
            Exchange = new(appeared.Mass, appeared.Momentum, appeared.Energy, inMomentum, inAngular, inEnergy),
        };
    }

    private static GasRegion Region(Scene scene, SceneObject node, Func<string, Mesh?> meshes)
    {
        var trait = node.Trait(TraitKeys.Gas)!;
        if (node.Trait(TraitKeys.Dynamics) is not null || BodyShape.Of(node, scene.WorldPose(node.Id), meshes)?.Exact is not { Shape: { Form: { Kind: SolidKind.Box or SolidKind.Cylinder } form } } exact)
            throw new WorldException(new(node.Id, null, new($"「{node.Name}」の形状を直方体か円柱にし、「力学」の特性を外してください。気体は、動かない領域を満たします", $"\"{node.Name}\" must be a box or cylinder without the Dynamics trait; a gas fills a region that does not move")));
        var round = form.Kind == SolidKind.Cylinder;
        var law = trait.Text("medium") == "air" && Materials.Read(scene, "air", "capacity") is { Entry.Table: { IsEmpty: false } table }
            ? new GasAdiabat(new(table), GasAdiabat.Air, trait.Real("temperature")) : null;
        return new(exact.Pose, round ? new(form.Size.X, form.Size.X, form.Size.Y) : form.Size, round, trait.Real("pressure"), trait.Real("temperature"), trait.Real("ratio"), trait.Real("outside")) { Law = law };
    }

    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<Scene, Tuple<Dictionary<(string, string), double>, Dictionary<(string, string), double>>> frictionPairs = new();

    private static Tuple<Dictionary<(string, string), double>, Dictionary<(string, string), double>> FrictionPairs(Scene scene) => frictionPairs.GetValue(scene, s =>
    {
        var used = s.Nodes.Values.Select(Materials.Of).Where(k => k.Length > 0).Distinct().ToArray();
        var (sliding, still) = (new Dictionary<(string, string), double>(), new Dictionary<(string, string), double>());
        foreach (var a in used)
            foreach (var b in used)
            {
                var (value, rest, _) = Materials.Friction(s, a, b);
                if (value is { } v)
                    sliding[Materials.Pair(a, b)] = v;
                if (rest is { } r)
                    still[Materials.Pair(a, b)] = r;
            }
        return Tuple.Create(sliding, still);
    });

    internal static Item? Read(Scene scene, SceneObject node, Func<string, Mesh?> meshes)
    {
        // ひもは、格子や剛体の計算に入れず、CordField が解く。
        if (node.Trait(TraitKeys.Dynamics) is not { } dynamics || node.Trait(TraitKeys.Shape)?.Text("kind") == "cord" || BodyShape.Of(node, scene.WorldPose(node.Id), meshes) is not { } shape)
            return null;
        var group = scene.UnifiedRoot(node.Id);
        var spin = dynamics.Vector("angularVelocity");
        var velocity = dynamics.Vector("velocity");
        // 剛体のヤング率は、触れた面の力の分け方にだけ使う。
        var material = new ElasticMaterial(dynamics.Real("density"), dynamics.Real("young"), dynamics.Real("poisson"))
        {
            Plasticity = dynamics.Real("yield") is > 0 and var yield ? new(yield, dynamics.Real("hardening"), dynamics.Real("tensileStrength")) : null,
            Fracture = dynamics.Real("fractureEnergy") is > 0 and var energy && dynamics.Real("tensileStrength") is > 0 and var strength ? new(strength, energy, dynamics.Real("elongation")) : null,
            Softening = SofteningOf(scene, node, dynamics),
        };
        var world = scene.WorldPose(node.Id);
        var body = new ContinuumBody(material, shape.Contains, shape.Min, shape.Max, p => velocity + Vector3D.Cross(spin, p - shape.Center))
        {
            Charge = dynamics.Real("charge"), Exact = shape.Exact, Faces = shape.Faces is { } faces ? new NearestSurface(faces) : null, Contact = new(dynamics.Real("friction"), dynamics.Real("restitution")) { Material = Materials.Of(node), Pairs = FrictionPairs(scene).Item1, Static = dynamics.Real("staticFriction"), StaticPairs = FrictionPairs(scene).Item2 }, Fixed = dynamics.Text("model") == "fixed",
            Pivot = dynamics.Text("model") is "rigid" or "auto" && dynamics.Text("support") == "pivot" ? world.Transform(dynamics.Vector("pivot")) : null,
        };
        return new(node, shape, body, spin.Length > 0, group);
    }

    /// <summary>空気と同じ重さの気体とみなした音速 [m/s]。</summary>
    /// <summary>材質に連動している熱伝導率と比熱が温度の表を持てば、計算中の温度で読む。上書きした値は変えない。</summary>
    private static HeatCurves? HeatCurvesOf(Scene scene, SceneObject node, Trait trait)
    {
        var material = Materials.Of(node);
        HeatCurve? Curve(string key) => trait.Follows(key) && Materials.Read(scene, material, key)?.Entry.Table is { IsEmpty: false } table ? new(table) : null;
        var (conductivity, capacity) = (Curve("conductivity"), Curve("capacity"));
        return conductivity is null && capacity is null ? null : new(trait.Real("temperature"), conductivity, capacity);
    }

    /// <summary>材質に連動しているヤング率と降伏応力が温度の表を持ち、物体が熱を持てば、計算中の温度で読む。上書きした値は変えない。</summary>
    private static Softening? SofteningOf(Scene scene, SceneObject node, Trait dynamics)
    {
        if (node.Trait(TraitKeys.Heat) is not { } heat)
            return null;
        var material = Materials.Of(node);
        HeatCurve? Curve(string key) => dynamics.Follows(key) && Materials.Read(scene, material, key)?.Entry.Table is { IsEmpty: false } table ? new(table) : null;
        var (young, yield) = (Curve("young"), Curve("yield"));
        return young is null && yield is null ? null : new(heat.Real("temperature"), young, yield);
    }

    /// <summary>流体の、材質の値に従っていて温度の表がある性質。値を直接変えた項目は、温度によらない値として使う。</summary>
    private static WaterCurves? WaterCurvesOf(Scene scene, SceneObject node, Trait dynamics, Trait heat)
    {
        var material = Materials.Of(node);
        HeatCurve? Curve(Trait trait, string follows, string key) => trait.Follows(follows) && Materials.Read(scene, material, key)?.Entry.Table is { IsEmpty: false } table ? new(table) : null;
        var curves = new WaterCurves(Curve(dynamics, "expansion", "density"), Curve(dynamics, "viscosity", "viscosity"), Curve(heat, "conductivity", "conductivity"));
        return curves is { Density: null, Viscosity: null, Conductivity: null } ? null : curves;
    }

    /// <summary>low から high までの温度で、流体の体積が変わる割合の最も大きいもの。</summary>
    private static double Swelled(WaterHeat heat, double low, double high)
    {
        if (heat.Curves?.Density is not { } density)
            return Math.Abs(heat.Expansion) * (high - low);
        double[] seen = [.. Enumerable.Range(0, 101).Select(i => density.At(low + (high - low) * i / 100))];
        return (seen.Max() - seen.Min()) / seen.Max();
    }

    private static double Volume(BodyShape s) => (s.Max.X - s.Min.X) * (s.Max.Y - s.Min.Y) * (s.Max.Z - s.Min.Z);

    private static WorldException Fail(Item item, string ja, string en) => new(new(item.Node.Id, null, new($"「{item.Node.Name}」{ja}", $"\"{item.Node.Name}\" {en}")));

    /// <summary>関節でつなぎ、ぶつからせない物の組。どちらの順でも引ける。</summary>
    private static HashSet<(Guid, Guid)> Passing(Scene scene)
    {
        var made = new HashSet<(Guid, Guid)>();
        foreach (var trait in scene.Nodes.Values.OfType<SceneObject>().Select(n => n.Trait(TraitKeys.Joint)).OfType<Trait>())
            if (trait.Text("contact") == "pass" && trait.Reference("first") is { } a && trait.Reference("second") is { } b)
                made.UnionWith([(Mover(a), Mover(b)), (Mover(b), Mover(a))]);
        return made;
        Guid Mover(Guid id) => scene.UnifiedRoot(id) ?? id;
    }

    /// <summary>初めから重なっている物体は、押し合う力を決められない。触れているだけなら構わない。</summary>
    /// <param name="passing">すり抜けてよい物の組（「一体」グループなら、グループの ID）。</param>
    private static void CheckOverlap(Item[] items, HashSet<(Guid, Guid)> passing)
    {
        for (var a = 0; a < items.Length; a++)
        for (var b = a + 1; b < items.Length; b++)
        {
            var (x, y) = (items[a], items[b]);
            if (x.Body.Fixed && y.Body.Fixed || !Lifetime.Of(x.Node).Overlaps(Lifetime.Of(y.Node)) || x.Group is { } g && g == y.Group || passing.Contains((x.Group ?? x.Node.Id, y.Group ?? y.Node.Id)))
                continue;
            var low = new Vector3D(Math.Max(x.Shape.Min.X, y.Shape.Min.X), Math.Max(x.Shape.Min.Y, y.Shape.Min.Y), Math.Max(x.Shape.Min.Z, y.Shape.Min.Z));
            var side = new Vector3D(Math.Min(x.Shape.Max.X, y.Shape.Max.X), Math.Min(x.Shape.Max.Y, y.Shape.Max.Y), Math.Min(x.Shape.Max.Z, y.Shape.Max.Z)) - low;
            if (Math.Min(side.X, Math.Min(side.Y, side.Z)) < 1e-3 * Math.Min(x.Shape.HalfThickness, y.Shape.HalfThickness))
                continue;
            const int n = 32;
            for (var i = 0; i < n * n * n; i++)
            {
                var p = low + new Vector3D(side.X * (i % n + 0.5) / n, side.Y * (i / n % n + 0.5) / n, side.Z * (i / (n * n) + 0.5) / n);
                if (x.Shape.Contains(p) && y.Shape.Contains(p))
                    throw new WorldException(new(y.Node.Id, null, new($"「{x.Node.Name}」と「{y.Node.Name}」が重なっているため、動かせません。離して置いてください",
                        $"\"{x.Node.Name}\" and \"{y.Node.Name}\" overlap; move them apart before starting")));
            }
        }
    }
}
