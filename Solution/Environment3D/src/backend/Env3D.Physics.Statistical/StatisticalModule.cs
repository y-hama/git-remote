using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Simulation.Modules;

namespace Env3D.Physics.Statistical;

/// <summary>統計力学 (設計 08)。熱浴と容器 (S08-T02)、物体との熱伝達 (S08-T03)。粒子そのものは各分野のモジュールが持ち、ここは熱の環境を公開する。</summary>
public sealed class StatisticalModule : IPhysicsModule, IRefinable
{
    /// <summary>精密再計算 (S08-T07): 熱浴・容器・放射の環境は分解能を持たないので同じ設定で動く (刻みはシーンの基本刻みで細かくなる)。</summary>
    public IPhysicsModule Refined(Refinement r) => new StatisticalModule();
    public void RefineScene(SceneDocument scene, Refinement r) { }

    public static readonly ModuleId ModuleIdValue = new("statistical");
    public ModuleId Id => ModuleIdValue;
    public string DisplayName => "統計力学";
    public IReadOnlyList<IComponentSchema> Components => [HeatBathComponent.Schema, ContainerComponent.Schema, RadiativeEnvironmentComponent.Schema];
    public IReadOnlyList<ModuleId> DependsOn => [];
    public IReadOnlyList<ApproximationDescriptor> Approximations => [];
    public IRenderContributor? Render => null;
    public IReadOnlyList<ICommandHandler> CommandHandlers => [];
    public IModuleState Compile(SceneDocument scene, ModuleContext ctx) => ThermalState.Build(scene);
    public IModuleStepper CreateStepper(ModuleContext ctx) => new ThermalStepper();
    public IReadOnlyList<IInvariant> Invariants(IModuleState s) => [];
}

/// <summary>熱浴・容器の状態。粒子に与えたエネルギーと壁が受けた力積を数える。</summary>
public sealed class ThermalState : IModuleState, IThermalEnvironment
{
    public sealed record Bath(EntityId Entity, double Temperature, double Friction, Box? Region, double HeatTransfer = 0);
    public sealed record Wall(EntityId Entity, Box Box, bool Thermal, double Temperature);

    /// <summary>向きのある箱 (中心・向き・半分の大きさ)。</summary>
    public readonly record struct Box(Vec3d Center, Quatd Rotation, Vec3d Half)
    {
        public Vec3d ToLocal(Vec3d x) => Rotation.Conjugate.Rotate(x - Center);
        public bool Contains(Vec3d x) { var r = ToLocal(x); return Math.Abs(r.X) <= Half.X && Math.Abs(r.Y) <= Half.Y && Math.Abs(r.Z) <= Half.Z; }
        public double Area => 8 * (Half.Y * Half.Z + Half.X * Half.Z + Half.X * Half.Y);
        public double Volume => 8 * Half.X * Half.Y * Half.Z;
    }

    public ModuleId Module => StatisticalModule.ModuleIdValue;
    public Bath[] Baths = [];
    public Wall[] Walls = [];
    public double KB = Core.Units.Constants.KB;
    public long Seed;
    /// <summary>熱浴が粒子に与えたエネルギー (J、通算)。</summary>
    public double BathEnergy;
    /// <summary>壁が粒子に与えたエネルギー (J、通算。鏡面なら 0)。</summary>
    public double WallEnergy;
    /// <summary>容器ごとの、壁が受けた力積の大きさ (N·s、法線方向、通算)。</summary>
    public double[] WallImpulse = [];
    /// <summary>経過時間 (s)。</summary>
    public double Time;

    public bool HasBath => Baths.Any(b => b.Friction > 0);
    public bool HasWalls => Walls.Length > 0;
    /// <summary>放射の環境の温度 (K)。</summary>
    public double EnvironmentTemperature;
    public double RadiationEnvironmentTemperature => EnvironmentTemperature;
    public bool HasConvection => Baths.Any(b => b.HeatTransfer > 0);

    /// <summary>点 x にある物体の表面が受ける熱伝達 (範囲に入る熱浴の h の和と、h で重みを付けた平均の温度)。</summary>
    public bool Convection(Vec3d x, out double h, out double temperature)
    {
        h = 0; double ht = 0;
        foreach (var b in Baths)
        {
            if (!(b.HeatTransfer > 0) || b.Region is { } r && !r.Contains(x)) continue;
            h += b.HeatTransfer; ht += b.HeatTransfer * b.Temperature;
        }
        temperature = h > 0 ? ht / h : 0;
        return h > 0;
    }

    /// <summary>容器 k の壁の平均の圧力 (Pa) = 力積 / (面積 × 時間)。</summary>
    public double Pressure(int k) => Time > 0 ? WallImpulse[k] / (Walls[k].Box.Area * Time) : 0;

    public IReadOnlyList<EntityId> Entities => [.. Baths.Select(b => b.Entity).Concat(Walls.Select(w => w.Entity))];

    private static Box? BoxOf(SceneDocument scene, EntityDocument e)
    {
        if (e.GetComponent<ShapeComponent>(CommonComponents.Shape) is not { Kind: "box" } sh) return null;
        var w = SceneGraph.WorldTransform(scene, e);
        return new Box(w.Position, w.Rotation, new Vec3d(sh.HalfExtents.X * Math.Abs(w.Scale.X), sh.HalfExtents.Y * Math.Abs(w.Scale.Y), sh.HalfExtents.Z * Math.Abs(w.Scale.Z)));
    }

    public static ThermalState Build(SceneDocument scene)
    {
        var baths = new List<Bath>(); var walls = new List<Wall>();
        double envT = 0; int envCount = 0;
        foreach (var e in scene.Entities)
        {
            if (e.GetComponent<HeatBathComponent>(HeatBathComponent.Name) is { } hb)
            {
                Box? region = null;
                if (hb.Region == "inside")
                    region = BoxOf(scene, e) ?? throw new InvalidOperationException($"熱浴 \"{e.Name}\" の範囲 inside には形状 box が必要です");
                if (!(hb.Temperature >= 0) || !(hb.Friction >= 0) || !(hb.HeatTransfer >= 0)) throw new InvalidOperationException($"熱浴 \"{e.Name}\" の温度・摩擦が不正です");
                baths.Add(new Bath(e.Id, hb.Temperature, hb.Friction, region, hb.HeatTransfer));
            }
            if (e.GetComponent<RadiativeEnvironmentComponent>(RadiativeEnvironmentComponent.Name) is { } re)
            {
                if (!(re.Temperature >= 0)) throw new InvalidOperationException($"放射の環境 \"{e.Name}\" の温度が不正です");
                if (++envCount > 1) throw new InvalidOperationException("放射の環境はシーンに 1 つだけ置けます");
                envT = re.Temperature;
            }
            if (e.GetComponent<ContainerComponent>(ContainerComponent.Name) is { } c)
            {
                var box = BoxOf(scene, e) ?? throw new InvalidOperationException($"容器 \"{e.Name}\" には形状 box が必要です");
                walls.Add(new Wall(e.Id, box, c.Walls == "thermal", c.WallTemperature));
            }
        }
        return new ThermalState { Baths = [.. baths], Walls = [.. walls], WallImpulse = new double[walls.Count], KB = scene.Settings.Constants.KB, Seed = scene.Settings.Seed, EnvironmentTemperature = envT };
    }

    private double[] _de = [];

    private double[] Scratch(int n)
    {
        if (_de.Length < n) _de = new double[n];
        Array.Clear(_de, 0, n);
        return _de;
    }

    public double ApplyBath(EntityId set, long step, double h, Vec3d[] x, Vec3d[] v, int start, int count, Func<int, double> mass)
    {
        double total = 0;
        for (int bi = 0; bi < Baths.Length; bi++)
        {
            var b = Baths[bi];
            if (!(b.Friction > 0)) continue;
            double c1 = Math.Exp(-b.Friction * h), c2 = Math.Sqrt(Math.Max(0, 1 - c1 * c1) * KB * b.Temperature);
            var de = Scratch(count);
            ulong seed = (ulong)Seed, key = ((ulong)set.Value << 8) ^ (ulong)bi, st = (ulong)step;
            Parallel.For(0, count, k =>
            {
                int i = start + k;
                if (b.Region is { } r && !r.Contains(x[i])) return;
                double m = mass(i), s = c2 / Math.Sqrt(m);
                var v0 = v[i];
                var v1 = c1 * v0 + s * new Vec3d(CounterRandom.Gaussian(seed, key, st, (ulong)k * 3), CounterRandom.Gaussian(seed, key, st, (ulong)k * 3 + 1), CounterRandom.Gaussian(seed, key, st, (ulong)k * 3 + 2));
                v[i] = v1;
                de[k] = 0.5 * m * (v1.LengthSquared - v0.LengthSquared);
            });
            for (int k = 0; k < count; k++) total += de[k];
        }
        BathEnergy += total;
        return total;
    }

    public double ApplyWalls(EntityId set, long step, Vec3d[] x, Vec3d[] v, int start, int count, Func<int, double> mass)
    {
        double total = 0;
        for (int wi = 0; wi < Walls.Length; wi++)
        {
            var w = Walls[wi];
            var de = Scratch(count);
            var dp = new double[count];
            ulong seed = (ulong)Seed, key = ((ulong)set.Value << 8) ^ 0x80UL ^ (ulong)wi, st = (ulong)step;
            Parallel.For(0, count, k =>
            {
                int i = start + k;
                var r = w.Box.ToLocal(x[i]);
                var h = w.Box.Half;
                if (Math.Abs(r.X) <= h.X && Math.Abs(r.Y) <= h.Y && Math.Abs(r.Z) <= h.Z) return;
                double m = mass(i);
                var vl = w.Box.Rotation.Conjugate.Rotate(v[i]);
                var v0 = vl;
                double imp = 0;
                // 軸ごとに、はみ出した分を折り返す (1 ステップで箱を何度も横切らない限り正しい)
                double[] rr = [r.X, r.Y, r.Z], vv = [vl.X, vl.Y, vl.Z], hh = [h.X, h.Y, h.Z];
                for (int a = 0; a < 3; a++)
                {
                    if (Math.Abs(rr[a]) <= hh[a]) continue;
                    double sgn = Math.Sign(rr[a]);
                    rr[a] = sgn * Math.Max(-hh[a], Math.Min(hh[a], 2 * hh[a] - Math.Abs(rr[a])));
                    double vin = vv[a];
                    if (w.Thermal)
                    {
                        // 拡散反射: 壁から出る粒子の流束の分布 (法線はレイリー分布、接線は正規分布)
                        double s = Math.Sqrt(KB * w.Temperature / m);
                        vv[a] = -sgn * s * Math.Sqrt(-2 * Math.Log(CounterRandom.Uniform(seed, key, st, (ulong)k * 4 + (ulong)a)));
                        for (int t = 1; t <= 2; t++)
                        {
                            int b2 = (a + t) % 3;
                            vv[b2] = s * CounterRandom.Gaussian(seed, key ^ 0x40UL, st, (ulong)k * 9 + (ulong)a * 3 + (ulong)t);
                        }
                    }
                    else if (vv[a] * sgn > 0) vv[a] = -vv[a];
                    imp += m * Math.Abs(vin - vv[a]);
                }
                var v1 = new Vec3d(vv[0], vv[1], vv[2]);
                x[i] = w.Box.Center + w.Box.Rotation.Rotate(new Vec3d(rr[0], rr[1], rr[2]));
                v[i] = w.Box.Rotation.Rotate(v1);
                de[k] = 0.5 * m * (v1.LengthSquared - v0.LengthSquared);
                dp[k] = imp;
            });
            double sum = 0;
            for (int k = 0; k < count; k++) { total += de[k]; sum += dp[k]; }
            WallImpulse[wi] += sum;
        }
        WallEnergy += total;
        return total;
    }

    public void CopyTo(IModuleState destination)
    {
        var d = (ThermalState)destination;
        d.Baths = Baths; d.Walls = Walls; d.KB = KB; d.Seed = Seed; d.EnvironmentTemperature = EnvironmentTemperature;
        d.BathEnergy = BathEnergy; d.WallEnergy = WallEnergy; d.WallImpulse = [.. WallImpulse]; d.Time = Time;
    }

    public IModuleState CreateEmptyLike() => new ThermalState();

    public void WriteSnapshot(ISnapshotWriter w) => w.Write("thermal", [Time, BathEnergy, WallEnergy, .. WallImpulse]);

    public void ReadSnapshot(ISnapshotReader r)
    {
        var a = r.ReadDoubles("thermal");
        if (a.Length != 3 + WallImpulse.Length) throw new InvalidDataException("容器の数がシーンと合いません");
        Time = a[0]; BathEnergy = a[1]; WallEnergy = a[2];
        for (int k = 0; k < WallImpulse.Length; k++) WallImpulse[k] = a[3 + k];
    }

    public void Dispose() { }
}

public sealed class ThermalStepper : IModuleStepper
{
    public double MaxStableDt(IModuleState s) => double.PositiveInfinity;
    public void Step(IModuleState s, StepContext ctx) => ((ThermalState)s).Time += ctx.Dt;
}
