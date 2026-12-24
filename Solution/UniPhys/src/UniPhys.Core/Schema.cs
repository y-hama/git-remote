using System.Collections.Immutable;

namespace UniPhys.Core;

public enum SceneScale { Micro, Normal, Macro }

public readonly record struct LocalizedText(string Ja, string En);

public enum Dimension { None, Length, Velocity, AngularVelocity, Density, Stress, Angle, Mass, Energy, Viscosity, Temperature, Pressure, Conductivity, HeatCapacity, HeatTransfer, Expansion, LatentHeat, Volume, Acceleration, MagneticField, Resistivity, Voltage, Current, ElectricField, Frequency, Power, ElectricConductivity, Time, Charge, Force, Torque, AngularDamping, LinearDamping }

/// <summary>画面に出す単位。表示値 = SI 値 / SiPerUnit。</summary>
public readonly record struct DisplayUnit(string Symbol, double SiPerUnit);

public static class Units
{
    /// <summary>質量 1 kg あたりの、重力半径 GM/c² [m]。</summary>
    public const double GravitationalRadius = 6.6743e-11 / (299_792_458.0 * 299_792_458.0);

    /// <summary>スケールの代表長さ [m]。寸法の既定値に使う。</summary>
    public static double CharacteristicLength(SceneScale scale) => scale switch
    {
        SceneScale.Micro => 1e-9,
        SceneScale.Normal => 1,
        _ => 1e9,
    };

    public static DisplayUnit Display(Dimension dimension, SceneScale scale) => (dimension, scale) switch
    {
        (Dimension.Length, SceneScale.Micro) => new("nm", 1e-9),
        (Dimension.Length, SceneScale.Macro) => new("km", 1e3),
        (Dimension.Length, _) => new("m", 1),
        (Dimension.Velocity, SceneScale.Macro) => new("km/s", 1e3),
        (Dimension.Velocity, _) => new("m/s", 1),
        (Dimension.AngularVelocity, _) => new("rad/s", 1),
        (Dimension.Density, _) => new("kg/m³", 1),
        (Dimension.Stress, _) => new("Pa", 1),
        (Dimension.Mass, SceneScale.Micro) => new("u", 1.66053906660e-27),
        (Dimension.Mass, _) => new("kg", 1),
        (Dimension.Viscosity, _) => new("Pa·s", 1),
        (Dimension.Energy, SceneScale.Micro) => new("eV", 1.602176634e-19),
        (Dimension.Temperature, _) => new("K", 1),
        (Dimension.Conductivity, _) => new("W/(m·K)", 1),
        (Dimension.HeatCapacity, _) => new("J/(kg·K)", 1),
        (Dimension.HeatTransfer, _) => new("W/(m²·K)", 1),
        (Dimension.Expansion, _) => new("1/K", 1),
        (Dimension.LatentHeat, _) => new("J/kg", 1),
        (Dimension.Volume, _) => new("m³", 1),
        (Dimension.Acceleration, _) => new("m/s²", 1),
        (Dimension.MagneticField, _) => new("T", 1),
        (Dimension.Resistivity, _) => new("Ω·m", 1),
        (Dimension.Voltage, _) => new("V", 1),
        (Dimension.Current, _) => new("A", 1),
        (Dimension.ElectricField, _) => new("V/m", 1),
        (Dimension.Frequency, _) => new("Hz", 1),
        (Dimension.Power, _) => new("W", 1),
        (Dimension.Time, _) => new("s", 1),
        (Dimension.Charge, _) => new("C", 1),
        (Dimension.Force, _) => new("N", 1),
        (Dimension.Torque, _) => new("N·m", 1),
        (Dimension.AngularDamping, _) => new("N·m·s", 1),
        (Dimension.LinearDamping, _) => new("N·s/m", 1),
        (Dimension.ElectricConductivity, _) => new("S/m", 1),
        (Dimension.Pressure, SceneScale.Micro) => new("MPa", 1e6),
        (Dimension.Pressure, _) => new("Pa", 1),
        (Dimension.Energy, _) => new("J", 1),
        (Dimension.Angle, _) => new("°", Math.PI / 180),
        _ => new("", 1),
    };
}

public enum PropertyType { Real, Choice, Vector, Color, Reference, File }

/// <summary>特性の値。型ごとに1つの record を持つ。</summary>
public abstract record PropertyValue
{
    public sealed record Real(double Value) : PropertyValue;
    /// <summary>選択肢のキー、またはファイルのパス。</summary>
    public sealed record Text(string Value) : PropertyValue;
    /// <summary>ベクトル、または線形 RGB の色。</summary>
    public sealed record Vector(Vector3D Value) : PropertyValue;
    public sealed record Reference(Guid? Value) : PropertyValue;
}

public sealed record ChoiceOption(string Key, LocalizedText Name)
{
    /// <summary>この特性を持つオブジェクトだけが選べる。null なら、どれでも選べる。</summary>
    public string? Needs { get; init; }
    /// <summary>この特性のどれかを持つオブジェクトは選べない。</summary>
    public ImmutableArray<string> Excludes { get; init; } = [];

    public bool IsOpenTo(SceneObject node) => (Needs is null || node.Trait(Needs) is not null) && Excludes.All(t => node.Trait(t) is null);
}

public sealed record PropertyDefinition(string Key, PropertyType Type, LocalizedText Name, LocalizedText Description)
{
    public Dimension Dimension { get; init; }
    public double Min { get; init; } = double.NegativeInfinity;
    public double Max { get; init; } = double.PositiveInfinity;
    /// <summary>true なら Min と等しい値を許さない（半径 0 など）。</summary>
    public bool ExclusiveMin { get; init; }
    public bool RequiresReset { get; init; }
    /// <summary>実行中でも値を変えられる。見え方だけに関わる項目と、関節のモーターの項目。特性の全体がそうなら、特性のほうに書く。</summary>
    public bool EditableWhileRunning { get; init; }
    /// <summary>次元ごとの単位の代わりに使う単位。</summary>
    public DisplayUnit? Unit { get; init; }
    public DisplayUnit Display(SceneScale scale) => Unit ?? Units.Display(Dimension, scale);
    public ImmutableArray<ChoiceOption> Options { get; init; } = [];
    /// <summary>参照する物を選んでいない時に出す文言。null なら「なし」。</summary>
    public LocalizedText? Empty { get; init; }
    /// <summary>この項目が意味を持つ条件。同じ特性の選択項目が意味を持ち、いずれかの値である時。</summary>
    public (string Key, ImmutableArray<string> Values)? VisibleWhen { get; init; }
    public required Func<SceneScale, PropertyValue> Default { get; init; }
    /// <summary>この項目が書かれていないファイルを読む時の値。null なら Default。既定を変えても、保存済みのシーンの動きを変えないために使う。</summary>
    public PropertyValue? WhenMissing { get; init; }
}

public sealed record TraitDefinition(string Key, LocalizedText Name, ImmutableArray<PropertyDefinition> Properties)
{
    public ImmutableHashSet<SceneScale> Scales { get; init; } = [.. Enum.GetValues<SceneScale>()];
    /// <summary>この特性を持つオブジェクトは物理状態に関わる。</summary>
    public bool IsPhysical { get; init; }
    /// <summary>見え方だけに関わり、実行中でも値を変えられる。</summary>
    public bool EditableWhileRunning { get; init; }

    public PropertyDefinition? Find(string key) => Properties.FirstOrDefault(p => p.Key == key);
    public Trait CreateDefault(SceneScale scale) =>
        new(Key, Properties.ToImmutableSortedDictionary(p => p.Key, p => p.Default(scale), StringComparer.Ordinal));
}

public static class TraitKeys
{
    public const string Jet = "jet", Shape = "shape", Appearance = "appearance", Light = "light", Camera = "camera", Dynamics = "dynamics", Heat = "heat", Electromagnetism = "electromagnetism", Particles = "particles", Container = "container", Wave = "wave", Potential = "potential", Gas = "gas", BlackHole = "blackHole", FieldSlice = "fieldSlice", Stars = "stars", Universe = "universe", Merger = "merger", NeutronStar = "neutronStar", StarPair = "starPair", GasStar = "gasStar", Joint = "joint", Plasma = "plasma";
}

public static class SchemaCatalog
{
    /// <summary>「力学」の「変形」ごとの、ヤング率の既定値 [Pa]。</summary>
    /// <remarks>
    /// 剛体と動かない物は、硬さを無限大とする解き方なので、硬い材料の値にする。衝突ではヤング率の比が効き、
    /// ゴム並みの物と硬い物が混ざると、ばねの計算の繰り返しが大きく増える。弾性体はゴム並みにする（硬いほど時間刻みが短くなる）。
    /// </remarks>
    public static double DefaultYoung(string model) => model == "elastic" ? 1e6 : 1e11;
    public static readonly ImmutableArray<TraitDefinition> Traits =
    [
        new(TraitKeys.Shape, new("形状", "Shape"),
        [
            Choice("kind", new("種類", "Kind"), new("物体の形", "Shape of the object"), true, "sphere",
                new("sphere", new("球", "Sphere")), new("box", new("直方体", "Box")),
                new("cylinder", new("円柱", "Cylinder")), new("cone", new("円錐", "Cone")),
                new("torus", new("トーラス", "Torus")), new("mesh", new("メッシュ", "Mesh"))),
            Length("radius", new("半径", "Radius"), new("球、または底面の半径", "Radius of the sphere or base"), 0.5, "sphere", "cylinder", "cone"),
            new("size", PropertyType.Vector, new("辺の長さ", "Size"), new("X・Y・Z 方向の長さ", "Length along X, Y and Z"))
            {
                Dimension = Dimension.Length, Min = 0, ExclusiveMin = true, RequiresReset = true,
                VisibleWhen = ("kind", ["box"]),
                Default = s => new PropertyValue.Vector(Vector3D.One * Units.CharacteristicLength(s)),
            },
            Length("height", new("高さ", "Height"), new("Z 方向の長さ", "Length along Z"), 1, "cylinder", "cone"),
            Length("majorRadius", new("大半径", "Major radius"), new("中心から管の中心までの距離", "Distance from the center to the tube center"), 0.5, "torus"),
            Length("minorRadius", new("小半径", "Minor radius"), new("管の半径。大半径より小さくする", "Tube radius; must be smaller than the major radius"), 0.2, "torus"),
            new("file", PropertyType.File, new("メッシュファイル", "Mesh file"), new("STL または OBJ", "STL or OBJ"))
            {
                RequiresReset = true, VisibleWhen = ("kind", ["mesh"]),
                Default = _ => new PropertyValue.Text(""),
            },
        ]) { IsPhysical = true },

        new(TraitKeys.Appearance, new("外観", "Appearance"),
        [
            Choice("material", new("光の通し方", "Light passage"), new("透明な物体では、光が表面で屈折し、一部は反射する", "Light is refracted at the surface of a transparent object and partly reflected"), false, "opaque",
                new("opaque", new("不透明", "Opaque")), new("clear", new("透明（水、ガラスなど）", "Transparent (water, glass)"))),
            Color("color", new(0.8, 0.8, 0.8)) with { VisibleWhen = ("material", ["opaque"]) },
            new("index", PropertyType.Real, new("屈折率", "Refractive index"), new("真空に対する値。水は 1.333、ガラスは約 1.5、ダイヤモンドは 2.42", "Relative to vacuum; 1.333 for water, about 1.5 for glass and 2.42 for diamond"))
            {
                Min = 1, Max = 4, VisibleWhen = ("material", ["clear"]), Default = _ => new PropertyValue.Real(1.333),
            },
            new("transmission", PropertyType.Color, new("1 m 進んだ後に残る光", "Light left after 1 m"), new("透明な物体の中で吸収されずに残る、赤・緑・青の割合。初めの値は純水。厚さとともに指数で減る", "Share of red, green and blue not absorbed inside the object; pure water by default. Falls exponentially with thickness"))
            {
                VisibleWhen = ("material", ["clear"]), Default = _ => new PropertyValue.Vector(new(0.74, 0.94, 0.99)),
            },
        ]),

        new(TraitKeys.Light, new("照明", "Light"),
        [
            Choice("kind", new("種類", "Kind"), new("物理には影響しない照明", "Light that does not affect physics"), false, "point",
                new("point", new("点", "Point")),
                new("area", new("面（物体の形のまま光る）", "Area (the whole surface shines)")) { Needs = TraitKeys.Shape, Excludes = [TraitKeys.Particles, TraitKeys.Wave, TraitKeys.Potential] },
                new("directional", new("平行光（−Z 方向）", "Directional (along −Z)"))),
            Color("color", Vector3D.One),
            new("intensity", PropertyType.Real, new("強さ", "Intensity"), new("点は代表長さの5倍（ノーマルでは 5 m）離れた面での明るさで、距離の2乗に反比例する。面が出す光の合計は、同じ強さの点と同じ。平行光は距離によらない", "Point: brightness at five characteristic lengths (5 m at normal scale), falling with the square of distance. Area: emits the same total light as a point of the same intensity. Directional: independent of distance"))
            {
                Min = 0, Max = 1000, Default = _ => new PropertyValue.Real(1),
            },
        ]),

        new(TraitKeys.Camera, new("カメラ", "Camera"),
        [
            new("fov", PropertyType.Real, new("画角", "Field of view"), new("短辺方向の視野角", "Angle along the shorter side"))
            {
                Dimension = Dimension.Angle, Min = Math.PI / 180, Max = 170 * Math.PI / 180,
                Default = _ => new PropertyValue.Real(Math.PI / 4),
            },
            Choice("follow", new("見る方向", "Viewing direction"), new("カメラが向く方向の決め方", "How the camera direction is determined"), false, "attitude",
                new("attitude", new("自分の軸", "Own axis")), new("lookAt", new("オブジェクトを注視", "Look at an object")),
                new("point", new("点を注視", "Look at a point"))),
            Choice("axis", new("向く軸", "Axis"), new("このオブジェクトの軸。オブジェクトを回すと、カメラの向きも変わる", "Axis of this object; rotating the object turns the camera"), false, "+y",
                new("+x", new("+X（赤）", "+X (red)")), new("-x", new("−X（赤の逆）", "−X (opposite of red)")),
                new("+y", new("+Y（緑）", "+Y (green)")), new("-y", new("−Y（緑の逆）", "−Y (opposite of green)")),
                new("+z", new("+Z（青）", "+Z (blue)")), new("-z", new("−Z（青の逆）", "−Z (opposite of blue)")))
                with { VisibleWhen = ("follow", ["attitude"]) },
            new("target", PropertyType.Reference, new("注視対象", "Target"), new("常に画面の中心に置く対象。選ぶまでは自分の軸に従う", "Object kept at the center of the view; the own axis is used until one is chosen"))
            {
                VisibleWhen = ("follow", ["lookAt"]), Default = _ => new PropertyValue.Reference(null),
            },
            new("point", PropertyType.Vector, new("注視点", "Point"), new("常に画面の中心に置く点（ワールド座標）", "Point kept at the center of the view (world coordinates)"))
            {
                Dimension = Dimension.Length, VisibleWhen = ("follow", ["point"]), Default = _ => new PropertyValue.Vector(Vector3D.Zero),
            },
            Choice("monitor", new("映像を並べる", "Show picture"), new("このカメラの映像を、描画領域の右下にいつも出す", "Always show the picture of this camera at the lower right of the view"), false, "off",
                new("off", new("しない", "Off")), new("on", new("する", "On"))),
            Pixels("width", new("映像の横の画素数", "Picture width"), 320),
            Pixels("height", new("映像の縦の画素数", "Picture height"), 240),
        ]) { EditableWhileRunning = true },

        new(TraitKeys.Dynamics, new("力学", "Dynamics"),
        [
            new("density", PropertyType.Real, new("密度", "Density"), new("変形していない時の密度", "Density when undeformed"))
            {
                Dimension = Dimension.Density, Min = 0, ExclusiveMin = true, RequiresReset = true,
                Default = _ => new PropertyValue.Real(1000),
            },
            Choice("model", new("変形", "Deformation"), new("剛体は、硬さを無限大とした極限として解く。動かない物体は、さらに質量も無限大とした極限。流体は縮まない液体で、形状は時刻0に液体がある所を表す。自動では、硬さ、重さ、ぶつかる速さから見込まれる変形が大きさの1%より小さい物体を、剛体として解く", "A rigid body is the limit of infinite stiffness; a fixed one is also the limit of infinite mass. A fluid is an incompressible liquid that fills the shape at time 0. Automatic treats a body as rigid when its expected deformation is below 1% of its size"), true, "rigid",
                new("auto", new("自動", "Automatic")), new("elastic", new("弾性体", "Elastic")), new("rigid", new("剛体", "Rigid")), new("fixed", new("動かない（床や壁）", "Fixed (floor or wall)")),
                new("fluid", new("流体（水など）", "Fluid (such as water)"))) with { WhenMissing = new PropertyValue.Text("auto") },
            new("young", PropertyType.Real, new("ヤング率", "Young's modulus"), new("引っ張りに対する硬さ。ゴムは約 1e6、鋼は約 2e11。「変形」を切り替えると、既定値のままの時は、切り替えた先の既定値（弾性体は 1e6、ほかは 1e11）になる", "Stiffness against stretching; about 1e6 for rubber and 2e11 for steel. Changing the deformation replaces an untouched default with that of the new choice (1e6 for elastic, 1e11 otherwise)"))
            {
                Dimension = Dimension.Stress, Min = 0, ExclusiveMin = true, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed"]),
                Default = _ => new PropertyValue.Real(DefaultYoung("rigid")), WhenMissing = new PropertyValue.Real(1e6),
            },
            new("poisson", PropertyType.Real, new("ポアソン比", "Poisson's ratio"), new("引っ張った時に横へ縮む割合", "Sideways contraction when stretched"))
            {
                Min = 0, Max = 0.49, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed"]),
                Default = _ => new PropertyValue.Real(0.3),
            },
            new("viscosity", PropertyType.Real, new("粘性率", "Viscosity"), new("流れにくさ。20 ℃ の水は約 0.001、食用油は約 0.07、蜂蜜は約 10", "Resistance to flow; about 0.001 for water at 20 °C, 0.07 for cooking oil and 10 for honey"))
            {
                Dimension = Dimension.Viscosity, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["fluid"]), Default = _ => new PropertyValue.Real(0.001),
            },
            new("thickening", PropertyType.Real, new("粘りが10倍になる冷え方", "Cooling that thickens tenfold"), new("この温度だけ冷えると、粘性率が10倍になり、温まると減る。「粘性率」は「熱」の特性の「初めの温度」での値になる。溶岩は約 60 K、溶けたガラスは約 150 K、蜂蜜は約 20 K。0 なら温度で変わらない", "Cooling by this much makes the fluid ten times as viscous, and warming reverses it. The viscosity is the value at the initial temperature of the Heat trait. About 60 K for lava, 150 K for molten glass and 20 K for honey; 0 for no change"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["fluid"]), Default = _ => new PropertyValue.Real(0),
            },
            new("expansion", PropertyType.Real, new("温まった時の膨張率", "Thermal expansion"), new("1 K 温まった時に体積が増える割合。「熱」の特性を付けると、温かい所が浮いて対流が起きる。水は 20 ℃ で約 0.0002、60 ℃ で約 0.0005", "Growth in volume per kelvin. With the Heat trait, warm fluid rises and convects. About 0.0002 for water at 20 °C and 0.0005 at 60 °C"))
            {
                Dimension = Dimension.Expansion, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["fluid"]), Default = _ => new PropertyValue.Real(2.07e-4),
            },
            new("friction", PropertyType.Real, new("摩擦係数", "Friction coefficient"), new("触れた相手との幾何平均を使う。静止と動の区別はしない。鋼どうしは約 0.6、氷の上は約 0.05", "Combined with the other body by the geometric mean; static and kinetic are equal. About 0.6 for steel on steel, 0.05 on ice"))
            {
                Min = 0, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed"]), Default = _ => new PropertyValue.Real(0.3),
            },
            new("restitution", PropertyType.Real, new("反発係数", "Restitution"), new("ぶつかった後の速さ ÷ 前の速さ。1 ならエネルギーを失わない", "Speed after an impact ÷ speed before; 1 loses no energy"))
            {
                Min = 0, Max = 1, RequiresReset = true, VisibleWhen = ("model", ["auto", "rigid", "fixed"]), Default = _ => new PropertyValue.Real(0.8),
            },
            new("charge", PropertyType.Real, new("電荷", "Charge"), new("帯電した物体どうしは、材質によらず、同じ符号なら退け合い、逆なら引き合う。電荷は物体の中に一様に分布するとみなす。こすった風船は約 1e-7、静電気の実験の大きな球で約 1e-5", "Charged bodies repel if the signs are equal and attract otherwise, whatever they are made of; uniform inside the body. About 1e-7 for a rubbed balloon and 1e-5 for a large laboratory sphere"))
            {
                Dimension = Dimension.Charge, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed"]), Default = _ => new PropertyValue.Real(0),
            },
            Choice("support", new("支え", "Support"), new("支点で留めると、その点のまわりにだけ回る。「一体」グループの中に支点が2つあれば、2点を結ぶ軸のまわりに回る", "A pivot keeps one point in place so the body only turns about it. Two pivots in a unified group make an axis"), true, "free",
                new("free", new("なし", "None")), new("pivot", new("支点で留める", "Pivot"))) with { VisibleWhen = ("model", ["auto", "rigid"]) },
            new("pivot", PropertyType.Vector, new("支点の位置", "Pivot position"), new("このオブジェクトの中心から見た位置（オブジェクトの軸に沿う）", "Measured from the center of this object along its own axes"))
            {
                Dimension = Dimension.Length, RequiresReset = true, VisibleWhen = ("support", ["pivot"]), Default = _ => new PropertyValue.Vector(Vector3D.Zero),
            },
            InitialVector("velocity", new("初速度", "Initial velocity"), Dimension.Velocity) with { VisibleWhen = ("model", ["auto", "elastic", "rigid", "fluid"]) },
            InitialVector("angularVelocity", new("初期角速度", "Initial angular velocity"), Dimension.AngularVelocity) with { VisibleWhen = ("model", ["auto", "elastic", "rigid"]) },
            new("thrust", PropertyType.Vector, new("推力による加速度", "Acceleration by thrust"), new("ワールド軸で、一定の力で押し続ける時の、力 ÷ 質量。光速に近づくほど、速くなりにくい。0 でない物があるシーンは特殊相対論で解き、重力は省く", "Force ÷ mass along the world axes, applied steadily. The closer to the speed of light, the less the speed grows. Scenes using it are solved with special relativity, without gravity"))
            {
                Dimension = Dimension.Acceleration, RequiresReset = true, VisibleWhen = ("model", ["auto", "rigid"]), Default = _ => new PropertyValue.Vector(Vector3D.Zero),
            },
            Choice("trail", new("通った道", "Trail"), new("重力で回り合う天体が通った所に、小さな点を残す。軌道の向きが回る様子が分かる。ほかの物体では何も残らない", "Leaves small dots along the path of bodies orbiting by gravity, showing how the orbit turns; other bodies leave nothing"), true, "none",
                new("none", new("残さない", "None")), new("dots", new("点で残す", "Dots"))) with { VisibleWhen = ("model", ["auto", "rigid"]) },
        ]) { IsPhysical = true, Scales = [SceneScale.Normal, SceneScale.Macro] },

        new(TraitKeys.Joint, new("関節", "Joint"),
        [
            Choice("kind", new("種類", "Kind"), new("ちょうつがいは、このオブジェクトの Z 軸のまわりにだけ回る（ひじ、ひざ、車輪）。玉は、どの向きにも回る（肩、股）。スライドは、Z 軸に沿ってだけ動く（ピストン、引き出し）", "A hinge turns only about the Z axis of this object (elbow, knee, wheel). A ball turns in every direction (shoulder, hip). A slider moves only along the Z axis (piston, drawer)"), true, "hinge",
                new("hinge", new("ちょうつがい（ひじ、車輪）", "Hinge (elbow, wheel)")), new("ball", new("玉（肩）", "Ball (shoulder)")), new("slide", new("スライド（ピストン）", "Slider (piston)"))),
            Joined("first", new("つなぐ物 1", "Object 1")),
            Joined("second", new("つなぐ物 2", "Object 2")),
            Choice("fix", new("フィックス", "Fix"), new("再生前に物を動かした時の動き方。入れると、つないだ物も、この関節の向きと範囲に従って一緒に動き、範囲の外には動かない。再生中の動きは変わらない", "How objects move when you place them before playing. When on, the joined objects move together, only the way this joint allows and never past its range. The simulation itself is not affected"), false, "off",
                new("off", new("切（別々に動かせる）", "Off (move separately)")), new("on", new("入（つないだ物も一緒に動く）", "On (joined objects move together)"))),
            new("turnStart", PropertyType.Real, new("時刻0の角度", "Angle at time 0"), new("動く範囲とモーターの角度を測る 0° から見た、時刻0の角度。フィックスを入れていれば、書き換えるとつないだ物が回る", "Angle at time 0 measured from the 0° of the range and the motor. With Fix on, changing it turns the joined object"))
            {
                Dimension = Dimension.Angle, RequiresReset = true, VisibleWhen = ("kind", ["hinge"]), Default = _ => new PropertyValue.Real(0),
            },
            new("shiftStart", PropertyType.Real, new("時刻0の位置", "Position at time 0"), new("動く範囲とモーターの位置を測る 0 から見た、時刻0の位置。フィックスを入れていれば、書き換えるとつないだ物が動く", "Position at time 0 measured from the 0 of the range and the motor. With Fix on, changing it moves the joined object"))
            {
                Dimension = Dimension.Length, RequiresReset = true, VisibleWhen = ("kind", ["slide"]), Default = _ => new PropertyValue.Real(0),
            },
            // 玉の向きは3つの角度では分かりにくいので、画面には出さない。物を動かすと決まる。
            new("lean", PropertyType.Vector, new("時刻0の傾き", "Tilt at time 0"), new("つないだ時の向きからの、つなぐ物 2 の回転（軸 × 角度、関節の座標）", "Rotation of object 2 from its joined direction (axis × angle, in joint coordinates)"))
            {
                Dimension = Dimension.Angle, RequiresReset = true, VisibleWhen = ("kind", []), Default = _ => new PropertyValue.Vector(Vector3D.Zero),
            },
            Choice("turnRange", new("動く範囲", "Range"), new("つないだ時の向きを 0° とする。今の向きは「時刻0の角度」", "The angle when joined is 0°; see Angle at time 0 for the current one"), true, "free",
                new("free", new("限らない", "Unlimited")), new("limited", new("限る", "Limited"))) with { VisibleWhen = ("kind", ["hinge"]) },
            new("low", PropertyType.Real, new("回る範囲の下の端", "Lowest angle"), new("Z 軸の先から見て、つなぐ物 2 が時計回りに動ける角度。0 以下にする", "How far object 2 may turn clockwise seen from the tip of the Z axis; 0 or less"))
            {
                Dimension = Dimension.Angle, Min = -4 * Math.PI, Max = 0, RequiresReset = true, VisibleWhen = ("turnRange", ["limited"]), Default = _ => new PropertyValue.Real(-Math.PI / 4),
            },
            new("high", PropertyType.Real, new("回る範囲の上の端", "Highest angle"), new("Z 軸の先から見て、つなぐ物 2 が反時計回りに動ける角度。0 以上にする", "How far object 2 may turn counterclockwise seen from the tip of the Z axis; 0 or more"))
            {
                Dimension = Dimension.Angle, Min = 0, Max = 4 * Math.PI, RequiresReset = true, VisibleWhen = ("turnRange", ["limited"]), Default = _ => new PropertyValue.Real(Math.PI / 4),
            },
            Choice("coneRange", new("動く範囲", "Range"), new("Z 軸が、つないだ時の向きから傾ける角度。ねじれは限らない", "How far the Z axis may tilt from its direction when joined; twisting is not limited"), true, "free",
                new("free", new("限らない", "Unlimited")), new("limited", new("限る", "Limited"))) with { VisibleWhen = ("kind", ["ball"]) },
            new("cone", PropertyType.Real, new("傾く角度の上限", "Largest tilt"), new("どの向きにも、この角度まで傾く", "The same in every direction"))
            {
                Dimension = Dimension.Angle, Min = Math.PI / 180, Max = Math.PI * 179 / 180, RequiresReset = true, VisibleWhen = ("coneRange", ["limited"]), Default = _ => new PropertyValue.Real(Math.PI / 4),
            },
            Choice("shiftRange", new("動く範囲", "Range"), new("つないだ時の位置を 0 とする。今の位置は「時刻0の位置」", "The position when joined is 0; see Position at time 0 for the current one"), true, "free",
                new("free", new("限らない", "Unlimited")), new("limited", new("限る", "Limited"))) with { VisibleWhen = ("kind", ["slide"]) },
            new("near", PropertyType.Real, new("動く範囲の下の端", "Lowest position"), new("つなぐ物 2 が、Z 軸と逆の向きに動ける距離。0 以下にする", "How far object 2 may move against the Z axis; 0 or less"))
            {
                Dimension = Dimension.Length, Max = 0, RequiresReset = true, VisibleWhen = ("shiftRange", ["limited"]), Default = _ => new PropertyValue.Real(-0.5),
            },
            new("far", PropertyType.Real, new("動く範囲の上の端", "Highest position"), new("つなぐ物 2 が、Z 軸の向きに動ける距離。0 以上にする", "How far object 2 may move along the Z axis; 0 or more"))
            {
                Dimension = Dimension.Length, Min = 0, RequiresReset = true, VisibleWhen = ("shiftRange", ["limited"]), Default = _ => new PropertyValue.Real(0.5),
            },
            Choice("turnMotor", new("モーター", "Motor"), new("軸を回す力の与え方。どれも、つなぐ物 1 と 2 に逆向きの力を加える。再生中にも変えられる", "How the axis is driven; objects 1 and 2 are always pushed in opposite directions. Can be changed while running"), false, "off",
                new("off", new("なし", "None")), new("on", new("速さを決める", "Set speed")), new("place", new("角度を決める", "Set angle")), new("swing", new("往復させる", "Swing back and forth")), new("push", new("トルクを決める", "Set torque"))) with { VisibleWhen = ("kind", ["hinge"]), EditableWhileRunning = true },
            Drive("speed", new("モーターの速さ", "Motor speed"), new("つなぐ物 1 から見た、つなぐ物 2 の速さ。正なら、Z 軸の先から見て反時計回り。0 なら、その場で止めるブレーキになる", "Speed of object 2 relative to object 1; positive is counterclockwise seen from the tip of the Z axis. 0 makes it a brake"),
                Dimension.AngularVelocity, Math.PI, "turnMotor", "on"),
            Drive("angle", new("目指す角度", "Target angle"), new("つないだ時の角度を 0° とする。着いた後は、その角度を保つ", "The angle when joined is 0°; held once reached"), Dimension.Angle, 0, "turnMotor", "place") with { Min = -4 * Math.PI, Max = 4 * Math.PI },
            Drive("middle", new("往復の中心", "Middle of the swing"), new("つないだ時の角度を 0° とする", "The angle when joined is 0°"), Dimension.Angle, 0, "turnMotor", "swing") with { Min = -4 * Math.PI, Max = 4 * Math.PI },
            Drive("reach", new("往復の幅", "Reach of the swing"), new("中心から端までの角度。負にすると、逆の向きから始まる", "Angle from the middle to an end; negative starts the other way"), Dimension.Angle, Math.PI / 6, "turnMotor", "swing") with { Min = -4 * Math.PI, Max = 4 * Math.PI },
            Drive("period", new("往復の周期", "Period of the swing"), new("1往復にかかる時間", "Time of one full swing"), Dimension.Time, 1, "turnMotor", "swing") with { Min = 0.01 },
            Drive("phase", new("往復の遅れ", "Delay of the swing"), new("1周期を 360° とした遅れ。周期の同じ関節どうしを、ずらして動かす時に使う", "Delay with one period as 360°, to stagger joints of the same period"), Dimension.Angle, 0, "turnMotor", "swing") with { Min = -2 * Math.PI, Max = 2 * Math.PI },
            Choice("sides", new("往復の仕方", "Shape of the swing"), new("片側だけにすると、残りの半周期は中心で止まる", "One side rests in the middle for the other half of the period"), false, "both",
                new("both", new("両側に振る", "Both sides")), new("one", new("片側だけに振る", "One side"))) with { VisibleWhen = ("turnMotor", ["swing"]), EditableWhileRunning = true },
            Drive("pace", new("速さの上限", "Largest speed"), new("目指す角度まで動く時の、最も速い速さ", "Fastest speed towards the target angle"), Dimension.AngularVelocity, 2 * Math.PI, "turnMotor", "place", "swing") with { Min = 0 },
            Drive("torque", new("モーターの強さ", "Motor torque"), new("出せるトルクの上限。足りなければ、速さや角度に届かない", "Largest torque; the speed or angle is not reached if it is too small"), Dimension.Torque, 100, "turnMotor", "on", "place", "swing") with { Min = 0 },
            Drive("applied", new("加えるトルク", "Applied torque"), new("正なら、つなぐ物 2 を、Z 軸の先から見て反時計回りに回す。速さは、抵抗と釣り合うまで上がる", "Positive turns object 2 counterclockwise seen from the tip of the Z axis; the speed rises until resistance balances it"), Dimension.Torque, 10, "turnMotor", "push"),
            Choice("shiftMotor", new("モーター", "Motor"), new("軸に沿って動かす力の与え方。どれも、つなぐ物 1 と 2 に逆向きの力を加える。再生中にも変えられる", "How the slider is driven; objects 1 and 2 are always pushed in opposite directions. Can be changed while running"), false, "off",
                new("off", new("なし", "None")), new("on", new("速さを決める", "Set speed")), new("place", new("位置を決める", "Set position")), new("push", new("力を決める", "Set force"))) with { VisibleWhen = ("kind", ["slide"]), EditableWhileRunning = true },
            Drive("shiftSpeed", new("モーターの速さ", "Motor speed"), new("つなぐ物 1 から見た、つなぐ物 2 の速さ。正なら Z 軸の向き。0 なら、その場で止めるブレーキになる", "Speed of object 2 relative to object 1; positive is along the Z axis. 0 makes it a brake"), Dimension.Velocity, 0.5, "shiftMotor", "on"),
            Drive("shiftTarget", new("目指す位置", "Target position"), new("つないだ時の位置を 0 とする。着いた後は、その位置を保つ", "The position when joined is 0; held once reached"), Dimension.Length, 0, "shiftMotor", "place"),
            Drive("shiftPace", new("速さの上限", "Largest speed"), new("目指す位置まで動く時の、最も速い速さ", "Fastest speed towards the target position"), Dimension.Velocity, 0.5, "shiftMotor", "place") with { Min = 0 },
            Drive("force", new("モーターの強さ", "Motor force"), new("出せる力の上限。足りなければ、速さや位置に届かない", "Largest force; the speed or position is not reached if it is too small"), Dimension.Force, 1000, "shiftMotor", "on", "place") with { Min = 0 },
            Drive("shiftApplied", new("加える力", "Applied force"), new("正なら、つなぐ物 2 を Z 軸の向きに押す", "Positive pushes object 2 along the Z axis"), Dimension.Force, 100, "shiftMotor", "push"),
            Choice("control", new("再生中の操作", "Operation while running"), new("描画領域の矢印キーや、操作のボタンで、モーターを動かす。操作の量（−1〜1）を、モーターの速さ、角度、往復の幅、トルクに掛ける", "Drives the motor with the arrow keys in the view or the control buttons. The input (−1 to 1) multiplies the speed, angle, reach or torque of the motor"), false, "none",
                new("none", new("しない", "None")), new("signed", new("する", "Yes")), new("size", new("する（逆の操作でも、同じ向きに動かす）", "Yes (same direction for opposite inputs)"))) with { VisibleWhen = ("kind", ["hinge", "slide"]), EditableWhileRunning = true },
            Drive("byDrive", new("前後の操作の効き", "Effect of forward / back"), new("前（↑）の操作でのモーターの割合。後ろ（↓）では逆になる", "Share of the motor for forward (↑); reversed for back (↓)"), Dimension.None, 1, "control", "signed", "size") with { Min = -1, Max = 1 },
            Drive("bySteer", new("左右の操作の効き", "Effect of left / right"), new("左（←）の操作でのモーターの割合。右（→）では逆になる。前後の分と足し合わせる", "Share of the motor for left (←); reversed for right (→). Added to the forward / back share"), Dimension.None, 0, "control", "signed", "size") with { Min = -1, Max = 1 },
            Drive("brake", new("ブレーキの強さ", "Brake torque"), new("ブレーキ（スペースキー）を操作した時に、回転を止めるトルクの上限。0 ならブレーキは無い", "Largest torque that stops the turning when the brake (space key) is used; 0 for no brake"), Dimension.Torque, 0, "kind", "hinge") with { Min = 0 },
            new("damping", PropertyType.Real, new("動きにくさ", "Damping"), new("回る速さに比例する抵抗。失った動きは熱になる", "Resistance proportional to the turning speed; the lost motion becomes heat"))
            {
                Dimension = Dimension.AngularDamping, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["hinge", "ball"]), Default = _ => new PropertyValue.Real(0),
            },
            new("shiftDamping", PropertyType.Real, new("動きにくさ", "Damping"), new("動く速さに比例する抵抗。失った動きは熱になる", "Resistance proportional to the speed; the lost motion becomes heat"))
            {
                Dimension = Dimension.LinearDamping, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["slide"]), Default = _ => new PropertyValue.Real(0),
            },
            Choice("contact", new("つないだ物どうし", "Joined objects"), new("関節の所では形が重なりやすいので、ふつうはすり抜けさせる。ほかの物とは、どちらでもぶつかる", "Shapes often overlap at a joint, so joined objects normally pass through each other. Both still collide with everything else"), true, "pass",
                new("pass", new("すり抜ける", "Pass through each other")), new("collide", new("ぶつかる", "Collide"))),
        ]) { IsPhysical = true, Scales = [SceneScale.Normal] },

        new(TraitKeys.Heat, new("熱", "Heat"),
        [
            new("temperature", PropertyType.Real, new("初めの温度", "Initial temperature"), new("時刻0の、物体の全体の温度。20 ℃ は 293.15 K", "Temperature of the whole body at time 0; 20 °C is 293.15 K"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, Default = _ => new PropertyValue.Real(293.15),
            },
            new("conductivity", PropertyType.Real, new("熱伝導率", "Thermal conductivity"), new("熱の伝わりやすさ。銅は約 400、鉄は約 80、ガラスは約 1、水は約 0.6、木は約 0.15", "About 400 for copper, 80 for iron, 1 for glass, 0.6 for water and 0.15 for wood"))
            {
                Dimension = Dimension.Conductivity, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(80),
            },
            new("capacity", PropertyType.Real, new("比熱", "Specific heat"), new("1 kg を 1 K 温めるのに要る熱。銅は約 385、鉄は約 450、ガラスは約 800、木は約 1700、水は約 4180", "Heat needed to warm 1 kg by 1 K: about 385 for copper, 450 for iron, 800 for glass, 1700 for wood and 4180 for water"))
            {
                Dimension = Dimension.HeatCapacity, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(450),
            },
            new("emissivity", PropertyType.Real, new("放射率", "Emissivity"), new("表面が熱を光として出す割合。真っ黒な物は 1、磨いた金属は約 0.05、0 なら出さない", "Share of heat radiated by the surface compared with a black body; about 0.05 for polished metal, 0 for none"))
            {
                Min = 0, Max = 1, RequiresReset = true, Default = _ => new PropertyValue.Real(0.9),
            },
            new("surroundings", PropertyType.Real, new("周りの温度", "Temperature of the surroundings"), new("物体を遠くで囲む壁と、触れている空気の温度", "Temperature of the distant walls and of the air around the body"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, Default = _ => new PropertyValue.Real(293.15),
            },
            new("transfer", PropertyType.Real, new("空気への伝わりやすさ", "Heat transfer to air"), new("表面から空気などへ逃げる熱。真空なら 0、静かな空気は約 5〜10、風は約 10〜100", "Heat carried off by air: 0 in vacuum, about 5 to 10 in still air and 10 to 100 in wind"))
            {
                Dimension = Dimension.HeatTransfer, Min = 0, RequiresReset = true, Default = _ => new PropertyValue.Real(0),
            },
            new("linearExpansion", PropertyType.Real, new("線膨張率", "Linear expansion"), new("1 K 温まった時に長さが伸びる割合。初めの温度を、力のかかっていない状態とし、「力学」のヤング率とポアソン比から、熱による変形と応力を求める。鋼は約 1.2e-5、銅は約 1.7e-5、ガラスは約 9e-6。0 なら求めない。流体には効かない", "Growth in length per kelvin; the initial temperature is free of stress, and the thermal deformation and stress follow from Young's modulus and Poisson's ratio. About 1.2e-5 for steel, 1.7e-5 for copper and 9e-6 for glass; 0 skips it. No effect on fluids"))
            {
                Dimension = Dimension.Expansion, Min = 0, RequiresReset = true, Default = _ => new PropertyValue.Real(0),
            },
            new("latent", PropertyType.Real, new("融解熱", "Heat of melting"), new("融ける温度の固体 1 kg を、すべて液体にするのに要る熱。氷は約 334000、ガリウムは約 80000。0 なら融けない。流体には効かない", "Heat that turns 1 kg of solid at its melting point into liquid: about 334000 for ice and 80000 for gallium. With 0 it never melts. No effect on fluids"))
            {
                Dimension = Dimension.LatentHeat, Min = 0, RequiresReset = true, Default = _ => new PropertyValue.Real(0),
            },
            new("melting", PropertyType.Real, new("融ける温度", "Melting point"), new("これより冷えると、同じ熱を出して固まる。氷は 273.15 K、ガリウムは 302.9 K", "Below it the liquid freezes and gives the heat back; 273.15 K for ice and 302.9 K for gallium"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, Default = _ => new PropertyValue.Real(273.15),
            },
        ]) { IsPhysical = true, Scales = [SceneScale.Normal] },

        new(TraitKeys.Gas, new("気体", "Gas"),
        [
            new("pressure", PropertyType.Real, new("初めの圧力", "Initial pressure"), new("形状（直方体か円柱）の中を満たす気体の圧力。1 気圧は 101325 Pa。形状の端を横切る物体は、すき間の無いピストンとして働く。中を見るには、外観を透明にする", "Pressure of the gas filling the shape, a box or cylinder; 1 atm is 101325 Pa. A body that crosses the edge of the shape acts as a tight piston. Make the appearance transparent to see inside"))
            {
                Dimension = Dimension.Pressure, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(101325),
            },
            new("temperature", PropertyType.Real, new("初めの温度", "Initial temperature"), new("押し縮めると上がり、広がると下がる", "Rises when the gas is compressed and falls when it expands"))
            {
                Dimension = Dimension.Temperature, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(293.15),
            },
            new("ratio", PropertyType.Real, new("比熱比", "Heat capacity ratio"), new("空気、窒素、酸素は 1.4、ヘリウムとアルゴンは 1.667、二酸化炭素は約 1.3。大きいほど、押し縮めた時に熱くなる", "1.4 for air, 1.667 for helium and argon, about 1.3 for carbon dioxide; the larger, the hotter it gets when compressed"))
            {
                Min = 1.01, Max = 1.667, RequiresReset = true, Default = _ => new PropertyValue.Real(1.4),
            },
            new("outside", PropertyType.Real, new("外の圧力", "Pressure outside"), new("ピストンを反対側から押す空気の圧力。真空なら 0", "Pressure of the air on the other side of the piston; 0 for vacuum"))
            {
                Dimension = Dimension.Pressure, Min = 0, RequiresReset = true, Default = _ => new PropertyValue.Real(101325),
            },
        ]) { IsPhysical = true, Scales = [SceneScale.Normal] },

        new(TraitKeys.Stars, new("星の集まり", "Stars"),
        [
            Choice("kind", new("種類", "Kind"), new("星団では、星がばらばらな向きに飛び交ってつり合う。銀河の円盤では、星がそろって回り、まわりを暗黒物質が包む。円盤の面は Z 軸（青）に垂直", "In a cluster stars fly in all directions in balance. In a galactic disk they turn together inside a halo of dark matter; the disk is perpendicular to the Z axis (blue)"), true, "cluster",
                new("cluster", new("星団", "Star cluster")), new("disk", new("銀河の円盤", "Galactic disk"))),
            new("mass", PropertyType.Real, new("全体の質量", "Total mass"), new("暗黒物質も含む。球状星団は太陽の約 10 万倍、天の川銀河は約 1 兆倍", "Including dark matter; about 1e5 suns for a globular cluster and 1e12 for the Milky Way"))
            {
                Dimension = Dimension.Mass, Unit = new("M☉", StarField.Sun), Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(1e5 * StarField.Sun),
            },
            new("radius", PropertyType.Real, new("半分の星が入る半径", "Radius holding half the stars"), new("1光年は約 9.46×10¹² km。球状星団は約 10 光年、天の川銀河は約 1.5 万光年", "One light-year is about 9.46×10¹² km; about 10 light-years for a globular cluster and 15,000 for the Milky Way"))
            {
                Dimension = Dimension.Length, Unit = new("光年 (ly)", StarField.LightYear), Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(10 * StarField.LightYear),
            },
            new("count", PropertyType.Real, new("点の数", "Number of points"), new("本物の星より少ない時は、1つの点が多くの星をまとめて表す。計算の時間は、数の2乗に比例する", "With fewer points than real stars, each stands for many stars. The computing time grows with the square of the number"))
            {
                Min = 2, Max = 200_000, RequiresReset = true, Default = _ => new PropertyValue.Real(3000),
            },
            new("dark", PropertyType.Real, new("暗黒物質の割合", "Share of dark matter"), new("全体の質量のうち、光らず、重力だけを及ぼす物の割合。円盤を包む球の形に広がる。画面には描かない", "Share of the mass that does not shine and acts only by gravity. It surrounds the disk and is not drawn"))
            {
                Min = 0, Max = 0.99, RequiresReset = true, VisibleWhen = ("kind", ["disk"]), Default = _ => new PropertyValue.Real(0.8),
            },
            InitialVector("velocity", new("初速度", "Initial velocity"), Dimension.Velocity),
        ]) { IsPhysical = true, Scales = [SceneScale.Macro] },

        new(TraitKeys.GasStar, new("気体の星", "Star of gas"),
        [
            new("mass", PropertyType.Real, new("質量", "Mass"), new("太陽を 1 とする。「ブラックホール」を付けた物があれば、その重力の中を動く。ブラックホールの 100 分の 1 より軽くする", "In units of the Sun. The star moves in the gravity of an object with the Black hole trait, which must be at least 100 times heavier"))
            {
                Dimension = Dimension.Mass, Unit = new("M☉", StarField.Sun), Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(StarField.Sun),
            },
            new("radius", PropertyType.Real, new("半径", "Radius"), new("太陽を 1 とする（約 70 万 km）。中の密度と圧力は、自分の重力とつり合うように決まる", "In units of the Sun (about 700,000 km). The density and pressure inside follow from balance with its own gravity"))
            {
                Dimension = Dimension.Length, Unit = new("R☉", GasStar.Sun), Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(GasStar.Sun),
            },
            InitialVector("velocity", new("初速度", "Initial velocity"), Dimension.Velocity) with { VisibleWhen = null },
            InitialVector("angularVelocity", new("自転の角速度", "Angular velocity"), Dimension.AngularVelocity) with { VisibleWhen = null },
            new("count", PropertyType.Real, new("粒の数", "Number of grains"), new("星の気体を表す粒の数。多いほど、細い流れまで正確で、遅い。計算の時間は、多い時は数の2乗に比例する", "Grains that carry the gas. More of them resolve thinner streams and take longer; the time grows with the square of a large number"))
            {
                Min = 500, Max = 50_000, RequiresReset = true, Default = _ => new PropertyValue.Real(5000),
            },
        ]) { IsPhysical = true, Scales = [SceneScale.Macro] },

        new(TraitKeys.Jet, new("宇宙ジェット", "Relativistic jet"),
        [
            new("radius", PropertyType.Real, new("吹き出し口の半径", "Radius of the nozzle"), new("噴流は、オブジェクトの Z 軸（青）の向きに出る。1光年は約 9.46×10¹² km。電波銀河の噴流は、太さが数十〜数千光年", "The jet leaves along the object's Z axis (blue). One light-year is about 9.46×10¹² km; jets of radio galaxies are tens to thousands of light-years wide"))
            {
                Dimension = Dimension.Length, Unit = new("光年 (ly)", StarField.LightYear), Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(100 * StarField.LightYear),
            },
            new("gamma", PropertyType.Real, new("噴流のローレンツ因子", "Lorentz factor of the jet"), new("速さは 光速 × √(1 − 1/γ²)。2 で光速の 87%、7 で 99%。銀河の中心の噴流は 3〜20 くらい", "The speed is c·√(1 − 1/γ²): 87% of light at 2, 99% at 7. Jets from galaxies have about 3 to 20"))
            {
                Min = 1.05, Max = 15, RequiresReset = true, Default = _ => new PropertyValue.Real(5),
            },
            new("light", PropertyType.Real, new("噴流の密度 ÷ まわりの密度", "Density of the jet ÷ surroundings"), new("軽いほど、先端で押し戻されたガスが、噴流のまわりに大きな繭（コクーン）を作る", "A lighter jet inflates a wider cocoon of gas thrown back from its head"))
            {
                Min = 1e-3, Max = 100, RequiresReset = true, Default = _ => new PropertyValue.Real(0.01),
            },
            new("mach", PropertyType.Real, new("噴流の速さ ÷ 噴流の中の音の速さ", "Mach number of the jet"), new("小さいほど、噴流のガスが熱い。まわりのガスの圧力は、吹き出し口の圧力と同じとする", "Smaller means hotter gas; the surroundings share the pressure of the nozzle"))
            {
                Min = 1.7, Max = 50, RequiresReset = true, Default = _ => new PropertyValue.Real(6),
            },
            Choice("sides", new("出る向き", "Direction"), new("両側に出すと、こちらへ向かう側が明るく、遠ざかる側が暗く見える（ビーミング）", "With both, the side coming toward you looks bright and the receding one dim (beaming)"), true, "both",
                new("both", new("両側", "Both sides")), new("one", new("片側（＋Z）", "One side (+Z)"))),
            new("length", PropertyType.Real, new("計算する長さ", "Computed length"), new("片側の長さ。吹き出し口の半径の何倍か。先へ出たガスは、そのまま出ていく", "Length of one side in radii of the nozzle; gas beyond it leaves"))
            {
                Min = 10, Max = 200, RequiresReset = true, Default = _ => new PropertyValue.Real(40),
            },
            Choice("grid", new("格子の細かさ", "Grid"), new("細かいほど、細い渦や衝撃波まで解ける。1段階で、計算は約 8 倍になる", "Finer grids resolve smaller eddies and shocks; each step costs about 8 times more"), true, "normal",
                new("coarse", new("粗い（半径あたり 4）", "Coarse (4 per radius)")), new("normal", new("標準（8）", "Normal (8)")), new("fine", new("細かい（16）", "Fine (16)"))),
            new("bright", PropertyType.Real, new("表示の明るさ", "Display brightness"), new("画面の明るさに掛ける値。計算には影響しない", "Multiplies the brightness on the screen; no effect on the computation"))
            {
                EditableWhileRunning = true, Min = 0.01, Max = 100, Default = _ => new PropertyValue.Real(1),
            },
        ]) { IsPhysical = true, Scales = [SceneScale.Macro] },

        new(TraitKeys.Plasma, new("磁場を持つ気体", "Magnetized gas"),
        [
            Choice("start", new("始めの様子", "Initial state"), new("電子と原子核に分かれた水素の気体。磁力線は気体と一緒に動き、曲げられると元に戻ろうとする。奥行きの向きには一様とする", "Hydrogen split into electrons and nuclei. Field lines move with the gas and resist bending. Everything is uniform along the depth"), true, "vortex",
                new("vortex", new("渦のぶつかり合い（Orszag–Tang）", "Colliding vortices (Orszag–Tang)")), new("shear", new("すれ違う流れ", "Shearing flows")), new("blast", new("爆発", "Explosion"))),
            new("size", PropertyType.Real, new("1辺の長さ", "Side length"), new("X（赤の軸）と Y（緑の軸）の向きに広がる正方形", "A square along X (red) and Y (green)"))
            {
                Dimension = Dimension.Length, Unit = new("km", 1e3), Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(1e7),
            },
            new("number", PropertyType.Real, new("陽子の数（1 cm³ あたり）", "Protons per cm³"), new("太陽のコロナは約 10⁹、星と星の間は約 1", "About 10⁹ in the solar corona and 1 between the stars"))
            {
                Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(1e9),
            },
            new("temperature", PropertyType.Real, new("温度", "Temperature"), new("太陽のコロナは約 100 万 K。約 1 万 K より低いと、水素は電子と原子核に分かれない", "About a million K in the solar corona; below about 10,000 K hydrogen is not split"))
            {
                Dimension = Dimension.Temperature, Min = 1e4, RequiresReset = true, Default = _ => new PropertyValue.Real(1e6),
            },
            new("speed", PropertyType.Real, new("流れの速さ", "Flow speed"), new("渦では、縦と横それぞれの最も速い所の速さ。すれ違う流れでは、それぞれの流れの速さ", "The top speed across and up for vortices; the speed of each stream for shearing flows"))
            {
                Dimension = Dimension.Velocity, Unit = new("km/s", 1e3), Min = 0, ExclusiveMin = true, RequiresReset = true, VisibleWhen = ("start", ["vortex", "shear"]), Default = _ => new PropertyValue.Real(1.66e5),
            },
            new("field", PropertyType.Real, new("磁場の強さ", "Magnetic field"), new("強いほど、磁力線が流れを抑える。太陽のコロナは 1〜100 G、星と星の間は約 5 μG", "A stronger field holds the flow back; 1–100 G in the solar corona and about 5 μG between the stars"))
            {
                Dimension = Dimension.MagneticField, Unit = new("G", 1e-4), Min = 0, RequiresReset = true, Default = _ => new PropertyValue.Real(1.45e-4),
            },
            new("hot", PropertyType.Real, new("爆発する所の温度 ÷ まわりの温度", "Temperature of the explosion ÷ surroundings"), new("真ん中の、半径が1辺の 1/10 の円の中だけを熱くする", "Only a circle at the center, a tenth of the side in radius, is heated"))
            {
                Min = 1, Max = 1000, RequiresReset = true, VisibleWhen = ("start", ["blast"]), Default = _ => new PropertyValue.Real(100),
            },
            Choice("grid", new("格子の細かさ", "Grid"), new("細かいほど、細い渦や衝撃波まで解ける。1段階で、計算は約 8 倍になる", "Finer grids resolve smaller eddies and shocks; each step costs about 8 times more"), true, "normal",
                new("coarse", new("粗い（1辺 128）", "Coarse (128 per side)")), new("normal", new("標準（256）", "Normal (256)")), new("fine", new("細かい（512）", "Fine (512)")), new("finest", new("とても細かい（1024）", "Finest (1024)"))),
            Choice("display", new("色で表す量", "Quantity in color"), new("暗い紫が小さく、橙から黄が大きい。目に見える色ではない", "Dark purple is small, orange to yellow is large. These are not visible colors"), false, "density",
                new("density", new("密度", "Density")), new("temperature", new("温度", "Temperature")), new("pressure", new("圧力", "Pressure")), new("field", new("磁場の強さ", "Magnetic field strength"))) with { EditableWhileRunning = true },
            new("span", PropertyType.Real, new("色の範囲（倍）", "Range of colors (times)"), new("始めの値の 1/この値 から この値 倍までを、色の端から端までにする", "The colors run from 1/this to this many times the initial value"))
            {
                EditableWhileRunning = true, Min = 1.01, Max = 1e6, Default = _ => new PropertyValue.Real(4),
            },
            Choice("lines", new("磁力線", "Field lines"), new("計算した磁場の、隣り合う線の間を通る磁束がどこも同じになるように引く。線が混むほど磁場が強い", "Drawn so that equal flux passes between neighboring lines; closer lines mean a stronger field"), false, "show",
                new("show", new("表示する", "Show")), new("hide", new("表示しない", "Hide"))) with { EditableWhileRunning = true },
        ]) { IsPhysical = true, Scales = [SceneScale.Macro] },

        new(TraitKeys.Universe, new("膨張する宇宙", "Expanding universe"),
        [
            Choice("display", new("見せ方", "View"), new("膨張そのものを見るか、膨張を除いて、物質が集まる模様を見るか。計算は同じ", "Watch the expansion itself, or leave it out to see how matter gathers. The computation is the same"), true, "pattern",
                new("pattern", new("膨張を除いた模様", "Pattern without the expansion")), new("expansion", new("膨張する様子", "Expansion"))),
            new("radius", PropertyType.Real, new("現在の半径", "Radius today"), new("宇宙から切り取る球の、現在の大きさ。観測できる宇宙は約 465 億光年。5 億光年までなら、銀河の網目模様がよく見える", "Present size of the sphere cut out of the universe; the observable universe is about 46.5 billion light-years"))
            {
                Dimension = Dimension.Length, Unit = new("光年 (ly)", StarField.LightYear), Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(2.5e8 * StarField.LightYear),
            },
            new("count", PropertyType.Real, new("点の数（およそ）", "Number of points (about)"), new("多いほど細かい模様が見える。計算の時間は、数の2乗に比例する", "More points show finer patterns. The computing time grows with the square of the number"))
            {
                Min = 50, Max = 200_000, RequiresReset = true, Default = _ => new PropertyValue.Real(8000),
            },
            new("hubble", PropertyType.Real, new("ハッブル定数", "Hubble constant"), new("現在の膨張の速さ。326 万光年離れるごとに、遠ざかる速さが何 km/s 増えるか。観測では 67〜73", "Present rate of expansion; measured values are 67 to 73"))
            {
                Dimension = Dimension.Frequency, Unit = new("km/s/Mpc", 1e3 / Cosmology.Megaparsec), Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(67.7e3 / Cosmology.Megaparsec),
            },
            new("matter", PropertyType.Real, new("物質の割合 Ωm", "Share of matter Ωm"), new("原子と暗黒物質の和。1 なら、暗黒エネルギーの無い平らな宇宙", "Atoms and dark matter together"))
            {
                Min = 0.01, Max = 10, RequiresReset = true, Default = _ => new PropertyValue.Real(0.31),
            },
            new("darkEnergy", PropertyType.Real, new("暗黒エネルギーの割合 ΩΛ", "Share of dark energy ΩΛ"), new("膨張を速める働き。0 にすると、膨張は遅くなり続ける。物質との和が 1 なら、空間は平ら", "Speeds up the expansion; with 0 the expansion keeps slowing down. Space is flat when it adds up to 1 with matter"))
            {
                Min = 0, Max = 2, RequiresReset = true, Default = _ => new PropertyValue.Real(0.69),
            },
            new("lumps", PropertyType.Real, new("むらの強さ σ8", "Strength of the lumps σ8"), new("観測では約 0.81。0 なら完全に一様で、膨張だけが起きる", "Measured to be about 0.81; with 0 everything is uniform and only expands"))
            {
                Min = 0, Max = 3, RequiresReset = true, Default = _ => new PropertyValue.Real(0.81),
            },
            new("redshift", PropertyType.Real, new("始まりの赤方偏移", "Starting redshift"), new("始める時の宇宙の大きさは、現在の 1 ÷（1 + 赤方偏移）", "The universe starts at 1 ÷ (1 + redshift) of its present size"))
            {
                Min = 1, Max = 100, RequiresReset = true, Default = _ => new PropertyValue.Real(15),
            },
        ]) { IsPhysical = true, Scales = [SceneScale.Macro] },

        new(TraitKeys.Merger, new("合体するブラックホール", "Merging black holes"),
        [
            Solar("first", new("1つめの質量", "First mass"), new("太陽の何倍か。軌道の形は、2つの質量の比だけで決まる。全体の質量を増やすと、大きさと時間が同じ割合で伸びる", "In suns. The shape of the orbit depends only on the ratio of the masses; the total mass stretches lengths and times alike"), 36),
            Solar("second", new("2つめの質量", "Second mass"), new("1つめとの差が大きいほど、細かい格子が要る", "The more it differs from the first, the finer the grid must be"), 29),
            Choice("motion", new("始めの動き", "Initial motion"), new("回り合いながら近づくか、止まった所から落ちて正面からぶつかるか", "Spiral together, or fall from rest and collide head-on"), true, "orbit",
                new("orbit", new("回り合う", "Orbiting")), new("still", new("止まっている", "At rest"))),
            new("apart", PropertyType.Real, new("始めの間隔 ÷ (GM/c²)", "Initial distance ÷ (GM/c²)"), new("M は2つの質量の和。GM/c² は、太陽の質量なら約 1.48 km。広いほど合体までの周回が増え、計算が長くなる", "M is the sum of the masses; GM/c² is about 1.48 km for one solar mass. The farther, the more turns before the merger and the longer the computation"))
            {
                Min = 2, Max = 12, RequiresReset = true, Default = _ => new PropertyValue.Real(4),
            },
            Turning("firstSpin", new("1つめの自転", "First spin")),
            Turning("secondSpin", new("2つめの自転", "Second spin")),
            Choice("grid", new("計算の細かさ", "Fineness of the grid"), new("細かいほど正確で、遅い。「標準」は「粗い」の約2倍、「細かい」は約8倍の時間がかかる", "A finer grid is more accurate and slower: standard takes about 2 times and fine about 8 times as long as coarse"), true, "standard",
                new("coarse", new("粗い", "Coarse")), new("standard", new("標準", "Standard")), new("fine", new("細かい", "Fine"))),
            Choice("display", new("見せ方", "View"), new("ブラックホールに色を付けて動きを見るか、本当の見え方にするか。本当の見え方では、真っ黒な影と、そのまわりでゆがむ星空を、計算した時空の中の光の道すじから描く。写るのは、少し前にそばを通った光", "Paint the holes to follow their motion, or show how they would really look: black shadows and the distorted stars around them, from light paths in the computed spacetime. The light seen passed the holes a moment ago"), true, "waves",
                new("waves", new("色を付け、重力波も描く", "Painted, with gravitational waves")), new("none", new("色を付ける", "Painted")), new("sky", new("本当の見え方（星空）", "True appearance with stars"))),
        ]) { IsPhysical = true, Scales = [SceneScale.Macro] },

        new(TraitKeys.NeutronStar, new("中性子星", "Neutron star"),
        [
            new("density", PropertyType.Real, new("中心の密度", "Density at the center"), new("星の重さと大きさは、これだけで決まる。約 19.8 より大きいと、圧力で支えきれず、つぶれてブラックホールになるか、膨らんで軽い星に変わる", "Decides the mass and the size of the star. Above about 19.8 the pressure cannot hold it up: it collapses into a black hole or swells into a lighter star"))
            {
                Dimension = Dimension.Density, Unit = new("10¹⁷ kg/m³", 1e17), Min = 1e17, Max = 1e19, RequiresReset = true, Default = _ => new PropertyValue.Real(7.9e17),
            },
            new("push", PropertyType.Real, new("始めに押す速さ", "Initial push"), new("表面での速さを、光速の何 % かで表す。正なら外向き、負なら内向き。星は膨らんだり縮んだりをくり返す", "Speed at the surface in percent of light speed, outward if positive. The star then swells and shrinks in turn"))
            {
                Unit = new("%", 0.01), Min = -0.2, Max = 0.2, RequiresReset = true, Default = _ => new PropertyValue.Real(0.01),
            },
            Choice("grid", new("計算の細かさ", "Fineness of the grid"), new("細かいほど正確で、遅い。「標準」は「粗い」の約3倍、「細かい」は約16倍の時間がかかる", "A finer grid is more accurate and slower: standard takes about 3 times and fine about 16 times as long as coarse"), true, "standard",
                new("coarse", new("粗い", "Coarse")), new("standard", new("標準", "Standard")), new("fine", new("細かい", "Fine"))),
            Choice("display", new("見せ方", "View"), new("表面を見るか、中心を通る面で切って、中の密度を見るか", "Show the surface, or the density inside on a plane through the center"), true, "inside",
                new("inside", new("切り口の密度", "Density on a cut")), new("surface", new("表面", "Surface"))),
        ]) { IsPhysical = true, Scales = [SceneScale.Macro] },

        new(TraitKeys.StarPair, new("ぶつかる中性子星", "Colliding neutron stars"),
        [
            Solar("first", new("1つめの質量", "First mass"), new("太陽の 1.6 倍まで。重いほど小さく固い。2つの和が大きいと、ぶつかった後につぶれてブラックホールになる", "Up to 1.6 suns; heavier stars are smaller and denser. If the sum is large, the merged star collapses into a black hole"), 1.4) with { Min = 0.5 * StarField.Sun, Max = 1.6 * StarField.Sun },
            Solar("second", new("2つめの質量", "Second mass"), new("1つめより軽いと、ぶつかる時に引き伸ばされて、尾を引く", "If lighter than the first, it is drawn out into a tail"), 1.4) with { Min = 0.5 * StarField.Sun, Max = 1.6 * StarField.Sun },
            Choice("motion", new("始めの動き", "Initial motion"), new("回り合いながら近づくか、止まった所から落ちて正面からぶつかるか", "Spiral together, or fall from rest and collide head-on"), true, "orbit",
                new("orbit", new("回り合う", "Orbiting")), new("still", new("止まっている", "At rest"))),
            new("apart", PropertyType.Real, new("始めの間隔", "Initial distance"), new("中心から中心まで。広いほど、ぶつかるまでの周回が増え、計算が長くなる。星が触れ合うほど狭い値は、触れない間隔に広げる", "Between the centers. A larger distance takes more orbits and longer to compute; stars that would touch are moved apart"))
            {
                Dimension = Dimension.Length, Unit = new("km", 1000), Min = 2e4, Max = 8e4, RequiresReset = true, Default = _ => new PropertyValue.Real(4e4),
            },
            Choice("grid", new("計算の細かさ", "Fineness of the grid"), new("細かいほど正確で、遅い。「標準」は「粗い」の約2倍、「細かい」は約8倍の時間がかかる", "A finer grid is more accurate and slower: standard takes about 2 times and fine about 8 times as long as coarse"), true, "standard",
                new("coarse", new("粗い", "Coarse")), new("standard", new("標準", "Standard")), new("fine", new("細かい", "Fine"))),
            Choice("display", new("見せ方", "View"), new("軌道の面で切って中の密度を見るか、表面を見るか、外へ出ていく重力波を見るか", "Show the density on the plane of the orbit, the surfaces, or the outgoing gravitational waves"), true, "inside",
                new("inside", new("切り口の密度", "Density on a cut")), new("surface", new("表面", "Surface")), new("waves", new("表面と重力波", "Surface and gravitational waves"))),
        ]) { IsPhysical = true, Scales = [SceneScale.Macro] },

        new(TraitKeys.Electromagnetism, new("電磁気", "Electromagnetism"),
        [
            Choice("role", new("種類", "Kind"), new("磁石は円柱、コイルはトーラスの形にし、「力学」も付ける。荷電粒子かアンテナがあるシーンでは、ほかの物体は止まったままになる", "A magnet must be a cylinder and a coil a torus, both with the Dynamics trait. Other bodies stay still in a scene with charged particles or antennas"), true, "magnet",
                new("magnet", new("磁石", "Magnet")), new("coil", new("コイル、金属の輪", "Coil or metal ring")), new("particle", new("荷電粒子", "Charged particle")),
                new("antenna", new("アンテナ", "Antenna")), new("matter", new("電波を通す物、反射する物", "Matter that passes or reflects radio waves"))),
            Choice("particle", new("粒子", "Particle"), new("飛ばす粒子。形状は目印で、大きさは運動に影響しない", "Particle to launch; its shape is only a marker and does not affect the motion"), true, "electron",
                new("electron", new("電子（−1）", "Electron (−1)")), new("positron", new("陽電子（＋1）", "Positron (+1)")), new("proton", new("陽子（＋1）", "Proton (+1)")), new("alpha", new("アルファ粒子（＋2）", "Alpha particle (+2)"))) with { VisibleWhen = ("role", ["particle"]) },
            new("velocity", PropertyType.Vector, new("初速度", "Initial velocity"), new("ワールド軸で測る。光速（299,792,458 m/s）より小さくする", "Along the world axes; below the speed of light (299,792,458 m/s)"))
            {
                Dimension = Dimension.Velocity, RequiresReset = true, VisibleWhen = ("role", ["particle"]), Default = _ => new PropertyValue.Vector(new(1e6, 0, 0)),
            },
            new("remanence", PropertyType.Real, new("磁石の強さ", "Remanence"), new("残留磁束密度。＋Z（青の軸）の向きが N 極。負にすると逆になる。ネオジム磁石は約 1.2、フェライト磁石は約 0.4", "Remanent flux density; north faces +Z (blue axis), or −Z if negative. About 1.2 for neodymium and 0.4 for ferrite"))
            {
                Dimension = Dimension.MagneticField, RequiresReset = true, VisibleWhen = ("role", ["magnet"]), Default = _ => new PropertyValue.Real(1.2),
            },
            new("turns", PropertyType.Real, new("巻き数", "Turns"), new("導線を巻いた回数。輪の断面を導線がすき間なく埋めるとみなす。金属の輪は 1", "Number of turns of wire filling the cross-section; 1 for a solid ring"))
            {
                Min = 1, RequiresReset = true, VisibleWhen = ("role", ["coil"]), Default = _ => new PropertyValue.Real(1),
            },
            new("resistivity", PropertyType.Real, new("抵抗率", "Resistivity"), new("電気の通しにくさ。銅は 1.68e-8、アルミは 2.65e-8、鉄は約 1e-7。0 なら超伝導体の輪のように、電流が減らない", "1.68e-8 for copper, 2.65e-8 for aluminium and about 1e-7 for iron; with 0 the current never decays, as in a superconducting ring"))
            {
                Dimension = Dimension.Resistivity, Min = 0, RequiresReset = true, VisibleWhen = ("role", ["coil"]), Default = _ => new PropertyValue.Real(1.68e-8),
            },
            new("voltage", PropertyType.Real, new("電池の電圧", "Battery voltage"), new("コイルにつないだ電池。0 なら、両端をつないだだけの輪になる。正の時、電流は＋Z の向きに磁場を作る", "Battery connected to the coil; 0 closes the loop without one. A positive voltage makes a field along +Z"))
            {
                Dimension = Dimension.Voltage, RequiresReset = true, VisibleWhen = ("role", ["coil"]), Default = _ => new PropertyValue.Real(0),
            },
            new("frequency", PropertyType.Real, new("周波数", "Frequency"), new("アンテナの電流が1秒に振動する回数。電波の波長は 299,792,458 m/s ÷ 周波数で、1 GHz なら約 30 cm。シーンの中のアンテナは、すべて同じ値にする", "The wavelength is 299,792,458 m/s divided by it, about 30 cm at 1 GHz; all antennas in a scene share one value"))
            {
                Dimension = Dimension.Frequency, Min = 0, ExclusiveMin = true, RequiresReset = true, VisibleWhen = ("role", ["antenna"]), Default = _ => new PropertyValue.Real(1e9),
            },
            new("current", PropertyType.Real, new("電流の振幅", "Current amplitude"), new("円柱の形にしたアンテナの、真ん中に流れる電流。長さが波長の半分を超える時は、最も大きい所の電流", "At the middle of the cylinder; for antennas longer than half a wavelength, at the largest point"))
            {
                Dimension = Dimension.Current, Min = 0, RequiresReset = true, VisibleWhen = ("role", ["antenna"]), Default = _ => new PropertyValue.Real(1),
            },
            new("phase", PropertyType.Real, new("位相の遅れ", "Phase delay"), new("ほかのアンテナより、振動をどれだけ遅らせるか。1周期は 360°。並べたアンテナでずらすと、電波の進む向きが変わる", "360° is one period; delaying neighbouring antennas steers the beam"))
            {
                Dimension = Dimension.Angle, RequiresReset = true, VisibleWhen = ("role", ["antenna"]), Default = _ => new PropertyValue.Real(0),
            },
            new("permittivity", PropertyType.Real, new("比誘電率", "Relative permittivity"), new("この値の平方根だけ、電波が遅くなる。空気は約 1、テフロンは 2.1、ガラスは約 5、水は約 80", "Radio waves slow down by its square root; about 1 for air, 2.1 for PTFE, 5 for glass and 80 for water"))
            {
                Min = 1, RequiresReset = true, VisibleWhen = ("role", ["matter"]), Default = _ => new PropertyValue.Real(1),
            },
            new("conductivity", PropertyType.Real, new("導電率", "Conductivity"), new("電気の通しやすさ。銅は 6.0e7、海水は約 5。大きいと電波を反射し、中くらいだと吸収して熱になる", "6.0e7 for copper and about 5 for sea water; large values reflect radio waves and moderate ones absorb them"))
            {
                Dimension = Dimension.ElectricConductivity, Min = 0, RequiresReset = true, VisibleWhen = ("role", ["matter"]), Default = _ => new PropertyValue.Real(5.95e7),
            },
        ]) { IsPhysical = true, Scales = [SceneScale.Normal] },

        new(TraitKeys.BlackHole, new("ブラックホール", "Black hole"),
        [
            new("mass", PropertyType.Real, new("質量", "Mass"), new("太陽は 1.99e30 kg、天の川の中心のブラックホールは約 8.6e36 kg", "The Sun is 1.99e30 kg; the black hole at the center of the Milky Way is about 8.6e36 kg"))
            {
                Dimension = Dimension.Mass, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(1.989e30),
            },
            new("spin", PropertyType.Real, new("回転の速さ", "Spin"), new("回転できる上限を 1 とした角運動量。回転軸は、オブジェクトの Z 軸（青）。負なら逆に回る", "Angular momentum with the maximum as 1, about the object's Z axis (blue); negative spins backward"))
            {
                Min = -0.998, Max = 0.998, RequiresReset = true, Default = _ => new PropertyValue.Real(0),
            },
            Choice("disk", new("降着円盤", "Accretion disk"), new("落ち込みながら光るガスの円盤。回転軸に垂直な面を、+Z から見て左回りに回る", "A disk of glowing, infalling gas in the plane normal to the axis, turning counterclockwise seen from +Z"), false, "none",
                new("none", new("なし", "None")), new("thin", new("薄い円盤（光）", "Thin disk (light)")), new("gas", new("気体の流れを計算する（電波）", "Computed gas flow (radio)"))),
            new("diskRadius", PropertyType.Real, new("円盤の外側の半径", "Outer radius of the disk"), new("重力半径 GM/c² の何倍か。内側は、最も内側の安定な円軌道で決まる", "In units of the gravitational radius GM/c²; the inner edge is the innermost stable circular orbit"))
            {
                EditableWhileRunning = true, Min = 2, VisibleWhen = ("disk", ["thin"]), Default = _ => new PropertyValue.Real(20),
            },
            new("diskTemperature", PropertyType.Real, new("円盤の最も熱い所の温度", "Hottest temperature of the disk"), new("色は、この温度と、ガスの動きと重力による光のずれで決まる。明るさは、画面で見える範囲に合わせる", "Sets the color together with the shifts by motion and gravity; the brightness is scaled to the screen"))
            {
                EditableWhileRunning = true, Dimension = Dimension.Temperature, Min = 500, Max = 1e5, VisibleWhen = ("disk", ["thin"]), Default = _ => new PropertyValue.Real(6000),
            },
            new("diskShift", PropertyType.Real, new("光のずれの強さ", "Strength of the light shift"), new("ガスの動きと重力で、光の色と明るさがずれる強さ。1 が物理法則どおりで、近づく側が青白く明るい。0 にすると、映画「インターステラー」と同じく左右の差が無くなる", "How much motion and gravity shift the light. 1 follows physics and brightens the approaching side; 0 removes the difference, as in the film Interstellar"))
            {
                EditableWhileRunning = true, Min = 0, Max = 1, VisibleWhen = ("disk", ["thin"]), Default = _ => new PropertyValue.Real(1),
            },
            new("diskDetail", PropertyType.Real, new("乱れの模様", "Turbulent pattern"), new("円盤の濃さと温度のむら。むらは、内側ほど速く回るガスに引き伸ばされて、細い筋になる。むらの形は乱数で作ったもので、計算した結果ではない。0 なら、むらの無い円盤の理論どおりになる", "Uneven density and temperature, drawn out into thin streaks because inner gas orbits faster. The pattern is random, not computed; 0 gives the smooth theoretical disk"))
            {
                EditableWhileRunning = true, Min = 0, Max = 1, VisibleWhen = ("disk", ["thin"]), Default = _ => new PropertyValue.Real(0.8),
            },
            new("diskDepth", PropertyType.Real, new("円盤の濃さ", "Opacity of the disk"), new("真上から見た時の光学的な厚さ。1 くらいだと奥が透けて見え、10 より大きいと透けない", "Optical depth seen face on; about 1 lets the light behind through, above 10 is opaque"))
            {
                EditableWhileRunning = true, Min = 0.01, Max = 1000, VisibleWhen = ("disk", ["thin"]), Default = _ => new PropertyValue.Real(3),
            },
            new("diskPower", PropertyType.Real, new("円盤の明るさ ÷ 限界の明るさ", "Luminosity ÷ Eddington limit"), new("限界は、光の圧力でガスが吹き飛ぶ明るさ（エディントン光度）。明るい円盤ほど、光の圧力で厚くふくらむ。0 なら、厚みの無い面として描く", "Relative to the brightness at which light blows the gas away; brighter disks are puffed up by light. 0 draws a surface without thickness"))
            {
                Min = 0, Max = 0.5, EditableWhileRunning = true, VisibleWhen = ("disk", ["thin"]), Default = _ => new PropertyValue.Real(0.1),
            },
            Choice("sky", new("背景の星空", "Starry sky"), new("星の光も、ブラックホールのそばで曲がる。星の位置、明るさ、色は実際の観測値（約11万8千個）。天の川の光は、知られている星と塵の分布から計算したもの", "Starlight bends near the hole too; about 118,000 real stars, with a Milky Way computed from the known distribution of stars and dust"), false, "stars",
                new("stars", new("描く", "Shown")), new("none", new("描かない", "Hidden"))) with { EditableWhileRunning = true, VisibleWhen = ("disk", ["none", "thin"]) },
            new("exposure", PropertyType.Real, new("露出", "Exposure"), new("カメラが光を集める量。明るすぎる所と暗い所の差は、映画のフィルムと同じようになだらかに縮めて見せる。0 なら、縮めずに、光の量をそのまま表す", "Light gathered by the camera; the range of brightness is compressed as on film. 0 shows the light as it is"))
            {
                EditableWhileRunning = true, Min = 0, Max = 100, VisibleWhen = ("disk", ["none", "thin"]), Default = _ => new PropertyValue.Real(1),
            },
            new("gasDensity", PropertyType.Real, new("気体の最も濃い所の密度", "Highest density of the gas"), new("始めの値。電波の明るさと透け方を決める。流れ方には影響しない。M87 の中心では 1e-17〜1e-14 kg/m³ と見積もられている", "Initial value; sets the brightness and opacity of the radio waves, not the flow; estimated at 1e-17 to 1e-14 kg/m³ at the center of M87"))
            {
                Dimension = Dimension.Density, Min = 0, ExclusiveMin = true, RequiresReset = true, VisibleWhen = ("disk", ["gas"]), Default = _ => new PropertyValue.Real(1e-15),
            },
            new("gasField", PropertyType.Real, new("始めの磁場の強さ", "Initial magnetic field"), new("気体の熱のエネルギーに対する、磁場のエネルギーの割合。磁場が、気体を乱して落ち込ませる。弱いほど、乱れを解くのに細かい格子が要る。0 なら、気体は輪のまま回り続ける", "Magnetic energy relative to the thermal energy; the field stirs the gas and makes it fall in; weaker fields need finer grids. At 0 the gas keeps circling as a ring"))
            {
                Min = 0, Max = 1, RequiresReset = true, VisibleWhen = ("disk", ["gas"]), Default = _ => new PropertyValue.Real(0.1),
            },
            Choice("gasLines", new("始めの磁力線の形", "Initial field lines"), new("閉じた輪では、磁場は気体の中だけにある。開いた形では、磁力線がブラックホールを貫いて上下へ広がる。ブラックホールが回っていれば、磁力線がねじられて、両極からジェットが噴き出す", "Closed loops stay inside the gas. Open lines pass through the hole and spread up and down; a spinning hole twists them and throws out jets from its poles"), true, "loops",
                new("loops", new("気体の中の閉じた輪", "Closed loops in the gas")), new("open", new("ブラックホールを貫く", "Open, through the hole"))) with { VisibleWhen = ("disk", ["gas"]) },
            new("jetElectrons", PropertyType.Real, new("ジェットの電子 ÷ 運ぶエネルギー", "Jet electrons ÷ carried energy"), new("磁場が外へ運び出すエネルギーのうち、光速近くまで加速された電子が持つ割合。どう加速されるかは分かっていないので、ここで決める。電波の明るさだけに影響し、流れ方は変わらない", "Share of the energy carried outward by the field that is held by electrons accelerated to nearly the speed of light. The acceleration is not understood, so it is set here; it changes only the brightness, not the flow"))
            {
                EditableWhileRunning = true, Min = 0, Max = 1, VisibleWhen = ("disk", ["gas"]), Default = _ => new PropertyValue.Real(0),
            },
            Choice("gasGrid", new("格子の細かさ", "Grid"), new("細かいほど、細い渦まで解ける。1段階で、計算は約 8 倍（細かさ 2 倍）になる", "Finer grids resolve smaller eddies; doubling the fineness costs about 8 times more"), true, "normal",
                new("coarse", new("粗い（48 × 32）", "Coarse (48 × 32)")), new("normal", new("標準（96 × 64）", "Normal (96 × 64)")), new("fine", new("細かい（192 × 128）", "Fine (192 × 128)"))) with { VisibleWhen = ("disk", ["gas"]) },
            new("radio", PropertyType.Real, new("見る電波の周波数", "Observed radio frequency"), new("電波望遠鏡 EHT がブラックホールの影を撮った周波数は 230 GHz（2.3e11 Hz）", "The Event Horizon Telescope imaged black hole shadows at 230 GHz (2.3e11 Hz)"))
            {
                EditableWhileRunning = true, Dimension = Dimension.Frequency, Min = 1e9, Max = 1e13, VisibleWhen = ("disk", ["gas"]), Default = _ => new PropertyValue.Real(2.3e11),
            },
            new("radioFull", PropertyType.Real, new("最も明るい色にする電波の強さ", "Radio strength of the brightest color"), new("輝度温度（同じ強さの電波を出す黒体の温度）で表す", "As a brightness temperature"))
            {
                EditableWhileRunning = true, Dimension = Dimension.Temperature, Min = 1e3, Max = 1e14, VisibleWhen = ("disk", ["gas"]), Default = _ => new PropertyValue.Real(3e10),
            },
            Choice("radioScale", new("電波の強さの表し方", "Scale of the radio colors"), new("ジェットは円盤の近くより何桁も暗いので、桁で表すと全体が見える。電波望遠鏡のジェットの図も、多くは桁で表している", "Jets are orders of magnitude fainter than the gas near the hole; a logarithmic scale shows both, as in most radio images of jets"), false, "linear",
                new("linear", new("強さに比例", "Proportional")), new("digits", new("桁（対数）", "Logarithmic"))) with { EditableWhileRunning = true, VisibleWhen = ("disk", ["gas"]) },
        ]) { IsPhysical = true, Scales = [SceneScale.Normal, SceneScale.Macro] },

        new(TraitKeys.FieldSlice, new("場の断面", "Field section"),
        [
            Choice("quantity", new("表示する場", "Field"), new("この面の上の場を、色で表す。物理には影響しない。電場は、アンテナか荷電粒子のあるシーンで計算する", "Shown in color on this plane without affecting the physics; the electric field is computed in scenes with antennas or charged particles"), true, "magnetic",
                new("magnetic", new("磁場", "Magnetic field")), new("electric", new("電場", "Electric field"))),
            Choice("component", new("表し方", "Shown as"), new("向きを選ぶと、その向きの成分を、正なら橙、負なら青で表す", "A direction shows that component, orange when positive and blue when negative"), true, "strength",
                new("strength", new("強さ", "Strength")), new("x", new("横（X）の向き", "Across (X)")), new("y", new("縦（Y）の向き", "Up (Y)")), new("z", new("面に垂直（Z）の向き", "Out of the plane (Z)"))),
            Choice("arrows", new("向きの矢印", "Direction arrows"), new("方位磁針のように、それぞれの場所での場の向きを矢印で示す。場が面から外れるほど短く、弱いほど薄い", "Like compass needles; shorter where the field leaves the plane and fainter where it is weak"), true, "show",
                new("show", new("表示する", "Show")), new("hide", new("表示しない", "Hide"))),
            SliceLength("width", new("横の長さ", "Width"), new("X（赤の軸）の向きの長さ", "Along X (red)")),
            SliceLength("height", new("縦の長さ", "Height"), new("Y（緑の軸）の向きの長さ", "Along Y (green)")),
            new("fullMagnetic", PropertyType.Real, new("最も濃くする強さ", "Strength of the full color"), new("これより強い所は、同じ色になる。0 なら自動", "Stronger places get the same color; 0 for automatic"))
            {
                Dimension = Dimension.MagneticField, Min = 0, RequiresReset = true, VisibleWhen = ("quantity", ["magnetic"]), Default = _ => new PropertyValue.Real(0),
            },
            new("fullElectric", PropertyType.Real, new("最も濃くする強さ", "Strength of the full color"), new("これより強い所は、同じ色になる。0 なら自動", "Stronger places get the same color; 0 for automatic"))
            {
                Dimension = Dimension.ElectricField, Min = 0, RequiresReset = true, VisibleWhen = ("quantity", ["electric"]), Default = _ => new PropertyValue.Real(0),
            },
        ]) { IsPhysical = true, Scales = [SceneScale.Normal] },

        new(TraitKeys.Particles, new("粒子集団", "Particles"),
        [
            Choice("substance", new("物質", "Substance"), new("形状の中を満たす原子やイオン。力は、希ガスでは Lennard-Jones、塩ではそれに電気の力を加えたもの", "Atoms or ions that fill the shape. Noble gases interact by Lennard-Jones forces; salt also by electric forces"), true, "argon",
                new("neon", new("ネオン", "Neon")), new("argon", new("アルゴン", "Argon")), new("krypton", new("クリプトン", "Krypton")), new("xenon", new("キセノン", "Xenon")),
                new("salt", new("塩（塩化ナトリウム）", "Salt (sodium chloride)"))),
            Choice("packing", new("詰め方", "Packing"), new("時刻0では、どちらも結晶の並びに置く。固体の密度は、絶対零度で圧力が 0 になる密度", "Both start from a crystal arrangement. The density of the solid is that at zero temperature and pressure"), true, "solid",
                new("solid", new("固体の密度", "Density of the solid")), new("custom", new("密度を指定", "Given density"))),
            new("density", PropertyType.Real, new("密度", "Density"), new("アルゴンの液体は約 1400、1気圧で 0 ℃ の気体は約 1.8", "About 1400 for liquid argon and 1.8 for the gas at 0 °C and 1 atm"))
            {
                Dimension = Dimension.Density, Min = 0, ExclusiveMin = true, RequiresReset = true, VisibleWhen = ("packing", ["custom"]), Default = _ => new PropertyValue.Real(1400),
            },
            new("temperature", PropertyType.Real, new("初めの温度", "Initial temperature"), new("時刻0の温度。その後の温度は、粒子の運動から決まる", "Temperature at time 0; afterwards it follows from the motion of the particles"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, Default = _ => new PropertyValue.Real(40),
            },
            InitialVector("velocity", new("初速度", "Initial velocity"), Dimension.Velocity),
        ]) { IsPhysical = true, Scales = [SceneScale.Micro] },

        new(TraitKeys.Container, new("容器", "Container"),
        [
            new("size", PropertyType.Vector, new("内側の大きさ", "Inner size"), new("粒子の中心や波が動ける範囲。壁は動かず、粒子を跳ね返す", "Region open to particle centers and waves. The walls do not move and reflect particles"))
            {
                Dimension = Dimension.Length, Min = 0, ExclusiveMin = true, RequiresReset = true,
                Default = s => new PropertyValue.Vector(Vector3D.One * (5 * Units.CharacteristicLength(s))),
            },
        ]) { IsPhysical = true, Scales = [SceneScale.Micro] },

        new(TraitKeys.Wave, new("物質の波", "Matter wave"),
        [
            Choice("kind", new("種類", "Kind"), new("波束は1個の粒子を表す。ボース凝縮体は、冷えた多くの原子が1つの波を共有したもの", "A packet is one particle. In a Bose condensate many cold atoms share one wave"), true, "packet",
                new("packet", new("波束（粒子1個）", "Packet (one particle)")), new("condensate", new("ボース凝縮体", "Bose condensate"))),
            Choice("particle", new("粒子", "Particle"), new("質量を決める", "Determines the mass"), true, "electron",
                new("electron", new("電子", "Electron")), new("neutron", new("中性子", "Neutron")), new("helium", new("ヘリウム4", "Helium-4")), new("sodium", new("ナトリウム23", "Sodium-23")), new("rubidium", new("ルビジウム87", "Rubidium-87"))),
            new("width", PropertyType.Vector, new("位置の広がり", "Position spread"), new("容器の軸に沿った、位置の標準偏差。狭いほど、速さの広がりが大きくなる", "Standard deviation of position along the container axes; a narrower packet has a wider spread of speeds"))
            {
                Dimension = Dimension.Length, Min = 0, ExclusiveMin = true, RequiresReset = true, VisibleWhen = ("kind", ["packet"]), Default = s => new PropertyValue.Vector(Vector3D.One * Units.CharacteristicLength(s)),
            },
            new("count", PropertyType.Real, new("原子の数", "Number of atoms"), new("凝縮している原子の数", "Number of condensed atoms"))
            {
                Min = 1, RequiresReset = true, VisibleWhen = ("kind", ["condensate"]), Default = _ => new PropertyValue.Real(3000),
            },
            new("scattering", PropertyType.Real, new("散乱長", "Scattering length"), new("原子どうしの反発の強さ。ルビジウム87 は約 5.3 nm、ナトリウム23 は約 2.8 nm", "Strength of the repulsion between atoms; about 5.3 nm for rubidium-87 and 2.8 nm for sodium-23"))
            {
                Dimension = Dimension.Length, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["condensate"]), Default = _ => new PropertyValue.Real(5.3e-9),
            },
            new("between", PropertyType.Real, new("別の凝縮体との散乱長", "Scattering length between condensates"), new("凝縮体を2つ置いた時に使う。2乗が、それぞれの散乱長の積より大きいと、混ざらずに分かれる", "Used when there are two condensates. They separate when its square exceeds the product of their own scattering lengths"))
            {
                Dimension = Dimension.Length, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["condensate"]), Default = _ => new PropertyValue.Real(5.3e-9),
            },
            new("damping", PropertyType.Real, new("周りとのやり取り", "Exchange with surroundings"), new("0 なら周りから切り離す。0 より大きいと、凝縮していない気体に触れて、つり合った状態へ近づく。実験では約 0.001〜0.03", "0 isolates the condensate; above 0 it relaxes toward equilibrium with the uncondensed gas. About 0.001 to 0.03 in experiments"))
            {
                Min = 0, Max = 1, RequiresReset = true, VisibleWhen = ("kind", ["condensate"]), Default = _ => new PropertyValue.Real(0),
            },
            new("temperature", PropertyType.Real, new("周りの温度", "Temperature of surroundings"), new("やり取りがある時に、波に加わるゆらぎの大きさを決める", "Sets the fluctuations added while exchanging with the surroundings"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["condensate"]), Default = _ => new PropertyValue.Real(1e-9),
            },
            InitialVector("velocity", new("初速度", "Initial velocity"), Dimension.Velocity),
        ]) { IsPhysical = true, Scales = [SceneScale.Micro] },

        new(TraitKeys.Potential, new("力の場", "Force field"),
        [
            Choice("kind", new("種類", "Kind"), new("物質の波に働く力。段差は形状の内側だけエネルギーが変わり、ばねは中心へ引き戻す", "Acts on the matter wave. A step changes the energy inside the shape; a trap pulls toward its center"), true, "block",
                new("block", new("段差（壁や井戸）", "Step (barrier or well)")), new("trap", new("ばね（閉じ込め）", "Harmonic trap"))),
            new("height", PropertyType.Real, new("高さ", "Height"), new("形状の内側での位置エネルギー。正なら壁、負なら井戸", "Potential energy inside the shape; positive for a barrier, negative for a well"))
            {
                Dimension = Dimension.Energy, RequiresReset = true, VisibleWhen = ("kind", ["block"]), Default = _ => new PropertyValue.Real(1.602176634e-19),
            },
            new("frequency", PropertyType.Vector, new("角振動数", "Angular frequency"), new("容器の軸ごとの、ばねの強さ。0 の向きには力が働かない", "Strength along each container axis; no force where 0"))
            {
                Dimension = Dimension.AngularVelocity, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["trap"]), Default = _ => new PropertyValue.Vector(new(300, 300, 300)),
            },
            new("spin", PropertyType.Real, new("回る速さ", "Rotation"), new("Z 軸のまわりに回る角速度。壁や容器も一緒に回るとする", "Angular velocity about the Z axis; walls and the container rotate together"))
            {
                Dimension = Dimension.AngularVelocity, RequiresReset = true, VisibleWhen = ("kind", ["trap"]), Default = _ => new PropertyValue.Real(0),
            },
        ]) { IsPhysical = true, Scales = [SceneScale.Micro] },
    ];

    public static TraitDefinition? Find(string key) => Traits.FirstOrDefault(t => t.Key == key);

    private static PropertyDefinition Solar(string key, LocalizedText name, LocalizedText description, double suns) =>
        new(key, PropertyType.Real, name, description)
        {
            Dimension = Dimension.Mass, Unit = new("M☉", StarField.Sun), Min = 0, ExclusiveMin = true, RequiresReset = true, Default = _ => new PropertyValue.Real(suns * StarField.Sun),
        };

    private static PropertyDefinition Joined(string key, LocalizedText name) =>
        new(key, PropertyType.Reference, name, new("「形状」と「力学」を持つ物体か、「一体」グループ。空間に固定すると、相手は動かない点になる", "An object with a shape and dynamics, or a unified group. When fixed in space, the other side is a point that does not move"))
        {
            RequiresReset = true, Empty = new("空間に固定", "Fixed in space"), Default = _ => new PropertyValue.Reference(null),
        };

    private static PropertyDefinition Turning(string key, LocalizedText name) =>
        new(key, PropertyType.Real, name, new("限界を 1 とする速さ。軸は軌道の面に垂直で、負にすると軌道と逆に回る", "1 is the limit. The axis is perpendicular to the orbit; a negative value turns against it"))
        {
            Min = -0.8, Max = 0.8, RequiresReset = true, Default = _ => new PropertyValue.Real(0),
        };

    private static PropertyDefinition Choice(string key, LocalizedText name, LocalizedText description, bool reset, string value, params ChoiceOption[] options) =>
        new(key, PropertyType.Choice, name, description)
        {
            Options = [.. options], RequiresReset = reset, Default = _ => new PropertyValue.Text(value),
        };

    /// <summary>画像の大きさ。小数は、近い整数とみなす。</summary>
    private static PropertyDefinition Pixels(string key, LocalizedText name, double value) =>
        new(key, PropertyType.Real, name, new("映像として計算する画素の数。画角は、短い辺で決まる", "Pixels computed for the picture; the field of view applies to the shorter side"))
        {
            Unit = new("px", 1), Min = 16, Max = 1024, Default = _ => new PropertyValue.Real(value),
        };

    /// <summary>関節を動かす値。物の配置は変えないので、再生中にも変えられ、時刻0に戻さない。</summary>
    private static PropertyDefinition Drive(string key, LocalizedText name, LocalizedText description, Dimension dimension, double value, string when, params string[] values) =>
        new(key, PropertyType.Real, name, description) { Dimension = dimension, EditableWhileRunning = true, VisibleWhen = (when, [.. values]), Default = _ => new PropertyValue.Real(value) };

    private static PropertyDefinition Length(string key, LocalizedText name, LocalizedText description, double factor, params string[] shapes) =>
        new(key, PropertyType.Real, name, description)
        {
            Dimension = Dimension.Length, Min = 0, ExclusiveMin = true, RequiresReset = true,
            VisibleWhen = ("kind", [.. shapes]),
            Default = s => new PropertyValue.Real(factor * Units.CharacteristicLength(s)),
        };

    private static PropertyDefinition SliceLength(string key, LocalizedText name, LocalizedText description) =>
        new(key, PropertyType.Real, name, description)
        {
            Dimension = Dimension.Length, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = s => new PropertyValue.Real(Units.CharacteristicLength(s)),
        };

    private static PropertyDefinition Color(string key, Vector3D value) =>
        new(key, PropertyType.Color, new("色", "Color"), new("線形 RGB（0〜1）", "Linear RGB (0 to 1)"))
        {
            Min = 0, Max = 1, Default = _ => new PropertyValue.Vector(value),
        };

    private static PropertyDefinition InitialVector(string key, LocalizedText name, Dimension dimension) =>
        new(key, PropertyType.Vector, name, new("時刻0での値（ワールド座標）", "Value at time 0 in world coordinates"))
        {
            Dimension = dimension, RequiresReset = true, Default = _ => new PropertyValue.Vector(Vector3D.Zero),
        };
}
