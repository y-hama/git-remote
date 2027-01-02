using System.Collections.Immutable;

namespace UniPhys.Core;

public readonly record struct LocalizedText(string Ja, string En);

public enum Dimension { None, Length, Velocity, AngularVelocity, Density, Stress, Angle, Mass, Energy, Viscosity, Temperature, Pressure, Conductivity, HeatCapacity, HeatTransfer, Expansion, LatentHeat, Volume, Acceleration, MagneticField, Resistivity, Voltage, Current, ElectricField, Frequency, Power, ElectricConductivity, Time, Charge, Force, Torque, AngularDamping, LinearDamping, SurfaceEnergy, SurfaceTension }

/// <summary>画面に出す単位。表示値 = SI 値 / SiPerUnit。</summary>
public readonly record struct DisplayUnit(string Symbol, double SiPerUnit);

public static class Units
{
    /// <summary>質量 1 kg あたりの、重力半径 GM/c² [m]。</summary>
    public const double GravitationalRadius = 6.6743e-11 / (299_792_458.0 * 299_792_458.0);

    public static DisplayUnit Display(Dimension dimension) => dimension switch
    {
        Dimension.Length => new("m", 1),
        Dimension.Velocity => new("m/s", 1),
        Dimension.AngularVelocity => new("rad/s", 1),
        Dimension.Density => new("kg/m³", 1),
        Dimension.Stress => new("Pa", 1),
        Dimension.Mass => new("kg", 1),
        Dimension.Viscosity => new("Pa·s", 1),
        Dimension.Temperature => new("K", 1),
        Dimension.Conductivity => new("W/(m·K)", 1),
        Dimension.HeatCapacity => new("J/(kg·K)", 1),
        Dimension.HeatTransfer => new("W/(m²·K)", 1),
        Dimension.Expansion => new("1/K", 1),
        Dimension.LatentHeat => new("J/kg", 1),
        Dimension.Volume => new("m³", 1),
        Dimension.Acceleration => new("m/s²", 1),
        Dimension.MagneticField => new("T", 1),
        Dimension.Resistivity => new("Ω·m", 1),
        Dimension.Voltage => new("V", 1),
        Dimension.Current => new("A", 1),
        Dimension.ElectricField => new("V/m", 1),
        Dimension.Frequency => new("Hz", 1),
        Dimension.Power => new("W", 1),
        Dimension.Time => new("s", 1),
        Dimension.Charge => new("C", 1),
        Dimension.Force => new("N", 1),
        Dimension.Torque => new("N·m", 1),
        Dimension.AngularDamping => new("N·m·s", 1),
        Dimension.LinearDamping => new("N·s/m", 1),
        Dimension.SurfaceEnergy => new("J/m²", 1),
        Dimension.SurfaceTension => new("N/m", 1),
        Dimension.ElectricConductivity => new("S/m", 1),
        Dimension.Pressure => new("Pa", 1),
        Dimension.Energy => new("J", 1),
        Dimension.Angle => new("°", Math.PI / 180),
        _ => new("", 1),
    };
}

public enum PropertyType { Real, Choice, Vector, Color, Reference, File, Material }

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
    public DisplayUnit Shown => Unit ?? Units.Display(Dimension);
    public ImmutableArray<ChoiceOption> Options { get; init; } = [];
    /// <summary>参照する物を選んでいない時に出す文言。null なら「なし」。</summary>
    public LocalizedText? Empty { get; init; }
    /// <summary>この項目が意味を持つ条件。同じ特性の選択項目が意味を持ち、いずれかの値である時。</summary>
    public (string Key, ImmutableArray<string> Values)? VisibleWhen { get; init; }
    public required PropertyValue Default { get; init; }
    /// <summary>この項目が書かれていないファイルを読む時の値。null なら Default。既定を変えても、保存済みのシーンの動きを変えないために使う。</summary>
    public PropertyValue? WhenMissing { get; init; }
}

public sealed record TraitDefinition(string Key, LocalizedText Name, ImmutableArray<PropertyDefinition> Properties)
{
    /// <summary>この特性を持つオブジェクトは物理状態に関わる。</summary>
    public bool IsPhysical { get; init; }
    /// <summary>見え方だけに関わり、実行中でも値を変えられる。</summary>
    public bool EditableWhileRunning { get; init; }

    public PropertyDefinition? Find(string key) => Properties.FirstOrDefault(p => p.Key == key);
    public Trait CreateDefault() =>
        new(Key, Properties.ToImmutableSortedDictionary(p => p.Key, p => p.Default, StringComparer.Ordinal));
}

public static class TraitKeys
{
    public const string Shape = "shape", Appearance = "appearance", Light = "light", Camera = "camera", Dynamics = "dynamics", Heat = "heat", Electromagnetism = "electromagnetism", Gas = "gas", Lifetime = "lifetime", FieldSlice = "fieldSlice", Joint = "joint", Presence = "presence", Motion = "motion";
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
                new("torus", new("トーラス", "Torus")), new("cord", new("ひも", "Cord")), new("mesh", new("メッシュ", "Mesh"))),
            Length("radius", new("半径", "Radius"), new("球、または底面の半径", "Radius of the sphere or base"), 0.5, "sphere", "cylinder", "cone", "cord"),
            Length("length", new("長さ", "Length"), new("ひもの長さ。初めは X 方向にまっすぐ置く。端が物体の中にあれば、その端は物体に留まる", "Length of the cord, laid straight along X. An end inside a body stays fastened to it"), 1, "cord"),
            new("size", PropertyType.Vector, new("辺の長さ", "Size"), new("X・Y・Z 方向の長さ", "Length along X, Y and Z"))
            {
                Dimension = Dimension.Length, Min = 0, ExclusiveMin = true, RequiresReset = true,
                VisibleWhen = ("kind", ["box"]),
                Default = new PropertyValue.Vector(Vector3D.One),
            },
            Length("height", new("高さ", "Height"), new("Z 方向の長さ", "Length along Z"), 1, "cylinder", "cone"),
            Length("majorRadius", new("大半径", "Major radius"), new("中心から管の中心までの距離", "Distance from the center to the tube center"), 0.5, "torus"),
            Length("minorRadius", new("小半径", "Minor radius"), new("管の半径。大半径より小さくする", "Tube radius; must be smaller than the major radius"), 0.2, "torus"),
            new("file", PropertyType.File, new("メッシュファイル", "Mesh file"), new("STL または OBJ", "STL or OBJ"))
            {
                RequiresReset = true, VisibleWhen = ("kind", ["mesh"]),
                Default = new PropertyValue.Text(""),
            },
        ]) { IsPhysical = true },

        new(TraitKeys.Lifetime, new("時間", "Time"),
        [
            new("appear", PropertyType.Real, new("現れる時刻", "Appears at"), new("この時刻より前は、無い。描かず、当たらず、力も及ぼさない", "Before this time it does not exist: it is not drawn, does not collide and exerts no force"))
            {
                Dimension = Dimension.Time, Min = 0, RequiresReset = true, Default = new PropertyValue.Real(0),
            },
            Choice("end", new("消える", "Disappears"), new("ある時刻から後は、無くすか", "Whether it stops existing after some time"), true, "never",
                new("never", new("しない", "Never")), new("at", new("する", "At a time"))),
            new("disappear", PropertyType.Real, new("消える時刻", "Disappears at"), new("現れる時刻より後にする", "Must be after the time it appears"))
            {
                Dimension = Dimension.Time, Min = 0, ExclusiveMin = true, RequiresReset = true, VisibleWhen = ("end", ["at"]), Default = new PropertyValue.Real(5),
            },
        ]) { IsPhysical = true },

        new(TraitKeys.Presence, new("条件で現れる・消える", "Appear or disappear"),
        [
            Choice("effect", new("すること", "Effect"), new("条件が成り立った時にすること", "What happens when the condition holds"), true, "appear",
                new("appear", new("現れる", "Appear")), new("disappear", new("消える", "Disappear"))),
            .. Condition(),
            Choice("latch", new("条件が外れた後", "After the condition ends"), new("元に戻すか、そのままにするか", "Whether to revert or stay"), true, "once",
                new("once", new("そのまま", "Stay")), new("while", new("元に戻す", "Revert"))),
        ]) { IsPhysical = true },

        new(TraitKeys.Motion, new("条件で動く", "Move by a rule"),
        [
            Choice("action", new("動き方", "Action"), new("条件が成り立つ間の動き。照明やカメラのように、力学の無い物も動かせる", "How it moves while the condition holds; works for lights and cameras too"), true, "keep",
                new("keep", new("相手と距離を保つ", "Keep a distance")), new("follow", new("今の位置関係のまま付いていく", "Follow with the same offset")), new("point", new("決めた位置へ向かう", "Go to a point"))),
            .. Condition(),
            new("gap", PropertyType.Real, new("保つ距離", "Kept distance"), new("相手からの水平の距離", "Horizontal distance from the target"))
            {
                Dimension = Dimension.Length, Min = 0, RequiresReset = true, VisibleWhen = ("action", ["keep"]), Default = new PropertyValue.Real(2),
            },
            Choice("side", new("いる側", "Side"), new("相手から見て、どちら側にいるか。「進む先」は、相手が進むと先へ逃げる", "Which side of the target to stay on; Ahead flees in the direction the target moves"), true, "ahead",
                new("ahead", new("進む先（逃げる）", "Ahead (flee)")), new("behind", new("後ろ（追いかける）", "Behind (chase)")), new("current", new("今いる側", "Current side")))
                with { VisibleWhen = ("action", ["keep"]) },
            new("point", PropertyType.Vector, new("行き先", "Destination"), new("ワールド座標。高さも使う", "World coordinates, including height"))
            {
                Dimension = Dimension.Length, RequiresReset = true, VisibleWhen = ("action", ["point"]), Default = new PropertyValue.Vector(Vector3D.Zero),
            },
            new("smooth", PropertyType.Real, new("向きを変える滑らかさ", "Smoothing time"), new("向きや距離の変化に追いつくまでの時間の目安。大きいほどゆっくり曲がる。0 ならすぐ変える", "Time taken to catch up with changes of direction and distance; 0 for immediately"))
            {
                Dimension = Dimension.Time, Min = 0, RequiresReset = true, VisibleWhen = ("action", ["keep"]), Default = new PropertyValue.Real(0.5),
            },
            new("speed", PropertyType.Real, new("速さの上限", "Speed limit"), new("0 なら上限なし", "0 for no limit"))
            {
                Dimension = Dimension.Velocity, Min = 0, RequiresReset = true, Default = new PropertyValue.Real(0),
            },
            Choice("face", new("相手の方を向く", "Face the target"), new("前（+X）を相手へ向ける", "Turn +X toward the target"), true, "off",
                new("off", new("向かない", "Off")), new("on", new("向く", "On"))),
        ]) { IsPhysical = true },

        new(TraitKeys.Appearance, new("外観", "Appearance"),
        [
            Choice("material", new("光の通し方", "Light passage"), new("透明な物体では、光が表面で屈折し、一部は反射する", "Light is refracted at the surface of a transparent object and partly reflected"), false, "opaque",
                new("opaque", new("不透明", "Opaque")), new("clear", new("透明（水、ガラスなど）", "Transparent (water, glass)")),
                new("catcher", new("影だけを受ける（背景を映す）", "Shadow catcher (shows the background)"))),
            Color("color", new(0.8, 0.8, 0.8)) with { VisibleWhen = ("material", ["opaque"]) },
            Choice("finish", new("表面の仕上げ", "Surface finish"), new("つやと金属の面には、周りの物と面の光源が映る", "Glossy and metal surfaces reflect the objects and area lights around them"), false, "matte",
                new("matte", new("つや消し", "Matte")), new("glossy", new("つや（塗装、樹脂、磨いた石）", "Glossy (paint, plastic, polished stone)")), new("metal", new("金属、鏡", "Metal, mirror")))
                with { VisibleWhen = ("material", ["opaque"]) },
            new("roughness", PropertyType.Real, new("粗さ", "Roughness"), new("0 は鏡のように映る。大きいほど映り込みがぼけ、光源のハイライトが広がる", "0 reflects like a mirror; higher values blur reflections and widen the highlights of lights"))
            {
                Min = 0, Max = 1, VisibleWhen = ("finish", ["glossy", "metal"]), Default = new PropertyValue.Real(0),
            },
            new("coatIndex", PropertyType.Real, new("つやの屈折率", "Index of the glossy coat"), new("大きいほど強く映る。塗装や樹脂は約 1.5、ダイヤモンドは 2.42", "Higher reflects more; about 1.5 for paint and plastic, 2.42 for diamond"))
            {
                Min = 1, Max = 4, VisibleWhen = ("finish", ["glossy"]), Default = new PropertyValue.Real(1.5),
            },
            Choice("pattern", new("模様", "Pattern"), new("面の色の明暗。平均の色は変わらない。金属と、変形する面には出ない", "Variation of the surface color around the same average; not shown on metals or deforming surfaces"), false, "none",
                new("none", new("なし", "None")), new("rings", new("年輪（木目）", "Growth rings (wood grain)")), new("speckle", new("粒（コンクリート、舗装、石）", "Speckle (concrete, pavement, stone)")))
                with { VisibleWhen = ("material", ["opaque"]) },
            new("patternSize", PropertyType.Real, new("模様の大きさ", "Pattern size"), new("年輪の間隔、または粒の大きさ", "Ring spacing, or grain size"))
            {
                Dimension = Dimension.Length, Min = 0, ExclusiveMin = true, VisibleWhen = ("pattern", ["rings", "speckle"]), Default = new PropertyValue.Real(0.003),
            },
            new("patternContrast", PropertyType.Real, new("模様の濃さ", "Pattern contrast"), new("明るい所と暗い所の差の、色に対する割合", "Difference between light and dark parts, relative to the color"))
            {
                Min = 0, Max = 1, VisibleWhen = ("pattern", ["rings", "speckle"]), Default = new PropertyValue.Real(0.25),
            },
            new("index", PropertyType.Real, new("屈折率", "Refractive index"), new("真空に対する値。水は 1.333、ガラスは約 1.5、ダイヤモンドは 2.42", "Relative to vacuum; 1.333 for water, about 1.5 for glass and 2.42 for diamond"))
            {
                Min = 1, Max = 4, VisibleWhen = ("material", ["clear"]), Default = new PropertyValue.Real(1.333),
            },
            new("transmission", PropertyType.Color, new("1 m 進んだ後に残る光", "Light left after 1 m"), new("透明な物体の中で吸収されずに残る、赤・緑・青の割合。初めの値は純水。厚さとともに指数で減る", "Share of red, green and blue not absorbed inside the object; pure water by default. Falls exponentially with thickness"))
            {
                VisibleWhen = ("material", ["clear"]), Default = new PropertyValue.Vector(new(0.74, 0.94, 0.99)),
            },
        ]),

        new(TraitKeys.Light, new("照明", "Light"),
        [
            Choice("kind", new("種類", "Kind"), new("物理には影響しない照明", "Light that does not affect physics"), false, "point",
                new("point", new("点", "Point")),
                new("area", new("面（物体の形のまま光る）", "Area (the whole surface shines)")) { Needs = TraitKeys.Shape },
                new("directional", new("平行光（−Z 方向）", "Directional (along −Z)"))),
            Color("color", Vector3D.One),
            new("intensity", PropertyType.Real, new("強さ", "Intensity"), new("点は 5 m 離れた面での明るさで、距離の2乗に反比例する。面が出す光の合計は、同じ強さの点と同じ。平行光は距離によらない。1 は 500 lx。地球の距離の太陽と同じ明るさは約 2.3E+23", "Point: brightness at 5 m, falling with the square of distance. Area: emits the same total light as a point of the same intensity. Directional: independent of distance. 1 is 500 lx. A light as bright as the Sun at the Earth is about 2.3E+23"))
            {
                // 太陽（約 2.3×10²³）まで入る大きさにする。
                Min = 0, Max = 1e30, Default = new PropertyValue.Real(1),
            },
        ]),

        new(TraitKeys.Camera, new("カメラ", "Camera"),
        [
            new("fov", PropertyType.Real, new("画角", "Field of view"), new("短辺方向の視野角", "Angle along the shorter side"))
            {
                Dimension = Dimension.Angle, Min = Math.PI / 180, Max = 170 * Math.PI / 180,
                Default = new PropertyValue.Real(Math.PI / 4),
            },
            new("aperture", PropertyType.Real, new("開口の直径", "Aperture diameter"), new("レンズの開口。0 ならすべての距離がくっきり写る。大きいほどピントから離れた物がぼける（止まっている画面の描き足し、静止画、録画、カメラの映像、学習のカメラに効く）", "Lens opening. 0 keeps every distance sharp; larger values blur what is away from the focus (applies to the refined view while paused, still images, recordings, camera pictures and learning cameras)"))
            {
                Dimension = Dimension.Length, Min = 0, Max = 1,
                Default = new PropertyValue.Real(0),
            },
            new("focusDistance", PropertyType.Real, new("ピントの距離", "Focus distance"), new("ピントを合わせる距離。0 なら注視点までの距離（注視しないカメラは 8 m）", "Distance in focus. 0 uses the distance to the gaze target (8 m if the camera does not look at a target)"))
            {
                Dimension = Dimension.Length, Min = 0, Max = 1e6,
                Default = new PropertyValue.Real(0),
            },
            new("exposureTime", PropertyType.Real, new("露光時間", "Exposure time"), new("1枚を撮る間の時間（シミュレーションの時間）。この間の動きがぶれて写る（録画に効く。画像の間隔より長くはならない）。0 なら一瞬を写す", "Time the shutter stays open (simulated time). Motion during it is blurred (applies to recordings; no longer than the frame interval). 0 for an instant"))
            {
                Dimension = Dimension.Time, Min = 0, Max = 10,
                Default = new PropertyValue.Real(0),
            },
            new("electrons", PropertyType.Real, new("白にあたる電子の数", "Electrons at white"), new("画面の白にあたる明るさで、素子の1画素（色ごと）にたまる電子の数。少ないほど雑音が多い（暗い所で感度を上げた撮影と同じ）。小型のカメラの低感度でおよそ 5000、高感度で数百。0 なら雑音なし", "Electrons collected per pixel and color at screen white; fewer electrons mean more noise (like raising the sensitivity in the dark). About 5000 for a small camera at low sensitivity, a few hundred at high sensitivity. 0 for no noise"))
            {
                Min = 0, Max = 1e7,
                Default = new PropertyValue.Real(0),
            },
            new("readNoise", PropertyType.Real, new("読み出し雑音 [電子]", "Read noise [electrons]"), new("素子から値を読み出す時に加わる雑音の標準偏差。小型のカメラでおよそ 1〜5", "Standard deviation of the noise added when reading the sensor; about 1 to 5 for a small camera"))
            {
                Min = 0, Max = 1e4,
                Default = new PropertyValue.Real(2),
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
                VisibleWhen = ("follow", ["lookAt"]), Default = new PropertyValue.Reference(null),
            },
            new("point", PropertyType.Vector, new("注視点", "Point"), new("常に画面の中心に置く点（ワールド座標）", "Point kept at the center of the view (world coordinates)"))
            {
                Dimension = Dimension.Length, VisibleWhen = ("follow", ["point"]), Default = new PropertyValue.Vector(Vector3D.Zero),
            },
            Choice("monitor", new("映像を並べる", "Show picture"), new("このカメラの映像を、描画領域の右下にいつも出す", "Always show the picture of this camera at the lower right of the view"), false, "off",
                new("off", new("しない", "Off")), new("on", new("する", "On"))),
            Pixels("width", new("映像の横の画素数", "Picture width"), 320),
            Pixels("height", new("映像の縦の画素数", "Picture height"), 240),
        ]) { EditableWhileRunning = true },

        new(TraitKeys.Dynamics, new("力学", "Dynamics"),
        [
            new("material", PropertyType.Material, new("材質", "Material"), new("選ぶと、密度、ヤング率、ポアソン比、摩擦係数（流体では密度、粘性率、膨張率）がその材質の値になる（後で変えられる）。触れる相手の材質との組に値があれば、摩擦にはそれを使う。組ごとの値は、何も選んでいない時のシーンの欄で確かめて変えられる", "Sets density, Young's modulus, Poisson's ratio and friction (for a fluid: density, viscosity and expansion) to those of the material (editable afterwards). If the pair of materials in contact has a value, friction uses it; see and change the pairs in the scene panel shown when nothing is selected"))
            {
                RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed", "fluid"]), Default = new PropertyValue.Text(""),
            },
            new("density", PropertyType.Real, new("密度", "Density"), new("変形していない時の密度", "Density when undeformed"))
            {
                Dimension = Dimension.Density, Min = 0, ExclusiveMin = true, RequiresReset = true,
                Default = new PropertyValue.Real(1000),
            },
            Choice("model", new("変形", "Deformation"), new("剛体は、硬さを無限大とした極限として解く。動かない物体は、さらに質量も無限大とした極限。流体は縮まない液体で、形状は時刻0に液体がある所を表す。自動では、硬さ、重さ、ぶつかる速さから見込まれる変形が大きさの1%より小さい物体を、剛体として解く", "A rigid body is the limit of infinite stiffness; a fixed one is also the limit of infinite mass. A fluid is an incompressible liquid that fills the shape at time 0. Automatic treats a body as rigid when its expected deformation is below 1% of its size"), true, "rigid",
                new("auto", new("自動", "Automatic")), new("elastic", new("弾性体", "Elastic")), new("rigid", new("剛体", "Rigid")), new("fixed", new("動かない（床や壁）", "Fixed (floor or wall)")),
                new("fluid", new("流体（水など）", "Fluid (such as water)"))) with { WhenMissing = new PropertyValue.Text("auto") },
            new("young", PropertyType.Real, new("ヤング率", "Young's modulus"), new("引っ張りに対する硬さ。ゴムは約 1e6、鋼は約 2e11。「変形」を切り替えると、既定値のままの時は、切り替えた先の既定値（弾性体は 1e6、ほかは 1e11）になる", "Stiffness against stretching; about 1e6 for rubber and 2e11 for steel. Changing the deformation replaces an untouched default with that of the new choice (1e6 for elastic, 1e11 otherwise)"))
            {
                Dimension = Dimension.Stress, Min = 0, ExclusiveMin = true, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed"]),
                Default = new PropertyValue.Real(DefaultYoung("rigid")), WhenMissing = new PropertyValue.Real(1e6),
            },
            new("poisson", PropertyType.Real, new("ポアソン比", "Poisson's ratio"), new("引っ張った時に横へ縮む割合", "Sideways contraction when stretched"))
            {
                Min = 0, Max = 0.49, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed"]),
                Default = new PropertyValue.Real(0.3),
            },
            new("yield", PropertyType.Real, new("降伏応力", "Yield strength"), new("引っ張りでこの力（面積あたり）を超えると、曲がったまま戻らなくなる（ミーゼスの条件）。0 なら、どれだけ変形しても戻る。構造用鋼は約 2.5e8、アルミニウムは約 9.5e7、銅は約 7e7。弾性体として解く時に働く", "Above this stress in tension the body stays bent (von Mises condition); 0 always springs back. About 2.5e8 for structural steel, 9.5e7 for aluminum and 7e7 for copper. Acts when solved as an elastic body"))
            {
                Dimension = Dimension.Stress, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic"]), Default = new PropertyValue.Real(0),
            },
            new("hardening", PropertyType.Real, new("硬化係数", "Hardening modulus"), new("塑性変形が進むほど降伏応力が増える割合（塑性ひずみ 1 あたり）。0 なら増えない", "How much the yield strength grows per unit plastic strain; 0 for none"))
            {
                Dimension = Dimension.Stress, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic"]), Default = new PropertyValue.Real(0),
            },
            new("tensileStrength", PropertyType.Real, new("引張強さ", "Tensile strength"), new("硬化した降伏応力は、この値を超えない。「破壊エネルギー」もあれば、引っ張りの主応力がこの値に達した所からひびが入る。0 なら上限なしで、割れない", "The hardened yield strength does not exceed this. With a fracture energy, cracks start where the largest tensile stress reaches it. 0 for no limit and no cracking"))
            {
                Dimension = Dimension.Stress, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic"]), Default = new PropertyValue.Real(0),
            },
            new("fractureEnergy", PropertyType.Real, new("破壊エネルギー", "Fracture energy"), new("割れた面を 1 m² 作るのに要るエネルギー。「引張強さ」と両方が 0 より大きいと割れる。ソーダ石灰ガラスは約 7.6、氷は約 1.4、コンクリートは約 140。弾性体として解く時に働く", "Energy needed to create 1 m² of crack surface; the body can break when this and the tensile strength are both above 0. About 7.6 for soda-lime glass, 1.4 for ice and 140 for concrete. Acts when solved as an elastic body"))
            {
                Dimension = Dimension.SurfaceEnergy, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic"]), Default = new PropertyValue.Real(0),
            },
            new("elongation", PropertyType.Real, new("延性破壊の始まる塑性ひずみ", "Plastic strain at ductile failure"), new("塑性ひずみがこの値を超えた所から傷んで切れる。引張強さと破壊エネルギーも要る。0 なら塑性では切れない", "Damage starts where the plastic strain exceeds this; also needs the tensile strength and fracture energy. 0 for no ductile failure"))
            {
                Min = 0, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic"]), Default = new PropertyValue.Real(0),
            },
            new("viscosity", PropertyType.Real, new("粘性率", "Viscosity"), new("流れにくさ。20 ℃ の水は約 0.001、食用油は約 0.07、蜂蜜は約 10", "Resistance to flow; about 0.001 for water at 20 °C, 0.07 for cooking oil and 10 for honey"))
            {
                Dimension = Dimension.Viscosity, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["fluid"]), Default = new PropertyValue.Real(0.001),
            },
            new("surfaceTension", PropertyType.Real, new("表面張力", "Surface tension"), new("空気との境目が縮もうとする力。20 ℃ の水は約 0.073、食用油は約 0.032、水銀は約 0.49。0 なら考えない。水滴が丸くなり、薄い水がまとまる。固体と壁には直角に接する（濡れ方の違いは未対応）", "Pull of the surface against air; about 0.073 for water at 20 °C, 0.032 for cooking oil and 0.49 for mercury. 0 to ignore. Drops round up and thin water gathers. Water meets solids and walls at a right angle (wetting is not modelled)"))
            {
                Dimension = Dimension.SurfaceTension, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["fluid"]), Default = new PropertyValue.Real(0.0728),
            },
            new("thickening", PropertyType.Real, new("粘りが10倍になる冷え方", "Cooling that thickens tenfold"), new("この温度だけ冷えると、粘性率が10倍になり、温まると減る。「粘性率」は「熱」の特性の「初めの温度」での値になる。溶岩は約 60 K、溶けたガラスは約 150 K、蜂蜜は約 20 K。0 なら温度で変わらない", "Cooling by this much makes the fluid ten times as viscous, and warming reverses it. The viscosity is the value at the initial temperature of the Heat trait. About 60 K for lava, 150 K for molten glass and 20 K for honey; 0 for no change"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, VisibleWhen = ("model", ["fluid"]), Default = new PropertyValue.Real(0),
            },
            new("expansion", PropertyType.Real, new("温まった時の膨張率", "Thermal expansion"), new("1 K 温まった時に体積が増える割合。「熱」の特性を付けると、温かい所が浮いて対流が起きる。水は 20 ℃ で約 0.0002、60 ℃ で約 0.0005", "Growth in volume per kelvin. With the Heat trait, warm fluid rises and convects. About 0.0002 for water at 20 °C and 0.0005 at 60 °C"))
            {
                Dimension = Dimension.Expansion, Min = -0.001, RequiresReset = true, VisibleWhen = ("model", ["fluid"]), Default = new PropertyValue.Real(2.07e-4),
            },
            new("friction", PropertyType.Real, new("摩擦係数", "Friction coefficient"), new("滑っている時の値。触れた相手との幾何平均を使う。鋼どうしは約 0.4、氷の上は約 0.02", "While sliding. Combined with the other body by the geometric mean. About 0.4 for steel on steel, 0.02 on ice"))
            {
                Min = 0, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed"]), Default = new PropertyValue.Real(0.3),
            },
            new("staticFriction", PropertyType.Real, new("静止摩擦係数", "Static friction coefficient"), new("滑り出すまで止めておける力の割合。摩擦係数より小さい値（0 を含む）なら、滑る時と同じ。鋼どうしは約 0.65、氷どうしは約 0.1", "Friction available before sliding starts; a value below the friction coefficient (including 0) means the same as sliding. About 0.65 for steel on steel, 0.1 for ice on ice"))
            {
                Min = 0, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed"]), Default = new PropertyValue.Real(0),
            },
            new("restitution", PropertyType.Real, new("反発係数", "Restitution"), new("ぶつかった後の速さ ÷ 前の速さ。1 ならエネルギーを失わない", "Speed after an impact ÷ speed before; 1 loses no energy"))
            {
                Min = 0, Max = 1, RequiresReset = true, VisibleWhen = ("model", ["auto", "rigid", "fixed"]), Default = new PropertyValue.Real(0.8),
            },
            new("charge", PropertyType.Real, new("電荷", "Charge"), new("帯電した物体どうしは、材質によらず、同じ符号なら退け合い、逆なら引き合う。電荷は物体の中に一様に分布するとみなす。こすった風船は約 1e-7、静電気の実験の大きな球で約 1e-5", "Charged bodies repel if the signs are equal and attract otherwise, whatever they are made of; uniform inside the body. About 1e-7 for a rubbed balloon and 1e-5 for a large laboratory sphere"))
            {
                Dimension = Dimension.Charge, RequiresReset = true, VisibleWhen = ("model", ["auto", "elastic", "rigid", "fixed"]), Default = new PropertyValue.Real(0),
            },
            Choice("support", new("支え", "Support"), new("支点で留めると、その点のまわりにだけ回る。「一体」グループの中に支点が2つあれば、2点を結ぶ軸のまわりに回る", "A pivot keeps one point in place so the body only turns about it. Two pivots in a unified group make an axis"), true, "free",
                new("free", new("なし", "None")), new("pivot", new("支点で留める", "Pivot"))) with { VisibleWhen = ("model", ["auto", "rigid"]) },
            new("pivot", PropertyType.Vector, new("支点の位置", "Pivot position"), new("このオブジェクトの中心から見た位置（オブジェクトの軸に沿う）", "Measured from the center of this object along its own axes"))
            {
                Dimension = Dimension.Length, RequiresReset = true, VisibleWhen = ("support", ["pivot"]), Default = new PropertyValue.Vector(Vector3D.Zero),
            },
            InitialVector("velocity", new("初速度", "Initial velocity"), Dimension.Velocity) with { VisibleWhen = ("model", ["auto", "elastic", "rigid", "fluid"]) },
            InitialVector("angularVelocity", new("初期角速度", "Initial angular velocity"), Dimension.AngularVelocity) with { VisibleWhen = ("model", ["auto", "elastic", "rigid"]) },
            new("thrust", PropertyType.Vector, new("推力による加速度", "Acceleration by thrust"), new("ワールド軸で、一定の力で押し続ける時の、力 ÷ 質量。光速に近づくほど、速くなりにくい。0 でない物があるシーンは特殊相対論で解き、重力は省く", "Force ÷ mass along the world axes, applied steadily. The closer to the speed of light, the less the speed grows. Scenes using it are solved with special relativity, without gravity"))
            {
                Dimension = Dimension.Acceleration, RequiresReset = true, VisibleWhen = ("model", ["auto", "rigid"]), Default = new PropertyValue.Vector(Vector3D.Zero),
            },
            Choice("trail", new("通った道", "Trail"), new("重力で回り合う天体が通った所に、小さな点を残す。軌道の向きが回る様子が分かる。ほかの物体では何も残らない", "Leaves small dots along the path of bodies orbiting by gravity, showing how the orbit turns; other bodies leave nothing"), true, "none",
                new("none", new("残さない", "None")), new("dots", new("点で残す", "Dots"))) with { VisibleWhen = ("model", ["auto", "rigid"]) },
        ]) { IsPhysical = true },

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
                Dimension = Dimension.Angle, RequiresReset = true, VisibleWhen = ("kind", ["hinge"]), Default = new PropertyValue.Real(0),
            },
            new("shiftStart", PropertyType.Real, new("時刻0の位置", "Position at time 0"), new("動く範囲とモーターの位置を測る 0 から見た、時刻0の位置。フィックスを入れていれば、書き換えるとつないだ物が動く", "Position at time 0 measured from the 0 of the range and the motor. With Fix on, changing it moves the joined object"))
            {
                Dimension = Dimension.Length, RequiresReset = true, VisibleWhen = ("kind", ["slide"]), Default = new PropertyValue.Real(0),
            },
            // 玉の向きは3つの角度では分かりにくいので、画面には出さない。物を動かすと決まる。
            new("lean", PropertyType.Vector, new("時刻0の傾き", "Tilt at time 0"), new("つないだ時の向きからの、つなぐ物 2 の回転（軸 × 角度、関節の座標）", "Rotation of object 2 from its joined direction (axis × angle, in joint coordinates)"))
            {
                Dimension = Dimension.Angle, RequiresReset = true, VisibleWhen = ("kind", []), Default = new PropertyValue.Vector(Vector3D.Zero),
            },
            Choice("turnRange", new("動く範囲", "Range"), new("つないだ時の向きを 0° とする。今の向きは「時刻0の角度」", "The angle when joined is 0°; see Angle at time 0 for the current one"), true, "free",
                new("free", new("限らない", "Unlimited")), new("limited", new("限る", "Limited"))) with { VisibleWhen = ("kind", ["hinge"]) },
            new("low", PropertyType.Real, new("回る範囲の下の端", "Lowest angle"), new("Z 軸の先から見て、つなぐ物 2 が時計回りに動ける角度。0 以下にする", "How far object 2 may turn clockwise seen from the tip of the Z axis; 0 or less"))
            {
                Dimension = Dimension.Angle, Min = -4 * Math.PI, Max = 0, RequiresReset = true, VisibleWhen = ("turnRange", ["limited"]), Default = new PropertyValue.Real(-Math.PI / 4),
            },
            new("high", PropertyType.Real, new("回る範囲の上の端", "Highest angle"), new("Z 軸の先から見て、つなぐ物 2 が反時計回りに動ける角度。0 以上にする", "How far object 2 may turn counterclockwise seen from the tip of the Z axis; 0 or more"))
            {
                Dimension = Dimension.Angle, Min = 0, Max = 4 * Math.PI, RequiresReset = true, VisibleWhen = ("turnRange", ["limited"]), Default = new PropertyValue.Real(Math.PI / 4),
            },
            Choice("coneRange", new("動く範囲", "Range"), new("Z 軸が、つないだ時の向きから傾ける角度。ねじれは限らない", "How far the Z axis may tilt from its direction when joined; twisting is not limited"), true, "free",
                new("free", new("限らない", "Unlimited")), new("limited", new("限る", "Limited"))) with { VisibleWhen = ("kind", ["ball"]) },
            new("cone", PropertyType.Real, new("傾く角度の上限", "Largest tilt"), new("どの向きにも、この角度まで傾く", "The same in every direction"))
            {
                Dimension = Dimension.Angle, Min = Math.PI / 180, Max = Math.PI * 179 / 180, RequiresReset = true, VisibleWhen = ("coneRange", ["limited"]), Default = new PropertyValue.Real(Math.PI / 4),
            },
            Choice("shiftRange", new("動く範囲", "Range"), new("つないだ時の位置を 0 とする。今の位置は「時刻0の位置」", "The position when joined is 0; see Position at time 0 for the current one"), true, "free",
                new("free", new("限らない", "Unlimited")), new("limited", new("限る", "Limited"))) with { VisibleWhen = ("kind", ["slide"]) },
            new("near", PropertyType.Real, new("動く範囲の下の端", "Lowest position"), new("つなぐ物 2 が、Z 軸と逆の向きに動ける距離。0 以下にする", "How far object 2 may move against the Z axis; 0 or less"))
            {
                Dimension = Dimension.Length, Max = 0, RequiresReset = true, VisibleWhen = ("shiftRange", ["limited"]), Default = new PropertyValue.Real(-0.5),
            },
            new("far", PropertyType.Real, new("動く範囲の上の端", "Highest position"), new("つなぐ物 2 が、Z 軸の向きに動ける距離。0 以上にする", "How far object 2 may move along the Z axis; 0 or more"))
            {
                Dimension = Dimension.Length, Min = 0, RequiresReset = true, VisibleWhen = ("shiftRange", ["limited"]), Default = new PropertyValue.Real(0.5),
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
            new("dryFriction", PropertyType.Real, new("乾いた摩擦", "Dry friction"), new("回す向きに関係なく一定の抵抗のトルク。この大きさより小さい力では、回り出さない", "Constant resisting torque; a smaller torque does not start the joint"))
            {
                Dimension = Dimension.Torque, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["hinge"]), Default = new PropertyValue.Real(0),
            },
            new("noLoadSpeed", PropertyType.Real, new("モーターの無負荷の速さ", "Motor no-load speed"), new("モーターが出せるトルクは速く回るほど直線で減り、この速さで 0 になる（直流モーターの特性）。0 なら限らない", "The motor torque falls linearly with speed and is zero at this speed (DC motor curve); 0 for no limit"))
            {
                Dimension = Dimension.AngularVelocity, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["hinge"]), Default = new PropertyValue.Real(0),
            },
            new("damping", PropertyType.Real, new("動きにくさ", "Damping"), new("回る速さに比例する抵抗。失った動きは熱になる", "Resistance proportional to the turning speed; the lost motion becomes heat"))
            {
                Dimension = Dimension.AngularDamping, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["hinge", "ball"]), Default = new PropertyValue.Real(0),
            },
            new("shiftDamping", PropertyType.Real, new("動きにくさ", "Damping"), new("動く速さに比例する抵抗。失った動きは熱になる", "Resistance proportional to the speed; the lost motion becomes heat"))
            {
                Dimension = Dimension.LinearDamping, Min = 0, RequiresReset = true, VisibleWhen = ("kind", ["slide"]), Default = new PropertyValue.Real(0),
            },
            Choice("contact", new("つないだ物どうし", "Joined objects"), new("関節の所では形が重なりやすいので、ふつうはすり抜けさせる。ほかの物とは、どちらでもぶつかる", "Shapes often overlap at a joint, so joined objects normally pass through each other. Both still collide with everything else"), true, "pass",
                new("pass", new("すり抜ける", "Pass through each other")), new("collide", new("ぶつかる", "Collide"))),
        ]) { IsPhysical = true },

        new(TraitKeys.Heat, new("熱", "Heat"),
        [
            new("temperature", PropertyType.Real, new("初めの温度", "Initial temperature"), new("時刻0の、物体の全体の温度。20 ℃ は 293.15 K", "Temperature of the whole body at time 0; 20 °C is 293.15 K"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, Default = new PropertyValue.Real(293.15),
            },
            new("conductivity", PropertyType.Real, new("熱伝導率", "Thermal conductivity"), new("熱の伝わりやすさ。銅は約 400、鉄は約 80、ガラスは約 1、水は約 0.6、木は約 0.15", "About 400 for copper, 80 for iron, 1 for glass, 0.6 for water and 0.15 for wood"))
            {
                Dimension = Dimension.Conductivity, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = new PropertyValue.Real(80),
            },
            new("capacity", PropertyType.Real, new("比熱", "Specific heat"), new("1 kg を 1 K 温めるのに要る熱。銅は約 385、鉄は約 450、ガラスは約 800、木は約 1700、水は約 4180", "Heat needed to warm 1 kg by 1 K: about 385 for copper, 450 for iron, 800 for glass, 1700 for wood and 4180 for water"))
            {
                Dimension = Dimension.HeatCapacity, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = new PropertyValue.Real(450),
            },
            new("emissivity", PropertyType.Real, new("放射率", "Emissivity"), new("表面が熱を光として出す割合。真っ黒な物は 1、磨いた金属は約 0.05、0 なら出さない", "Share of heat radiated by the surface compared with a black body; about 0.05 for polished metal, 0 for none"))
            {
                Min = 0, Max = 1, RequiresReset = true, Default = new PropertyValue.Real(0.9),
            },
            new("surroundings", PropertyType.Real, new("周りの温度", "Temperature of the surroundings"), new("物体を遠くで囲む壁と、触れている空気の温度", "Temperature of the distant walls and of the air around the body"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, Default = new PropertyValue.Real(293.15),
            },
            new("transfer", PropertyType.Real, new("空気への伝わりやすさ", "Heat transfer to air"), new("表面から空気などへ逃げる熱。真空なら 0、静かな空気は約 5〜10、風は約 10〜100", "Heat carried off by air: 0 in vacuum, about 5 to 10 in still air and 10 to 100 in wind"))
            {
                Dimension = Dimension.HeatTransfer, Min = 0, RequiresReset = true, Default = new PropertyValue.Real(0),
            },
            new("linearExpansion", PropertyType.Real, new("線膨張率", "Linear expansion"), new("1 K 温まった時に長さが伸びる割合。初めの温度を、力のかかっていない状態とし、「力学」のヤング率とポアソン比から、熱による変形と応力を求める。鋼は約 1.2e-5、銅は約 1.7e-5、ガラスは約 9e-6。0 なら求めない。流体には効かない", "Growth in length per kelvin; the initial temperature is free of stress, and the thermal deformation and stress follow from Young's modulus and Poisson's ratio. About 1.2e-5 for steel, 1.7e-5 for copper and 9e-6 for glass; 0 skips it. No effect on fluids"))
            {
                Dimension = Dimension.Expansion, Min = 0, RequiresReset = true, Default = new PropertyValue.Real(0),
            },
            new("latent", PropertyType.Real, new("融解熱", "Heat of melting"), new("融ける温度の固体 1 kg を、すべて液体にするのに要る熱。氷は約 334000、ガリウムは約 80000。0 なら融けない。流体には効かない", "Heat that turns 1 kg of solid at its melting point into liquid: about 334000 for ice and 80000 for gallium. With 0 it never melts. No effect on fluids"))
            {
                Dimension = Dimension.LatentHeat, Min = 0, RequiresReset = true, Default = new PropertyValue.Real(0),
            },
            new("melting", PropertyType.Real, new("融ける温度", "Melting point"), new("これより冷えると、同じ熱を出して固まる。氷は 273.15 K、ガリウムは 302.9 K", "Below it the liquid freezes and gives the heat back; 273.15 K for ice and 302.9 K for gallium"))
            {
                Dimension = Dimension.Temperature, Min = 0, RequiresReset = true, Default = new PropertyValue.Real(273.15),
            },
        ]) { IsPhysical = true },

        new(TraitKeys.Gas, new("気体", "Gas"),
        [
            new("pressure", PropertyType.Real, new("初めの圧力", "Initial pressure"), new("形状（直方体か円柱）の中を満たす気体の圧力。1 気圧は 101325 Pa。形状の端を横切る物体は、すき間の無いピストンとして働く。中を見るには、外観を透明にする", "Pressure of the gas filling the shape, a box or cylinder; 1 atm is 101325 Pa. A body that crosses the edge of the shape acts as a tight piston. Make the appearance transparent to see inside"))
            {
                Dimension = Dimension.Pressure, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = new PropertyValue.Real(101325),
            },
            new("temperature", PropertyType.Real, new("初めの温度", "Initial temperature"), new("押し縮めると上がり、広がると下がる", "Rises when the gas is compressed and falls when it expands"))
            {
                Dimension = Dimension.Temperature, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = new PropertyValue.Real(293.15),
            },
            Choice("medium", new("比熱", "Heat capacity"), new("「空気」は、比熱の実測値の表（200〜1000 K）を温度ごとに読む。強く縮めると比熱比が 1.4 より下がり、温度と圧力は一定の式より低くなる（293 K から 1/20 に縮めると、972 K ではなく 912 K）", "Air reads the measured specific heat for each temperature (200 to 1000 K). Under strong compression the ratio falls below 1.4 and the gas stays cooler than the constant-ratio law says (912 K instead of 972 K for a 20-fold compression from 293 K)"), true, "ratio",
                new("ratio", new("比熱比を指定（一定）", "Constant ratio")), new("air", new("空気（温度で変わる）", "Air (varies with temperature)"))),
            new("ratio", PropertyType.Real, new("比熱比", "Heat capacity ratio"), new("空気、窒素、酸素は 1.4、ヘリウムとアルゴンは 1.667、二酸化炭素は約 1.3。大きいほど、押し縮めた時に熱くなる", "1.4 for air, 1.667 for helium and argon, about 1.3 for carbon dioxide; the larger, the hotter it gets when compressed"))
            {
                Min = 1.01, Max = 1.667, RequiresReset = true, Default = new PropertyValue.Real(1.4), VisibleWhen = ("medium", ["ratio"]),
            },
            new("outside", PropertyType.Real, new("外の圧力", "Pressure outside"), new("ピストンを反対側から押す空気の圧力。真空なら 0", "Pressure of the air on the other side of the piston; 0 for vacuum"))
            {
                Dimension = Dimension.Pressure, Min = 0, RequiresReset = true, Default = new PropertyValue.Real(101325),
            },
        ]) { IsPhysical = true },

        new(TraitKeys.Electromagnetism, new("電磁気", "Electromagnetism"),
        [
            Choice("role", new("種類", "Kind"), new("磁石は円柱、コイルはトーラスの形にし、「力学」も付ける。荷電粒子かアンテナがあるシーンでは、ほかの物体は止まったままになる", "A magnet must be a cylinder and a coil a torus, both with the Dynamics trait. Other bodies stay still in a scene with charged particles or antennas"), true, "magnet",
                new("magnet", new("磁石", "Magnet")), new("coil", new("コイル、金属の輪", "Coil or metal ring")), new("particle", new("荷電粒子", "Charged particle")),
                new("antenna", new("アンテナ", "Antenna")), new("matter", new("電波を通す物、反射する物", "Matter that passes or reflects radio waves"))),
            Choice("particle", new("粒子", "Particle"), new("飛ばす粒子。形状は目印で、大きさは運動に影響しない", "Particle to launch; its shape is only a marker and does not affect the motion"), true, "electron",
                new("electron", new("電子（−1）", "Electron (−1)")), new("positron", new("陽電子（＋1）", "Positron (+1)")), new("proton", new("陽子（＋1）", "Proton (+1)")), new("alpha", new("アルファ粒子（＋2）", "Alpha particle (+2)"))) with { VisibleWhen = ("role", ["particle"]) },
            new("velocity", PropertyType.Vector, new("初速度", "Initial velocity"), new("ワールド軸で測る。光速（299,792,458 m/s）より小さくする", "Along the world axes; below the speed of light (299,792,458 m/s)"))
            {
                Dimension = Dimension.Velocity, RequiresReset = true, VisibleWhen = ("role", ["particle"]), Default = new PropertyValue.Vector(new(1e6, 0, 0)),
            },
            new("remanence", PropertyType.Real, new("磁石の強さ", "Remanence"), new("残留磁束密度。＋Z（青の軸）の向きが N 極。負にすると逆になる。ネオジム磁石は約 1.2、フェライト磁石は約 0.4", "Remanent flux density; north faces +Z (blue axis), or −Z if negative. About 1.2 for neodymium and 0.4 for ferrite"))
            {
                Dimension = Dimension.MagneticField, RequiresReset = true, VisibleWhen = ("role", ["magnet"]), Default = new PropertyValue.Real(1.2),
            },
            new("turns", PropertyType.Real, new("巻き数", "Turns"), new("導線を巻いた回数。輪の断面を導線がすき間なく埋めるとみなす。金属の輪は 1", "Number of turns of wire filling the cross-section; 1 for a solid ring"))
            {
                Min = 1, RequiresReset = true, VisibleWhen = ("role", ["coil"]), Default = new PropertyValue.Real(1),
            },
            new("resistivity", PropertyType.Real, new("抵抗率", "Resistivity"), new("電気の通しにくさ。銅は 1.68e-8、アルミは 2.65e-8、鉄は約 1e-7。0 なら超伝導体の輪のように、電流が減らない", "1.68e-8 for copper, 2.65e-8 for aluminium and about 1e-7 for iron; with 0 the current never decays, as in a superconducting ring"))
            {
                Dimension = Dimension.Resistivity, Min = 0, RequiresReset = true, VisibleWhen = ("role", ["coil"]), Default = new PropertyValue.Real(1.68e-8),
            },
            new("voltage", PropertyType.Real, new("電池の電圧", "Battery voltage"), new("コイルにつないだ電池。0 なら、両端をつないだだけの輪になる。正の時、電流は＋Z の向きに磁場を作る", "Battery connected to the coil; 0 closes the loop without one. A positive voltage makes a field along +Z"))
            {
                Dimension = Dimension.Voltage, RequiresReset = true, VisibleWhen = ("role", ["coil"]), Default = new PropertyValue.Real(0),
            },
            new("frequency", PropertyType.Real, new("周波数", "Frequency"), new("アンテナの電流が1秒に振動する回数。電波の波長は 299,792,458 m/s ÷ 周波数で、1 GHz なら約 30 cm。シーンの中のアンテナは、すべて同じ値にする", "The wavelength is 299,792,458 m/s divided by it, about 30 cm at 1 GHz; all antennas in a scene share one value"))
            {
                Dimension = Dimension.Frequency, Min = 0, ExclusiveMin = true, RequiresReset = true, VisibleWhen = ("role", ["antenna"]), Default = new PropertyValue.Real(1e9),
            },
            new("current", PropertyType.Real, new("電流の振幅", "Current amplitude"), new("円柱の形にしたアンテナの、真ん中に流れる電流。長さが波長の半分を超える時は、最も大きい所の電流", "At the middle of the cylinder; for antennas longer than half a wavelength, at the largest point"))
            {
                Dimension = Dimension.Current, Min = 0, RequiresReset = true, VisibleWhen = ("role", ["antenna"]), Default = new PropertyValue.Real(1),
            },
            new("phase", PropertyType.Real, new("位相の遅れ", "Phase delay"), new("ほかのアンテナより、振動をどれだけ遅らせるか。1周期は 360°。並べたアンテナでずらすと、電波の進む向きが変わる", "360° is one period; delaying neighbouring antennas steers the beam"))
            {
                Dimension = Dimension.Angle, RequiresReset = true, VisibleWhen = ("role", ["antenna"]), Default = new PropertyValue.Real(0),
            },
            new("permittivity", PropertyType.Real, new("比誘電率", "Relative permittivity"), new("この値の平方根だけ、電波が遅くなる。空気は約 1、テフロンは 2.1、ガラスは約 5、水は約 80", "Radio waves slow down by its square root; about 1 for air, 2.1 for PTFE, 5 for glass and 80 for water"))
            {
                Min = 1, RequiresReset = true, VisibleWhen = ("role", ["matter"]), Default = new PropertyValue.Real(1),
            },
            new("conductivity", PropertyType.Real, new("導電率", "Conductivity"), new("電気の通しやすさ。銅は 6.0e7、海水は約 5。大きいと電波を反射し、中くらいだと吸収して熱になる", "6.0e7 for copper and about 5 for sea water; large values reflect radio waves and moderate ones absorb them"))
            {
                Dimension = Dimension.ElectricConductivity, Min = 0, RequiresReset = true, VisibleWhen = ("role", ["matter"]), Default = new PropertyValue.Real(5.95e7),
            },
        ]) { IsPhysical = true },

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
                Dimension = Dimension.MagneticField, Min = 0, RequiresReset = true, VisibleWhen = ("quantity", ["magnetic"]), Default = new PropertyValue.Real(0),
            },
            new("fullElectric", PropertyType.Real, new("最も濃くする強さ", "Strength of the full color"), new("これより強い所は、同じ色になる。0 なら自動", "Stronger places get the same color; 0 for automatic"))
            {
                Dimension = Dimension.ElectricField, Min = 0, RequiresReset = true, VisibleWhen = ("quantity", ["electric"]), Default = new PropertyValue.Real(0),
            },
        ]) { IsPhysical = true },
    ];

    public static TraitDefinition? Find(string key) => Traits.FirstOrDefault(t => t.Key == key);

    private static PropertyDefinition Joined(string key, LocalizedText name) =>
        new(key, PropertyType.Reference, name, new("「形状」と「力学」を持つ物体か、「一体」グループ。空間に固定すると、相手は動かない点になる", "An object with a shape and dynamics, or a unified group. When fixed in space, the other side is a point that does not move"))
        {
            RequiresReset = true, Empty = new("空間に固定", "Fixed in space"), Default = new PropertyValue.Reference(null),
        };

    /// <summary>「現れる・消える」と「動く」で共通の、条件の項目。</summary>
    private static PropertyDefinition[] Condition() =>
    [
        Choice("when", new("条件", "When"), new("いつそうするか。相手との距離は、水平に測る", "When to do it; distances are horizontal"), true, "always",
            new("always", new("いつも", "Always")), new("near", new("相手が近い", "Target is near")), new("far", new("相手が遠い", "Target is far")), new("after", new("時刻を過ぎた", "After a time"))),
        new("target", PropertyType.Reference, new("相手", "Target"), new("距離を測り、付いていく物。関節でつないだ体は、グループか胴体を選ぶ", "Object to measure from and follow; for a jointed body choose its group or torso"))
        {
            RequiresReset = true, Empty = new("選んでいない", "Not chosen"), Default = new PropertyValue.Reference(null),
        },
        new("distance", PropertyType.Real, new("条件の距離", "Condition distance"), new("これより近い、または遠い時", "Nearer or farther than this"))
        {
            Dimension = Dimension.Length, Min = 0, RequiresReset = true, VisibleWhen = ("when", ["near", "far"]), Default = new PropertyValue.Real(2),
        },
        new("time", PropertyType.Real, new("条件の時刻", "Condition time"), new("この時刻から後", "From this time on"))
        {
            Dimension = Dimension.Time, Min = 0, RequiresReset = true, VisibleWhen = ("when", ["after"]), Default = new PropertyValue.Real(1),
        },
    ];

    private static PropertyDefinition Turning(string key, LocalizedText name) =>
        new(key, PropertyType.Real, name, new("限界を 1 とする速さ。軸は軌道の面に垂直で、負にすると軌道と逆に回る", "1 is the limit. The axis is perpendicular to the orbit; a negative value turns against it"))
        {
            Min = -0.8, Max = 0.8, RequiresReset = true, Default = new PropertyValue.Real(0),
        };

    private static PropertyDefinition Choice(string key, LocalizedText name, LocalizedText description, bool reset, string value, params ChoiceOption[] options) =>
        new(key, PropertyType.Choice, name, description)
        {
            Options = [.. options], RequiresReset = reset, Default = new PropertyValue.Text(value),
        };

    /// <summary>画像の大きさ。小数は、近い整数とみなす。</summary>
    private static PropertyDefinition Pixels(string key, LocalizedText name, double value) =>
        new(key, PropertyType.Real, name, new("映像として計算する画素の数。画角は、短い辺で決まる", "Pixels computed for the picture; the field of view applies to the shorter side"))
        {
            Unit = new("px", 1), Min = 16, Max = 1024, Default = new PropertyValue.Real(value),
        };

    /// <summary>関節を動かす値。物の配置は変えないので、再生中にも変えられ、時刻0に戻さない。</summary>
    private static PropertyDefinition Drive(string key, LocalizedText name, LocalizedText description, Dimension dimension, double value, string when, params string[] values) =>
        new(key, PropertyType.Real, name, description) { Dimension = dimension, EditableWhileRunning = true, VisibleWhen = (when, [.. values]), Default = new PropertyValue.Real(value) };

    private static PropertyDefinition Length(string key, LocalizedText name, LocalizedText description, double factor, params string[] shapes) =>
        new(key, PropertyType.Real, name, description)
        {
            Dimension = Dimension.Length, Min = 0, ExclusiveMin = true, RequiresReset = true,
            VisibleWhen = ("kind", [.. shapes]),
            Default = new PropertyValue.Real(factor),
        };

    private static PropertyDefinition SliceLength(string key, LocalizedText name, LocalizedText description) =>
        new(key, PropertyType.Real, name, description)
        {
            Dimension = Dimension.Length, Min = 0, ExclusiveMin = true, RequiresReset = true, Default = new PropertyValue.Real(1),
        };

    private static PropertyDefinition Color(string key, Vector3D value) =>
        new(key, PropertyType.Color, new("色", "Color"), new("線形 RGB（0〜1）", "Linear RGB (0 to 1)"))
        {
            Min = 0, Max = 1, Default = new PropertyValue.Vector(value),
        };

    private static PropertyDefinition InitialVector(string key, LocalizedText name, Dimension dimension) =>
        new(key, PropertyType.Vector, name, new("時刻0での値（ワールド座標）", "Value at time 0 in world coordinates"))
        {
            Dimension = dimension, RequiresReset = true, Default = new PropertyValue.Vector(Vector3D.Zero),
        };
}
