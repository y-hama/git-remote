using System.Collections.Immutable;

namespace UniPhys.Core;

public sealed record Trait(string Key, ImmutableSortedDictionary<string, PropertyValue> Values)
{
    /// <summary>材質の値に連動している項目。ほかの項目の値は、この物が持つ値（材質の上書き）。</summary>
    public ImmutableArray<string> Linked { get; init; } = [];
    public bool Follows(string key) => Linked.Contains(key);

    /// <summary>値を変える。材質に連動していた項目は、この値の上書きになる。</summary>
    public Trait With(string key, PropertyValue value) => this with { Values = Values.SetItem(key, value), Linked = Linked.Remove(key) };
    /// <summary>材質の値にして、連動させる。</summary>
    public Trait Follow(string key, PropertyValue value) => this with { Values = Values.SetItem(key, value), Linked = Follows(key) ? Linked : Linked.Add(key) };
    public Trait Release(string key) => this with { Linked = Linked.Remove(key) };
    public double Real(string key) => ((PropertyValue.Real)Values[key]).Value;
    public string Text(string key) => ((PropertyValue.Text)Values[key]).Value;
    public Vector3D Vector(string key) => ((PropertyValue.Vector)Values[key]).Value;
    public Guid? Reference(string key) => ((PropertyValue.Reference)Values[key]).Value;
}

/// <summary>
/// 体（物体かグループ）が持つ、学んだ動き。シーンやグループのファイルに一緒に保存し、別の所に置いても、動きが付いていく。
/// </summary>
/// <param name="Title">何を学んだかの説明。</param>
/// <param name="Parts">学んだ時の、体の中の各要素のコードでの名前（Subtree の順）。名前を変えた写しでも、学んだコードが自分の体を指せる。</param>
/// <param name="Policy">学習結果（.uniphys-policy と同じ JSON）。中身は学習の側が読む。</param>
public sealed record Skill(string Title, ImmutableArray<string> Parts, string Policy);

/// <summary>ツリーの要素。姿勢は親からの相対値。</summary>
public abstract record SceneNode(Guid Id, string Name)
{
    public Guid? Parent { get; init; }
    /// <summary>コーディング用の英名。</summary>
    public string Code { get; init; } = "";
    /// <summary>学んだ動き。無ければ null。</summary>
    public Skill? Skill { get; init; }
    public Pose Pose { get; init; } = Pose.Identity;
    /// <summary>描く時刻での速度（ワールド座標、m/s）。計算の結果を描く時だけ入り、保存も編集もしない。</summary>
    public Vector3D Motion { get; init; }
    /// <summary>描く時刻から見た、過去の動き（ワールド座標）。Motion のまま来たのなら空。Motion と同じく、描く時だけ入る。</summary>
    public ImmutableArray<Passage> Past { get; init; } = [];
}

public sealed record SceneObject(Guid Id, string Name) : SceneNode(Id, Name)
{
    public Vector3D Scale { get; init; } = Vector3D.One;
    /// <summary>付与した順に並ぶ特性。</summary>
    public ImmutableArray<Trait> Traits { get; init; } = [];

    public Trait? Trait(string key) => Traits.FirstOrDefault(t => t.Key == key);
    /// <summary>つないだ物を一緒に動かす関節か。</summary>
    public bool IsFixedJoint => Trait(TraitKeys.Joint)?.Text("fix") == "on";
    public bool IsPhysical => Traits.Any(t => SchemaCatalog.Find(t.Key)!.IsPhysical);
}

public sealed record SceneGroup(Guid Id, string Name) : SceneNode(Id, Name)
{
    public ImmutableArray<Guid> Children { get; init; } = [];
    /// <summary>「一体として扱う」。</summary>
    public bool Unified { get; init; }
    /// <summary>1つの塊（Structure）として扱う時の情報。普通のグループなら null。</summary>
    public StructureInfo? Structure { get; init; }
}

/// <summary>周りから来る光。Sky は曇り空（CIE の標準曇天空）、Room はどの向きからも同じ明るさの部屋、Clear は太陽と晴れた空、Image は全方位の明るさの画像。</summary>
public enum Surroundings { None, Sky, Room, Clear, Image }

/// <summary>常設の自由カメラ。注視点を中心に回る。角度はラジアン。</summary>
public sealed record FreeCamera(Vector3D Target, double Distance, double Azimuth, double Elevation, double Fov);

public sealed record ViewSettings(FreeCamera FreeCamera)
{
    /// <summary>表示に使うカメラ。null は自由カメラ。</summary>
    public Guid? ActiveCamera { get; init; }
    /// <summary>自由カメラの注視点を、選択オブジェクト（無ければ <see cref="FollowTarget"/>、それも無ければ最初の動く物）の移動に合わせて動かすか。落ちる物や走る物を見失わないため。</summary>
    public bool Follow { get; init; }
    /// <summary>何も選んでいない時に追う物。追うを入れた時に選んでいた物。</summary>
    public Guid? FollowTarget { get; init; }
    public bool ShowGrid { get; init; } = true;
    public bool ShowAxes { get; init; } = true;
    /// <summary>環境光による表示。全体を見渡すための光を加える。false なら光源だけで描く。</summary>
    public bool AmbientLight { get; init; }

    /// <summary>光の量に合わせて、露出を決めるか。false なら、光の量をそのまま写す。</summary>
    public bool AutoExposure { get; init; }
    /// <summary>露出の補正 [段]。1 段ごとに、2倍明るく写す。光の量は変えない。</summary>
    public double ExposureStops { get; init; }
    /// <summary>周りから来る光。空や部屋。</summary>
    public Surroundings Surroundings { get; init; }
    /// <summary>周りの光が、上を向いた面を照らす明るさ（照度）[lx]。</summary>
    public double SurroundingsLux { get; init; } = RoomLux;
    /// <summary>晴れた空の時の、太陽の高さと向き [rad]。向きは +X から +Y へ測る。</summary>
    public double SunElevation { get; init; } = Math.PI / 4;
    public double SunAzimuth { get; init; }
    /// <summary>晴れた空の時の、空気の濁りの係数 Tv。</summary>
    public double Turbidity { get; init; } = 2.5;
    /// <summary>全方位の明るさの画像の名前（拡張子なし）。</summary>
    public string SurroundingsImage { get; init; } = DefaultImage;
    /// <summary>画像を +Z のまわりに回す角度 [rad]。</summary>
    public double SurroundingsTurn { get; init; }
    public const string DefaultImage = "room-lobby";
    public static bool CanRaise(double elevation) => elevation is >= 0 and <= Math.PI / 2;
    public static bool CanTurn(double angle) => double.IsFinite(angle) && Math.Abs(angle) <= 4 * Math.PI;
    public static bool CanCloud(double turbidity) => turbidity is >= Daylight.Clearest and <= Daylight.Haziest;
    public static bool CanName(string image) => image.Length is > 0 and <= 100 && image.IndexOfAny(['/', '\\', ':']) < 0 && !image.StartsWith('.');

    /// <summary>照明の「強さ」1 が表す照度 [lx]。強さ 1 の点の光源は、5 m 離れた面をこの明るさで照らし、露出を変えなければ、白い面は画面の最も明るい値になる。</summary>
    public const double LuxPerUnit = 500;

    /// <summary>晴れた空の時の、水平な面の明るさ（太陽と空を合わせた照度）[lx]。null なら、太陽の高さと空気の濁りから決まる現実の値。</summary>
    public double? ClearLux { get; init; }

    /// <summary>太陽の高さと空気の濁りから決まる、晴れた日の水平な面の照度 [lx]。</summary>
    public double DaylightLux => Daylight.SkyLux(SunElevation, Turbidity) + Daylight.SunLux(SunElevation, Turbidity) * Math.Max(0, Math.Sin(SunElevation));

    /// <summary>晴れた空の太陽と空の光に掛ける倍率。</summary>
    public double ClearScale => ClearLux is { } chosen && DaylightLux > 0 ? chosen / DaylightLux : 1;

    /// <summary>画面で曇り空か晴れた空を選んだ時の初めの明るさ [lx]。露出の補正が 0 のままで、白く飛ばない値（<see cref="LuxPerUnit"/> と同じ）。</summary>
    public const double ChosenSkyLux = LuxPerUnit;
    /// <summary>周りの光を選んだ時の初めの照度 [lx]。明るい室内と、曇りの日の屋外。</summary>
    public const double RoomLux = 300, SkyLux = 5000;
    public static bool CanExpose(double stops) => stops is >= -16 and <= 16;
    public static bool CanSurround(double lux) => lux is >= 0 and <= 200_000;

    /// <summary>物体に当たって跳ね返った光が、ほかの物体を照らす分も描くか。</summary>
    public bool IndirectLight { get; init; }
    /// <summary>温度を計算する物体を、温度を表す色で描く。</summary>
    public bool ShowHeat { get; init; }
    /// <summary>選択オブジェクトの通り道と、別の時刻の姿を重ねるか。</summary>
    public bool ShowTrail { get; init; }
    /// <summary>画面の輪郭と、間接光のざらつきを消すか。高解像度の静止画には使わない。</summary>
    public bool Denoise { get; init; } = true;
    /// <summary>見え方の光の速さ [m/s]。null なら実際の値。動きの計算には使わない。</summary>
    public double? LightSpeed { get; init; }
    /// <summary>温度の色の範囲 [K]。null なら、再生を始めてからの最低と最高の温度に合わせる。</summary>
    public (double Low, double High)? HeatRange { get; init; }
    /// <summary>熱い物が出す光を描く時の、最も明るく写す温度 [K]。null なら描かない。</summary>
    public double? Glow { get; init; }
    /// <summary>最も明るく写す温度に使える値か。これより冷たい物の光は、色の表で表せない。</summary>
    public static bool CanGlow(double kelvin) => kelvin is >= 300 and <= 100_000;
}

/// <summary>弾性体の解き方。Mpm は、ニュートン力学による検証用で、Gpr の結果と見比べるために使う。</summary>
public enum ElasticMethod { Gpr, Mpm }

/// <summary>学習の回し方。</summary>
/// <param name="Units">同時に並べるユニット（世界）の数。</param>
/// <param name="Speed">1つの世界の実時間比の目標。0 は上限なし。</param>
/// <param name="TrialTime">1回の試しの長さ [s]。</param>
/// <param name="Every">方策を呼ぶ間隔。物理のステップの数。</param>
/// <param name="ImageSize">学習で使うカメラの画像の、一辺の画素の数。</param>
/// <param name="Fluid">水を式で表さず、実際の流体を解きながら1つのユニットで学ぶ（追加の学習）。</param>
public sealed record LearningProperties(int Units = 256, double Speed = 0, double TrialTime = 10, int Every = 5, int ImageSize = 32, int Seed = 1, bool Fluid = false, string Method = LearningMethods.Ppo);

/// <summary>学習手法の名前。保存する値。</summary>
public static class LearningMethods
{
    public const string Ppo = "ppo", Sac = "sac";
    public static bool Known(string method) => method is Ppo or Sac;
    public static string Title(string method) => method.ToUpperInvariant();
}

/// <summary>学習設定。何を学ばせるかは、すべてユーザが決める。</summary>
/// <param name="Unit">ユニット（学習させる環境の物の配置）。学習設定を持たないシーン。</param>
/// <param name="Code">観測、報酬、打ち切る条件などを書いた C# のコード。</param>
public sealed record LearningSetup(Scene Unit, string Code, LearningProperties Properties)
{
    /// <summary>試しを始めるたびに引き直す、現実とのずれ（雑音、遅れ、モーターの強さなど）。空なら何も加えない。</summary>
    public ImmutableArray<Variation> Variations { get; init; } = [];
}

/// <summary>
/// 時刻0のシーンの定義。不変であり、描画など他のスレッドへそのまま渡せる。
/// 時間発展で変わる状態はここには持たない。
/// </summary>
public sealed record Scene(ViewSettings View)
{
    public ImmutableDictionary<Guid, SceneNode> Nodes { get; init; } = ImmutableDictionary<Guid, SceneNode>.Empty;
    public ImmutableArray<Guid> Roots { get; init; } = [];
    public ElasticMethod Method { get; init; }
    /// <summary>計算の細かさ（<see cref="Core.Detail"/>）。0 が、計算するデバイスの標準。</summary>
    public int Detail { get; init; }
    /// <summary>グループから作ったメッシュの形。鍵は SceneMeshes.Key。</summary>
    public ImmutableDictionary<string, Mesh> Meshes { get; init; } = ImmutableDictionary<string, Mesh>.Empty;
    /// <summary>作ったメッシュ。「追加」に並べ、何個でも置ける。1つにつき、置く物（1つのオブジェクトか、関節でつないだグループ）だけを持つシーン。</summary>
    public ImmutableArray<Scene> Library { get; init; } = [];
    /// <summary>一様な重力加速度 [m/s²]。遠くの大きな天体の引力を、近くで一様とみなす。0 なら何もない空間。</summary>
    public Vector3D Gravity { get; init; }
    /// <summary>物の周りを満たすもの（空気など）。抗力、浮力、風を物体に働かせる。</summary>
    public Medium Medium { get; init; } = Medium.Vacuum;
    /// <summary>このシーンで作った材質。</summary>
    public ImmutableArray<MaterialDefinition> Materials { get; init; } = [];
    /// <summary>このシーンで指定した、材質の組の摩擦係数。</summary>
    public ImmutableArray<FrictionPair> Frictions { get; init; } = [];
    /// <summary>答えのわかる量の確かめ。計算の結果には影響しない。</summary>
    public ImmutableArray<Check> Checks { get; init; } = [];
    /// <summary>時間倍率。1秒に進める、シミュレーションの時間 [s]。</summary>
    public double TimeScale { get; init; } = 1;
    /// <summary>画面に出す時だけ手前に重ねる線（重心の軌跡）。保存しない。</summary>
    public ImmutableArray<Stroke> Strokes { get; init; } = [];
    /// <summary>学習設定。まだ作っていなければ null。</summary>
    public LearningSetup? Learning { get; init; }

    public static Scene Create() => new(new ViewSettings(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 3, Math.PI / 6, Math.PI / 4)));

    /// <summary>画面で新しく作るシーン。地球の上で、周りには何も無い状態（周りの光なし、周りを満たすものなし）から始める。露出の自動は切ってある。</summary>
    public static Scene CreateForViewing() => Create() is var scene
        ? scene with { Gravity = new(0, 0, -StandardGravity) }
        : scene;

    /// <summary>地球の標準重力加速度 [m/s²]。</summary>
    public const double StandardGravity = 9.80665;

    public ImmutableArray<Guid> ChildrenOf(Guid? parent) => parent is { } id ? ((SceneGroup)Nodes[id]).Children : Roots;

    public Pose WorldPose(Guid id)
    {
        var node = Nodes[id];
        return node.Parent is { } parent ? WorldPose(parent) * node.Pose : node.Pose;
    }

    /// <summary>自身を含む子孫を、親が先になる順で返す。</summary>
    public IEnumerable<SceneNode> Subtree(Guid id)
    {
        var node = Nodes[id];
        yield return node;
        if (node is SceneGroup group)
            foreach (var child in group.Children)
                foreach (var n in Subtree(child))
                    yield return n;
    }

    public IEnumerable<SceneNode> InTreeOrder() => Roots.SelectMany(Subtree);

    /// <summary>id を含む、最も外側のグループ。どのグループにも入っていなければ null。</summary>
    public Guid? TopGroup(Guid id)
    {
        var top = id;
        while (Nodes[top].Parent is { } parent)
            top = parent;
        return Nodes[top] is SceneGroup ? top : null;
    }

    /// <summary>カメラの一覧と映像に出す名前。グループに入っていれば「グループ名-カメラ名」。同じ名前のグループが複数あれば、一覧の順の番号を付けて区別する。</summary>
    public string CameraLabel(Guid id)
    {
        var name = Nodes[id].Name;
        if (TopGroup(id) is not { } top)
            return name;
        var group = Nodes[top].Name;
        var same = Roots.Where(r => Nodes[r] is SceneGroup && Nodes[r].Name == group).ToList();
        return $"{group}{(same.Count > 1 ? $"({same.IndexOf(top) + 1})" : "")}-{name}";
    }

    /// <summary>一塊として運動する単位。最も外側の「一体」グループ。無ければ null。</summary>
    public Guid? UnifiedRoot(Guid id)
    {
        Guid? result = null;
        for (Guid? current = id; current is { } c; current = Nodes[c].Parent)
            if (Nodes[c] is SceneGroup { Unified: true })
                result = c;
        return result;
    }

    /// <summary>ハンドルを出す点。フィックスした関節でつないだ「一体」グループは、原点が物から離れていることがあるので、中の物の真ん中とする。</summary>
    public Vector3D HandlePoint(Guid id)
    {
        if (Nodes[id] is SceneGroup { Unified: true } && Nodes.Values.Any(n => n is SceneObject { IsFixedJoint: true } joint
            && new[] { "first", "second" }.Any(side => joint.Trait(TraitKeys.Joint)!.Reference(side) is { } to && Nodes.ContainsKey(to) && (to == id || UnifiedRoot(to) == id))))
        {
            var parts = Subtree(id).OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Shape) is not null).Select(n => WorldPose(n.Id).Position).ToArray();
            if (parts.Length > 0)
                return parts.Aggregate((a, b) => a + b) * (1.0 / parts.Length);
        }
        return WorldPose(id).Position;
    }

    internal Scene Set(SceneNode node) => this with { Nodes = Nodes.SetItem(node.Id, node) };

    internal Scene SetChildren(Guid? parent, ImmutableArray<Guid> children) =>
        parent is { } id ? Set((SceneGroup)Nodes[id] with { Children = children }) : this with { Roots = children };
}
