using System.Collections.Immutable;

namespace UniPhys.Core;

/// <summary>ばらつきの分布。値は試しを始めるたびに、世界ごとに引き直す。</summary>
public enum Spread
{
    /// <summary>Low から High まで、どの値も同じ確率。</summary>
    Uniform,
    /// <summary>平均 Low、標準偏差 High の正規分布。0 より小さくできない量は 0 で打ち切る。</summary>
    Normal,
    /// <summary>Low から High まで、桁ごとに同じ確率。どちらも正の値。</summary>
    LogUniform,
}

/// <summary>何にばらつきを与えるか。</summary>
public enum VariedPart
{
    /// <summary>方策が受け取る値（観測）。</summary>
    Sensor,
    /// <summary>方策が出した行動が、モーターや力に届くまで。</summary>
    Action,
    /// <summary>物と関節の性質。個体差や、測った値の誤差。</summary>
    Body,
}

/// <summary>ばらつかせられる量の1つ。この一覧に1行足し、使う所を書けば、保存と画面の一覧まで扱える。</summary>
/// <param name="Least">取れる最小の値。</param>
/// <param name="Most">取れる最大の値。</param>
/// <param name="Low">加えた時の初めの範囲。</param>
public sealed record VariedQuantity(string Key, VariedPart Part, LocalizedText Name, string Unit, double Least, double Most, double Low, double High, LocalizedText Hint);

public static class VariedQuantities
{
    public const string SensorNoise = "sensorNoise", SensorBias = "sensorBias", SensorDelay = "sensorDelay", SensorStep = "sensorStep", SensorLoss = "sensorLoss",
        ActionNoise = "actionNoise", ActionDelay = "actionDelay", ActionStep = "actionStep", ActionLoss = "actionLoss", MotorLag = "motorLag", MotorStrength = "motorStrength",
        BodyMass = "bodyMass", BodyFriction = "bodyFriction", JointFriction = "jointFriction", MotorSpeed = "motorSpeed";

    /// <summary>遅れの上限 [s]。</summary>
    public const double LongestDelay = 0.5;

    public static readonly ImmutableArray<VariedQuantity> All =
    [
        new(SensorNoise, VariedPart.Sensor, new("雑音", "Noise"), "", 0, 1e6, 0, 0.02,
            new("受け取る値のそれぞれに、毎回違う正規分布の雑音を加えます。値は雑音の標準偏差で、単位は観測の値と同じです。",
                "Adds fresh Gaussian noise to every value the policy receives. The setting is its standard deviation, in the unit of the observation.")),
        new(SensorBias, VariedPart.Sensor, new("ずれ", "Offset"), "", -1e6, 1e6, -0.02, 0.02,
            new("試しの間ずっと同じだけずれます。センサーの取り付けの誤差や、ゼロ点のずれに当たります。", "A constant error during one trial, such as a mounting or zero-point error.")),
        new(SensorDelay, VariedPart.Sensor, new("遅れ", "Delay"), "s", 0, LongestDelay, 0, 0.04,
            new("値が遅れて届きます。判断の間隔の整数倍に丸めます。", "Values arrive late, rounded to a whole number of decision intervals.")),
        new(SensorStep, VariedPart.Sensor, new("刻み", "Resolution"), "", 0, 1e6, 0.01, 0.01,
            new("値をこの刻みに丸めます。エンコーダーなどの分解能に当たります。", "Rounds values to this step, like the resolution of an encoder.")),
        new(SensorLoss, VariedPart.Sensor, new("欠け", "Dropout"), "", 0, 0.9, 0, 0.05,
            new("この確率で値が届かず、前に届いた値が残ります。", "With this probability a value is lost and the previous one stays.")),
        new(ActionNoise, VariedPart.Action, new("雑音", "Noise"), "", 0, 1, 0, 0.02,
            new("行動（−1〜1）に雑音を加えます。値は標準偏差です。", "Adds noise to the action (-1 to 1). The setting is its standard deviation.")),
        new(ActionDelay, VariedPart.Action, new("指令の遅れ", "Command delay"), "s", 0, LongestDelay, 0, 0.04,
            new("指令が遅れて届きます。物理の1ステップ（約4ミリ秒）の単位です。", "Commands arrive late, in units of one physics step (about 4 ms).")),
        new(ActionStep, VariedPart.Action, new("刻み", "Resolution"), "", 0, 1, 0.01, 0.01,
            new("行動（−1〜1）をこの刻みに丸めます。", "Rounds the action (-1 to 1) to this step.")),
        new(ActionLoss, VariedPart.Action, new("欠け", "Dropout"), "", 0, 0.9, 0, 0.05,
            new("この確率で指令が届かず、前の指令が続きます。", "With this probability a command is lost and the previous one stays.")),
        new(MotorLag, VariedPart.Action, new("モーターの応答の遅れ", "Motor response time"), "s", 0, 1, 0.01, 0.05,
            new("指令に1次遅れで追いつきます。値は時定数（指令の約63%に届くまでの時間）です。", "The motor follows the command as a first-order lag. The setting is its time constant.")),
        new(MotorStrength, VariedPart.Action, new("モーターの強さ（倍率）", "Motor strength (scale)"), "×", 0, 10, 0.8, 1.2,
            new("出せるトルクと力に掛ける倍率です。", "Scales the torque and force the motor can produce.")),
        new(BodyMass, VariedPart.Body, new("質量（倍率）", "Mass (scale)"), "×", 0.05, 20, 0.8, 1.2,
            new("質量と慣性に掛ける倍率です（密度の違いに当たります）。対象を空にすると、動く物すべてが同じ倍率になります。", "Scales mass and inertia, like a change of density. With no target, all moving objects share one factor.")),
        new(BodyFriction, VariedPart.Body, new("摩擦（倍率）", "Friction (scale)"), "×", 0, 10, 0.6, 1.4,
            new("接触の摩擦係数に掛ける倍率です。対象を空にすると、すべての接触にかかります。", "Scales the friction coefficient of contacts. With no target, it applies to every contact.")),
        new(JointFriction, VariedPart.Body, new("関節の乾いた摩擦", "Joint dry friction"), "N·m", 0, 1e4, 0, 0.5,
            new("関節に、回す向きに関係なく一定の抵抗のトルクを加えます。回る軸の関節だけにかかります。", "Adds a constant resisting torque to hinge joints.")),
        new(MotorSpeed, VariedPart.Body, new("モーターの無負荷の速さ", "Motor no-load speed"), "rad/s", 0.01, 1e4, 10, 30,
            new("出せるトルクは速く回るほど直線で減り、この速さで 0 になります。関節に設定した値より、こちらを使います。", "Torque falls linearly with speed and is zero at this speed. Overrides the value set on the joint.")),
    ];

    public static VariedQuantity? Find(string key) => All.FirstOrDefault(q => q.Key == key);
}

/// <summary>ばらつき1つ。</summary>
/// <param name="Target">観測のまとまりの名前か、行動の関節・物の名前。空ならすべて。</param>
public sealed record Variation(string Quantity, string Target, Spread Spread, double Low, double High)
{
    /// <summary>正しくなければ理由、正しければ null。</summary>
    public LocalizedText? Problem()
    {
        if (VariedQuantities.Find(Quantity) is not { } q)
            return new($"不明なばらつき「{Quantity}」です", $"Unknown variation \"{Quantity}\"");
        var (name, range) = (q.Name, $"{q.Least:g}〜{q.Most:g}");
        var fine = double.IsFinite(Low) && double.IsFinite(High) && Spread switch
        {
            Spread.Uniform => Low <= High && Low >= q.Least && High <= q.Most,
            Spread.LogUniform => Low > 0 && Low <= High && Low >= q.Least && High <= q.Most,
            Spread.Normal => Low >= q.Least && Low <= q.Most && High >= 0 && High <= q.Most,
            _ => false,
        };
        return fine ? null : new($"ばらつき「{name.Ja}」の値を確かめてください（範囲は {range}、下限は上限以下）", $"Check the values of \"{name.En}\" (range {range}, low not above high)");
    }
}
