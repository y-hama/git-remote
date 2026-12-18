using System.Text.Json;
using System.Text.Json.Serialization;

namespace Env3D.Protocol;

/// <summary>フロントから送る型に付ける。既定値のある欄は TypeScript で省略可になる (サーバは既定値で補う)。</summary>
[AttributeUsage(AttributeTargets.Class)]
public sealed class ProtocolInputAttribute : Attribute;

/// <summary>メッセージの向き。</summary>
public enum Direction { ToServer, ToClient }

/// <summary>メッセージの payload 型に付ける。type 名と向きを TypeScript 生成と振り分けに使う。</summary>
[AttributeUsage(AttributeTargets.Class, AllowMultiple = true)]
public sealed class ProtocolMessageAttribute(string type, Direction direction) : Attribute
{
    public string Type { get; } = type;
    public Direction Direction { get; } = direction;
}

/// <summary>共通の封筒 (設計 01 §9.1)。</summary>
public sealed record Envelope(int V, string Type, string? Id, JsonElement? Payload)
{
    public const int CurrentVersion = 1;
}

public enum FrameTransport { Shared, WebSocket }

public enum SimStatusKind { Empty, Ready, Running, Paused, Faulted, Exporting, Recomputing }

public enum SeverityKind { Info, Notice, Warning, Error }

// ---- セッション ----

[ProtocolMessage("session.hello", Direction.ToServer)]
public sealed record SessionHello(string ClientVersion, FrameTransport PreferredTransport);

public sealed record ModuleInfo(string Id, string DisplayName);

[ProtocolMessage("session.welcome", Direction.ToClient)]
public sealed record SessionWelcome(string ServerVersion, int ProtocolVersion, string DeviceKind, string DeviceName,
    IReadOnlyList<ModuleInfo> Modules, IReadOnlyList<FrameTransport> Transports, bool NativeFileDialogs = false);

// ---- シミュレーション制御 ----

[ProtocolMessage("sim.play", Direction.ToServer)]
[ProtocolMessage("sim.pause", Direction.ToServer)]
[ProtocolMessage("sim.reset", Direction.ToServer)]
[ProtocolMessage("scene.undo", Direction.ToServer)]
[ProtocolMessage("scene.new", Direction.ToServer)]
[ProtocolMessage("scene.list", Direction.ToServer)]
[ProtocolMessage("scene.openDialog", Direction.ToServer)]
[ProtocolMessage("scene.saveAsDialog", Direction.ToServer)]
[ProtocolMessage("scene.redo", Direction.ToServer)]
[ProtocolMessage("sim.snapshotSave", Direction.ToServer)]
[ProtocolMessage("sim.snapshotList", Direction.ToServer)]
[ProtocolMessage("sim.csvStop", Direction.ToServer)]
[ProtocolMessage("sim.recomputeCancel", Direction.ToServer)]
public sealed record Empty;

/// <summary>スナップショットを読み込む (一時停止になる、設計 06 §6.2)。Name は sim.snapshots の一覧のファイル名。</summary>
[ProtocolMessage("sim.snapshotLoad", Direction.ToServer)]
public sealed record SimSnapshotLoad(string Name);

/// <summary>保存したスナップショットの一覧 (新しい順)。</summary>
[ProtocolMessage("sim.snapshots", Direction.ToClient)]
public sealed record SimSnapshots(string Folder, IReadOnlyList<string> Files);

/// <summary>CSV の記録を始める (設計 06 §6.1)。EverySteps ステップごとに 1 行。</summary>
[ProtocolMessage("sim.csvStart", Direction.ToServer)]
[ProtocolInput]
public sealed record SimCsvStart(int EverySteps = 1);

/// <summary>CSV の記録の状態。</summary>
[ProtocolMessage("sim.csv", Direction.ToClient)]
public sealed record SimCsvStatus(bool Recording, string? Path, long Rows);

/// <summary>精密再計算の所要時間の見込みを求める (設計 06 §6.3)。答えは sim.recompute。</summary>
[ProtocolMessage("sim.recomputeEstimate", Direction.ToServer)]
public sealed record SimRecomputeEstimate(int TimeFactor = 2, int SpaceFactor = 1);

/// <summary>精密再計算を始める (一時停止中のみ)。時間刻みを 1/TimeFactor (2, 4, 8)、変形体の分割を SpaceFactor 倍 (1, 2)。Tolerance は位置の差の許容 (系の大きさとの比)。</summary>
[ProtocolMessage("sim.recomputeStart", Direction.ToServer)]
[ProtocolInput]
public sealed record SimRecomputeStart(int TimeFactor = 2, int SpaceFactor = 1, double Tolerance = 1e-3);

/// <summary>表示する状態を切り替える。Result = true で再計算の結果、false で元の状態。</summary>
[ProtocolMessage("sim.recomputeView", Direction.ToServer)]
public sealed record SimRecomputeView(bool Result);

/// <summary>再計算の結果の要約。差は同じ物体どうしの最大。WorstName は位置の差が最大の物体。</summary>
public sealed record RecomputeSummary(int TimeFactor, int SpaceFactor, double TargetTime, long Steps,
    double MaxPositionDiff, double MaxVelocityDiff, double SystemSize, double RelativeDiff, double Tolerance, bool Warning,
    string? WorstName, int Compared, double ElapsedSeconds);

/// <summary>
/// 精密再計算の状態。State: idle / estimate / running / done / cancelled / failed。
/// EstimateSeconds は見込み (未計測なら null)。ViewingResult は結果の状態を表示中か。
/// </summary>
[ProtocolMessage("sim.recompute", Direction.ToClient)]
public sealed record SimRecomputeStatus(string State, double Fraction = 0, double? ElapsedSeconds = null, double? RemainingSeconds = null,
    double? EstimateSeconds = null, long TargetStep = 0, double TargetTime = 0, RecomputeSummary? Result = null, string? Error = null,
    bool ViewingResult = false);

[ProtocolMessage("sim.step", Direction.ToServer)]
public sealed record SimStep(int Count = 1);

[ProtocolMessage("sim.setTimeScale", Direction.ToServer)]
public sealed record SimSetTimeScale(double Scale);

[ProtocolMessage("sim.status", Direction.ToClient)]
public sealed record SimStatus(SimStatusKind Status, long Step, double Time, double RequestedTimeScale, double EffectiveTimeScale,
    bool TooHeavy, double PhysicsStepsPerSecond, double RenderFps, string? FaultMessage, double PhysicsFrameMs = 0);

// ---- カメラ (設計 02 §4) ----

/// <summary>カメラの状態。position は [x,y,z]、rotation は四元数 [x,y,z,w]、pivotDistance は注視点までの距離。</summary>
[ProtocolMessage("camera.set", Direction.ToServer)]
[ProtocolMessage("camera.state", Direction.ToClient)]
public sealed record CameraMessage(IReadOnlyList<double> Position, IReadOnlyList<double> Rotation, double FovYDeg, double PivotDistance);

// ---- フレーム (共有メモリ転送路、設計 01 §9.3) ----

/// <summary>共有メモリの面 plane に新しいフレームを書いた。generation は共有メモリを作り直すたびに増える。</summary>
[ProtocolMessage("frame.ready", Direction.ToClient)]
public sealed record FrameReady(int Plane, long Sequence, int Generation);

/// <summary>面 plane を読み終えた (再利用してよい)。</summary>
[ProtocolMessage("frame.done", Direction.ToServer)]
public sealed record FrameDone(int Plane, int Generation);

// ---- 描画設定 (設計 02 §5) ----

/// <summary>描画解像度 (フロントが表示領域と倍率から決める)。</summary>
[ProtocolMessage("render.setResolution", Direction.ToServer)]
public sealed record RenderSetResolution(int Width, int Height);

// ---- 通知 ----

[ProtocolMessage("diag.event", Direction.ToClient)]
public sealed record DiagEvent(SeverityKind Severity, string Source, string Message, IReadOnlyList<long> EntityIds, long Step);

public sealed record SeriesPoint(long Step, double Error);

public sealed record InvariantSeries(string Key, string DisplayName, double Baseline, double LastValue, double MaxError, IReadOnlyList<SeriesPoint> Points,
    bool Applicable = true);

[ProtocolMessage("diag.series", Direction.ToClient)]
public sealed record DiagSeries(IReadOnlyList<InvariantSeries> Series, double NoticeThreshold = 1e-6, double WarningThreshold = 1e-3);

/// <summary>粒子の速さの分布 (S08-T06)。Measured・Theory は区間ごとの確率密度 (1/(m/s))、Theory は同じ ⟨v²⟩ のマクスウェル・ボルツマン分布。</summary>
[ProtocolMessage("diag.speedDistribution", Direction.ToClient)]
public sealed record DiagSpeedDistribution(double BinWidth, IReadOnlyList<double> Measured, IReadOnlyList<double> Theory, double MeanSquare, int Count);

/// <summary>1 フレームの処理時間の内訳 (S13-T01)。ms。Frame* はシミュレーションの 1 フレーム、Render/View は描画の 1 フレーム。約 2Hz。</summary>
[ProtocolMessage("diag.timings", Direction.ToClient)]
public sealed record DiagTimings(double FrameMs, double FrameMaxMs, double PhysicsMs, double MonitorMs, double PublishMs, double OtherMs,
    double StepsPerFrame, IReadOnlyList<ModuleTimingInfo> Modules, double RenderMs, double ViewMs, int MonitorEverySteps = 0);

public sealed record ModuleTimingInfo(string Module, double Ms);

public sealed record ApproximationInfo(string Key, string Owner, string DisplayName, string Description, string ValidityText, bool InRange, string? Reason);

/// <summary>使用中の近似の一覧 (設計 02 §8)。変わったときと接続時に送る。</summary>
[ProtocolMessage("diag.approximations", Direction.ToClient)]
public sealed record DiagApproximations(IReadOnlyList<ApproximationInfo> Items);

// ---- 応答 ----

[ProtocolMessage("ack", Direction.ToClient)]
public sealed record Ack(string RequestType);

[ProtocolMessage("error", Direction.ToClient)]
public sealed record ErrorMessage(string Code, string Message);

/// <summary>JSON の設定と封筒の組み立て。</summary>
public static class ProtocolJson
{
    public static readonly JsonSerializerOptions Options = new(JsonSerializerDefaults.Web)
    {
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.CamelCase) },
        DefaultIgnoreCondition = JsonIgnoreCondition.Never,
    };

    public static string Serialize<T>(string type, T payload, string? id = null)
        => JsonSerializer.Serialize(new Envelope(Envelope.CurrentVersion, type, id, JsonSerializer.SerializeToElement(payload, Options)), Options);

    public static Envelope ParseEnvelope(string json)
        => JsonSerializer.Deserialize<Envelope>(json, Options) ?? throw new JsonException("空のメッセージ");

    public static T PayloadAs<T>(this Envelope e) where T : new()
        => e.Payload is { ValueKind: not JsonValueKind.Null and not JsonValueKind.Undefined } p
            ? p.Deserialize<T>(Options) ?? new T()
            : new T();

    public static T PayloadAsRecord<T>(this Envelope e)
        => e.Payload is { } p ? p.Deserialize<T>(Options) ?? throw new JsonException($"{e.Type} の payload がありません")
            : throw new JsonException($"{e.Type} の payload がありません");

    /// <summary>ProtocolMessage 属性の付いた全メッセージ (type 名順)。</summary>
    public static IReadOnlyList<(string Type, Direction Direction, Type PayloadType)> AllMessages()
        => typeof(Envelope).Assembly.GetTypes()
            .SelectMany(t => t.GetCustomAttributes(typeof(ProtocolMessageAttribute), false).Cast<ProtocolMessageAttribute>()
                .Select(a => (a.Type, a.Direction, t)))
            .OrderBy(x => x.Type, StringComparer.Ordinal).ToList();
}

// ---- シーンの編集 (設計 03 §5) ----

/// <summary>
/// 編集操作 1 つ。Op: add / remove / duplicate / setTransform / setComponent / reparent / rename / setVisible。
/// add の Value はエンティティ (name・transform・components、id は 0 なら自動) 、setComponent の Value はコンポーネント (null で削除)。
/// 位置・回転 (x,y,z,w)・拡大は倍精度で送る (ギズモの変位を元の値に足した結果)。
/// </summary>
[ProtocolInput]
public sealed record SceneEditOp(string Op, long Entity = 0, long? Parent = null, string? Name = null, bool? Visible = null,
    IReadOnlyList<double>? Position = null, IReadOnlyList<double>? Rotation = null, IReadOnlyList<double>? Scale = null,
    string? Component = null, JsonElement? Value = null, int? Index = null, bool KeepWorld = true);

/// <summary>複数の操作は 1 回の元に戻すでまとめて戻る。</summary>
[ProtocolMessage("scene.edit", Direction.ToServer)]
[ProtocolInput]
public sealed record SceneEditRequest(IReadOnlyList<SceneEditOp> Ops, string? Label = null);

/// <summary>シーン全体と履歴の状態。編集・元に戻す・読込のたびに全員へ送る。Created は直前の編集で作られたエンティティ。</summary>
[ProtocolMessage("scene.state", Direction.ToClient)]
public sealed record SceneState(JsonElement Scene, long Version, bool CanUndo, bool CanRedo, string? UndoLabel, string? RedoLabel, bool Dirty,
    IReadOnlyList<long> Created, string? Path = null, string? Name = null);

/// <summary>
/// 画面の点で物体を選ぶ。u, v は 0〜1 (左上が原点)。カメラはフロントが表示に使っているものをそのまま送る (描画との食い違いを避ける)。
/// </summary>
[ProtocolMessage("scene.pick", Direction.ToServer)]
public sealed record ScenePick(IReadOnlyList<double> Position, IReadOnlyList<double> Rotation, double FovYDeg, double Aspect, double U, double V,
    bool Additive = false);

/// <summary>
/// 実行中の物体の引っ張り (設計 05 §3.4)。Phase は begin / move / end。カメラと画面の点 (u, v) は scene.pick と同じ。
/// サーバーは光線にして物理コマンド (cmd.drag.*) として操作履歴に記録する。
/// </summary>
[ProtocolMessage("sim.drag", Direction.ToServer)]
public sealed record SimDrag(string Phase, IReadOnlyList<double> Position, IReadOnlyList<double> Rotation, double FovYDeg, double Aspect, double U, double V);

/// <summary>物理量の色分け表示を切り替える (設計 04 §2、05 §4)。Quantity が null なら通常の表示。Max が null なら上限は自動。</summary>
[ProtocolMessage("view.setQuantity", Direction.ToServer)]
public sealed record ViewSetQuantity(string? Quantity, double? Max = null);

public sealed record QuantityChoice(string Key, string DisplayName, string Unit);

/// <summary>色分けできる物理量と、今の色分け (凡例の上限)。変わったときに送る。</summary>
[ProtocolMessage("view.quantity", Direction.ToClient)]
public sealed record ViewQuantity(IReadOnlyList<QuantityChoice> Available, string? Current, double? Max, string? Unit, string? DisplayName);

/// <summary>scene.pick の答え (同じ id)。Entity が null なら何にも当たっていない。</summary>
[ProtocolMessage("scene.picked", Direction.ToClient)]
public sealed record ScenePicked(long? Entity, IReadOnlyList<double>? Point, bool Additive);

// ---- Inspector の自動生成 (設計 03 §6) ----

public sealed record FieldInfo(string Key, string DisplayName, Core.Scene.FieldKind Kind, string? Unit, double? Min, double? Max,
    JsonElement? Default, IReadOnlyList<string>? EnumValues, string? Description);

public sealed record ComponentSchemaInfo(string Name, string DisplayName, IReadOnlyList<FieldInfo> Fields, JsonElement DefaultValue);

public sealed record MaterialPresetInfo(string Key, string DisplayName, IReadOnlyList<double> BaseColor, JsonElement Physical, string Note);

/// <summary>コンポーネントの欄の定義と物性値のプリセット。接続時に送る。</summary>
[ProtocolMessage("scene.schemas", Direction.ToClient)]
public sealed record SceneSchemas(IReadOnlyList<ComponentSchemaInfo> Components, IReadOnlyList<MaterialPresetInfo> MaterialPresets, string PresetSource);

// ---- シーンファイル (設計 03 §7) ----

/// <summary>開く。Path は scenes/ からの相対パス (または標準ダイアログで選んだパス)。</summary>
[ProtocolMessage("scene.open", Direction.ToServer)]
public sealed record SceneOpen(string Path);

/// <summary>保存。Path が null なら今のファイルへ (新規なら error)。</summary>
[ProtocolMessage("scene.save", Direction.ToServer)]
[ProtocolInput]
public sealed record SceneSave(string? Path = null);

public sealed record SceneFileInfo(string Path, string Name, bool Sample);

/// <summary>scene.list の答え: scenes/ の中のシーン (サンプルが先)。</summary>
[ProtocolMessage("scene.files", Direction.ToClient)]
public sealed record SceneFileList(string Root, IReadOnlyList<SceneFileInfo> Files);

// ---- 高解像度出力 (設計 04 §7) ----

/// <summary>高解像度出力を始める (Paused のときのみ)。カメラは今の表示のもの。</summary>
[ProtocolMessage("export.start", Direction.ToServer)]
[ProtocolInput]
public sealed record ExportStart(int Width, int Height, int SamplesPerPixel = 256, int MaxBounces = 8, bool Png16 = false);

/// <summary>
/// 連番画像を始める (設計 04 §8)。Mode: realtime (表示中のフレームを Every ステップごとに PNG、実行中でもよい) /
/// offline (Paused のときのみ。高解像度出力 → Every ステップ進める、を Frames 回)。Frames が 0 なら realtime は止めるまで続ける。
/// </summary>
[ProtocolMessage("sequence.start", Direction.ToServer)]
[ProtocolInput]
public sealed record SequenceStart(string Mode, int Every = 1, int Frames = 0, int Width = 1920, int Height = 1080,
    int SamplesPerPixel = 64, int MaxBounces = 8, bool Png16 = false);

/// <summary>連番画像を止める。</summary>
[ProtocolMessage("sequence.stop", Direction.ToServer)]
public sealed record SequenceStop();

/// <summary>連番画像の状態。State: running / done / stopped / failed。Folder は書き出し先。</summary>
[ProtocolMessage("sequence.status", Direction.ToClient)]
public sealed record SequenceStatus(string State, string Mode, int Saved, int Total, string? Folder = null, long Step = 0,
    double Fraction = 0, string? Error = null);

/// <summary>出力を中止する。</summary>
[ProtocolMessage("export.cancel", Direction.ToServer)]
public sealed record ExportCancel();

/// <summary>出力の状態。State: running / done / cancelled / failed。Path は書いた PNG (done のとき)。</summary>
[ProtocolMessage("export.status", Direction.ToClient)]
public sealed record ExportStatus(string State, double Fraction, double? RemainingSeconds = null, string? Path = null, string? Error = null,
    int Width = 0, int Height = 0);
