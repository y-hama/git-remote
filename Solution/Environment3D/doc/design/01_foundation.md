# S01 基盤 (インターフェース・共通クラス・定義)

- 対象要件: FR-05 (制御), FR-09 (監視の仕組み), FR-10/12 (形式), FR-14 (操作履歴・決定的計算), NFR-01, NFR-02, NFR-04, NFR-07
- 前提工程: なし
- 完了時の状態: 画面はまだ無い。ヘッドレスホストで「ダミーの物理モジュール」を再生/一時停止/リセットでき、外部から状態を取得でき、テストと計測ツールが Linux と Windows で動く

---

## 1. 目的
後続の全工程が同じ土台の上に物理モジュール・描画・UI を追加できるよう、次を確定させる。
1. ソリューション構成とビルド・テスト・起動の手順
2. 数学型・単位・ID などの共通定義
3. シーン (作成・保存する世界) と、シミュレーション状態 (計算中の世界) の 2 層のデータモデル
4. 物理モジュールの差し込み口 (インターフェース)
5. シミュレーション制御 (再生・一時停止・リセット・コマ送り・時間倍率)
6. 正しさの監視 (監視量・近似の適用範囲・警告)
7. 操作履歴・スナップショット・決定的計算 (精密再計算の土台)
8. 計算デバイスの抽象化 (ILGPU、CUDA / CPU の切替)
9. バックエンドと画面の接ぎ目 (アプリ層の窓口とイベント、フレーム転送路)
10. 実機計測ツール (NFR-07)

## 2. 共通定義 (Env3D.Core)

### 2.1 数学型
すべて `readonly struct`、倍精度版と単精度版を持つ。GPU カーネルからも使えるよう、参照型・可変長配列を含めない。

| 型 | 内容 |
|---|---|
| `Vec3d` / `Vec3f` | 3 次元ベクトル。`Dot`, `Cross`, `Length`, `Normalize` |
| `Vec4d` / `Vec4f` | 4 元ベクトル (相対論用。成分の並びは (t, x, y, z)) |
| `Quatd` / `Quatf` | 回転 (単位四元数)。`FromAxisAngle`, `Rotate`, `Integrate(omega, dt)` |
| `Mat3d` / `Mat4d` | 3×3 (慣性テンソル等)、4×4 (計量・変換) |
| `Transform` | 位置 `Vec3d` + 回転 `Quatd` + 拡大 `Vec3d` (拡大は配置時の形状用。物理は剛体の拡大を扱わない) |
| `Aabb` | 軸に平行な箱 (倍精度) |
| `DF64` | 倍精度エミュレーション (単精度 2 つ)。Env3D.Compute に置く (§6.3) |

座標系: **右手系、Y 軸が上**。長さ・時間などの値は §2.2 の単位系に従う。

### 2.2 単位系
```csharp
public enum UnitSystemKind { SI, Geometric, Gaussian }
public sealed record UnitSystem(UnitSystemKind Kind, double LengthScale, double TimeScale, double MassScale)
{
    // 内部値 → SI。物理モジュールは内部値のみを扱う
    public double ToSI(double value, Dimension dim);
    public double FromSI(double valueSI, Dimension dim);
}
public readonly record struct Dimension(int L, int T, int M, int I, int Theta); // 長さ・時間・質量・電流・温度の指数
```
- `Geometric` は G = c = 1、`MassScale` に基準質量 (例: 太陽質量) を与えると長さ・時間の換算が決まる。
- 物理定数: `Constants.G`, `Constants.C`, `Constants.KB`, `Constants.Epsilon0`, `Constants.Mu0`, `Constants.SigmaSB`, `Constants.ElementaryCharge` (CODATA 2018)。

### 2.3 ID
| 型 | 内容 |
|---|---|
| `EntityId` | 64bit。シーン内で一意。生成は単調増加 (再利用しない)。決定的計算の乱数の種にも使う |
| `ModuleId` | 文字列 (`"classical"`, `"deformable"` など)。物理モジュールの識別 |
| `StepIndex` | 64bit 整数。物理の時間の正本 |

## 3. データモデル (2 層)

### 3.1 シーン (作成・保存する世界: `SceneDocument`)
人が編集し、JSON で保存するもの。エンティティとコンポーネントの集まり。

```csharp
public sealed class SceneDocument
{
    public int FormatVersion;            // 形式の版。読込時に移行処理を通す
    public SceneSettings Settings;       // 単位系、BaseDt、重力の既定値、境界、乱数の種、目標 FPS
    public List<EntityDocument> Entities;
    public CameraDocument Camera;
    public RenderSettingsDocument Render;
}
public sealed class EntityDocument
{
    public EntityId Id; public string Name; public EntityId? Parent;   // Hierarchy の親子 (表示上の整理用。物理的な結合ではない)
    public Transform Transform;
    public Dictionary<string, JsonElement> Components;               // キー = コンポーネント型名 (例 "RigidBody")
}
```
- コンポーネントの中身は各モジュールが型 (`IComponentSchema`) を登録して解釈する。未知のコンポーネントは読み飛ばさず保持する (後の版で失わないため)。
- 共通コンポーネント (S01 で定義): `Shape` (形状と中身: 詰まっている / 殻 / 面)、`Material` (描画用材質と両面表示)、`Emission` (発光: スペクトル・強さ・模様。S04-T09 で追加)、`PhysicalMaterial` (密度または質量・弾性・摩擦・反発・熱物性)、`Light` (形を持たない理想化した光源)。形状を持つ物体はすべて「中身・両面・発光・質量密度」を持つ (S04 §4.2)。空・床のような特別な物体はなく、すべて普通の物体で表す。各工程が独自コンポーネントを追加する (例: S06 `RigidBody`, S07 `Charge`)。
- JSON 形式は §9.2。

### 3.2 シミュレーション状態 (計算中の世界: `SimulationState`)
シーンから**コンパイル**して作る、計算用のデータ。モジュールごとに配列の構造 (SoA: 成分ごとの配列) で持ち、GPU に置く。

```csharp
public interface IModuleState : IDisposable
{
    ModuleId Module { get; }
    void CopyTo(IModuleState destination);              // 公開用の複製 (ダブルバッファ)
    void WriteSnapshot(ISnapshotWriter writer);          // スナップショット (§8.2)
    void ReadSnapshot(ISnapshotReader reader);
}
public sealed class SimulationState
{
    public StepIndex Step; public double Time;
    public IReadOnlyDictionary<ModuleId, IModuleState> Modules;
    public EntityIndexMap Index;                         // EntityId ⇔ 各モジュール配列の添字
}
```
- 「シーン → 状態」の変換 (`ISceneCompiler`) はリセット時と編集の確定時に行う。
- 状態 → シーンへの書き戻し (`ISceneExtractor`) は「現在の状態をシーンとして保存」で使う (S06)。

### 3.3 描画用の公開状態 (`RenderView`)
描画スレッドが読むための、物理状態の読み取り専用の複製。モジュールは `IRenderContributor` (§4) を通じて「描画プリミティブ」(球・三角形メッシュ・粒子・体積データ・発光など) を提供する。描画側は物理モジュールの内部を知らない。

## 4. 物理モジュールの差し込み口
```csharp
public interface IPhysicsModule
{
    ModuleId Id { get; }
    string DisplayName { get; }                                  // 日本語表示名
    IReadOnlyList<IComponentSchema> Components { get; }           // このモジュールが解釈するコンポーネント
    IReadOnlyList<ModuleId> DependsOn { get; }                    // 実行順の依存 (例: 熱は力学の後)
    IModuleState Compile(SceneDocument scene, ModuleContext ctx);  // シーン → 状態
    IModuleStepper CreateStepper(ModuleContext ctx);              // 時間発展
    IReadOnlyList<IInvariant> Invariants(IModuleState s);         // 監視量 (§7.1)
    IReadOnlyList<ApproximationDescriptor> Approximations { get; } // 近似の宣言 (§7.2)
    IRenderContributor? Render { get; }
    IReadOnlyList<ICommandHandler> CommandHandlers { get; }       // このモジュール固有の操作 (例: 物体を引っ張る)
}
// 任意で実装する追加インターフェース (S01 で定義し、各工程で実装する)
public interface IAdaptiveQuality { /* 規模の自動調整 (§5.3) */ }
public interface IRefinable { IPhysicsModule Refined(Refinement r); void RefineScene(SceneDocument scene, Refinement r); }   // 精密再計算用に細かくしたモジュールとシーン (06 §6.3)
public interface IModuleStepper
{
    double MaxStableDt(IModuleState s);                           // 安定条件から決まる最大刻み
    void PrepareCoupling(IModuleState s, StepContext ctx) { }     // ステップの初めに連成の量を写す (下記「力のやり取り」、S13-T08)
    void Step(IModuleState s, StepContext ctx);                   // ctx: dt, StepIndex, 他モジュールの状態への読み取り参照, デバイス
}
```
- **積分の担当 (所有権)**: 動く物体 (エンティティ) は、ある時点で**ちょうど 1 つ**のモジュール (またはその中の経路) が時間積分を担当する。担当は `IntegrationOwnership` 表で管理し、担当の移動 (例: S06 の経路 A↔B、S10 のニュートン↔測地線) は「引き渡し」(状態の変換を含む) として行う。毎ステップ、担当が 0 個や 2 個の物体がないことを検査し、あればエラー (Faulted) にする。力の寄与は担当と無関係に、どのモジュールからでも `ForceAccumulator` に加えられる。
- **組み込みの環境モジュール** (`EnvironmentModule`, Env3D.Simulation): シーン設定の一様重力と計算領域の境界を扱う。物理モジュールではなく基盤の一部として常に存在する。一様重力は状態 (`IEnvironmentState`) として公開し、積分を担当するモジュールが `StepContext.Environment` から読む (S13-T07)。全体のエネルギーの収支 `system.energyBalance` もここに置く (S13-T08)。
- **モジュール間の結合**は「力」と「場」を介して行う。直接ほかのモジュールの内部配列を書き換えない。
  - **力のやり取り** (2 種類):
    - (a) **状態の窓口** (S13 で方式を確定): 位置・速度・時刻の関数として決まる寄与 (外部電磁場 `IElectromagneticFieldSource`、電荷 `IChargeSource`、熱浴と容器 `IThermalEnvironment`、一様重力 `IEnvironmentState`) は、持ち主のモジュールの状態が窓口として公開し、積分を担当するモジュールが積分の途中の必要な時点 (サブステップ、速度ベルレの終わりなど) で問い合わせる。シンプレクティック積分の正しさ (力を新しい位置で評価する) を保つため。当初の `IForceProvider`/`ForceRegistry` (力を 1 か所で合計する形) は使われなかったので削除した (S13-T07)。
    - **ステップの初めの値で読む** (S13-T08): ほかのモジュールが動かす量 (電荷の位置など) は、各モジュールが `PrepareCoupling` でステップの初めの位置・速度を写し (`ChargeSnapshot`)、読む側は必要な時刻へ速度で 1 次に外挿する。全モジュールの `PrepareCoupling` が `Step` より前に呼ばれるので、結果がモジュールの実行順に依らず、作用・反作用のずれと全体のエネルギーの誤差は刻みの 2 乗になる。外部の場・熱浴など時刻の式で決まるものは写さない。
    - **エネルギーの台帳**: 連成で受けた仕事は、受けた側が外からの仕事と分けて数える (`CouplingWork`)。各モジュールは `IEnergyAccount` (力学的エネルギーと、系の外から受けた仕事) を公開し、環境モジュールの `system.energyBalance` が Σ (エネルギー − 系の外からの仕事) + モジュールをまたぐ相互作用のエネルギー を監視する。
    - (b) **受け渡し型の力** (`ForceAccumulator`): 他のモジュールの計算の結果として生じる力 (流体が固体を押す力、引っ張り操作のばねなど)。あるステップで計算された力を、次のステップの間一定の外力として担当モジュールが使う。1 ステップの遅れがある陽的な連成であり、近似として登録する (適用範囲: 連成の時間刻みが両モジュールの安定条件内)。
  - **場の公開** (`FieldRegistry`): 重力ポテンシャル・電磁場・温度場などを格子や式として公開し、他のモジュール・可視化が読む。
- 実行順は `DependsOn` からトポロジカル順を作る。同じ順位では `ModuleId` の辞書順 (決定的)。
- 1 ステップの流れ (`SimulationHost.StepOnce`):
  1. 操作コマンドの適用 (§5.2)
  2. 各モジュールの `PrepareCoupling` を呼んでから、`Step` を実行順に呼ぶ (サブステップを含む)。積分中は (a) の窓口を必要な時点で問い合わせ、(b) の力は前のステップで蓄えられたものを使う。`Step` の中で他モジュール向けの (b) の力を `ForceAccumulator` の次ステップ用の面に書く
  3. `ForceAccumulator` の面を切り替える (次ステップ用 → 今ステップ用)
  4. 積分の担当の検査
  5. 監視量・近似の判定 (N ステップごと。既定 N = 10)
  6. 状態の公開 (描画・UI 向け)

## 5. シミュレーション制御 (FR-05)

### 5.1 状態遷移
```
           Load/Reset            Play
 [Empty] ───────────▶ [Ready] ─────────▶ [Running]
                        ▲  ▲   ◀───────── │  Pause
                        │  └──── Step ────┘ (Paused から 1 ステップ進めて Paused)
                        │      Reset (初期状態に戻す)
                  [Paused] ◀──── Pause ── [Running]
   どの状態からも: エラー (発散) → [Faulted] (一時停止扱い。Reset で Ready へ)
   [Exporting] / [Recomputing]: Paused からのみ入る。終了・中止で Paused に戻る
```
| 操作 | 内容 |
|---|---|
| Play | 物理スレッドが時間倍率に従ってステップを進める |
| Pause | 現在のステップの完了後に止まる |
| Step | Paused 中に 1 ステップ (または指定ステップ数) 進める |
| Reset | 初期状態 (最後に読込/確定したシーン) をコンパイルし直す。操作履歴は新しい「実行」として始まる |
| 編集の確定 | Ready / Paused 中のみ。シーンを書き換え、Ready に戻す (シミュレーション時刻 0 から) ※実行中の物理パラメータ変更は §5.2 |

### 5.2 操作コマンド
UI からの操作はすべて `ISimCommand` として表し、物理スレッドがステップの先頭で適用する。
```csharp
public interface ISimCommand
{
    string Type { get; }                       // 例 "SetComponentValue", "ApplyImpulse", "DragBegin"
    bool AffectsPhysics { get; }               // true なら操作履歴に記録する (カメラ操作などは false)
    void Apply(SimulationState state, CommandContext ctx);
}
```
- 実行中の変更 (例: 電荷を変える、物体を引っ張る) も `AffectsPhysics = true` のコマンドとして記録し、精密再計算で同じステップに再適用する (§8.1)。

### 5.3 時間倍率と負荷調整
- 目標: 表示 60fps (NFR-03)。物理スレッドは「実時間 × 時間倍率」に追いつくようステップ数を決める。
- 1 フレーム分の物理が 1 フレーム時間を超えたら、時間倍率を自動で下げる (`EffectiveTimeScale`)。下げたことを UI に通知。実効時間倍率が設定値の 1/10 を下回ったら「シーンが重すぎる」警告を出す (NFR-05)。
- 規模や解像度の自動調整は要件 §2.2 の優先順位に従う。物理の規模 (粒子数など) の自動調整は各モジュールが `IAdaptiveQuality` を実装した場合のみ行い、**正しさの基準を満たす範囲内**で行う。

## 6. 計算デバイスの抽象化 (Env3D.Compute)

### 6.1 デバイス選択
```csharp
public enum DeviceKind { Cuda, OpenCL, Cpu }
public sealed class ComputeDevice : IDisposable
{
    public DeviceKind Kind { get; }
    public string Name { get; }
    public bool SupportsFp64 { get; }
    public Accelerator Accelerator { get; }     // ILGPU
    public static ComputeDevice SelectBest(DevicePreference pref);   // CUDA > OpenCL(FP64 対応のみ) > CPU
}
```
- 起動引数・設定ファイル・UI で強制指定できる (`--device cpu` 等)。Linux の開発環境・テストは CPU。
- 物理用と描画用で**別のストリーム**を使う (`ComputeDevice.CreateStream()`)。

### 6.2 カーネルの作り方の規約
- カーネルは `static` メソッド、引数は `ArrayView`・構造体のみ。カーネルの読み込みは起動時に一度 (`LoadAutoGroupedStreamKernel`) してキャッシュする。
- 同じカーネルを CPU アクセラレータで動かして単体テストする (NFR-04)。
- ILGPU の最適化設定はリリース時 `OptimizationLevel.O1` を既定とし、**高速演算モード (精度を落とす数学関数) は使わない**。double-float のカーネルは別途、精度テスト (§6.3) を通ること。

### 6.3 倍精度エミュレーション `DF64`
- 単精度 2 つ (hi, lo) で値を表す。加減乗除・平方根を「誤差なし変換」(TwoSum, TwoProd) で実装。
- 積和演算への自動変換 (FMA 縮約) で精度が変わる可能性があるため、TwoProd は FMA を明示的に使う版を既定とする (FMA は IEEE で丸めが 1 回なので、明示使用は精度を保つ)。
- 精度テスト: 乱数入力で `double` 実装との相対誤差が 1e-13 以下であること (CPU・CUDA 両方)。
- 採用はモジュールの設定で切り替え、NFR-07 の計測で速い場合のみ既定にする。

### 6.4 決定的な集計
- `DeterministicReduce.Sum(ArrayView<double>)`: ブロック内は固定の二分木、ブロック間も固定の二分木で足す。ブロックサイズは固定 (256)。CPU アクセラレータでも同じ順序になる。
- 近傍探索のための並べ替え: 基数ソート (安定)。キーは (セル番号, EntityId)。

## 7. 正しさの監視 (FR-09, 要件 §2.0)

### 7.1 監視量
```csharp
public interface IInvariant
{
    string Key { get; }                 // 例 "classical.energy"
    string DisplayName { get; }         // 例 "全エネルギー"
    InvariantKind Kind { get; }         // Conserved (保存) / Balance (収支: 散逸分を含めて保存) / Constraint (0 であるべき量)
    double Scale(IModuleState s);       // 相対誤差の分母に使う代表値
    double Evaluate(IModuleState s);    // 決定的な集計で計算
}
```
- `InvariantMonitor` が基準値 (リセット直後の値) との相対誤差を計算し、`1e-6` 以上で Notice、`1e-3` 以上で Warning を発行 (閾値はシーン設定で変更可)。
- `Constraint` 種は基準値 0 からの大きさを `Scale` で割って評価する。
- 履歴は直近 N 点をリングバッファに保持し、UI のグラフに送る。

### 7.2 近似の宣言
近似の登録先 (`ApproximationRegistry`) はシミュレーション全体で 1 つで、物理モジュールだけでなく描画器 (S04 §10 など) も登録できる。
```csharp
public sealed record ApproximationDescriptor(
    string Key, string DisplayName, string Description,           // 例 "pn.binary", "ポストニュートン近似", ...
    string ValidityText,                                          // 例 "v/c < 0.3 かつ 距離 > 10M"
    Func<IModuleState, ValidityResult> Check);                    // 範囲内 / 範囲外 (理由と対象エンティティ)
```
- 使用中の近似は UI に常時一覧表示し、範囲外になったら Warning を発行する。

### 7.3 通知
`DiagnosticsEvent { Severity (Info/Notice/Warning/Error), Source, Message, EntityIds, StepIndex }` をアプリ層のイベント (§9.1 `Diagnostic`) で画面に通知する。

## 8. 操作履歴・スナップショット・精密再計算の土台 (FR-12, FR-14)

### 8.1 操作履歴 (`RunLog`)
- 1 回の実行 (Reset から次の Reset まで) を `Run` とし、`{初期シーン (JSON), 設定, [ (StepIndex, コマンド) ... ]}` を記録する。
- メモリ上に持ち、スナップショット保存時や精密再計算時にファイルに書く。
- 精密再計算は `Run` を別の設定 (解像度倍率・刻み・精度) で頭から再生する (S06 で実装)。

### 8.2 スナップショット
- 形式: 1 ファイル (`*.e3snap`) = ヘッダ (JSON: 形式版・StepIndex・時刻・シーン・RunLog) + モジュールごとのバイナリ区画 (長さ付き)。
- 用途: 状態の保存/復元 (FR-12)、精密再計算のチェックポイント (要件 §5.2)。
- バイナリは little-endian、`double` は IEEE そのまま。圧縮は任意 (Deflate)。

### 8.3 チェックポイント
- 精密再計算中は一定間隔 (既定: 実時間 5 分ごと) にスナップショットを保存し、中断後に再開できる。

## 9. 通信 (Env3D.App / Env3D.Server)

### 9.1 アプリ層 (Env3D.App) — UI とバックエンドの接ぎ目
UI (Blazor Server の Razor 画面) はバックエンドと同じプロセスで動くので、接ぎ目は**型付きの C# の窓口**にする (要件 §2 通信、設計 S12)。JSON の封筒や要求 ID は使わない。

> **目標の設計**。現状 (S12-T10 時点) は `ILocalLink` で JSON のメッセージを受け渡しており (§9.4)、この窓口への置き換えは S12-T12 で行う。

```csharp
public interface IEnv3DApp
{
    SessionInfo Session { get; }          // 版、デバイス情報、モジュール一覧、使える画像の転送路
    ISimulationService Sim { get; }       // 制御・ドラッグ・スナップショット・CSV・精密再計算
    ISceneService Scene { get; }          // シーンの編集・元に戻す・ピック・ファイル
    IViewService View { get; }            // カメラ・解像度・表示する量
    IOutputService Output { get; }        // 高解像度出力・連番画像
    AppState State { get; }               // 最新の状態 (不変のスナップショットの集まり)
    event Action<AppChange>? Changed;     // どの状態が変わったか (フラグ)
    event Action<DiagnosticsEvent>? Diagnostic;
}
```
| 窓口 | 操作 (メソッド) | 対応する現行の JSON メッセージ |
|---|---|---|
| `Sim` | `Play` / `Pause` / `Step(n)` / `Reset` / `SetTimeScale` | `sim.play` ほか (§5) |
| `Sim` | `BeginDrag` / `UpdateDrag` / `EndDrag` | `sim.drag` (S05) |
| `Sim` | `SaveSnapshot` / `ListSnapshots` / `LoadSnapshot`、`StartCsv` / `StopCsv` | `sim.snapshot*`、`sim.csv*` (S06) |
| `Sim` | `EstimateRecompute` / `StartRecompute` / `CancelRecompute` / `ViewRecompute` | `sim.recompute*` (S06) |
| `Scene` | `New` / `Open` / `Save` / `List`、`Edit(SceneEdit)` / `Undo` / `Redo`、`Pick(camera, 画面座標)` | `scene.*` (S03) |
| `Scene` | `Schemas` (コンポーネントのスキーマ。インスペクタの自動生成用) | `scene.schemas` |
| `View` | `SetCamera` / `SetResolution` / `SetQuantity` | `camera.set`、`render.setResolution`、`view.setQuantity` |
| `Output` | `StartExport` / `CancelExport`、`StartSequence` / `StopSequence` | `export.*`、`sequence.*` (S04) |
| ホスト | ファイルを開く・保存するダイアログ | `scene.openDialog` / `scene.saveAsDialog`。`IHostDialogs` としてホストが注入する (Windows: OS のダイアログ、ヘッドレス: 画面内の一覧) |

| 状態 (`AppState` の項目) | 内容 | 更新の頻度 |
|---|---|---|
| `Sim` | 状態 (Running など)、StepIndex、時刻、実効時間倍率、物理 FPS、描画 FPS | 約 10Hz |
| `Scene` | シーンの不変スナップショットと版番号 (Hierarchy・Inspector 用)。編集のたびに版が増える | 変更時 |
| `Camera`、`Quantity` | カメラ (倍精度)、表示する量 | 変更時 |
| `Series`、`Approximations` | 監視量の時系列、使用中の近似と適用範囲 | 約 2Hz |
| `Csv`、`Recompute`、`Export`、`Sequence` | 各処理の進捗 | 変更時 |

- **呼び出しの規則**: シミュレーションの状態を変える操作は、すべてコマンドキュー (§5.2) に入れて物理スレッドで適用する。これにより操作履歴 (§8.1) と決定的計算が、UI の方式に関係なく保たれる。メソッドは `Task` を返し、適用されたら完了する。失敗は `AppException` (コードと日本語の文言) で返す (現行の `ack` / `error` に当たる)。
- **通知の規則**: `Changed` と `Diagnostic` はバックエンドのスレッドで発生する。UI は受けたら `InvokeAsync` で画面のスレッドに戻し、必要な頻度に間引いて再描画する。状態は不変のスナップショットなので、受け取った UI がそのまま参照してよい (複製・直列化は不要)。
- **利用者は 1 人**: シミュレーションは 1 つで、開いている画面 (Blazor の回線) はすべて同じ状態を見る。カメラもバックエンドの 1 つを共有する (現行と同じ)。
- **物理モジュールからの見え方**: 物理モジュールは UI もアプリ層も知らない。コンポーネントのスキーマ (§3.1)、監視量 (§7.1)、近似 (§7.2)、表示する量を登録するだけで、アプリ層がそれを画面に出す。モジュールの追加 (S08 以降) で、アプリ層の窓口を増やす必要はない。モジュール固有の操作が要る場合だけ、`Sim.Send(ModuleCommand)` (§5.2 の `cmd.*` に当たる) を使う。
- 型の置き場: 窓口と状態の型は `Env3D.App` に置く。`Env3D.Protocol` の DTO は、アプリ層の型としてそのまま使えるものは使う。

### 9.2 シーンの JSON 形式
```json
{
  "formatVersion": 1,
  "settings": { "units": { "kind": "SI", "lengthScale": 1, "timeScale": 1, "massScale": 1 },
                "baseDt": 0.001, "gravity": [0, -9.80665, 0], "seed": 1, "targetFps": 60 },
  "camera": { "position": [0, 2, 8], "target": [0, 0, 0], "fovYDeg": 50 },
  "render": { "exposureEv": 9, "showGrid": true },
  "entities": [
    { "id": 1, "name": "地面", "parent": null,
      "transform": { "position": [0, 0, 0], "rotation": [0, 0, 0, 1], "scale": [1, 1, 1] },
      "components": { "Shape": { "kind": "plane" }, "Material": { "baseColor": [0.8, 0.8, 0.8] } } }
  ]
}
```
- 旧い `formatVersion` は `SceneMigrator` が順に変換する。

### 9.3 フレーム転送路
```csharp
public interface IFrameSink
{
    FrameTransport Kind { get; }                               // Shared / WebSocket
    bool TryAcquire(int width, int height, out FrameBuffer buf);   // 空きバッファを得る (無ければ false = このフレームは捨てる)
    void Publish(FrameBuffer buf, FrameMeta meta);              // meta: 連番、幅、高さ、描画時間、カメラ行列 (オーバーレイ用)
}
```
- `SharedBufferFrameSink` (Windows): `CoreWebView2SharedBuffer` を 3 面確保 (トリプルバッファ)。画素は RGBA8。`PostSharedBufferToScript` で 1 度だけ渡し、以降は先頭 64 バイトのヘッダ (連番・幅・高さ・面番号) を書き換えて `/ws/frames` で「面 k が更新された」を通知する。解像度変更時は作り直す。
- `WebSocketFrameSink` (開発・テスト): `/ws/frames` のバイナリメッセージ (ヘッダ 64 バイト + RGBA8)。
- 両者とも同じヘッダ形式 (`FrameHeader`) を使い、フロントの受信側も同じ処理で表示する。
- 共有メモリ転送路の「面 k が更新された」(`frame.ready`) と「表示し終えた」(`frame.done`) の通知は、画像の転送路 `/ws/frames` で送る。Blazor の回線 (SignalR) は通さない (60fps を回線の混雑から守るため。設計 S12 D3)。
- 接続先: `ws://127.0.0.1:{port}/ws/frames`。画面と同じ Kestrel が配信するので、画面は自分の配信元 (`location.host`) に接続すればよい。ポートは起動時に空きを選ぶ (ヘッドレスホストの既定は 5170)。

### 9.4 現状の接続 (`ILocalLink` と JSON の `/ws`。S12-T12 で置き換え)
- S12-T02〜T10 では、§9.1 のアプリ層を作らずに Blazor 化を完了した。画面の回線ごとの `Env3DClient` (Env3D.UI) が、`ILocalLink` (Env3D.Protocol) で `Env3DServer` に**JSON の封筒メッセージ**をソケットを通さずに送り、同じ形の応答・通知を受ける。外部・テスト用の `/ws` (WebSocket) も同じメッセージで動く。
- 封筒: `{ "v": 1, "type": "sim.play", "id": "c-12", "payload": { } }`。メッセージの一覧は §9.1 の表の右列。応答は `ack` / `error`。
- この形の欠点: 操作が文字列の `type` と JSON の往復になり、型の検査が効かない。シーンのような大きな状態も毎回 JSON に直列化する。部品のテストで差し替えられる窓口がない。
- **S12-T12 (目標への移行)**: `Env3D.App` を新設し、`Env3DServer` の処理 (文字列の `switch`) を §9.1 の窓口へ動作を変えずに移す。`Env3DClient` は `IEnv3DApp` を直接呼ぶ状態サービスにし、`ILocalLink` を削除する。`/ws` は外部・テスト用にアプリ層への薄い変換として残す。結合テストはアプリ層 (ソケットなし) を主にする。

## 10. テスト基盤 (NFR-01, NFR-04)
| 種類 | 置き場 | 内容 | 実行環境 |
|---|---|---|---|
| 単体 (バックエンド) | `tests/Env3D.*.Tests` | 数学型、単位換算、JSON 入出力、制御の状態遷移、決定的集計、DF64 精度 | Linux / Windows |
| 検証 (正しさ) | `tests/Env3D.Validation.Tests` | 各工程の「検証項目」。`[Trait("Stage","S06")]` で工程別に実行 | Linux (CPU) / Windows (CUDA で再実行) |
| 結合 | `tests/Env3D.Integration.Tests` | ヘッドレスホスト + WebSocket クライアント (`/ws`・`/ws/frames`)。S12-T12 以降は、実物のバックエンド + アプリ層をソケットなしで呼ぶテストを主にする | Linux / Windows |
| 単体 (画面) | `src/ui/Env3D.UI.Tests` | xUnit (カメラ・ギズモ・解像度などのロジック)。S12-T12 で bUnit (偽の `IEnv3DApp` に対するパネル・ダイアログ) を追加 | Linux / Windows |
| 画面操作 | `src/ui/e2e` | Playwright + Chromium + ヘッドレスホスト | Linux / Windows |
| 実機計測 | `bench/Env3D.Bench` | NFR-07 ほか | Windows (RTX 4070 SUPER) |

- 検証テストのうち時間がかかるもの (`[Trait("Cost","Long")]`) は既定では除外し、工程の完了時にまとめて実行する。

## 11. スクリプト
| ファイル | 内容 |
|---|---|
| `build.bat` | `dotnet build -c Release` (画面も同じソリューション) |
| `run.bat` | ビルド済みでなければビルドし起動する。S01 時点ではヘッドレスホストを起動して既定のブラウザで最小画面を開く。S02-T01 以降は `Env3D.App.Windows.exe` を起動する |
| `test.bat` | 単体 (画面を含む)・検証 (短時間分)・結合テスト、Playwright の画面操作。`test.bat all` で長時間分も |
| `bench.bat` | 実機計測 (NFR-07)。結果を `bench-results/` に Markdown で保存 |
| `publish.bat` | 配布物を `dist/` に作成 (自己完結型 .NET。画面の静的ファイルは `Env3D.UI` の `wwwroot` として同梱) |
| `scripts/*.sh` | Linux 用の同等スクリプト (開発環境でのテスト用) |

既存の `run.bat` (削除済みの `build.bat` を呼ぶ) と `Environment3D.code-workspace` (C++ 用の設定) は S01-T01 で置き換える。

## 12. 実機計測ツール (NFR-07)
`bench.bat` で次を計測し、結果を Markdown で出す。ユーザーの PC で実行してもらう。
| 計測 | 内容 | 判定の目安 |
|---|---|---|
| B1 倍精度の実効性能 | FMA を並べたカーネルで GFLOPS を計測 (double / float / DF64) | double ≥ 300 GFLOPS |
| B2 DF64 の精度 | 1e6 個の乱数演算で double との相対誤差の最大値 | ≤ 1e-13 |
| B3 DF64 と double の速度比 | B1 の比 | DF64 が速ければ採用候補 |
| B4 メモリ帯域 | 配列コピーの GB/s | ≥ 350 GB/s |
| B5 同時実行 | 物理 (double) と描画 (float) のカーネルを別ストリームで同時に動かしたときの各速度の低下率 | 低下 20% 以内 |
| B6 フレーム転送 | WebView2 共有メモリで FullHD RGBA を 60fps 送り、フロントで描画した時の実 FPS と遅延 | 60fps、遅延 2 フレーム以内 (S02 完了後に実行。S01 では WebView2 の最小ページで計測) |

## 13. タスク分解
| ID | タスク | 成果物 | 完了条件 |
|---|---|---|---|
| S01-T01 | ソリューションの骨組み | `src/backend/*.csproj` (00 §4 の全プロジェクトの空の雛形)、`src/frontend` の雛形、`.gitignore`、`build.bat`/`run.bat`/`test.bat`/`scripts/*.sh`、code-workspace の更新 (`publish.bat` は S02-T01) | Linux で `scripts/build.sh` と `scripts/test.sh` が通る。ILGPU の最小カーネルが CPU アクセラレータで動く |
| S01-T02 | 数学型・単位・ID | `Env3D.Core` の §2 | 単体テスト (演算・換算) が通る |
| S01-T03 | シーンモデルと JSON | §3.1, §9.2、`SceneMigrator` | 往復 (保存→読込) で一致、未知コンポーネント保持のテスト |
| S01-T04 | 計算デバイス抽象・DF64・決定的集計 | §6 | CPU での DF64 精度テスト、決定的集計が順序に依存しないテスト (同じ入力→同じビット列) |
| S01-T05 | モジュール機構・シミュレーション制御 | §3.2, §4, §5、ダミーモジュール (等速直線運動) | 状態遷移のテスト、時間倍率の自動調整のテスト |
| S01-T06 | 監視・近似・通知 | §7 | ダミーモジュールでエネルギーをわざとずらし、Notice/Warning が出るテスト |
| S01-T07 | 通信 | §9.3 (WebSocket 転送路まで)、JSON の WebSocket と TypeScript 型の生成 (実装済み。TS 型の生成は S12-T10 で削除。§9.1 のアプリ層は S12-T12 で導入) | 結合テスト: ヘッドレスホストに接続し再生/一時停止/状態取得 |
| S01-T08 | 操作履歴・スナップショット | §8 | 保存→復元で状態がビット単位で一致するテスト。同じ RunLog の再生でビット単位で一致するテスト |
| S01-T09 | フロントの最小画面 | 接続状態と `sim.status` を表示するだけのページ、Vitest/Playwright の雛形 (実装済み。React 版は S12-T10 で Blazor 版に置き換え) | Playwright で接続・再生ボタンのテストが通る |
| S01-T10 | 実機計測ツール | §12 (B1〜B5。B6 は最小ページ) | Linux で CPU 版が動く。**ユーザーの Windows PC で実行して結果を記録** |

依存: T01 → T02 → (T03, T04) → T05 → (T06, T07, T08) → T09, T10。

## 14. 完了条件 (工程)
- 全タスクの完了条件を満たす。
- `test.bat` (Windows) と `scripts/test.sh` (Linux) が全て通る。
- NFR-07 の計測結果 (B1〜B5) を `doc/process/verification/S01.md` に記録し、結果に応じて精度方針 (DF64 の採否) を `00_overview.md` §6.1 に反映する。

## 15. 変更履歴
| 版 | 日付 | 内容 |
|---|---|---|
| 1.0 | 2026-12-16 | 初版 |
| 1.1 | 2026-12-16 | 見直しで修正: 積分の担当 (所有権)、力のやり取りを問い合わせ型と受け渡し型に分離、環境モジュール、`IRefinable`/`IForceProvider`、近似の登録先を全体で 1 つに、TypeScript 型の生成ツール、フロントの配信元、run.bat の段階的な動作、重すぎる場合の警告 |
| 1.2 | 2026-12-17 | S12 (要件 v2.3): §9.1 に目標の設計としてアプリ層 `IEnv3DApp` (型付きの窓口・状態・イベント、現行の JSON メッセージとの対応表) を定義。§9.4 に現状の `ILocalLink` + JSON の接続と、S12-T12 での置き換えを記述。画像の転送路の通知は `/ws/frames`。テスト基盤とスクリプトを S12-T10 後の構成に更新 |
| 1.3 | 2026-12-18 | S13 (R4): 力のやり取り (a) を状態の窓口に確定し `IForceProvider` を削除。`PrepareCoupling` (ステップの初めの値で読む)、エネルギーの台帳と `system.energyBalance`、一様重力の持ち主を環境モジュールに |
