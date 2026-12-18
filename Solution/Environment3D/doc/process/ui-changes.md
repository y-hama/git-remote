# UI 変更ログ

画面に関わる変更 (data-testid・パネル・フィールド・ja.json のキー・E2E) をタスクごとに記す。

## S08-T01
- 画面の変更なし。

## S08-T02
- コンポーネント追加 (サーバのスキーマから自動でインスペクタに出る): HeatBath (temperature, friction, region)、Container (walls, wallTemperature)。
- ja.json: enum.HeatBath.region.all / inside、enum.Container.walls.specular / thermal。
- data-testid・パネル・E2E の追加なし。プロトコル・Env3DServer.cs の変更なし。

## S08-T03
- フィールド追加 (スキーマから自動でインスペクタに出る): PhysicalMaterial.contactConductance (接触熱伝達係数)、HeatBath.heatTransfer (物体との熱伝達係数)。材質プリセット (assets/materials.json) に contactConductance。
- 色分けの物理量に temperature (温度、K) を追加 (物体モジュールの Quantities。表示名はサーバから)。
- ja.json・data-testid・パネル・E2E の追加なし。

## S12 (Blazor 化)
- 画面は Blazor Server (`src/ui/Env3D.UI`)。React・three.js・zustand・Vite は廃止。`src/frontend` は削除。
- E2E は `src/ui/e2e` (`npx playwright test`)。**data-testid は従来のまま**。ホストは設定ファイルが起動する (`--www` と Vite は不要)。
- 以降の画面変更は Razor 部品 (`Components/*.razor`)・`Services/Env3DClient.cs`・`wwwroot/css/theme.css`・`Services/ja.json` に入れる。インスペクタのフィールドはスキーマから自動で出る (従来どおり)。
- 入力は `@oninput` (Playwright の `fill` に反応させるため。`@onchange` は blur 時)。確認ダイアログは JS 相互運用で非同期なので、テストでは `expect.poll` で待つ。
- 画像は `/ws/frames` 専用の WebSocket (応答 `a` を送って流量制御)。`Env3DServer` の `/ws` (JSON) は E2E の補助 (`side.ts`) のために残す。
- 単体テストは `src/ui/Env3D.UI.Tests` (数学・グラフ・Env3DClient の状態遷移)。

## S08-T04
- コンポーネント追加 (スキーマから自動でインスペクタに出る): RadiativeEnvironment (temperature、放射の環境の温度)。
- 描画: 500 K 以上の物体が黒体放射の色で光る (サーバの SceneRenderSource。画面側の変更なし)。
- 近似の一覧に thermal.radiationViewFactor (表示名はサーバから)。
- E2E: tests/quantity.spec.ts の色分けの選択肢に「温度」(S08-T03 で追加済み) を加え、選べることを確かめる。
- ja.json・data-testid・パネル・プロトコル・Env3DServer.cs の変更なし。

## S08-T05
- フィールド追加 (スキーマから自動でインスペクタに出る): PhysicalMaterial.thermalExpansion (線膨張係数)。材質プリセット (assets/materials.json) に thermalExpansion。
- 近似の一覧に thermal.linearExpansion (表示名はサーバから)。
- ja.json・data-testid・パネル・E2E・プロトコル・Env3DServer.cs の変更なし。

## S08-T06
- プロトコル追加 (追加のみ): ToClient `diag.speedDistribution` (DiagSpeedDistribution: BinWidth, Measured, Theory, MeanSquare, Count)。粒子が 10 個以上あるとき約 2Hz。
- Env3DServer.cs: 状態の送信ループで上記を送る数行と `_lastSpeed` フィールドを追加 (既存の変更なし)。SceneRenderSource に SpeedDistribution。
- Env3DClient: `SpeedDistribution` プロパティと受信 (Change.Series で通知)。
- Graphs.razor: 監視量のグラフの下に速さの分布 (SVG の棒 + マクスウェル・ボルツマン分布の線)。data-testid 追加: `speed-distribution`・`speed-bar`・`speed-theory`。
- ja.json 追加: graphs.speedTitle・speedMeasured・speedTheory・speedAxis。
- 監視量 stat.energyBalance・stat.temperatureRange、近似 thermal.nonRelativisticTemperature (表示名はサーバから)。

## S09-T02
- コンポーネント追加 (スキーマから自動でインスペクタに出る): FluidVolume (液体: fluid・spacing・density・viscosity・velocity)。
- 描画: FluidVolume の粒子を粒子群として表示 (SceneRenderSource の粒子群の対象に FluidVolume を追加。1 行)。色分けの選択肢に「圧力」(fluid.pressure) が液体のあるシーンで出る (サーバから)。
- ホスト (Headless・Windows) のモジュール一覧に FluidModule を追加。
- ja.json・data-testid・パネル・E2E・プロトコル・Env3DServer.cs の変更なし。

## S08-T08
- サンプルシーン追加: 「箱の中の気体」「熱伝導の棒」「赤熱する鉄球の冷却」(scenes/samples)。
- 画面・ja.json・data-testid・E2E・プロトコル・Env3DServer.cs の変更なし。
