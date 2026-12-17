# S12 フロントの Blazor 化 (T00: 要件・設計の改訂案)

- 状態: **提案 (未承認)**。承認されるまで、要件 (`requirements.md`) と他の設計書は変更しない
- 版: 0.1 (2026-12-17)
- 前提: S08 を別セッションが進行中。React 版は S08 の間も維持し、並行して Blazor 版を作る (§7)

---

## 1. 目的と受け入れの基準
- フロントエンドを **React (TypeScript) から Blazor WebAssembly (C# / Razor) へ置き換える**。
- **操作感・見た目・機能は完全に現状維持**する (ユーザー指示)。
- 受け入れの基準 (V12-1): 既存の Playwright E2E (`frontend/tests/e2e`、20 ファイル) を**無改造で**すべて通す。そのため、画面の DOM の契約 (§4) を維持する。

## 2. 変更しないもの
- バックエンド (物理、描画、GPU、シミュレーション制御) と、要件の「通信は WebSocket、画像は共有メモリ」。
- `Env3D.App.Windows` (WinForms + WebView2 のシェル)、共有メモリの経路 (`WebView2SharedBuffers`)。
- 要件 §2 の「描画はバックエンド、フロントは画像を表示」。

## 3. 決定してほしい事項

| ID | 内容 | 推奨 | 理由 |
|---|---|---|---|
| D1 | 方式 | **Blazor WebAssembly (スタンドアロン)** を既存 Kestrel から配信 | 既存の配信方式 (`--www`) のまま差し替えられる。ブラウザ単体でも動き、Linux で E2E できる |
| D2 | 画像の経路 | **JS のまま**(WebSocket のバイナリ受信、共有メモリ受信、WebGL2 転送)。C# にはヘッダ情報だけ渡す | 画像は大きく、WASM 経由のコピーを避けて 60fps を守る (NFR-03, NFR-07) |
| D3 | ドッキング | **dockview-core (JS) を継続**。中身のパネルを Razor にする | Blazor に同等の部品がない。レイアウトの保存・復元 (`toJSON/fromJSON`) と操作感を保つ |
| D4 | ギズモとオーバーレイ (three.js) | **T01 のスパイクで決める** (three.js を JS として残す / C# で投影して SVG か Canvas 2D で描く) | 実測と規模を見て判断する |
| D5 | サーバとプロトコル | 並行運用の間は**追加のみ**。移行完了後に TypeScript 型の生成 (`Env3D.Protocol.TsGen`) を廃止し、Blazor が `Env3D.Protocol` を直接参照する | 型の二重管理を無くす |
| D6 | テスト | Playwright は継続 (E2E は無改造)。Vitest の単体テスト 8 ファイルは xUnit へ移植。bUnit は任意 | §6 |
| D7 | 進め方 | React 版を残して並行で作り、全 E2E が通ってから切り替える (T08) | 常に動く状態を保つ |
| D8 | 時期 | T00 (本書) と T01 (スパイク) は今すぐ。T02 以降は S08 の UI タスクが落ち着いてから | 動く的への移植を避ける |

## 4. 画面の契約 (E2E が頼っているもの) — 維持する
- `data-testid`: 40 個 (例: `connection`、`frame-seq`、`frame-size`、`frame-center` + `data-rgb`、`image-layer`、`overlay-layer` + `data-x-handle`、`selection` + `data-ids`、`scene-view`)。
- アクセシブルな名前: `getByRole` の名前 (再生、一時停止ほか)、`getByLabel` のラベル、テキスト (日本語)。
- 接続: 同一オリジンの `ws://{host}/ws`、メッセージの形 (`{ v, type, id, payload }`)。E2E の補助 (`side.ts`) が直接この形を使う。
- 追加: S08 以降の UI 変更は、`doc/process/ui-changes.md` に記録され、移植時にこの契約へ反映する。

## 5. 要件・設計の変更案 (承認後に適用)

### 5.1 要件 (`requirements.md`) → v2.2
| 箇所 | 現在 | 変更案 |
|---|---|---|
| §2 フロントエンド | Web 技術 (TypeScript + React) を WebView2 で表示 | Web 技術 (Blazor WebAssembly = C# / Razor。画像表示・ドッキング・グラフのみ JavaScript) を WebView2 で表示 |
| §6.1 フロント UI | Vitest (部品単体)、Playwright + Chromium (画面操作) | xUnit (ロジック単体。必要なら bUnit で部品)、Playwright + Chromium (画面操作) |
| §8 変更履歴 | — | 「2.2 \| 日付 \| フロントを React から Blazor WebAssembly へ変更 (操作感は維持)」を追記 |
| FR-13 (日本語 UI)、通信、NFR-01/03/07 | — | 変更なし (内容は維持される) |

### 5.2 設計書
| 文書 | 変更案 |
|---|---|
| `00_overview.md` §4 | フォルダ構成の `frontend/` を `web/` に置き換える (`Env3D.Web`、`Env3D.Web.Logic`、`tests/e2e`)。`Env3D.Protocol` の説明から「TypeScript 型もここから生成」を削除 |
| `00_overview.md` §5 | 下表のとおり |
| `01_foundation.md` §9.1 | TS 型の生成 (`TsGen`) の記述を削除し、「Blazor が `Env3D.Protocol` を直接参照」へ。接続先の説明から Vite を削除 |
| `01_foundation.md` §10, §11 | 単体 (フロント) を xUnit へ。`build.bat` / `test.bat` / `publish.bat` の `npm` 手順を `dotnet publish` へ |
| `02_viewport.md` §3.2, §3.3 | フロントの構成を Razor + 状態サービスへ。画像の表示は JS のまま (内容は同じ) |
| `licenses.md` | 削除: React、react-dom、zustand、Vite、@vitejs/plugin-react、Vitest、jsdom、@testing-library/react (three.js は D4 次第)。追加: Blazor (.NET に含まれる) |
| `feasibility.md` (§70 付近)、`notes_for_user.md` (2-5)、`design/traceability.md` (§2 の行) | フロントの記述を更新 |
| `process/board.md` | S12 の工程とタスクを追加 (§8) |

`00_overview.md` §5 の技術選定の変更:
| 項目 | 現在 | 変更案 |
|---|---|---|
| フロント | TypeScript + React + Vite | **Blazor WebAssembly (C# / Razor)**。JS は画像・ドッキング・グラフの 3 か所に限る |
| ドッキング UI | dockview | dockview-core (継続。Razor のパネルを載せる) |
| 状態管理 | zustand | C# の状態サービス (イベント通知) |
| 3D オーバーレイ | three.js | T01 で決定 (D4) |
| グラフ | uPlot | uPlot (継続。JS 呼び出し) |
| フロントのテスト | Vitest、Playwright | xUnit (ロジック)、Playwright (画面) |

## 6. テストの方針
| 種類 | 現在 | 移行後 |
|---|---|---|
| ロジック単体 | Vitest 8 ファイル (camera、gizmo、frame、resolution、mass、layout、export、shared) | xUnit に移植 (`Env3D.Web.Logic.Tests`)。ロジックは平らな net10.0 ライブラリに置き、Linux で実行する。`Env3D.Core` の `Vec3d`、`Quatd`、`Mat4d` を使う |
| 画面操作 | Playwright 20 ファイル | **無改造**。起動コマンドだけ `vite build` → `dotnet publish` に変える |
| 部品 | @testing-library/react | 任意 (bUnit)。E2E で足りない部分だけ追加する |
| 型の整合 | `gen-protocol.sh --check` | 不要 (C# の型を直接参照するため、コンパイルで保証される) |

## 7. 並行運用と Git 運用 (S08 進行中)
- 作業ブランチ: `claude/confident-volta-ix024a` (私の指定ブランチ)。S08 は `claude/dazzling-cori-ebrtvy` で進行中。
- 私は dazzling-cori の最新を**取り込むだけ**で、push しない。最終的な統合は、切替 (T08) のときにユーザーと相談して行う。
- S08 のセッションには次を依頼済み:
  1. 画面に関わる変更を `doc/process/ui-changes.md` に追記する。
  2. サーバとプロトコルは追加のみにする (既存の型名・形を変えない、`Env3DServer.cs` を大きく整理しない)。
- ボードは S12 を末尾の別セクションに置き、S08 の行には触れない。
- `scripts/finish-task.sh` はコミットの署名にセッション URL を固定で書いているため、S12 では使わない (使うなら先に直す)。

## 8. 作業計画

新規は `src/web/` に置き、React 版 (`src/frontend/`) は T08 まで残す。

| ID | タスク | 完了条件 | 確認 |
|---|---|---|---|
| S12-T00 | 要件・設計の改訂案 (本書) | ユーザーの了承 | 要 (承認) |
| S12-T01 | スパイク: 最小の Blazor アプリを `--www` で配信し、WebSocket 接続、JS 経由の画像表示、dockview への Razor パネルの載せ方、WASM での大きなシーンの `scene.state` 解釈時間、Playwright での実行を確認。D4 を決め、go/no-go と規模を報告 | `basic.spec` と `frames.spec` が新フロントで通る。計測値を報告 | 報告 |
| S12-T01b | サーバの下ごしらえ (追加のみ): Blazor の配信、型付きメッセージ登録表、WASM 参照の可否、依存境界のテスト、共有ライブラリの切り出し | 既存のサーバ側テストが全て通る | — |
| S12-T02 | 骨組み: 接続、状態サービス、i18n、画像の JS 橋、ドッキングの殻 | `layout`、`toolbar`、`settings` | — |
| S12-T03 | 単純なパネル: ツールバー、Console、近似、階層 | `objects` ほか | — |
| S12-T04 | Inspector と SimDialogs | `inspector`、`lights`、`charge`、`quantity`、`recompute` | — |
| S12-T05 | Scene ビュー: カメラ、解像度、ポインタ入力 | `camera`、`resolution` | — |
| S12-T06 | ギズモとピック | `gizmo` | — |
| S12-T07 | ファイル・エクスポート・シーケンスのダイアログ、グラフ | `files`、`export`、`sequence` | — |
| S12-T08 | 切替と掃除: React 関連、TsGen、`protocol.gen.ts`、不要なスクリプトを削除し、文書を更新 | `scripts/test.sh` 全通し | — |
| S12-T09 | 実機確認 (Windows) | V12-3〜V12-6 | 要 |
| (条件付き) | シーン差分配信、サーバのインプロセス経路 (テスト用) | T01 の計測で必要と判断した場合のみ | — |

Vitest の移植は、各タスクで対応するロジックと一緒に行う。

## 9. 検証項目
| ID | 内容 | 基準 | 環境 |
|---|---|---|---|
| V12-1 | 既存 E2E の通過 | 20 ファイルすべて、無改造で通る | Linux |
| V12-2 | 単体テストの移植 | Vitest の 8 ファイル分のケースが xUnit に移り、すべて通る | Linux |
| V12-3 | 共有メモリでの 60fps 表示 | 現状 (B6) と同等以上 | Windows |
| V12-4 | 起動から「接続済み」表示まで | 目標値は T01 の実測で決める [推奨: 現状 + 3 秒以内] | Windows |
| V12-5 | ギズモのドラッグ中の応答 | 体感・フレームの落ち込みが現状と同等 (「積み木 1000 個」で確認) | Windows |
| V12-6 | 配布物 (`publish.bat`) | フォルダコピーで動く。サイズの増加を報告 | Windows |
| V12-7 | 残骸の排除 | React、Vite、TsGen への参照が残らない | Linux |

## 10. リスク
| リスク | 影響 | 対策 |
|---|---|---|
| dockview に Razor パネルを載せられない | ドッキングを自作する必要があり、全体が重くなる | T01 で最初に確認し、不成立なら再相談 |
| WASM の JSON 解釈が遅い (大きなシーン) | 操作感が落ちる | T01 で計測し、必要なら差分配信を入れる |
| WASM の起動・実行 (AOT なし) | 起動が遅い、重い処理が遅い | 計測。必要なら AOT を検討 (追加ワークロードが要る) |
| S08 の UI 変更に追従できない | 移植が遅れる | `ui-changes.md` で追従。T02 以降は S08 の UI タスクが落ち着いてから |
| 開発環境 (Linux) に dotnet SDK が必要 | テストが実行できない | T01 の最初に導入できるか確認 (未検証) |

## 11. 未決事項
- D1〜D8 のユーザーの了承。
- D4 は T01 の結果で決定。

## 12. 変更履歴
| 版 | 日付 | 内容 |
|---|---|---|
| 0.1 | 2026-12-17 | 初版 (提案) |
