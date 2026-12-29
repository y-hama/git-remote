# UniPhys 作業の入口（AIエージェント向け）

1. [docs/plan/board.md](docs/plan/board.md) の「現在地」を読む。次にやることはここに書いてある。
2. [docs/Project.md](docs/Project.md) を最初から読む。**唯一の正本**であり、他の文書と食い違えば Project.md が正しい。
3. [docs/plan/README.md](docs/plan/README.md) の手順で作業する（再開、着手、中断、完了、ブランチ）。
4. 担当タスクが参照する [docs/specification/](docs/specification/README.md) の仕様を読む。

必ず守ること:

- 目的は、正確な物理法則の再現と正確なレイトレーシングを、リアルタイムに実現すること。速くするために物理と画像の正しさを落とさない（Project.md D-295）。
- 開発や確認に使う PC は GPU 動作のデバッグ用。その PC の測定値に合わせて、設定値、上限、既定値、目標、優先順位を決めない（Project.md §0.2）。
- 作業は `feature/UniPhys-claude/<内容>` で行い、`feature/UniPhys` へマージする。`feature/UniPhys-claude` という名前のブランチは作らない。
- 設計判断が必要になったら勝手に決めず、[open_questions.md](docs/specification/open_questions.md) に推奨案つきで書いてユーザに確認する。
- `Solution/UniPhys` 直下にファイルを増やさない（置けるものは Project.md D-33）。
- 機能は、まず汎用の仕組みを考え、題材（特定のロボットやデモ）はその適用として作る（D-281）。題材の名前やIDをコードに書かない。
- カーネルで小数に入れる条件の値は `条件 ? 1f : 0f` と小数の定数で書く。整数の `? 1 : 0` は、OpenCL への変換で整数のビット列がそのまま小数になる（1 が約 1e-45 になる）。
- テストは1件30秒以内。フロントエンドに物理・描画・判定のロジックを置かない。
- 作業を終える前、または中断する前に、必ず board.md を更新して push する。
- 作業を終えたら、できるようになったこと、使い方、画面の様子（スクリーンショット）をユーザに報告する（[README.md](docs/plan/README.md) §4）。
