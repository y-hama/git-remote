# UniPhys

統合物理シミュレータ（開発中）。現在は M0（基盤）で、オブジェクトの配置・編集・カメラ操作ができます。物理の計算はまだありません。

- 要件・設計: [docs/Project.md](docs/Project.md)
- 進捗: [docs/plan/board.md](docs/plan/board.md)
- 開発の進め方: [docs/plan/README.md](docs/plan/README.md)

## 前提ソフト

- .NET 10 SDK
- FFmpeg（録画機能で使用。M2 以降）
- GPU を使う場合は、そのドライバ

## 起動

Windows では、`build.bat` でビルド、`run.bat` でビルドと起動をします。どちらもダブルクリックで動きます。

画面は、専用のウィンドウ（Edge または Chrome のアプリ表示）で開きます。画面を閉じると、計算もコンソールも終わります。未保存の変更がある時は、閉じる前に確認が出ます。

```bat
run.bat scenes\m0-basic.uniphys.json
```

```bash
# Linux
scripts/run.sh scenes/m0-basic.uniphys.json
```

シーンを省くと、空のシーンで始まります。シーンファイルを `run.bat` にドラッグ＆ドロップしても開けます。GPU を使わない場合は `-Cpu`（Linux は `UNIPHYS_CPU=1`）を付けます。

## デモシーン

| ファイル | 内容 |
| --- | --- |
| `scenes/m0-basic.uniphys.json` | 基本形状、グループ、注視カメラ、照明の配置例 |
| `scenes/m1-rigid.uniphys.json` | 鋼球の衝突と、「一体」グループのダンベルの回転。剛体だけなので、CPU でも実時間で動く |
| `scenes/m1-unified.uniphys.json` | 同じ形の棒を2本並べ、端に鋼球を当てる。「一体」の棒は全体が回り、一体でない棒は当たった部品だけが飛ぶ |
| `scenes/m1-rubber.uniphys.json` | 中心を少し外したゴム球の衝突。CPU では1秒に数ステップの、ごく遅いスロー再生になる |
| `scenes/m2-blocks.uniphys.json` | 積み木に鉄球を当てて崩す（重力、摩擦、反発） |
| `scenes/m2-pendulum.uniphys.json` | 5つ並んだ振り子。端の球が当たると、反対側の1つが上がる |
| `scenes/m2-slope.uniphys.json` | 斜面を滑る箱、転がる球・円柱・輪、摩擦で止まる箱 |
| `scenes/m2-planets.uniphys.json` | 水星から火星までの軌道。1秒で約1か月進む。球の大きさだけ広げてある |
| `scenes/m2-rubber.uniphys.json` | 弾むゴム球、柔らかい台に落ちる鉄球、摩擦で止まるゴムの箱。10分の1のスロー |
| `scenes/m2-auto.uniphys.json` | 鉄、木、柔らかいゴムの球を落とす。剛体と弾性体が自動で選ばれる。10分の1のスロー |

## ビルドとテスト

```bash
dotnet build UniPhys.slnx
dotnet test UniPhys.slnx
```

画面のテスト（`UniPhys.Frontend.E2E`）には Chromium が必要です。初回だけ `pwsh tests/UniPhys.Frontend.E2E/bin/Debug/net10.0/playwright.ps1 install chromium` を実行します。
