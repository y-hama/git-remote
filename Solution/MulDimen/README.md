# MulDimen

4次元以上の図形を、動かしながら見るビジュアライザー（開発中）。今は、4次元の超立方体を回し、投影で見られます。

- 要件・設計: [docs/Project.md](docs/Project.md)
- 進捗: [docs/plan/board.md](docs/plan/board.md)
- 開発の進め方: [docs/plan/README.md](docs/plan/README.md)

## 前提ソフト

- .NET 10 SDK
- GPU を使う場合は、そのドライバ（無くても CPU で動くが、遅い）

## 起動

初めて使う時と、新しい版を取り込んだ後は、先にビルドします。ビルドは、MulDimen の画面を閉じてから行ってください。

| 用途 | Windows（ダブルクリックでも動く） | Linux |
| --- | --- | --- |
| ビルドだけ | `build.bat` | `scripts/build.sh` |
| 起動だけ | `run.bat` | `scripts/run.sh` |

```bat
build.bat
run.bat scenes\m0-tesseract.muldimen.json
```

デモを省くと、止まった超立方体で始まります。デモのファイルを `run.bat` にドラッグ＆ドロップしても開けます。GPU を使わない場合は `-Cpu`（Linux は `MULDIMEN_CPU=1`）を付けます。画面を閉じると、すべて終わります。

## 操作

| したいこと | 操作 |
| --- | --- |
| 図形を回し続ける | 右の「回転」で平面ごとの速さを決め、左下の「再生」を押す |
| 図形を手で回す | 平面の両端の「−」「＋」、または描画領域で Shift＋ドラッグ（横が XW、縦が ZW） |
| 過去や先の時刻を見る | 下のつまみを動かす |
| 投影を変える | 「透視」「平行」と「視点の距離」 |
| 視点を変える | 左ドラッグで移動、右ドラッグ（または R＋左ドラッグ）で回転、ホイールで拡大、ダブルクリックで戻す |

## デモ

| ファイル | 内容 |
| --- | --- |
| `scenes/m0-tesseract.muldimen.json` | XW 平面で回る超立方体 |
| `scenes/m0-double-rotation.muldimen.json` | XY と ZW の2つの平面で同時に回る、4次元にしか無い回り方 |

## テスト

```bash
dotnet test MulDimen.slnx -c Release -m:1
```

画面のテスト（`MulDimen.Frontend.E2E`）には Chromium が必要です。初回だけ `pwsh tests/MulDimen.Frontend.E2E/bin/Release/net10.0/playwright.ps1 install chromium` を実行します。
