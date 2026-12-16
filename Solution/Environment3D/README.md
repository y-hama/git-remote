# Environment3D

相対論や場の理論を取り入れた 3 次元物理シミュレーター。
多体系の運動、強重力場、場の時間発展を同じ枠組み (`System` インターフェース) で扱う。

## 動作環境
- Windows 10/11
- Visual Studio 2019 以降 (「C++ によるデスクトップ開発」ワークロード)。外部ライブラリは不要
- VS Code で開く場合は `Environment3D.code-workspace` を開く (拡張機能 C/C++ を推奨)

## 使い方
| ファイル | 内容 |
|---|---|
| `build.bat` | ビルド (`build.bat debug` でデバッグビルド)。成果物は `bin\Environment3D.exe` |
| `run.bat` | ビルドして全シナリオを実行。引数を渡すとそのまま exe に渡す |

```
run.bat                          全シナリオを実行して output\*.csv を出力
run.bat list                     シナリオ一覧
run.bat blackhole --steps 80000  オプション: --dt --steps --every --out
```

## 単位系
幾何学単位系 G = c = 1 を基本とする。SI との変換は `src/core/Units.h`。

## 構成
```
src/
  main.cpp                 CLI エントリポイント
  core/       Vec3.h       ベクトル型
              Units.h      単位系・物理定数
  sim/        System.h     物理モデルの共通インターフェース (Step / Energy / 出力)
              Simulation   時間発展ループ・保存量の監視・CSV 出力
  bodies/     NBody        ニュートン重力多体系 (velocity Verlet)
  relativity/ Schwarzschild シュワルツシルト時空の測地線 (RK4)
  fields/     ScalarField  3D 格子上のクライン-ゴルドン場 (leapfrog)
  scenarios/  Scenarios    名前付きシナリオ (初期条件 + 既定の実行設定)
```

## 初期シナリオ
| 名前 | 内容 |
|---|---|
| `figure8` | 3 体問題の 8 の字周期解 (ニュートン重力) |
| `blackhole` | ブラックホール周りの離心軌道。近日点移動が見える |
| `scalarwave` | 質量のあるスカラー場のガウス波束の伝播 |

## 今後の予定 (案)
- 多体系: 1PN (EIH) 補正、Barnes-Hut 法、重力波放射による軌道減衰 (2.5PN)
- 強重力場: 一般の 3D 測地線、カー時空、光線追跡によるブラックホールの見え方
- 場: 電磁場 (Yee 格子)、曲がった時空上の場、吸収境界
- 可視化: Direct3D 11 によるリアルタイム 3D 表示
