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

ビルドと起動は別のコマンドです。初めて使う時と、新しい版を取り込んだ後は、先にビルドします。

| 用途 | Windows（ダブルクリックでも動く） | Linux |
| --- | --- | --- |
| ビルドだけ | `build.bat` | `scripts/build.sh` |
| 起動だけ | `run.bat` | `scripts/run.sh` |
| 何に時間がかかり、GPU がいつ働くかを1シーンで調べる（ビルドから） | `scripts\diagnose.bat` をダブルクリック | `dotnet UniPhys.Backend.dll --diagnose=シーン --out=報告` |
| デモの速さを測る（画面は開かない） | `run.bat -Speed` | `scripts/run.sh --speed` |
| 同じデモをたくさん並べた時の速さを測る（画面は開かない） | `run.bat -Many` | `scripts/run.sh --many` |
| 速さと、GPU と CPU の結果の一致をまとめて測り、前回と比べる報告を作る（ビルドから）。省くと代表のシーンだけを短く測り、`all` ですべて測る | `scripts\measure.bat` をダブルクリック（すべては `scripts\measure.bat all`） | `scripts/run.sh --measure`（すべては `--measure all`） |

一度もビルドしていない時は、起動せずに知らせます。ビルドの後にソースが変わっている時も知らせ、Enter を押すと前回ビルドしたまま起動します。ビルドは、UniPhys の画面を閉じてから行ってください。

画面は、専用のウィンドウ（Edge または Chrome のアプリ表示）で開きます。画面を閉じると、計算もコンソールも終わります。未保存の変更がある時は、閉じる前に確認が出ます。

```bat
build.bat
run.bat scenes\m0-basic.uniphys.json
```

```bash
# Linux
scripts/build.sh
scripts/run.sh scenes/m0-basic.uniphys.json
```

シーンを省くと、空のシーンで始まります。シーンファイルを `run.bat` にドラッグ＆ドロップしても開けます。GPU を使わない場合は `-Cpu`（Linux は `UNIPHYS_CPU=1`）を付けます。

## 時間と見え方

| したいこと | 操作 |
| --- | --- |
| 物を途中で現れさせる、消す | 特性「時間」を追加し、現れる時刻と消える時刻を入れる（今は剛体の動きとだけ組み合わせられる） |
| 過去の時刻を見る | 再生した後、画面の下の「時刻」のつまみを動かす。「今へ」で戻る |
| 落ちる物や走る物を見失わないようにする | 描画の上の「追う」を入れる。選択オブジェクト（無ければ最初の動く物）にカメラがついていく |
| 通り道と別の時刻の姿を見る | 物を選び、右の「表示設定」の「世界線と別の時刻の姿」を入れる |
| 光が遅い世界の見え方を見る | 「見え方の光の速さ」を 100〜3 m/s にする |
| 画質の処理を切って比べる | 「ざらつきと輪郭の粗さを消す」を外す |

## デモシーン

| ファイル | 内容 |
| --- | --- |
| `scenes/m0-basic.uniphys.json` | 基本形状、グループ、注視カメラ、照明の配置例 |
| `scenes/m1-rigid.uniphys.json` | 鋼球の衝突と、「一体」グループのダンベルの回転。剛体だけなので、CPU でも実時間で動く |
| `scenes/m1-unified.uniphys.json` | 同じ形の棒を2本並べ、端に鋼球を当てる。「一体」の棒は全体が回り、一体でない棒は当たった部品だけが飛ぶ |
| `scenes/m1-rubber.uniphys.json` | 中心を少し外したゴム球の衝突。CPU では1秒に数ステップの、ごく遅いスロー再生になる |
| `scenes/m2-blocks.uniphys.json` | 積み木に鉄球を当てて崩す（重力、摩擦、反発） |
| `scenes/m2-pendulum.uniphys.json` | 5つ並んだ振り子。端の球が当たると、反対側の1つが上がる |
| `scenes/m2-joints.uniphys.json` | 関節でつないだ人形、モーターで走る車、重りの付いた鎖 |
| `scenes/m2-car.uniphys.json` | 白一色のシンプルな車。再生し、車をクリックして選んで、矢印キー（前後、左右）とスペースキー（ブレーキ）で操作する。前後のカメラの映像が右下に並ぶ |
| `scenes/m2-quadruped.uniphys.json` | 白一色のシンプルな四足歩行ロボット。車と同じ操作で、歩いて向きを変える。頭のカメラの映像が右下に出る |
| `scenes/m2-mannequin.uniphys.json` | 人の関節の可動範囲を持つ、白一色のシンプルなマネキン。関節を選び、再生中に「目指す角度」を変えると動く。左右の目の映像が右下に並ぶ |
| `scenes/m2-lights.uniphys.json` | 形のまま光る照明（天井の板、輪、球）と、縁のぼけた影 |
| `scenes/m2-indirect.uniphys.json` | 跳ね返った光（間接光）。白い箱と球に、赤と緑の壁の色が映る |
| `scenes/m2-mirrors.uniphys.json` | つやと金属・鏡の面。金の球、銀の輪、ガラス球、奥の鏡に、周りの物と照明が映る |
| `scenes/m2-slope.uniphys.json` | 斜面を滑る箱、転がる球・円柱・輪、摩擦で止まる箱 |
| `scenes/m2-planets.uniphys.json` | 水星から火星までの軌道。1秒で約1か月進む。球の大きさだけ広げてある |
| `scenes/m2-asteroids.uniphys.json` | 止まっていた小惑星が、互いの引力で近づいてぶつかる。2つは弾性体、1つは剛体。1秒で10分進む |
| `scenes/m2-attraction.uniphys.json` | 同じ質量の弾性体の組と剛体の組が、互いの引力で同じように近づいてぶつかる |
| `scenes/m2-rubber.uniphys.json` | 弾むゴム球、柔らかい台に落ちる鉄球、摩擦で止まるゴムの箱。10分の1のスロー |
| `scenes/m2-auto.uniphys.json` | 鉄、木、柔らかいゴムの球を落とす。剛体と弾性体が自動で選ばれる。10分の1のスロー |
| `scenes/m2-water.uniphys.json` | 崩れる水の柱が、木の箱を押し流す。10分の1のスロー |
| `scenes/m4-heat.uniphys.json` | 熱い鉄板に載せた銅、鉄、ガラスの温まり方 |
| `scenes/m4-rubber.uniphys.json` | 床を滑るゴムの箱と、摩擦の熱でできる跡 |
| `scenes/m4-convection.uniphys.json` | 温まって昇る水 |
| `scenes/m4-lava.uniphys.json` | 長さ 60 cm の岩の溝を流れ下り、冷えて粘る溶岩。熱で光る |
| `scenes/m4-melting.uniphys.json` | 融けるガリウム |
| `scenes/m4-gas.uniphys.json` | 気体を閉じ込めた筒の上で揺れるおもり |
| `scenes/m5-magnet.uniphys.json` | 銅の輪の中を、ゆっくり落ちる磁石 |
| `scenes/m5-charges.uniphys.json` | 帯電したゴムの玉と剛体の玉が、電気の力で引き合い、退け合う |
| `scenes/m5-cyclotron.uniphys.json` | 磁場の中で円を描く電子 |
| `scenes/m5-antenna.uniphys.json` | アンテナから出て、2つのすき間を抜ける電波 |
| `scenes/m5-beam.uniphys.json` | アンテナを並べて、電波の向きを変える |

## ビルドとテスト

```bash
dotnet build UniPhys.slnx -c Release
dotnet test UniPhys.slnx -c Release -m:1   # -m:1 が無いと、重いテストと同時に走り、画面のテストが時間切れになる
```

画面のテスト（`UniPhys.Frontend.E2E`）には Chromium が必要です。初回だけ `pwsh tests/UniPhys.Frontend.E2E/bin/Debug/net10.0/playwright.ps1 install chromium` を実行します。
