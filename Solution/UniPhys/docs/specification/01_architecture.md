# 01 全体構成

## プロジェクトと依存関係

構成は Project.md §6.3 に従う。M0 で作るのは次の範囲で、物理の各プロジェクトは必要な段階で追加する。

| プロジェクト | 依存先 | 置くもの |
| --- | --- | --- |
| `UniPhys.Contracts` | なし | proto と生成コード |
| `UniPhys.Core` | なし | シーン、特性、スキーマ、検査、状態遷移 |
| `UniPhys.Compute` | ILGPU | デバイス、役割割当、計測 |
| `UniPhys.Physics.Common` | Core, Compute | FP32/FP64 共通の数値型、連続体の入力・単位・保存量、ソルバの共通の窓口 |
| `UniPhys.Physics.Continuum` | Physics.Common, Physics.Fields | GPR 連続体と剛体極限のソルバ、シーンの物体の組み立て（`SceneWorld`） |
| `UniPhys.Physics.Fields` | Physics.Common | 電磁場のソルバ（Maxwell 方程式、電磁誘導、荷電粒子） |
| `UniPhys.Physics.Validation` | Physics.Common, Physics.Fields | 検証用 MPM、理論値、合格基準の測り方 |
| `UniPhys.Rendering` | Core, Compute | カメラ、交差、各レイヤー |
| `UniPhys.Learning` | Rendering, Compute, Physics.Continuum | 学習（[22](22_learning.md)） |
| `UniPhys.Recording` | Core | フレームの時刻、FFmpeg への受け渡し、CSV |
| `UniPhys.Backend` | 上のすべて | ホスト、API、描画ループ、画像圧縮、デモの速さの計測 |
| `UniPhys.Frontend` | Contracts のみ | 画面 |
| `UniPhys.Bench` | Compute, Physics.Continuum, Physics.Validation | 実機のデバイスの計測、物理の合格基準の測定 |

- Core は ILGPU と通信に依存しない。シーンの規則を単体で高速にテストするため。
- Frontend が Contracts 以外を参照しないことを自動テストで確認し、責務原則（§6.1）を守る。
- テストは `tests/`、デモシーンは `scenes/`、起動処理と環境準備は `scripts/`、共通のビルド設定とパッケージ版は `config/` に置く。直下に置けるファイルは Project.md D-33 に従う。
- M0 のテストは `UniPhys.Core.Tests`、`UniPhys.Compute.Tests`、`UniPhys.Rendering.Tests`、`UniPhys.Api.Tests`、`UniPhys.Frontend.E2E` に分ける。物理は `UniPhys.Physics.Tests` に置く。

## 通信

```text
ブラウザ ─ Blazor の通信（操作・表示） ─┐
         ─ WebSocket（画像）           ─┤ Frontend ─ gRPC ─ Backend
```

- 両プロセスとも `127.0.0.1` だけで待ち受ける。外部からの利用は対象外（§2.4）。
- ブラウザは Backend に直接つながない。

## スレッド

- **シミュレーション**: 物理状態を変更できる唯一のスレッド。編集コマンドも待ち行列に入れてここで実行する。
- **描画**: 状態の写しを読むだけで、変更しない。写しは毎秒60回までに限って作る。
- 物理と描画は、同じデバイスを使う時も、アクセラレータ（命令の列）を分ける。別々のスレッドから同時に使うため。
- **圧縮・配信**: 送信が詰まったら古い画像を捨てる。物理と描画を待たせない。

## 起動

ビルドは `build.bat`（Linux は `scripts/build.sh`）、起動は `run.bat`（Linux は `scripts/run.sh`）と分ける（D-140）。起動の処理はビルドをしない。

Windows は `run.bat`（中身は `scripts/run.ps1`）、Linux は `scripts/run.sh` が次を行う。引数でシーンファイルを渡せる。`run.bat -Speed`（Linux は `scripts/run.sh --speed`）は、2 までを行った後、画面を開かずにデモの速さを測って終わる（D-125、`SpeedTest`）。表は、計算の設定と同じフォルダの `speed.md` にも残す。表の後に、物理（1ステップ）と描画（1枚）の時間の内訳（起動の回数、カーネルごとの時間、CPU の計算と読み戻し）を加える（`KernelProbe`）。Windows では、終わるとそのファイルを選んだ状態でフォルダを開く。`run.bat -Many`（Linux は `scripts/run.sh --many`）は、同じ世界をたくさん並べた時の速さを測る（D-220、`many.md`）。

1. 前提ソフトを確認し、不足は警告する。.NET が無い時だけ中止する。
2. ビルドの状態を調べる。Backend と Frontend は、ビルドに成功するたびに出力先の `built.stamp` の時刻を新しくする（Visual Studio や `dotnet build` でも同じ）。
   - `built.stamp` が無ければ、先にビルドするよう知らせて中止する。
   - `src/` か `config/` に `built.stamp` より新しいファイルがあれば、知らせて Enter を待ち、前回ビルドしたまま起動する。入力できない環境では、知らせるだけで進む。
3. 空きポートを選んで Backend を起動し、準備完了を待つ。
4. Backend の接続先を渡して Frontend を起動し、専用のアプリ画面で開く（D-39）。Edge、Chrome の順に探し、どちらも無ければ普段のブラウザで開く。`UNIPHYS_BROWSER` で別の Chrome 系ブラウザを指定できる。
5. どちらかが終了したら、もう一方も終了する。正常に終わればコンソールも閉じ、異常終了ならエラーを表示して残す。

専用のアプリ画面で開いた時は、起動処理が Frontend に `--exit-with-window=true` を渡す。

- ページは閉じる時に `POST /closing` を送る。Frontend は3秒待ち、画像の接続が1つも無ければ終了する。再読み込みでは、つなぎ直されるため終了しない。
- 通信が切れただけでは終了しない。PC のスリープなどで未保存の変更を失わないためである。
- 通知が届かないままブラウザが終わった時は、起動処理が代わりに `/closing` を送る。
- ブラウザのプロファイルは普段のものと分け、`%LOCALAPPDATA%\UniPhys\browser` に置く。画面の位置と大きさもここに残る。

Backend が切断した場合、画面は切断中と表示して再接続する。再接続後はシーン全体を取り直す。
