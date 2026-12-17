# Environment3D

相対論や場の理論を取り入れた 3 次元物理シミュレーター。

- 要件・設計・進捗: `doc/` (入口は `doc/process/README.md`)
- 作業ボード: `doc/process/board.md`

## Windows
| ファイル | 内容 |
|---|---|
| `build.bat` | ビルド (.NET 10 SDK, Node.js が必要) |
| `run.bat` | 起動 |
| `test.bat` | テスト (`test.bat all` で長時間の検証も) |

## 開発環境 (Linux)
```
scripts/setup-dev.sh   # .NET 10 SDK とフロントの依存関係を導入
scripts/build.sh
scripts/test.sh
```
