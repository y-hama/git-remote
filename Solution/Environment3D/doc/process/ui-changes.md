# UI 変更ログ

画面に関わる変更 (data-testid・パネル・フィールド・ja.json のキー・E2E) をタスクごとに記す。

## S08-T01
- 画面の変更なし。

## S08-T02
- コンポーネント追加 (サーバのスキーマから自動でインスペクタに出る): HeatBath (temperature, friction, region)、Container (walls, wallTemperature)。
- ja.json: enum.HeatBath.region.all / inside、enum.Container.walls.specular / thermal。
- data-testid・パネル・E2E の追加なし。プロトコル・Env3DServer.cs の変更なし。
