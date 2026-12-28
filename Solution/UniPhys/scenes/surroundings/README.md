# 周りの光の画像

全方位の明るさの画像（Radiance .hdr、正距円筒図法 512×256）。このフォルダに .hdr を置くと、「周りの光」の「画像」で選べる。

| ファイル | 中身 | 出典と許諾 |
| --- | --- | --- |
| `room-lobby.hdr` | 窓と照明のある室内 | [Poly Haven](https://polyhaven.com/hdris) の写真を縮小した [@pmndrs/assets](https://www.npmjs.com/package/@pmndrs/assets) 1.7.0 の `hdri/lobby.exr`。CC0 1.0 |
| `outdoor-venice.hdr` | 屋外（水辺の夕方） | 同じく `hdri/venice.exr`。CC0 1.0 |

元の EXR を RGBE に変えた。非可逆圧縮で照明の中心などに出た負の値の画素は、隣の画素の値で埋めた。それ以外の明るさは変えていない。明るさの単位は写真ごとに異なるので、「周りの明るさ [lx]」で上を向いた面の照度を指定して使う。
