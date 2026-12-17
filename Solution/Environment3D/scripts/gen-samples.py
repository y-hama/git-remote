#!/usr/bin/env python3
"""S06 のサンプルシーンを作る (scenes/samples/*.e3scene)。値を変えたらこれを実行し直す。"""
import json, math, os

OUT = os.path.join(os.path.dirname(__file__), '..', 'scenes', 'samples')
ID = [100]


def ent(name, pos=(0, 0, 0), rot=(0, 0, 0, 1), **comps):
    ID[0] += 1
    return {"id": ID[0], "name": name, "parent": None, "visible": True,
            "transform": {"position": list(pos), "rotation": list(rot), "scale": [1, 1, 1]},
            "components": comps}


def scene(settings, camera, entities, exposure=9):
    base = {"units": {"kind": "SI", "lengthScale": 1, "timeScale": 1, "massScale": 1},
            "baseDt": 0.001, "gravity": [0, 0, 0], "seed": 1, "targetFps": 60,
            "noticeThreshold": 1e-6, "warningThreshold": 1e-3}
    base.update(settings)
    return {"formatVersion": 3, "settings": base, "camera": camera,
            "render": {"realtimeScale": 0.5, "exposureEv": exposure}, "entities": entities, "name": None}


def dark_sky(radiance=2):
    return ent("天球", Shape={"kind": "sphere", "radius": 1000, "interior": "surface", "atInfinity": True},
               Material={"baseColor": [0, 0, 0], "metallic": 1, "sides": "both"},
               Emission={"spectrum": "rgb", "color": [0.2, 0.25, 0.4], "radiance": radiance, "pattern": "uniform", "side": "back"})


def day_sky():
    return ent("天球", Shape={"kind": "sphere", "radius": 1000, "interior": "surface", "atInfinity": True},
               Material={"baseColor": [0, 0, 0], "metallic": 1, "sides": "both"},
               Emission={"spectrum": "rgb", "color": [0.45, 0.55, 0.7], "radiance": 100, "pattern": "uniform", "side": "back"})


def sun_light():
    return ent("太陽", (0, 6, 0), (0.166277, 0.0, -0.218238, 0.961626),
               Light={"kind": "directional", "color": [1, 0.97, 0.92], "irradiance": 1000, "angularRadiusDeg": 0.27})


def ground():
    return ent("地面", (0, -0.5, 0), Shape={"kind": "box", "halfExtents": [25, 0.5, 25]},
               Material={"baseColor": [0.45, 0.47, 0.45], "roughness": 0.5},
               PhysicalMaterial={"density": 2400, "restitution": 0.3, "staticFriction": 0.6, "dynamicFriction": 0.5, "fixed": True})


def ball(name, pos, radius, mass, vel, color, emission=None):
    c = {"Shape": {"kind": "sphere", "radius": radius},
         "Material": {"baseColor": list(color), "roughness": 0.6},
         "PhysicalMaterial": {"mass": mass},
         "Body": {"kind": "rigid", "velocity": list(vel)}}
    if emission:
        c["Emission"] = emission
    return ent(name, pos, **c)


def write(name, sc):
    path = os.path.join(OUT, name + '.e3scene')
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        json.dump(sc, f, ensure_ascii=False, indent=2)
        f.write('\n')
    print('書き出し:', path)


# ---- 太陽系: 天文単位 (長さ AU・質量 太陽質量・時間 年) で G = 4π²。1 年が 1 秒 (時間倍率 1) ----
def solar_system():
    ID[0] = 100
    G = 4 * math.pi ** 2
    planets = [  # 名前, 軌道長半径 [AU], 質量 [太陽質量], 表示の半径 [AU], 色
        ("水星", 0.387, 1.660e-7, 0.012, (0.6, 0.6, 0.6)),
        ("金星", 0.723, 2.448e-6, 0.018, (0.9, 0.8, 0.55)),
        ("地球", 1.000, 3.003e-6, 0.019, (0.3, 0.5, 0.9)),
        ("火星", 1.524, 3.227e-7, 0.015, (0.85, 0.4, 0.25)),
        ("木星", 5.203, 9.548e-4, 0.08, (0.85, 0.7, 0.5)),
        ("土星", 9.537, 2.859e-4, 0.07, (0.9, 0.82, 0.6)),
        ("天王星", 19.19, 4.366e-5, 0.05, (0.6, 0.85, 0.9)),
        ("海王星", 30.07, 5.151e-5, 0.05, (0.35, 0.5, 0.95)),
    ]
    ents = [dark_sky(1)]
    p_sun = [0.0, 0.0, 0.0]
    bodies = []
    for k, (name, a, m, r, col) in enumerate(planets):
        ph = 2.399963 * k   # 黄金角でずらした位相 (重ならないように)
        x = (a * math.cos(ph), 0, a * math.sin(ph))
        v0 = math.sqrt(G * (1 + m) / a)
        v = (-v0 * math.sin(ph), 0, v0 * math.cos(ph))   # 上 (+y) から見て反時計回り
        bodies.append(ball(name, x, r, m, v, col))
        for i in range(3):
            p_sun[i] -= m * v[i]
    sun = ball("太陽", (0, 0, 0), 0.1, 1.0, p_sun, (1, 0.9, 0.6),
               emission={"spectrum": "rgb", "color": [1, 0.9, 0.6], "radiance": 20000, "pattern": "uniform", "side": "front"})
    light = ent("太陽の光", (0, 0, 0), Light={"kind": "point", "color": [1, 0.95, 0.85], "power": 2e4, "radius": 0.1})
    ents += [sun, light] + bodies
    settings = {"baseDt": 1e-3, "mutualGravity": True, "integrationRoute": "conservative",
                "constants": {"g": G}, "uniformGravityRadius": 1}
    write("太陽系", scene(settings, {"position": [0, 25, 30], "target": [0, 0, 0], "fovYDeg": 50}, ents, exposure=4))


# ---- 3 体問題の 8 の字解 (Chenciner & Montgomery 2000)。G = 1、質量 1、周期 6.3259 ----
def figure_eight():
    ID[0] = 100
    x1 = (0.97000436, -0.24308753)
    v3 = (-0.93240737, -0.86473146)
    pos = [x1, (-x1[0], -x1[1]), (0.0, 0.0)]
    vel = [(-v3[0] / 2, -v3[1] / 2), (-v3[0] / 2, -v3[1] / 2), v3]
    cols = [(0.9, 0.3, 0.25), (0.3, 0.8, 0.35), (0.3, 0.5, 0.95)]
    em = lambda c: {"spectrum": "rgb", "color": list(c), "radiance": 300, "pattern": "uniform", "side": "front"}
    ents = [dark_sky(1)]
    for k in range(3):
        ents.append(ball(f"星 {k + 1}", (pos[k][0], pos[k][1], 0), 0.05, 1.0, (vel[k][0], vel[k][1], 0), cols[k], em(cols[k])))
    settings = {"baseDt": 1e-3, "mutualGravity": True, "integrationRoute": "conservative", "constants": {"g": 1}}
    write("8 の字解 (3 体問題)", scene(settings, {"position": [0, 0, 3.2], "target": [0, 0, 0], "fovYDeg": 50}, ents, exposure=5))


# ---- 銀河の衝突: 円盤銀河 2 つ (各 5 万体)。G = 1、各銀河の質量 1・半径 1 ----
def galaxies():
    ID[0] = 100
    ents = [dark_sky(0.5)]
    def galaxy(name, pos, rot, vel, seed, color):
        return ent(name, pos, rot,
                   ParticleCloud={"count": 50000, "distribution": "disk", "scale": 1, "totalMass": 1, "velocities": "equilibrium",
                                  "velocity": list(vel), "softening": 0.03, "displayRadius": 0.006, "seed": seed},
                   Material={"baseColor": list(color)},
                   Emission={"spectrum": "rgb", "color": list(color), "radiance": 200, "pattern": "uniform", "side": "front"})
    s = math.sin(math.radians(30) / 2); c = math.cos(math.radians(30) / 2)
    ents.append(galaxy("銀河 A", (-2.5, 0, -0.6), (0, 0, 0, 1), (0.35, 0, 0.05), 1, (0.95, 0.85, 0.6)))
    ents.append(galaxy("銀河 B", (2.5, 0, 0.6), (s, 0, 0, c), (-0.35, 0, -0.05), 2, (0.6, 0.75, 1.0)))
    settings = {"baseDt": 2e-3, "mutualGravity": True, "integrationRoute": "conservative", "constants": {"g": 1}}
    write("銀河の衝突", scene(settings, {"position": [0, 6, 7], "target": [0, 0, 0], "fovYDeg": 50}, ents, exposure=5))


# ---- コマ: 床の上で傾けて回す円盤のコマ。重力で歳差運動する ----
def top():
    ID[0] = 100
    tilt = math.radians(15)
    q = (math.sin(tilt / 2), 0, 0, math.cos(tilt / 2))   # x 軸まわりに傾ける
    axis = (0, math.cos(tilt), math.sin(tilt))   # 傾けた後の円盤の軸 (+y を x まわりに tilt 回したもの)
    spin = 80.0
    # 縁 (半径 0.3) で床に立つ高さ: 0.3 sin(tilt) + 0.04 cos(tilt) ≈ 0.116。少し上から置く
    top = ent("コマ (円盤)", (0, 0.13, 0), q,
              Shape={"kind": "cylinder", "radius": 0.3, "halfHeight": 0.04},
              Material={"baseColor": [0.85, 0.3, 0.25], "roughness": 0.4},
              PhysicalMaterial={"density": 1000, "restitution": 0.1, "staticFriction": 0.3, "dynamicFriction": 0.2},
              Body={"kind": "rigid", "angularVelocity": [spin * a for a in axis]})
    ents = [day_sky(), sun_light(), ground(), top]
    settings = {"baseDt": 1e-3, "gravity": [0, -9.80665, 0]}
    write("コマ", scene(settings, {"position": [0, 1.2, 2.2], "target": [0, 0.3, 0], "fovYDeg": 50}, ents))


# ---- テニスラケットの定理: 無重力で、中間の主軸のまわりに回した箱が裏返りを繰り返す ----
def tennis_racket():
    ID[0] = 100
    box = ent("箱 (中間の軸まわりに回す)", (0, 1, 0),
              Shape={"kind": "box", "halfExtents": [0.4, 0.2, 0.05]},
              Material={"baseColor": [0.9, 0.75, 0.3], "roughness": 0.5},
              PhysicalMaterial={"density": 1000},
              Body={"kind": "rigid", "angularVelocity": [0.01, 6, 0.0]})
    ents = [day_sky(), sun_light(), box]
    settings = {"baseDt": 1e-3, "gravity": [0, 0, 0], "integrationRoute": "conservative"}
    write("テニスラケットの定理", scene(settings, {"position": [0, 1.4, 2.5], "target": [0, 1, 0], "fovYDeg": 50}, ents))


# ---- 積み木 1,000 個: 剛体の接触の性能の確認 (V06-11) ----
def blocks():
    ID[0] = 100
    ents = [day_sky(), sun_light(), ground()]
    k = 0
    for iy in range(10):
        for ix in range(10):
            for iz in range(10):
                k += 1
                hue = ((ix * 7 + iz * 3 + iy * 5) % 10) / 10
                col = (0.5 + 0.4 * math.cos(6.283 * hue), 0.5 + 0.4 * math.cos(6.283 * (hue + 0.33)), 0.5 + 0.4 * math.cos(6.283 * (hue + 0.67)))
                ents.append(ent(f"積み木 {k}", (-2.25 + 0.5 * ix, 0.5 + 0.45 * iy, -2.25 + 0.5 * iz),
                                Shape={"kind": "box", "halfExtents": [0.18, 0.18, 0.18]},
                                Material={"baseColor": [round(c, 3) for c in col], "roughness": 0.6},
                                PhysicalMaterial={"density": 600, "restitution": 0.2, "staticFriction": 0.6, "dynamicFriction": 0.5},
                                Body={"kind": "rigid"}))
    settings = {"baseDt": 1 / 240, "gravity": [0, -9.80665, 0]}
    write("積み木 1000 個", scene(settings, {"position": [0, 5, 10], "target": [0, 1.5, 0], "fovYDeg": 50}, ents))


if __name__ == '__main__':
    solar_system(); figure_eight(); galaxies(); top(); tennis_racket(); blocks()
