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


# ---- S07 電磁気のサンプル ----
def em_scene(name, ents, dt, camera, gravity=(0, 0, 0)):
    write(name, scene({"baseDt": dt, "gravity": list(gravity)}, camera, [dark_sky(1)] + ents))


def particles(name, pos, color, **p):
    return ent(name, pos, ParticleSet=p, Material={"baseColor": list(color), "roughness": 0.5},
               Emission={"spectrum": "rgb", "color": list(color), "radiance": 30, "pattern": "uniform", "side": "front"})


# サイクロトロン: 一様磁場 1 T と、y = 0 の隙間 (幅 数 cm) だけにある、陽子の回転と同じ周期の交流電場。陽子は半周ごとに加速され渦巻きで広がる
def cyclotron():
    ID[0] = 100
    B, q, m = 1.0, 1.602176634e-19, 1.67262192369e-27
    w = q * B / m
    field = ent("磁場と加速電場", ElectromagneticField={"kind": "expression", "ex": "0", "ey": f"2e6*cos({w:.6e}*t)*exp(-(y/0.03)^2)", "ez": "0",
                                                         "bx": "0", "by": "0", "bz": "1"})
    p = particles("陽子", (0, 0, 0), (1, 0.45, 0.3), species="proton", count=1, distribution="point", velocity=[0, 1e5, 0], displayRadius=0.004, interacting=False)
    em_scene("サイクロトロン", [field, p], 2 * math.pi / w / 50, {"position": [0, 0, 0.6], "target": [0, 0, 0], "fovYDeg": 50})


# 磁気ミラー: 両端の磁場が強いコイルの組。ピッチ角の大きい陽子は跳ね返されて往復し、小さいものは抜け出る
def mirror():
    ID[0] = 100
    field = ent("磁気ミラー", ElectromagneticField={"kind": "mirror", "radius": 0.3, "length": 1, "current": 87600})
    p = particles("陽子 (熱運動)", (0, 0, 0), (1, 0.6, 0.3), species="proton", count=300, distribution="gaussian", scale=0.03,
                  velocities="thermal", temperature=2e6, displayRadius=0.006, interacting=False)
    em_scene("磁気ミラー", [field, p], 2e-8, {"position": [1.6, 0.6, 0], "target": [0, 0, 0], "fovYDeg": 50})


# ラザフォード散乱: 金の原子核 (79e) に 5 MeV の α 粒子の束を当てる。距離の単位は fm 程度なので、場面の長さを 1e-13 m にする
def rutherford():
    ID[0] = 100
    m_a = 6.644657e-27
    v = math.sqrt(2 * 5e6 * 1.602176634e-19 / m_a)
    nucleus = ent("金の原子核", ElectromagneticField={"kind": "pointCharge", "charge": 79 * 1.602176634e-19})
    beam = particles("α 粒子の束", (-2e-12, 0, 0), (0.4, 0.8, 1), species="custom", mass=m_a, chargeNumber=2, count=2000,
                     distribution="box", scale=2e-13, velocity=[v, 0, 0], displayRadius=3e-15, interacting=False)
    em_scene("ラザフォード散乱", [nucleus, beam], 1e-22, {"position": [0, 0, 6e-12], "target": [0, 0, 0], "fovYDeg": 50})


# プラズマ振動: 動かないとみなせる陽子の球 (重い背景) の中で、電子の球を少しずらして放す。電子はプラズマ周波数で往復する
def plasma():
    ID[0] = 100
    ions = particles("陽子", (0, 0, 0), (1, 0.4, 0.3), species="custom", mass=1e3, chargeNumber=1, count=4000, distribution="sphere",
                     scale=1e-3, displayRadius=1.5e-5, softening=6e-5)
    elec = particles("電子", (1e-4, 0, 0), (0.3, 0.6, 1), species="electron", count=4000, distribution="sphere", scale=1e-3,
                     displayRadius=1.5e-5, softening=6e-5, seed=2)
    em_scene("プラズマ振動", [ions, elec], 1e-9, {"position": [0, 0, 4e-3], "target": [0, 0, 0], "fovYDeg": 50})


# ---- S08 統計力学 ----
# 箱の中の気体: アルゴン 10 万個を 600 K で放し、300 K の熱浴で冷やす。鏡面の壁の箱 (一辺 10 cm)。速さの分布はグラフのパネルに出る
def gas_box():
    ID[0] = 100
    gas = ent("アルゴン", (0, 0, 0), ParticleSet={"species": "custom", "mass": 6.6335209e-26, "chargeNumber": 0, "count": 100000, "distribution": "box",
                                                 "scale": 0.05, "velocities": "thermal", "temperature": 600, "displayRadius": 0.0006, "interacting": False},
              Material={"baseColor": [0.5, 0.7, 1], "roughness": 0.5},
              Emission={"spectrum": "rgb", "color": [0.5, 0.7, 1], "radiance": 30, "pattern": "uniform", "side": "front"})
    bath = ent("熱浴 (300 K)", HeatBath={"temperature": 300, "friction": 2000, "region": "all"})
    box = ent("容器", Shape={"kind": "box", "halfExtents": [0.05, 0.05, 0.05]}, Container={"walls": "specular", "wallTemperature": 300})
    write("箱の中の気体", scene({"baseDt": 1e-6}, {"position": [0.12, 0.09, 0.16], "target": [0, 0, 0], "fovYDeg": 50}, [dark_sky(1), gas, bath, box], exposure=5))


# 熱伝導の棒: 宙に浮かせたアルミニウムの棒 (長さ 20 cm) の左端だけを 600 K の熱浴に浸す。熱が右へ伝わる (表示の色分けを「温度」にすると見える)
# 熱の性質はアルミニウムのまま、ヤング率だけ下げて刻みを大きくする (硬いと弾性波の安定条件で刻みが数 μs になり、熱が伝わるのを待てない)
def rod_conduction():
    ID[0] = 100
    rod = ent("アルミニウムの棒", (0, 0, 0), Shape={"kind": "box", "halfExtents": [0.1, 0.01, 0.01]},
              Material={"baseColor": [0.91, 0.92, 0.92], "metallic": 1, "roughness": 0.35},
              PhysicalMaterial={"density": 2700, "youngModulus": 5e4, "poissonRatio": 0.33, "specificHeat": 897, "thermalConductivity": 237,
                                "contactConductance": 5000, "emissivity": 0.09, "initialTemperature": 300},
              Body={"kind": "deformable", "resolution": 20, "damping": 20})
    bath = ent("熱浴 (600 K、左端)", (-0.1, 0, 0), Shape={"kind": "box", "halfExtents": [0.02, 0.03, 0.03]},
               HeatBath={"temperature": 600, "friction": 0, "region": "inside", "heatTransfer": 20000})
    write("熱伝導の棒", scene({"baseDt": 0.002}, {"position": [0, 0.08, 0.3], "target": [0, 0, 0], "fovYDeg": 50},
                              [day_sky(), sun_light(), rod, bath]))


# 赤熱する鉄球の冷却: 1300 K の鉄球 (半径 5 cm) を地面に置く。放射で冷え、赤く光る色が暗くなる (500 K 未満で消える)
def iron_ball():
    ID[0] = 100
    floor = ground()
    floor["components"]["PhysicalMaterial"].update({"contactConductance": 0})   # 地面とは熱をやり取りしない (放射だけで冷える)
    ball_ = ent("鉄球 (1300 K)", (0, 0.05, 0), Shape={"kind": "sphere", "radius": 0.05},
                Material={"baseColor": [0.3, 0.3, 0.3], "roughness": 0.6},
                PhysicalMaterial={"density": 7870, "youngModulus": 2e11, "poissonRatio": 0.29, "specificHeat": 449, "thermalConductivity": 80,
                                  "contactConductance": 3000, "emissivity": 0.8, "initialTemperature": 1300},
                Body={"kind": "rigid"})
    env = ent("環境 (300 K)", RadiativeEnvironment={"temperature": 300})
    write("赤熱する鉄球の冷却", scene({"baseDt": 0.01, "gravity": [0, -9.80665, 0]}, {"position": [0, 0.25, 0.5], "target": [0, 0.05, 0], "fovYDeg": 40},
                                    [dark_sky(0.5), floor, ball_, env], exposure=3))


if __name__ == '__main__':
    solar_system(); figure_eight(); galaxies(); top(); tennis_racket(); blocks()
    cyclotron(); mirror(); rutherford(); plasma()
    gas_box(); rod_conduction(); iron_ball()
