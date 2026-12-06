#!/usr/bin/env python3
"""簡報色調（紫色系）的移動機械臂模型渲染：依實際 URDF 視覺網格正交投影（沿用 tools/render_urdf_diagram_asset.py 的方法），
另輸出各座標系原點與軸向的投影座標，供 產生模型圖.py 標註。"""
from pathlib import Path
import sys, json
import numpy as np
import xml.etree.ElementTree as ET

ROOT = Path("/home/howardchen/masterthesis")
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "src/ammr_wholebody_mpc"))
from render_urdf_diagram_asset import primitive          # noqa: E402
from ammr_wholebody_mpc.wholebody_kinematics import WholeBodyKinematics, rpy_to_rot  # noqa: E402
from PIL import Image, ImageDraw                          # noqa: E402

HERE = Path(__file__).resolve().parent
URDF = ROOT / "evaluation/models/omni_bot_manip.urdf"
Q = np.array([0, .3641, .5263, 0, -1.4086, 0])   # 與論文模型圖相同的手臂姿態（底盤位於世界原點）
EYE = np.array([1.7, -2.6, 1.55])

# 簡報色調：底盤紫、手臂淺灰紫、輪與感測器深紫灰
C_BASE = [.66, .48, .72]
C_ARM = [.88, .86, .92]
C_DARK = [.27, .22, .31]
C_TOOL = [.40, .35, .45]
C_BIN = [.55, .38, .62]          # 車尾收納盒：同紫色系、比底盤稍深
BIN_SPEC = ROOT / "src/my_omnibot_description/config/rear_bin_v1.yaml"


def color_of(name):
    if name == "base_link":
        return C_BASE
    if name.startswith(("roller", "rim")) or name in ("lidar_link", "base_camera_link"):
        return C_DARK
    if name == "link_eef" or "gripper" in name or "finger" in name:
        return C_TOOL
    return C_ARM


def main():
    tree = ET.parse(URDF).getroot()
    K = WholeBodyKinematics.from_urdf_file(str(URDF), dof_names=[f"joint{i}" for i in range(1, 7)])
    tris, cols, layer = [], [], []    # layer 0＝底盤本體（含輪、LiDAR、機身相機）；1＝頂板上方物件（手臂、收納盒底板）；2＝收納盒側壁，畫在底盤之後避免與大面積頂板排序錯誤
    for link in tree.findall("link"):
        name = link.get("name")
        if name.startswith("$"):
            continue
        T = K.fk(Q, name)
        for visual in link.findall("visual"):
            g = visual.find("geometry")
            m = g.find("mesh")
            o = visual.find("origin")
            xyz = np.fromstring(o.get("xyz", "0 0 0") if o is not None else "0 0 0", sep=" ")
            rpy = np.fromstring(o.get("rpy", "0 0 0") if o is not None else "0 0 0", sep=" ")
            if m is not None and m.get("filename", "").endswith(".dae"):
                # 機身相機 D435 的 .dae 網格無法以 STL 讀入：以外型尺寸方塊代替（寬 90、深 25、高 25 mm）
                g = ET.fromstring('<geometry><box size="0.025 0.090 0.025"/></geometry>')
                rpy = np.zeros(3)
            p = primitive(g)
            if not len(p):
                continue
            p = p @ rpy_to_rot(*rpy).T + xyz
            p = p @ T[:3, :3].T + T[:3, 3]
            tris.append(p)
            cols.append(np.tile(color_of(name), (len(p), 1)))
            on_top = name.startswith("link") or "gripper" in name or "finger" in name or name.startswith("camera")
            layer.append(np.full(len(p), int(on_top)))
    # 車尾收納盒（rear_bin_v1.yaml；base_footprint 座標，開口朝上：底板＋四面側壁）
    import yaml
    spec = yaml.safe_load(BIN_SPEC.read_text())
    (bx, by, bz), (hx, hy, hz) = spec["outer"]["center"], spec["outer"]["half"]
    wall, bottom = spec["wall"], spec["bottom"]
    Tb = K.fk(Q, "base_footprint")
    for k, (pos, size) in enumerate([((0, 0, -hz + bottom / 2), (2 * hx, 2 * hy, bottom)),
                      ((-hx + wall / 2, 0, 0), (wall, 2 * hy, 2 * hz)), ((hx - wall / 2, 0, 0), (wall, 2 * hy, 2 * hz)),
                      ((0, -hy + wall / 2, 0), (2 * hx - 2 * wall, wall, 2 * hz)),
                      ((0, hy - wall / 2, 0), (2 * hx - 2 * wall, wall, 2 * hz))]):
        g = ET.fromstring(f'<geometry><box size="{size[0]} {size[1]} {size[2]}"/></geometry>')
        p = primitive(g) + np.array([bx + pos[0], by + pos[1], bz + pos[2]])
        p = p @ Tb[:3, :3].T + Tb[:3, 3]
        tris.append(p)
        cols.append(np.tile(C_BIN, (len(p), 1)))
        layer.append(np.full(len(p), 1 if k == 0 else 2))   # 底板先畫、側壁後畫（避免底板大三角形蓋到外側壁）
    tri = np.concatenate(tris); col = np.concatenate(cols); lay = np.concatenate(layer)
    view = EYE / np.linalg.norm(EYE)
    right = np.cross([0, 0, 1], view); right /= np.linalg.norm(right)
    up = np.cross(view, right)
    basis = np.array([right, -up, view])
    pr = tri @ basis.T
    lo = pr[:, :, :2].reshape(-1, 2).min(0); hi = pr[:, :, :2].reshape(-1, 2).max(0)
    S = 2200
    scale = min(1900 / (hi - lo)[0], 2000 / (hi - lo)[1])
    offset = np.array([S / 2, S / 2]) - (lo + hi) / 2 * scale
    px = pr[:, :, :2] * scale + offset
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1)[:, None], 1e-12)
    light = np.array([-1, -2, 4.]); light /= np.linalg.norm(light)
    shade = .50 + .40 * np.abs(n @ light) + .12 * np.abs(n @ view)
    c = np.clip(col * shade[:, None] * 255, 0, 255).astype(np.uint8)
    img = Image.new("RGBA", (S, S), (255, 255, 255, 0)); d = ImageDraw.Draw(img)
    for i in np.lexsort((pr[:, :, 2].mean(1), lay)):
        d.polygon([tuple(v) for v in px[i]], fill=tuple(c[i]) + (255,))
    img.save(HERE / "模型渲染_紫色.png")

    def proj(p):
        return ((np.asarray(p) @ basis.T)[:2] * scale + offset).tolist()

    frames = {}
    for key, link in [("B", "base_footprint"), ("L", "lidar_link"), ("Cb", "base_camera_color_optical_frame"),
                      ("A", "link_base"), ("q1", "link1"), ("q2", "link2"), ("q3", "link3"), ("q4", "link4"),
                      ("q5", "link5"), ("q6", "link6"), ("E", "link_tcp"), ("C", "camera_color_optical_frame")]:
        T = K.fk(Q, link)
        o = T[:3, 3]
        frames[key] = {"link": link, "origin_m": o.tolist(), "o": proj(o),
                       "x": proj(o + .09 * T[:3, 0]), "y": proj(o + .09 * T[:3, 1]), "z": proj(o + .09 * T[:3, 2])}
    bin_c = Tb[:3, :3] @ np.array([bx, by, bz]) + Tb[:3, 3]
    frames["bin"] = {"link": "rear_bin（rear_bin_v1.yaml）", "origin_m": bin_c.tolist(), "o": proj(bin_c),
                     "top_rear": proj(bin_c + Tb[:3, :3] @ np.array([-hx, 0, hz]))}
    (HERE / "模型渲染_紫色.json").write_text(json.dumps(
        {"source": str(URDF), "rear_bin": str(BIN_SPEC), "q": Q.tolist(), "eye": EYE.tolist(), "size_px": S, "frames": frames},
        ensure_ascii=False, indent=1))
    print(HERE / "模型渲染_紫色.png", len(tri))


if __name__ == "__main__":
    main()
