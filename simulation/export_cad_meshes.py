"""
export_cad_meshes.py — 将 SolidWorks 装配体 (STEP / 7z) 拆分并导出为 MuJoCo STL 网格。
用法:
    python export_cad_meshes.py
    python export_cad_meshes.py --input ../cad/两栖机器人装配体.7z

坐标系变换：
  CAD 坐标系: X = 椭球长轴 ([-0.318, +0.318] m), Y/Z = 椭球短轴 (±0.208 m)
  MuJoCo 坐标系: X = 前进方向, Y = 椭球长轴 (hinge/slide 轴), Z = 竖直向上
  变换: 绕 Z 轴逆时针旋转 +90° (x_mj = -y_cad, y_mj = +x_cad, z_mj = +z_cad)
  配重块 (counterweight): 沿 y_mj 平移归零，使 cw_slide=0 位于导轨中点。
"""
import argparse
import os
import re
import shutil
import subprocess
import tempfile
import numpy as np
import cascadio
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_INPUT = os.path.normpath(os.path.join(HERE, "..", "cad", "两栖机器人装配体.7z"))
DEFAULT_OUT = os.path.join(HERE, "assets")

R_CAD_TO_MJ = np.array([
    [0.0, -1.0, 0.0, 0.0],
    [1.0,  0.0, 0.0, 0.0],
    [0.0,  0.0, 1.0, 0.0],
    [0.0,  0.0, 0.0, 1.0],
])

REMOTE_PARTS = {
    "9V电池", "potentiometer_기본", "OLED 2.42 12864 v7_Défaut", "遥控外壳",
    "joystickhead_기본", "board", "body_기본", "tactileswitch-short",
}

SHELL_MAIN_PARTS = {
    "椭圆外壳", "压环",
    "圆柱齿轮 2M 180T 20PA 25FW ---S180S400OD 1.0AF_GB - Internal spur gear 2M 180T 20PA 25FW ---S180S400OD 1.0AF",
    "挡片（动力侧）", "挡片（对称侧）",
}
SHELL_TRANSPARENT_PARTS = {"透明半球"}
SHELL_PERFORATED_PARTS = {"镂空半球"}
SHELL_PADDLE_PARTS = {"波轮"}

CW_PARTS = {
    "滑块_MGN15C-O",
    "滑块齿轮2M 32T 20PA 25FW ---S32A75H50L6.0N_GB - Spur gear 2M 32T 20PA 25FW ---S32A75H50L6.0N",
    "电机固定架", "金属法兰", "35_STEPPER_MOTOR.STEP", "ZDT_X35_V1.2.STEP",
    "SHIM_3x7x3.STEP", "Extruded-0.step.STEP", "Extruded.step.STEP",
    "WIRE_2.54.STEP", "User_Library-XH2_54-4P-AW.step.STEP",
    "M3x6mm_Phillips.STEP", "Open CASCADE STEP translator 6.8 2.1.1.step.STEP",
    "ts-1145a-b-a_White.step.STEP", "XH2.54-8P_H-1.step.STEP",
}


def classify(base_name, x_center):
    if base_name in REMOTE_PARTS or x_center < -0.40:
        return "remote"
    if base_name in SHELL_MAIN_PARTS:
        return "shell_main"
    if base_name in SHELL_TRANSPARENT_PARTS:
        return "shell_transparent"
    if base_name in SHELL_PERFORATED_PARTS:
        return "shell_perforated"
    if base_name in SHELL_PADDLE_PARTS:
        return "shell_paddles"
    if base_name in CW_PARTS:
        return "counterweight"
    return "internal_frame"


def export_meshes(input_path, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        if input_path.lower().endswith(".7z"):
            subprocess.check_call(["tar", "-xf", input_path, "-C", tmp])
            step_files = [
                os.path.join(tmp, f) for f in os.listdir(tmp)
                if f.lower().endswith((".step", ".stp"))
            ]
            if not step_files:
                raise FileNotFoundError(f"No STEP file found inside {input_path}")
            raw_step = step_files[0]
        else:
            raw_step = input_path

        # OpenCASCADE on Windows requires ASCII path
        ascii_step = os.path.join(tmp, "robot_assembly.step")
        shutil.copy2(raw_step, ascii_step)
        glb_path = os.path.join(tmp, "assembly.glb")

        print(f"Converting {os.path.basename(raw_step)} -> GLB via cascadio...")
        cascadio.step_to_glb(ascii_step, glb_path, 0.5, 0.5, False, False, True)
        scene = trimesh.load(glb_path)

    buckets = {
        "shell_main": [],
        "shell_transparent": [],
        "shell_perforated": [],
        "shell_paddles": [],
        "counterweight": [],
        "internal_frame": [],
    }

    for node in scene.graph.nodes_geometry:
        T, gname = scene.graph.get(node)
        g = scene.geometry[gname]
        if g.bounds is None or len(g.faces) == 0:
            continue
        base = re.sub(r"_\d+$", "", gname)
        corners = trimesh.bounds.corners(g.bounds)
        wc = trimesh.transform_points(corners, T)
        cat = classify(base, float(wc[:, 0].mean()))
        if cat == "remote":
            continue
        m = g.copy()
        m.apply_transform(R_CAD_TO_MJ @ T)
        buckets[cat].append(m)

    merged = {}
    for name, meshes in buckets.items():
        if not meshes:
            continue
        comb = trimesh.util.concatenate(meshes)
        if name == "counterweight":
            y_mid = float((comb.bounds[0][1] + comb.bounds[1][1]) / 2.0)
            comb.apply_translation([0.0, -y_mid, 0.0])
        merged[name] = comb
        out_stl = os.path.join(out_dir, f"{name}.stl")
        comb.export(out_stl)
        print(f"Exported {name:18s}: faces={len(comb.faces):6d}  size={os.path.getsize(out_stl)/1024:7.1f} KB")

    shell_all = trimesh.util.concatenate([
        merged["shell_main"], merged["shell_transparent"],
        merged["shell_perforated"], merged["shell_paddles"],
    ])
    shell_hull = shell_all.convex_hull
    hull_path = os.path.join(out_dir, "shell_collision_hull.stl")
    shell_hull.export(hull_path)
    print(f"Exported shell_collision_hull: faces={len(shell_hull.faces):5d}  size={os.path.getsize(hull_path)/1024:6.1f} KB")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Export WetlandSentinel CAD STEP/7z to MuJoCo STL meshes.")
    parser.add_argument("--input", default=DEFAULT_INPUT, help="Path to STEP or 7z CAD archive")
    parser.add_argument("--out", default=DEFAULT_OUT, help="Output directory for STL meshes")
    args = parser.parse_args()
    export_meshes(args.input, args.out)
