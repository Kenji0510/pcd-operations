import json
import numpy as np
import open3d as o3d

# JSONファイルのパス
json_path = "adjusted_matrix_config.json"

# JSONをロード
with open(json_path, "r") as f:
    matrix_config = json.load(f)

# 各LiDARの回転行列（3x3部分のみ）を格納
lidar_rotations = {}
for key, mat in matrix_config.items():
    mat_np = np.array(mat)
    lidar_rotations[key] = mat_np[:4, :4]  # 3x3の回転行列部分のみ

# 例: 各LiDARの回転行列を表示
for lidar_id, rot in lidar_rotations.items():
    np.set_printoptions(precision=16, suppress=False)
    print(f"{lidar_id} rotation matrix:\n{rot}\n")

# pcd_9601_path = "/home/kenji/workspace/cpp/align_pcd/data/alignment_data/by_mimotos_matrix/20250627/livox-pcd-room/livox_lidar_3JEDKBS001G9601/voxelization/livox_lidar_3JEDKBS001G9601_2.pcd"
# pcd_U011_path = "/home/kenji/workspace/cpp/align_pcd/data/alignment_data/by_mimotos_matrix/20250627/livox-pcd-room/livox_lidar_3JEDKC50014U011/voxelization/livox_lidar_3JEDKC50014U011_2.pcd"
# pcd_X621_path = "/home/kenji/workspace/cpp/align_pcd/data/alignment_data/by_mimotos_matrix/20250627/livox-pcd-room/livox_lidar_3JEDL3N0015X621/voxelization/livox_lidar_3JEDL3N0015X621_2.pcd"
# pcd_4201_path = "/home/kenji/workspace/cpp/align_pcd/data/alignment_data/by_mimotos_matrix/20250627/livox-pcd-room/livox_lidar_3JEDL76001L4201/voxelization/livox_lidar_3JEDL76001L4201_2.pcd"
pcd_1691_path = "/home/kenji/workspace/python3/research/pcd_operations/data/H927-hallway/cut-livox_lidar_3JEDL9M001C1691_10.pcd"
pcd_185_path = "/home/kenji/workspace/python3/research/pcd_operations/data/H927-hallway/cut-livox_lidar_192_168_10_185_12.pcd"
# pcd_back_path = "/home/kenji/workspace/python3/research/pcd_operations/data/H927-hallway/cut-export-vulkano-voxelization-005.pcd"

# pcd_9601 = o3d.io.read_point_cloud(pcd_9601_path)
# pcd_U011 = o3d.io.read_point_cloud(pcd_U011_path)
# pcd_X621 = o3d.io.read_point_cloud(pcd_X621_path)
# pcd_4201 = o3d.io.read_point_cloud(pcd_4201_path)
pcd_1691 = o3d.io.read_point_cloud(pcd_1691_path)
pcd_185 = o3d.io.read_point_cloud(pcd_185_path)
# pcd_back = o3d.io.read_point_cloud(pcd_back_path)

pcd_1691_copy = o3d.geometry.PointCloud(pcd_1691)  # 深いコピー

def rot_z(deg: float) -> np.ndarray:
    """Z 軸回りの回転行列を返す（同次 4×4）"""
    rad = np.deg2rad(deg)
    c, s = np.cos(rad), np.sin(rad)
    return np.array([
        [ c, -s, 0.0, 0.0],
        [ s,  c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])

def rot_x(deg: float) -> np.ndarray:
    """X軸回りの回転行列を返す（同次 4×4）"""
    rad = np.deg2rad(deg)
    c, s = np.cos(rad), np.sin(rad)
    return np.array([
        [1.0, 0.0, 0.0, 0.0],
        [0.0,  c, -s, 0.0],
        [0.0,  s,  c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])

def rot_y(deg: float) -> np.ndarray:
    """Y軸回りの回転行列を返す（同次 4×4）"""
    rad = np.deg2rad(deg)
    c, s = np.cos(rad), np.sin(rad)
    return np.array([
        [ c, 0.0,  s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [-s, 0.0,  c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])

# 回転行列の調整
# offset = np.array([-0.2, 0.0, 0.0])
# lidar_rotations["3JEDL3N0015X621"][:3, 3] += offset

# offset = np.array([0.05, 0.0, 0.0])
# lidar_rotations["3JEDKBS001G9601"][:3, 3] += offset
# lidar_rotations["3JEDKBS001G9601"] = lidar_rotations["3JEDKBS001G9601"] @ rot_z(-1.0)

# offset = np.array([-0.1, -0.25, 0.0])
# lidar_rotations["3JEDL76001L4201"][:3, 3] += offset
# lidar_rotations["3JEDL76001L4201"] = lidar_rotations["3JEDL76001L4201"] @ rot_z(-1.5)

# offset = np.array([-0.0, 0.0, 0.0])
# lidar_rotations["3JEDKC50014U011"][:3, 3] += offset

# offset = np.array([0.0, 0.0, 0.0])
# lidar_rotations["3JEDL9M001C1691"][:3, 3] = offset
# lidar_rotations["3JEDL9M001C1691"] = lidar_rotations["3JEDL9M001C1691"] @ rot_z(170.0) @ rot_y(20.0) @ rot_x(-20.0)
offset = np.array([0.0, 0.0, 0.0])
lidar_rotations["3JEDL9M001C1691"][:3, 3] = offset
lidar_rotations["3JEDL9M001C1691"] = lidar_rotations["3JEDL9M001C1691"] @ rot_z(185.0) @ rot_y(45.0) @ rot_x(-3.0)
offset = np.array([5.25, 1.1, 2.6])
lidar_rotations["3JEDL9M001C1691"][:3, 3] += offset

lidar_rotations["192_168_10_185"][:3, 3] = offset
# lidar_rotations["192_168_10_185"] += lidar_rotations["192_168_10_185"] @ rot_z(-1.0)


pcd_185 = pcd_185.transform(lidar_rotations["192_168_10_185"])
pcd_1691 = pcd_1691.transform(lidar_rotations["3JEDL9M001C1691"])
# pcd_9601 = pcd_9601.transform(lidar_rotations["3JEDKBS001G9601"])
# pcd_U011 = pcd_U011.transform(lidar_rotations["3JEDKC50014U011"])
# pcd_X621 = pcd_X621.transform(lidar_rotations["3JEDL3N0015X621"])
# pcd_4201 = pcd_4201.transform(lidar_rotations["3JEDL76001L4201"])

lidar_rotations["3JEDL9M001C1691"] = lidar_rotations["3JEDL9M001C1691"] @ rot_z(-15.0) @ rot_y(-25.0) @ rot_x(-17.0)
pcd_1691_copy = pcd_1691_copy.transform(lidar_rotations["3JEDL9M001C1691"])

# 色を設定
# pcd_9601.paint_uniform_color([1, 0, 0])  # 赤
# pcd_U011.paint_uniform_color([0, 1, 0])  # 緑
# pcd_X621.paint_uniform_color([0, 0, 1])  # 青
# pcd_4201.paint_uniform_color([1, 1, 0])  # 黄
pcd_1691.paint_uniform_color([1, 0.5, 0])  # マゼンタ
pcd_185.paint_uniform_color([0, 0, 1])  # 青
# pcd_back.paint_uniform_color([1.0, 0.0, 0.0])  # 赤

pcd_1691_copy.paint_uniform_color([1, 0, 1])  # 赤

# 合成された点群を保存
# combined_pcd = pcd_9601 + pcd_U011 + pcd_X621 + pcd_4201 + pcd_185
combined_pcd = pcd_1691 + pcd_185 + pcd_1691_copy

# RangeOfPCDのリスト
# ranges = [
#     [0.8923884630203247, 20.285907745361328, -3.962829113006592, 4.626590728759766, -1.707780361175537, 9.287016868591309],
#     [1.1724756956100464, 14.176774024963379, -1.6134074926376343, 5.420030117034912, -1.6735774278640747, 4.790696620941162],
#     [0.9760320782661438, 17.90216636657715, -5.24258279800415, 7.931314945220947, -1.727616786956787, 8.659235000610352],
#     [1.6328357458114624, 12.819284439086914, -3.1208698749542236, 4.626590728759766, -1.9136099815368652, 5.554135322570801],
# ]

# indices = set()
# for r in ranges:
#     x_min, x_max, y_min, y_max, z_min, z_max = r
#     for i, pt in enumerate(combined_pcd.points):
#         x, y, z = pt
#         if (x_min <= x <= x_max) and (y_min <= y <= y_max) and (z_min <= z <= z_max):
#             indices.add(i)

# indices = list(indices)
# clipped_pcd = combined_pcd.select_by_index(indices)

# 可視化
# o3d.visualization.draw_geometries([clipped_pcd])
# o3d.visualization.draw_geometries([combined_pcd])

o3d.visualization.draw_geometries([pcd_185])
o3d.visualization.draw_geometries([pcd_1691])

o3d.visualization.draw_geometries([pcd_1691, pcd_185])

# 保存
o3d.io.write_point_cloud("/home/kenji/workspace/python3/research/pcd_operations/data/room_pcd/adjusted_combined_room.pcd", combined_pcd, write_ascii=True)

matrix_config_to_save = {}
for key, mat in lidar_rotations.items():
    matrix_config_to_save[key] = np.asarray(mat, dtype=np.float64).tolist()

# JSONとして保存
with open("adjusted_matrix_config_02.json", "w") as f:
    json.dump(matrix_config_to_save, f, indent=4)