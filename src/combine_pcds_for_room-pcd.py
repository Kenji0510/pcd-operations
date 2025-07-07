import open3d as o3d
import glob
import os
import numpy as np
import matplotlib.pyplot as plt

# ディレクトリ内の全ての.pcdファイルを取得
pcd_dir = "/home/kenji/workspace/cpp/align_pcd/data/alignment_data/by_mimotos_matrix/20250627/room/combined_data/"
pcd_files = glob.glob(os.path.join(pcd_dir, "*.pcd"))

# 全ての点群を読み込んでリストに格納
pcds = []
for file in pcd_files:
    pcd = o3d.io.read_point_cloud(file)
    pcds.append(pcd)

# 点群を合成
if pcds:
    combined_pcd = pcds[0]
    for pcd in pcds[1:]:
        combined_pcd += pcd
# ...existing code...

    # 可視化
    o3d.visualization.draw_geometries([combined_pcd])

    # 保存
    o3d.io.write_point_cloud("../data/room_pcd/room.pcd", combined_pcd, write_ascii=True)
    print("Combined point cloud saved as ../data/removed_data/combined.pcd")
else:
    print("No .pcd files found in the directory.")