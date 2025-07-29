import time
import open3d as o3d
import open3d.core as o3c
import numpy as np
import glob
import os
import re

# 背景点群パス
room_path = "../data/room_pcd/room.pcd"
# room_path = "/home/kenji/workspace/python3/mimotos_avias/data/combine_data/combined.pcd"
room_pcd = o3d.io.read_point_cloud(room_path)

voxel_size = 0.01  # 必要に応じて調整

if len(room_pcd.points) == 0:
    print("Error: Background point cloud is empty!")
    exit(1)
    
print(f"Background point cloud loaded: {len(room_pcd.points)} points")

# Downsample background point cloud to reduce memory usage
room_pcd = room_pcd.voxel_down_sample(voxel_size)  # Use larger voxel size for background
print(f"Background point cloud downsampled: {len(room_pcd.points)} points")

# 対象ディレクトリ
pcd_dir = "/home/kenji/workspace/cpp/align_pcd/data/alignment_data/by_mimotos_matrix/20250627/lidar03/person/voxelized_combined_data"
save_dir = "../data/background_diff/20250630/lidar03/person"
os.makedirs(save_dir, exist_ok=True)

# ファイル名から番号を抽出してソート
def extract_number(filename):
    match = re.search(r'combined_(\d+)\.pcd', filename)
    return int(match.group(1)) if match else -1

pcd_files = glob.glob(os.path.join(pcd_dir, "combined_*.pcd"))
pcd_files_sorted = sorted(pcd_files, key=lambda x: extract_number(os.path.basename(x)))

voxel_size = 0.025  # 必要に応じて調整
threshold = 0.020  # 必要に応じて調整

for pcd_path in pcd_files_sorted:
    print(f"Processing: {pcd_path}")
    total_pcd = o3d.io.read_point_cloud(pcd_path)
    total_pcd = total_pcd.voxel_down_sample(voxel_size)

    start_time = time.time()

    room_tree = o3d.geometry.KDTreeFlann(room_pcd)
    diff_indices = []
    for i, point in enumerate(np.asarray(total_pcd.points)):
        [_, idx, dists] = room_tree.search_knn_vector_3d(point, 1)
        if dists[0] > threshold*2:
            diff_indices.append(i)

    # background_diff_pcd = total_pcd.select_by_index(diff_indices)
    # save_path = os.path.join(save_dir, f"background_diff_{extract_number(os.path.basename(pcd_path))}.pcd")
    # o3d.io.write_point_cloud(save_path, background_diff_pcd)
    # print(f"Saved: {save_path}")
    background_diff_pcd = total_pcd.select_by_index(diff_indices)

    end_time = time.time()  # 処理終了時間
    processing_time = end_time - start_time
    print(f"Processing time: {processing_time:.2f} seconds")

    if len(background_diff_pcd.points) > 0:
        save_path = os.path.join(save_dir, f"background_diff_{extract_number(os.path.basename(pcd_path))}.pcd")
        o3d.io.write_point_cloud(save_path, background_diff_pcd)
        print(f"Saved: {save_path}")
    else:
        print("No difference points found, not saved.")