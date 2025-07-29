import time
import open3d as o3d
import open3d.core as o3c
import numpy as np

def back_subtraction_02(back, target):
    room = o3d.t.geometry.PointCloud.from_legacy(back)
    target = o3d.t.geometry.PointCloud.from_legacy(target)
    device = o3d.core.Device("CUDA:0")  

    room.to(device)
    target.to(device)

    room_pts = room.point.positions  # Tensor[N_r,3]
    scan_pts = target.point.positions  # Tensor[N_s,3]

    start_time = time.time()

    # GPU 上に KD-tree を構築・検索
    nns = o3c.nns.NearestNeighborSearch(room_pts)
    nns.knn_index()
    idxs, sqdists = nns.knn_search(scan_pts, knn=1)

    # 距離を算出
    min_dists = sqdists[:, 0].sqrt()     # Tensor[N_s]

    # --- ここからGPU上でマスク処理 ---
    tau = 0.060  # 閾値
    mask = (min_dists > tau)  # Tensor[N_s] bool
    diff_idx_tensor = mask.nonzero().reshape(-1)  # 1-D Tensor
    diff_idx = diff_idx_tensor.cpu().numpy().tolist()  # CPUに転送
    # --- ここまで ---

    end_time = time.time()  # 処理終了時間

    # Legacy PointCloud に変換して差分点群を保存
    legacy_scan = target.to_legacy()
    background_diff = legacy_scan.select_by_index(diff_idx)

    processing_time = end_time - start_time
    print(f"Processing time: {processing_time:.2f} seconds")

    o3d.io.write_point_cloud("background_diff_gpu.pcd", background_diff)

def back_subtraction(back, target):
    # start_time = time.time()

    room = o3d.t.geometry.PointCloud.from_legacy(back)
    target = o3d.t.geometry.PointCloud.from_legacy(target)
    device = o3d.core.Device("CUDA:0")  

    room.to(device)
    target.to(device)

    room_pts = room.point.positions  # Tensor[N_r,3]
    scan_pts = target.point.positions  # Tensor[N_s,3]

    start_time = time.time()

    # GPU 上に KD-tree を構築・検索
    nns = o3c.nns.NearestNeighborSearch(room_pts)
    nns.knn_index()
    idxs, sqdists = nns.knn_search(scan_pts, knn=1)

    # 距離を算出
    min_dists = sqdists[:, 0].sqrt()     # Tensor[N_s]

    # ←ここで一度 NumPy に落とす！
    dists_np = min_dists.cpu().numpy()   # shape=(N_s,)

    # end_time = time.time()  # 処理終了時間

    # NumPy 側で閾値処理 → 真となるインデックスを取得
    threshold = 0.060  # 必要に応じて調整
    diff_idx = np.where(dists_np > threshold)[0].tolist()

    # Legacy PointCloud に変換して差分点群を保存
    legacy_scan = target.to_legacy()
    background_diff = legacy_scan.select_by_index(diff_idx)

    end_time = time.time()  # 処理終了時間
    processing_time = end_time - start_time
    print(f"Processing time: {processing_time:.2f} seconds")

    o3d.io.write_point_cloud("background_diff_gpu.pcd", background_diff)


room_path = "../data/room_pcd/room.pcd"
room_pcd = o3d.io.read_point_cloud(room_path)
print(f"Background point cloud loaded: {len(room_pcd.points)} points")

target_path = "/home/kenji/workspace/cpp/align_pcd/data/alignment_data/by_mimotos_matrix/20250627/lidar03/person/voxelized_combined_data/combined_50.pcd"
target_pcd = o3d.io.read_point_cloud(target_path)
print(f"Target point cloud loaded: {len(target_pcd.points)} points")

# --- ここで統一的なボクセル化 ---
voxel_size = 0.05  # 必要に応じて調整
room_pcd = room_pcd.voxel_down_sample(voxel_size)
target_pcd = target_pcd.voxel_down_sample(voxel_size)
print(f"Downsampled background: {len(room_pcd.points)} points")
print(f"Downsampled target: {len(target_pcd.points)} points")
# --------------------------------

back_subtraction(room_pcd, target_pcd)
