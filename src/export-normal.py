import open3d as o3d
import numpy as np

# 1. 点群を読み込む
# input_path = "../data/dbscan/each_cluster/20250616-0856/cluster_148_00.pcd"  # 読み込みたい PCD ファイルパス
input_path = "/home/kenji/workspace/cpp/align_pcd/data/alignment_data/by_mimotos_matrix/20250616-0916-bringSuitcase/combined_data/combined_0.pcd"  # 読み込みたい PCD ファイルパス

pcd = o3d.io.read_point_cloud(input_path)
print(f"Loading pcd: {pcd}")

# 2. 法線を推定する
#    KDTree を使った半径探索による法線推定
#    radius: 探索半径（適宜調整）
#    max_nn: 1 点あたり最大何近傍を使うか
pcd.estimate_normals(
    search_param=o3d.geometry.KDTreeSearchParamHybrid(
        radius=0.15,
        max_nn=30
    )
)

# 3. 法線の向きを揃える（オプション）
#    カメラ位置からの向きに揃える場合など
#    例: 原点(0,0,0) をカメラ位置とみなす
# pcd.orient_normals_towards_camera_location(camera_location=[0, 0, 0])

# 1) 重心を求める
pts = np.asarray(pcd.points)
centroid = pts.mean(axis=0)

# 2) 外向きベクトル = 点 − 重心
to_out = pts - centroid  # ← ここがポイント

# 3) 法線配列取得・内積判定・マスク反転
norms = np.asarray(pcd.normals)
# 各点の法線と「外向きベクトル」との内積
dots = np.einsum("ij,ij->i", norms, to_out)
# 内積 < 0 → 内向き なので反転
mask = dots < 0
norms[mask] *= -1
pcd.normals = o3d.utility.Vector3dVector(norms)


# 4. 法線情報を確認（先頭 5 点だけ表示）
normals = np.asarray(pcd.normals)
print("先頭 5 点の法線ベクトル:")
for i in range(min(5, len(normals))):
    print(normals[i])

# 5. 法線付き点群を保存する
output_path = "../data/normal/output_with_normals.pcd"
o3d.io.write_point_cloud(output_path, pcd, write_ascii=True)
print(f"法線付き点群を保存しました: {output_path}")

o3d.visualization.draw_geometries(
    [pcd],
    point_show_normal=True,        # ← これが重要！
    window_name='法線表示',
    width=800,
    height=600,
    left=50,
    top=50
)