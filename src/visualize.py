import open3d as o3d
import numpy as np

# 回転行列の定義
lidar_rotations = {
    "192_168_10_185": np.array([
        [
            0.46290251501227486,
            -3.9723186224920144,
            0.06301039024300198,
            5.25
        ],
        [
            3.9726785767114423,
            0.4622954385625948,
            -0.040897949141628705,
            1.1
        ],
        [
            0.03335382018681811,
            0.06731295271526314,
            3.999294190425869,
            2.6
        ],
        [
            0.0,
            0.0,
            0.0,
            4.0
        ]
    ]),
    "3JEDL9M001C1691": np.array([
        [
            -0.9003812023611197,
            -0.2630133235743805,
            -0.3466088314760112,
            5.25
        ],
        [
            0.272475334469725,
            -0.9619087215395211,
            0.022108901643000427,
            1.1
        ],
        [
            -0.33922099366109715,
            -0.07453591784237787,
            0.9377491745723211,
            2.6
        ],
        [
            0.0,
            0.0,
            0.0,
            1.0
        ]
    ])
}

def vis():
    # 2つの点群ファイルのパス
    pcd_path1 = "/home/kenji/workspace/cpp/align_pcd/data/H927_hallway/livox-pcd/livox_lidar_3JEDL9M001C1691/voxelization/livox_lidar_3JEDL9M001C1691_100.pcd"  # 適宜パスを変更
    pcd_path2 = "/home/kenji/workspace/cpp/align_pcd/data/H927_hallway/livox-pcd/livox_lidar_192_168_10_185/raw/livox_lidar_192_168_10_185_100.pcd"  # 適宜パスを変更

    # 点群をロード
    pcd1 = o3d.io.read_point_cloud(pcd_path1)
    pcd2 = o3d.io.read_point_cloud(pcd_path2)

    # 回転行列を適用
    pcd1.transform(lidar_rotations["3JEDL9M001C1691"])
    pcd2.transform(lidar_rotations["192_168_10_185"])

    # 色を設定
    pcd1.paint_uniform_color([1, 0, 0])  # 赤色
    pcd2.paint_uniform_color([0, 1, 0])  # 緑色

    # 可視化
    o3d.visualization.draw_geometries([pcd1, pcd2])

def vis01():
    # 2つの点群ファイルのパス
    # pcd_path1 = "/home/kenji/workspace/cpp/align_pcd/data/H927_hallway/livox-pcd/livox_lidar_3JEDL9M001C1691/voxelization/livox_lidar_3JEDL9M001C1691_100.pcd"  # 適宜パスを変更
    pcd_path1 = "/home/kenji/workspace/cpp/align_pcd/data/H927_hallway/livox-pcd/livox_lidar_192_168_10_185/raw/livox_lidar_192_168_10_185_100.pcd"  # 適宜パスを変更

    # 点群をロード
    pcd1 = o3d.io.read_point_cloud(pcd_path1)
    # pcd2 = o3d.io.read_point_cloud(pcd_path2)

    # 回転行列を適用
    pcd1.transform(lidar_rotations["3JEDL9M001C1691"])
    # pcd2.transform(lidar_rotations["192_168_10_185"])

    # 色を設定
    pcd1.paint_uniform_color([0, 1, 0])  # 赤色
    # pcd2.paint_uniform_color([0, 1, 0])  # 緑色

    # 可視化
    # o3d.visualization.draw_geometries([pcd1, pcd2])
    o3d.visualization.draw_geometries([pcd1])

def vis02():
    # 2つの点群ファイルのパス
    pcd_path1 = "/home/kenji/workspace/cpp/align_pcd/data/H927_hallway/livox-pcd/livox_lidar_3JEDL9M001C1691/voxelization/livox_lidar_3JEDL9M001C1691_0.pcd"  # 適宜パスを変更
    pcd_path2 = "/home/kenji/workspace/cpp/align_pcd/data/H927_hallway/livox-pcd/livox_lidar_192_168_10_185/raw/livox_lidar_192_168_10_185_0.pcd"  # 適宜パスを変更
    pcd_path3 = "/home/kenji/workspace/python3/research/pcd_operations/data/dbscan/h927-hallway/person/each_cluster/cluster_100_00.pcd"

    # 点群をロード
    pcd1 = o3d.io.read_point_cloud(pcd_path1)
    pcd2 = o3d.io.read_point_cloud(pcd_path2)
    pcd3 = o3d.io.read_point_cloud(pcd_path3)

    # 回転行列を適用
    pcd1.transform(lidar_rotations["3JEDL9M001C1691"])
    pcd2.transform(lidar_rotations["192_168_10_185"])

    # 色を設定
    pcd1.paint_uniform_color([0, 0, 1])  # 青色
    pcd2.paint_uniform_color([0, 0, 1])  # 青色
    pcd3.paint_uniform_color([1, 0, 0])  # 赤色

    # 可視化
    o3d.visualization.draw_geometries([pcd1, pcd2, pcd3])
    # o3d.visualization.draw_geometries([pcd1])

if __name__ == "__main__":
    # vis()
    # vis01()
    vis02()