import open3d as o3d
pcd = o3d.io.read_point_cloud("/home/kenji/workspace/python3/research/pcd_operations/data/temp/ply/ply/test/cambridge_block_27.ply")
# xyz座標のみの新しい点群を作成
xyz_pcd = o3d.geometry.PointCloud()
xyz_pcd.points = pcd.points  # xyz座標のみコピー

o3d.io.write_point_cloud("/home/kenji/workspace/python3/research/pcd_operations/data/temp/pcd/cambridge_block_27_xyz.pcd", xyz_pcd, write_ascii=True)
