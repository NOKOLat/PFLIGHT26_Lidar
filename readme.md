# NokoLAT - PointCloud Republisher

Livox Mid70で撮影した点群データと、ROS2 Humbleを使用して、点群データを再生するためのリポジトリです。

実際のデータをそのまま保存しているため、Mid70の特性が含まれていて、データセットとして使い勝手が良いと思います。


## ビルドについて

`build.md` にビルドと実行のコマンドが書いてあるため、これを参考にしてください


## データセットについて

ここにあります
https://drive.google.com/drive/folders/1aY_KTiPC_ghwXnDdnRwD-Yidn1u2X-fC?usp=drive_link

`config/pointcloud_republisher.yaml` の `bag_path` を変更することで、再生するデータセットを変更できます。

ここには`raw_data/{データセットフォルダ名}`というフォルダ構成を想定したパスが入っています