
## 保存したデータの読み取り

### ビルド

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select pointcloud_republisher --symlink-install
```

### launch で実行

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pointcloud_republisher republish_pointcloud.launch.py
```

## 点群処理

### ビルド

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select pointcloud_processer --symlink-install
```

### launch で実行

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# コンフィグファイルを指定して実行
ros2 run pointcloud_processer pointcloud_processer_node \
  --ros-args \
  -p config_file:=config/filter_config.yaml
```