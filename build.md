
## 保存したデータの読み取り

### ビルド

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select pointcloud_republisher --symlink-install
```

### launch で実行する場合

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pointcloud_republisher republish_pointcloud.launch.py
```

## 