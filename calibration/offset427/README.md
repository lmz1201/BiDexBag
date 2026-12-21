# TrackerToCasing 安装偏移 · CAD v2

[左手](LeftOffset.xml) · [右手](RightOffset.xml) · [几何假设和单位](assumptions.txt)

左右手采用相同的名义安装几何。平移 XYZ 为 (0, 7.50, 0) mm，旋转 XYZ 为 (180, 0, 0)°。高度来自 (2.50 − 1.50) + (9.30 − 2.80) = 7.50 mm。计算假设转接件贴合、左右安装对称且安装方向一致。未对佩戴后的实际偏移做实测验证。

仓库中的 [run_publisher.sh](../../ros2/run_publisher.sh) 将目录参数传给 [ManusDataPublisher.cpp](../../ros2/src/ManusDataPublisher.cpp) 的 `tracker_offset_dir`。在 Integrated 模式下，从仓库根目录调用以下命令加载两份 XML。

```bash
bash ros2/run_publisher.sh calibration/offset427
```

平移使用毫米，旋转使用度。不要将毫米值按厘米导入 Dashboard。
