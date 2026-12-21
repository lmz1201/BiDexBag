# TrackerToCasing 安装偏移 · CAD v2

[左手](LeftOffset.xml) · [右手](RightOffset.xml) · [几何假设和单位](assumptions.txt)

左右手采用相同的名义安装几何。平移 XYZ 为 (0, 7.50, 0) mm，旋转 XYZ 为 (180, 0, 0)°。高度来自 (2.50 − 1.50) + (9.30 − 2.80) = 7.50 mm。计算假设转接件贴合、左右安装对称且安装方向一致。未对佩戴后的实际偏移做实测验证。

本仓库 ROS 2 发布器在 Integrated 模式下读取参数 `tracker_offset_dir`。把该参数设为包含这两个 XML 的目录绝对路径，例如将当前文件夹复制到 `~/manus/offset427` 后使用 `--ros-args -p tracker_offset_dir:="$HOME/manus/offset427"`。不要将毫米值按厘米导入 Dashboard。仅下载文件不会改变生效的配置。

[原五动作拟合结果](../offsets/) 仍保留。
