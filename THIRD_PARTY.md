# 模型来源和第三方许可

## Franka Emika Panda 模型

[Google DeepMind MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26/franka_emika_panda) 的 Panda 模型来自 [Franka 的公开机器人描述](https://github.com/frankarobotics/franka_ros/tree/develop/franka_description)。模型按 [Apache License 2.0](models/franka_emika_panda/LICENSE) 发布。原始作者、贡献者和其他权利人的权利保留。重发模型时请保留随附许可、来源及变更声明。

以下模型数据位于 `models/franka_emika_panda/`，继续适用 Apache-2.0。仓库根目录对自有程序的非商业授权不限制这些模型数据的上游权利。

| 文件 | 处理 |
| --- | --- |
| `scene.xml`、59 个原始 OBJ 网格 | 沿用 Menagerie 文件 |
| `assets/hand_collision.obj` 和 `assets/link{0,1,2,3,4,6,7}_collision.obj` | KaymasterTX 将八个 STL 碰撞网格转换为文本 OBJ，保留三角形顶点坐标和方向 |
| `panda.xml` | KaymasterTX 更新了上述八个碰撞文件的引用 |
| `panda_axes.xml` | KaymasterTX 合并场景与机械臂模型，添加坐标系、工具中心、位姿传感器，调整初始视角 |

`panda_lab.py` 和 `check_frames.py` 为配套程序。坐标推导参考 [Franka 关节定义](https://github.com/frankarobotics/franka_ros/blob/develop/franka_description/robots/common/franka_arm.xacro) 及 [手部安装方向](https://github.com/frankarobotics/franka_ros/blob/develop/franka_description/robots/common/franka_robot.xacro)。

## Windows x64 便携版

Release 便携包包含 CPython 3.13.17 x64、MuJoCo 4.1.0 的桌面组件、NumPy 2.2.6、GLFW Python 绑定 2.11.1 和 Pillow 12.0.0。仅打包本机桌面运行所需的组件，未提供浏览器版 Studio、开发环境或完整的第三方软件发行版。保留上游文件的原有许可，详见解压目录中的 `runtime/LICENSE.txt` 和 `notices/`。

Studio 自带的界面字体随其资源提供。Play 使用用户系统上的中文字体。Microsoft Visual C++ x64 运行库及显卡驱动由系统提供。

## 从源码安装的运行依赖

GitHub 源码包不含 Python 解释器、字体、MuJoCo 运行库或其他软件包。安装和分发这些依赖时，请分别遵守对应版本的许可及所附第三方声明。

- [MuJoCo 4.1.0](https://pypi.org/project/mujoco/4.1.0/) 及 [Studio 插件接口](https://mujoco.readthedocs.io/en/4.1.0/studio/python_plugins.html)
- [NumPy](https://numpy.org/doc/stable/license.html)
- [Python GLFW 绑定](https://pypi.org/project/glfw/) 与 [GLFW](https://www.glfw.org/license.html)
- [Pillow](https://pillow.readthedocs.io/en/stable/about.html#license)
