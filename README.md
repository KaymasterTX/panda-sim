# Panda Sim · 机械臂抓放练习

在 MuJoCo 中操纵七轴 Panda 机械臂，把橙色方块从桌面移到绿色目标区。夹爪依靠接触力和摩擦搬运方块，夹偏了会滑落。模型和网格已包含在仓库里。

| 选择 | Panda Play | Panda Studio |
| --- | --- | --- |
| 适合 | 第一次体验，跟随中文提示操作 | 观察运动学、关节角度和仿真力矩 |
| 启动 | 双击 `Panda Play.cmd` | 双击 `Panda Studio.cmd` |
| 启动或停止演示 | P | P 或 Reset + demo |
| 开合夹爪 | 空格 | G |
| 空格键 | 开合夹爪 | 暂停或继续仿真 |
| 重置 | Backspace | Backspace |

**仅供教学仿真。** 程序不连接实物机械臂、相机或控制器。练习范围、摩擦参数和力矩读数未经过实机校准，不能将示例轨迹和控制参数用于真机。

## 安装

建议使用 Windows x64、CPython 3.13 和支持 OpenGL 的桌面。下载源码并解压，在项目根目录打开 PowerShell，运行以下三条命令。首次安装需要访问 Python 软件包索引。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -B play\panda_play.py --test
```

看到 `PASS` 后即可双击启动。脚本优先使用项目的 `.venv`，也可以从已安装依赖的环境执行 `python play/panda_play.py` 或 `python play/panda_studio.py`。两个入口各自拥有独立的仿真状态。Studio 的插件 API 按 MuJoCo 4.1.0 编写，请保留版本约束。

若 Play 无法加载微软雅黑，可在同一 PowerShell 窗口将环境变量 `PANDA_FONT` 设为本机有权使用的中文 TTF 或 TTC 字体路径，再运行脚本。字体不随本仓库发布。

## 第一次抓取

先按 **P** 看一次演示，按 **Backspace** 重置。Studio 选择 **TCP jog → Move**，确保仿真正在运行。每一步先按住方向键，等机械臂到位再松开。

1. 按 **F** 降低夹爪至桌面上方约 21 毫米。
2. 在 Play 按空格，或在 Studio 按 **G**。等半秒，夹住时开度约为 42 毫米。
3. 按 **R** 抬起，再按 **D** 右移至绿色区域上方。
4. 按 **F** 降至桌面，松开夹爪，最后按 **R** 抬起。方块落稳后检查成功提示。

沿基座的 X、Y、Z 轴移动，分别用 **A / D**、**S / W**、**F / R**。按住 **Shift** 微调。转动相机不会改变基座轴的方向。

### 两种界面的其他操作

- **Play** 支持右侧按钮。用 **V** 切换全景、近景和俯视，**C** 切换坐标轴。左键拖动旋转相机，滚轮缩放。白色十字表示夹爪中心的竖直投影。
- **Studio** 在 Options 中找到 **Panda / control**，可选 **Rotate** 用面板的 RX、RY、RZ 旋转末端，或选 **Joint controls** 手动改动执行器。切回 **TCP jog** 时从当前姿态接管。Inspector 显示工具中心点、关节角、角速度与执行器力矩。力矩不等于末端夹持力。

## 控制与验证

阻尼最小二乘逆运动学将末端目标转换为七个关节指令，位置执行器跟踪这些指令并补偿偏置力。仿真步长为 2 毫秒，目标约每 10 毫秒更新一次。演示成功需要双指夹持、方块中心抬到 65 毫米以上、释放后完全落在目标区且速度足够小。

在已安装依赖的 Python 环境中，以下命令不打开三维窗口。

```powershell
python -B play/panda_play.py --test
python -B play/panda_studio.py --test
python -B models/franka_emika_panda/check_frames.py
```

前两项用各自的控制循环验证抓放结果。第三项检查初始姿态及 100 组固定随机种子的构型，比较标称法兰、工具中心的正运动学与仿真结果，再检查一个关节的响应。该测试打印 JSON，成功退出时应看到 `poses` 为 101。

要单独观察坐标系，可运行 `python models/franka_emika_panda/panda_lab.py`。修改模型后，使用该脚本的 `--build` 参数重新生成 `panda_axes.xml`，接着重跑测试。

## 模型与依赖

模型来自 [Google DeepMind MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26/franka_emika_panda)。模型及网格的上游许可、修改说明和运行依赖详见 [THIRD_PARTY.md](THIRD_PARTY.md)。本项目与机器人制造商、MuJoCo 团队无隶属关系。

## 署名分享与商业授权

欢迎署名分享原版及非商业修改版。请注明 [KaymasterTX](https://github.com/KaymasterTX) 和[项目出处](https://github.com/KaymasterTX/panda-sim)，保留许可及版权声明，并说明所做修改。**商业使用须事先取得明确书面授权。**

详见[使用许可](LICENSE)。以上条件只适用于作者有权授权的部分。第三方组件及上游贡献保留各自许可。参见[第三方说明](THIRD_PARTY.md)。
