# Intelligent-Rescue-Robot

> 智能救援机器人赛项的**视觉识别与抓取定位子系统**。
> 从 **OpenMV + Lab 颜色阈值**（初赛）到 **YOLOv8 → ONNX → nncase → CanMV K230**（决赛）的两代完整实现，包含数据集整理、模型训练、量化部署、串口协议与比赛状态机的全部源码。

---

## 目录

- [1. 项目简介](#1-项目简介)
- [2. 任务与机器人工作流](#2-任务与机器人工作流)
- [3. 两代方案总览](#3-两代方案总览)
- [4. 仓库结构](#4-仓库结构)
- [5. 方案一：OpenMV 颜色阈值方案](#5-方案一openmv-颜色阈值方案)
- [6. 方案二：YOLOv8 + CanMV K230 方案](#6-方案二yolov8--canmv-k230-方案)
- [7. 快速开始](#7-快速开始)
- [8. 关键参数速查](#8-关键参数速查)
- [9. 已知问题与注意事项](#9-已知问题与注意事项)
- [10. 方案演进经验](#10-方案演进经验)
- [11. 参考资料](#11-参考资料)

---

## 1. 项目简介

本项目实现了一台救援机器人的"眼睛"（动作由下位机主控 + 机械爪执行）：摄像头采集画面 → 识别场上的小球与安全区 → 计算目标的**水平偏角 yaw** 与**距离 distance** → 通过串口发给主控 → 主控驱动底盘与机械爪完成抓取/放置。

场上物体共 **8 类**（决赛版）：

| 类别 ID | 名称 | 说明 |
| :---: | :--- | :--- |
| 0 | `Red` | 红方小球 |
| 1 | `Blue` | 蓝方小球 |
| 2 | `Yellow` | 黄球（两轮都可抓，但有严格数量限制） |
| 3 | `Black` | 黑球（仅第二轮可抓） |
| 4 | `RedSafe` | 红方安全区 |
| 5 | `BlueSafe` | 蓝方安全区 |
| 6 | `RedHome` | 红方出发区 |
| 7 | `BlueHome` | 蓝方出发区 |

两种实现分别面向不同的算力与赛制阶段：

- **方案一（初赛，`25.3.29recuse-first`）**：OpenMV 摄像头 + MicroPython，用 Lab 颜色阈值 `find_blobs` 做色块检测，纯几何规则决策。零训练成本、上电即跑，但严重依赖现场光照。
- **方案二（决赛，`26.6.15recuse`）**：YOLOv8 检测 8 类目标 → ONNX → nncase 2.11.0 量化 → CanMV K230 边缘 NPU 推理，配合多线程串口监听 + 模式状态机。抗光照、可分语义类别（球/安全区/出发区）。

---

## 2. 任务与机器人工作流

一场比赛分两轮，机器人需在红/蓝方之间选择己方颜色：

1. **第一轮**：只允许抓取**己方颜色**的 1 个球，投入己方安全区。
2. **第二轮**：允许抓取**己方球 + 黄球 + 黑球**，总数 ≤ 3；其中**黄球最多 1 个，且不能与其他球同时抓**（否则判犯规）。
3. 出发前由主控下发 `[R]` 或 `[B]` 告知本机是红方还是蓝方。
4. 抓球前可请求"检查颜色"，放球后请求"检查是否入区"，主控据此决定继续找球还是重试。

视觉程序本身不控制电机，只做**感知 + 应答**：随时把"目标在哪、偏多少度、多远、是不是合法目标"通过串口告诉主控。

---

## 3. 两代方案总览

| 维度 | 方案一（初赛） | 方案二（决赛） |
| :--- | :--- | :--- |
| 计算平台 | OpenMV Cam（STM32 MCU） | CanMV K230（RISC-V + KPU） |
| 摄像头分辨率 | 320×240 (QVGA, RGB565) | 800×480 (RGB888P) |
| 算法 | Lab 阈值 + `find_blobs` 色块 | YOLOv8 目标检测（8 类） |
| 模型 | 无 | `lastnew.kmodel`（约 3.25 MB） |
| 输入尺寸 | 320×240 | 640×640 |
| 推理后端 | 纯 CPU | KPU（nncase 量化 uint8） |
| 决策 | 颜色/面积/圆度几何规则 | 置信度框 + ROI + 数量规则 + 状态机 |
| 串口 | UART3 @115200，`@x,len#` | UART1 @115200（TX=3, RX=4），`[yaw,len]` |
| 轮次切换 | 收到 `-` 字节 | 收到 `[FB]` 指令帧 |
| 主要弱点 | 光照敏感、阈值需现场手调、无法区分安全区 | 需要采集标注、训练与量化流程 |
| 代码量 | 约 400 行（模块化后） | 约 500 行（端侧） + 训练工程 |

### 数据流

```
              方案一
  ┌─────────┐   RGB565   ┌──────────────┐  (x, len)  ┌──────────┐
  │ OpenMV  │ ─────────► │ Lab 阈值筛选  │ ─────────► │  主控    │
  │ Camera  │            │ find_blobs   │  UART3     │  MCU     │
  └─────────┘            └──────────────┘            └──────────┘

              方案二
  ┌─────────┐  800×480   ┌──────────────┐  640×640   ┌──────────┐
  │  K230   │ ─────────► │ PipeLine 缩放 │ ─────────► │ YOLOv8   │
  │ Sensor  │            │   + OSD 显示  │            │  kmodel  │
  └─────────┘            └──────────────┘            └────┬─────┘
                                                          │ 8 类检测框
                                                          ▼
                     ┌──────────────┐  [yaw,len]/[Y]/[N]  ┌──────────┐
                     │  状态机/ROI   │ ──────────────────► │  主控    │
                     │  规则判定      │ ◄────────────────── │  MCU     │
                     └──────────────┘   [AA]/[CB]/[FS]...  └──────────┘
```

---

## 4. 仓库结构

```
Intelligent-Rescue-Robot/
├── 25.3.29recuse-first/                 # ===== 方案一：OpenMV 初赛 =====
│   ├── first/                           # 早期单文件版本
│   │   ├── 001blue.py                   # 蓝方单文件脚本（蓝/红两份各自独立）
│   │   ├── 002red.py
│   │   └── test/                        # 第 0 ~ 10 版迭代留档
│   │       ├── 第0版工创球（红色）.py
│   │       ├── 第1版只抓一个红球（一）.py
│   │       ├── 第2版只抓一个红球（时间）.py
│   │       ├── 第3版两个循环（错）.py
│   │       ├── 第4版两个循环（新）.py
│   │       ├── 第5版两个循环（亮度调整）.py
│   │       ├── 第6版安全区（一）.py
│   │       ├── 第7版安全区（二）.py
│   │       ├── 第8版错误识别（一）.py
│   │       ├── 第9版轻量化（一）.py
│   │       └── 第10版判断多个球（一）.py
│   └── 12.4change/                      # 模块化重构版（推荐入口 main.py）
│       ├── main.py                      # 程序入口，实例化 Blue/RedProcessor
│       ├── ball_processor.py            # 检测-判定-发送主循环 + 轮次参数
│       ├── color_detector.py            # Lab 阈值、色块过滤、测距、安全区
│       ├── camera_config.py             # 摄像头初始化/取帧重试
│       ├── serial_commmunicator.py      # UART3 收发封装（注意文件名有 3 个 m）
│       ├── 001blue.py                   # 重构前的蓝方整段脚本（对照用）
│       └── 002red.py
│
└── 26.6.15recuse/                       # ===== 方案二：YOLOv8 + K230 决赛 =====
    ├── test/                            # K230 端 MicroPython 脚本（01 → 16 演进）
    │   ├── 01length.py                  # 单帧测距/偏角
    │   ├── 02uart.py                    # 串口收发
    │   ├── 03one_and_two.py             # 单球/双球逻辑
    │   ├── 04封装.py                    # 封装 UART/FPIOA/初始化
    │   ├── 05run.py                     # 完整主循环雏形
    │   ├── 06safe.py                    # 加入安全区（8 类）
    │   ├── 07.py ~ 15check_in_safe.py   # 流程/ROI/策略/标定逐步打磨
    │   └── 16K230.py                    # ★ 最终上板程序
    ├── model/
    │   ├── first/888.kmodel             # 早期 640×640 模型（10.55 MB）
    │   └── second/
    │       ├── last.kmodel              # 过渡版本（3.24 MB）
    │       └── lastnew.kmodel           # ★ 最终部署模型（3.25 MB）
    ├── ultralytics-main/                # YOLOv8 训练工程（Ultralytics 官方仓库 + 本项目改动）
    │   ├── train.py                     # 训练脚本（本项目的核心改动）
    │   ├── pic.yaml                     # 数据集配置（注意见§9）
    │   ├── testpt.py                    # 电脑端 USB 摄像头实时验证
    │   ├── ultralytics/                 # 官方库源码
    │   └── datasets/                    # 数据集（不入库，见§9）
    ├── take_photo.py                    # K230 采集数据集照片
    ├── resize.py                        # 镜像 + 居中裁剪为 640×640
    ├── rename.py                        # 按序重命名图片
    ├── to_ONNX.py                       # PyTorch → ONNX
    ├── to_kmodel.py                     # ONNX → kmodel（nncase 2.11.0 PTQ）
    ├── nncase-2.11.0-cp310-cp310-win_amd64.whl
    └── nncase_kpu-2.11.0-py2.py3-none-win_amd64.whl
```

> 两个目录名以日期命名，分别是初赛与决赛的比赛/提交日期，不要改名以免破坏脚本里的相对路径引用。

---

## 5. 方案一：OpenMV 颜色阈值方案

### 5.1 硬件与运行环境

- **视觉端**：OpenMV Cam（MicroPython），`sensor` / `pyb.UART` / `image` 库
- **分辨率**：`sensor.QVGA` = 320×240，`sensor.RGB565`
- **稳定措施**：`skip_frames(time=2000)`；关闭自动增益、自动白平衡、自动曝光（`set_auto_gain(False)` 等），保证阈值在整场比赛中稳定
- **串口**：`pyb.UART(3, 115200)`，8N1

### 5.2 模块划分（`12.4change/`）

| 文件 | 职责 | 关键点 |
| :--- | :--- | :--- |
| `main.py` | 入口 | 实例化 `BlueProcessor(K=1000, interval=100)`；捕获 `ImportError` / `RuntimeError` 并打印排查清单 |
| `camera_config.py` | 摄像头 | `CameraConfig().snapshot()`，取帧超时（`frame capture has timed out`）自动重试 |
| `color_detector.py` | 底层视觉 | Lab 阈值字典、`find_balls`、`find_max`、安全区检测、测距 |
| `serial_commmunicator.py` | 通信 | `send_coordinates` / `send_signal` / `receive_round_info` |
| `ball_processor.py` | 业务逻辑 | `BallProcessor` 基类 + `BlueProcessor` / `RedProcessor` 子类，按轮次给出"可抓/禁抓"颜色表 |

### 5.3 Lab 颜色阈值

Lab 空间中 L 为亮度，a 正=红、负=绿，b 正=黄、负=蓝。阈值随场馆灯光现场标定，仓库中记录的是最后一套可用值：

| 颜色 | L 范围 | a 范围 | b 范围 |
| :--- | :---: | :---: | :---: |
| Red | 25 ~ 75 | 5 ~ 80 | -30 ~ 50 |
| Blue | 20 ~ 95 | -50 ~ 50 | -60 ~ -10 |
| Yellow | 70 ~ 98 | -30 ~ -10 | 30 ~ 90 |
| Black | 1 ~ 60 | -12 ~ 3 | -5 ~ 10 |

安全区为地面大面积色块，另用一组更宽的阈值 + **白色像素掩膜**（`white_pixels`）过滤高光，面积门槛 `area >= 9000` 才认为是安全区。

### 5.4 检测与测距

```python
# color_detector.py 核心逻辑（示意）
blobs = img.find_blobs([threshold],
                       pixels_threshold=500,     # 最小面积
                       area_threshold=500)
for blob in blobs:
    if blob.roundness() > 0.6:                   # 圆度过滤，排除长条杂物
        dist = K / ((blob[2] + blob[3]) / 2)     # K / 框平均边长
        balls.append((blob.cx(), blob.cy(), dist))
```

- **距离模型**：`distance = K / ((w + h) / 2)`，`K = 1000`（`main.py` 传入）
- **横向定位**：直接发送色块中心横坐标 `cx`（像素），由主控换算偏角
- **选择目标**：`find_max()` 取面积最大的球作为当前目标

### 5.5 决策逻辑

机器人根据收到的轮次切换"可抓颜色"：

| 我方 | 轮次 | 可抓（右键） | 禁抓（近距离即判犯规） |
| :--- | :---: | :--- | :--- |
| 蓝 | 1 | Blue | Red, Yellow, Black |
| 蓝 | 2 | Blue, Yellow, Black | Red |
| 红 | 1 | Red | Blue, Yellow, Black |
| 红 | 2 | Red, Yellow, Black | Blue |

每帧判定流程：

1. 对 4 种颜色都跑一次 `find_balls`（全图搜索）；
2. 若**禁抓颜色**的最大球 `distance <= 30`（很近，说明已经被爪子碰到）→ 发送 `^`（捡球错误）；
3. 若第一轮没有己方球、或第二轮三种目标球都没有 → 发送 `$`（没找到球）；
4. 否则对每个可抓颜色发送 `%`（发现目标）+ `@x,len#`（坐标/距离）。

> 顺序上先报错、再报"没找到"、最后报坐标，主控据此决定是抬爪放回、前进搜索还是对准抓取。

### 5.6 串口协议（方案一）

| 方向 | 报文 | 含义 |
| :--- | :--- | :--- |
| 视觉 → 主控 | `@x,length#` | 目标横向像素 `x`、距离 `length`（整数，单位由主控定义） |
| 视觉 → 主控 | `%` | 检测到合格目标 |
| 视觉 → 主控 | `$` | 未检测到目标球 |
| 视觉 → 主控 | `^` | 捡球错误（抓到禁抓颜色且距离过近） |
| 主控 → 视觉 | `-` | 进入第二轮 |

报文用 `@...#` 包裹，避免与单字节信号混淆。

### 5.7 迭代历程（`first/test/`）

| 版本 | 文件 | 主要改动 |
| :---: | :--- | :--- |
| 0 | 第0版工创球（红色） | 最朴素的红色色块检测 |
| 1 | 第1版只抓一个红球（一） | 锁定单个目标 |
| 2 | 第2版只抓一个红球（时间） | 加入时间节流 |
| 3 | 第3版两个循环（错） | 尝试双轮循环（失败，留作对照） |
| 4 | 第4版两个循环（新） | 重写双循环结构 |
| 5 | 第5版两个循环（亮度调整） | 针对现场亮度重新标定阈值 |
| 6 | 第6版安全区（一） | 首次加入安全区识别 |
| 7 | 第7版安全区（二） | 安全区判定修正 |
| 8 | 第8版错误识别（一） | 加入错误球/犯规判定 |
| 9 | 第9版轻量化（一） | 降低计算量、提高帧率 |
| 10 | 第10版判断多个球（一） | 多球场景 |

`12.4change/` 是在第 10 版基础上做的**模块化重构**：把摄像头、颜色检测、串口、业务逻辑拆成 5 个文件，用 `BlueProcessor`/`RedProcessor` 子类承载红蓝差异，主流程从 200+ 行单文件变成可维护的类结构。

---

## 6. 方案二：YOLOv8 + CanMV K230 方案

### 6.1 软硬件栈

| 环节 | 工具/版本 |
| :--- | :--- |
| 标注 | LabelImg / Roboflow（YOLO txt 格式） |
| 训练 | Ultralytics YOLOv8（仓库内 `ultralytics-main`），PyTorch + CUDA |
| 导出 | `torch.onnx`，opset 11，`simplify=True`，固定 batch=1 |
| 量化 | nncase 2.11.0 + nncase-kpu（仓库内附 Windows cp310 轮子） |
| 部署 | CanMV K230 固件，MicroPython + `libs.PipeLine` / `libs.YOLO` |
| 显示 | ST7701 LCD，800×480 |
| 主控通信 | UART1，TX=GPIO3，RX=GPIO4，115200 8N1 |

### 6.2 完整链路

```
K230 拍照(take_photo.py) → 镜像+裁剪(resize.py) → 重命名(rename.py)
        → LabelImg 标注 → datasets/second/{images,labels}/{train,val,test}
        → train.py(YOLOv8, 100 epochs, imgsz 480×800)
        → runs/train/ball/weights/best.pt
        → to_ONNX.py → best.onnx (opset 11, 固定 1×3×H×W)
        → to_kmodel.py(nncase PTQ, 20 张校准图, uint8)
        → lastnew.kmodel
        → 拷贝到 K230 /sdcard/ → 运行 test/16K230.py
```

### 6.3 数据集

- 采集：`take_photo.py` 用 K230 + ST7701 屏幕实时取景，按键保存 `.jpg` 到 `/sdcard`；分辨率为屏幕 640×640。
- 清洗：`resize.py` 先做**水平镜像**（`FLIP_LEFT_RIGHT`），再"等比缩放 + 居中裁剪"到 640×640（LANCZOS），保证不拉伸。
- 命名：`rename.py` 通过临时名两段式重排，避免批量改名时互相覆盖/冲突。
- 组织：标准 YOLO 结构

```
datasets/dataset/
├── first/            # 第一阶段：仅球类
│   ├── images/{train,val,test}
│   └── labels/{train,val,test}
└── second/           # 第二阶段：加入安全区/出发区
    ├── images/{train,val,test}
    └── labels/{train,val,test}
```

仓库快照中 `first/images/train` 约 205 张、`second/images/train` 约 405 张（另有少量根目录原图），合计约 640 张；`val`/`test` 目录在快照中为空，实际训练用的是 `ultralytics` 自动按比例切分。

### 6.4 训练（`ultralytics-main/train.py`）

```python
model = YOLO('best800.pt', task='detect')
model.train(
    data='pic.yaml',
    epochs=100,
    imgsz=(480, 800),        # (h, w)，与摄像头 800×480 比例一致，避免变形
    rect=True,               # 矩形训练
    workers=4, batch=4, cache='ram',

    # 颜色/几何增强：小球对颜色敏感，色相只做微调，饱和度/亮度可大改
    hsv_h=0.02, hsv_s=0.5, hsv_v=0.5,
    degrees=2.0, translate=0.2, scale=0.2, fliplr=0.2,

    optimizer='AdamW', lr0=0.001, lrf=0.01,
    momentum=0.937, weight_decay=0.0005, warmup_epochs=5.0,

    box=7.5, cls=0.5, dfl=1.5,   # 定位权重高于分类：抓取对框中心要求高
    patience=50,
    project=r'runs\train', name='ball',
)
```

调参依据：

- 数据集小（几百张），用 `AdamW` 比 SGD 收敛更快，`lr0=0.001` 偏小避免过拟合；
- `hsv_h=0.02` 只做轻微色相扰动——红/蓝/黄是**类别语义**，不能把红球增强成橙球；
- `hsv_s=0.5 / hsv_v=0.5` 模拟场馆明暗与反光；
- `box=7.5 > cls=0.5`，因为抓取依赖框中心的精度，而类别只有 8 个且区分度大；
- `rect=True` + `imgsz=(480,800)` 与实时画面同比例，减少 letterbox 带来的精度损失。

### 6.5 ONNX 导出（`to_ONNX.py`）

```python
YOLO("best.pt").export(
    format="onnx",
    imgsz=(480, 800),   # 注意：与最终部署的 640×640 不同，见 §9
    batch=1,            # K230 只做单帧推理
    opset=11,           # nncase 2.11 兼容性最好的 opset
    simplify=True,      # onnxslim，去掉冗余节点便于量化
    dynamic=False, half=False,
)
```

### 6.6 量化转换（`to_kmodel.py`）

基于 nncase 2.11.0 命令行接口（`nncase compile`），关键配置：

| 参数 | 值 | 说明 |
| :--- | :--- | :--- |
| `--target` | `k230` | KPU 目标 |
| `--input_width/--input_height` | 需显式传 **640** | 脚本默认 320，**上板前必须改** |
| `--input_type` / `--quant_type` | `uint8` | K230 推荐量化类型 |
| `--input_range` | `[0,1]` | |
| `--mean` / `--std` | `[0,0,0]` / `[1,1,1]` | 归一化在模型内完成 |
| `--swapRB` | False | 传感器本身是 RGB |
| `--dataset` | `../calibration_data` | 量化校准图 |
| `--calibrate_method` | NoClip / Kld | 校准算法 |
| `--samples_count` | 20 | 校准样本数 |

脚本会校验宽高可被 32 整除（`640 % 32 == 0` ✓），并生成 `<model>.kmodel`。

### 6.7 端侧部署（`test/16K230.py`，最终版）

#### 6.7.1 初始化与推理参数

```python
kmodel_path   = "/sdcard/lastnew.kmodel"
model_input_size = [640, 640]
confidence_threshold = 0.75
nms_threshold        = 0.75
max_boxes_num        = 20
display_mode = "lcd"          # ST7701, 800×480
rgb888p_size = [800, 480]
```

启动流程：`init_hardware()`（FPIOA 复用到 UART1）→ `PipeLine(rgb888p_size, display_mode)` → `init_yolo()` → `config_preprocess()` → 等待主控发 `[R]`/`[B]` 确定己方（最多等 100×0.1s，超时默认红方）→ `run(our)`。

主循环每帧：`pl.get_frame()` → `yolo.run(img)` → 分类筛选 → 分模式处理 → `yolo.draw_result(res, pl.osd_img)` → `pl.show_image()` → `gc.collect()`（K230 内存紧张，每帧手动回收）。

#### 6.7.2 测距与偏角模型

```python
K = 2600

def cal(x1, y1, w, h, image_w=800, image_h=480, h_fov=65, v_fov=40):
    cx = int(x1 + w / 2)
    yaw = (cx - image_w / 2) * (h_fov / image_w)   # 像素偏移 × 每像素角度
    length = K / ((w + h) / 2)                     # 框尺寸反比于距离
    return (yaw, length)
```

- **yaw**：水平视场 65°/800px = 0.08125°/px，画面中心为 0°，向右为正。
- **length**：由于球是球体，检测框 `(w+h)/2` 近似与距离成反比，用 `K=2600` 标定。
- **安全区距离**不能用同一公式（安全区是地面上的大面积矩形，框高随距离变化剧烈），因此 `safe_length()` 按**框底边 y 坐标**分段线性插值：

| 底边 `bottom_y` | 距离 (cm，示意) |
| :--- | :--- |
| ≤ 200 | 145 |
| 200 ~ 260 | 145 → 110 |
| 260 ~ 370 | 110 → 75 |
| 370 ~ 450 | 75 → 50 |
| 450 ~ 480 | 50 → 30 |
| > 480 | 30 |

该表由多次实测标定得到，是"安全区停在多远"的唯一依据。

#### 6.7.3 状态机

三个全局变量构成控制状态：

- `A`：工作模式 —— `0` 找球 / `1` 检查抓到的球 / `2` 找安全区 / `3` 检查球是否入区
- `stage_r`：轮次 —— `1` 第一轮 / `2` 第二轮
- `S` / `send_count`：倒数发送状态（收到 `[SS]` 后仅再发 3 次位置就静默，防止主控已经压线时视觉还乱发）

切换完全由主控指令驱动：

| 指令 | 效果 |
| :--- | :--- |
| `[AA]` | `A=0`，回到找球 |
| `[CB]` | `A=1`，检查爪中球颜色 |
| `[FS]` | `A=2`，发送安全区位置（清零倒数） |
| `[IS]` | `A=3`，检查球是否在安全区内 |
| `[FB]` | `stage_r=2`，`A=0`，进入第二轮 |
| `[SS]` | 启动倒数：再发 3 次后停止 |

串口监听跑在 `_thread` 后台线程里，主循环只读全局变量；接收端做了**缓冲 + `[...]` 帧解析**，解决 USB-TTL 粘包/半包问题（`receive()` 维护 `_uart_buf`）。

#### 6.7.4 感兴趣区域（ROI）

| 常量 | 值 (x, y, w, h) | 用途 |
| :--- | :--- | :--- |
| `CB_ROI` | `(200, 0, 400, 480)` | 检查球颜色时只看画面中列——爪子在正中，两侧的球不可能是爪中球 |
| `FB_ROI` | `(0, 60, 800, 420)` | 找球时忽略画面顶部 60px（背景/天花板）与底部边缘 |

ROI 过滤 + `find_max()` 取最大框，既提速又避免"看到旁边的球就发错坐标"。

#### 6.7.5 抓取合法性规则

`check_ball()` 在 `CB_ROI` 内统计我方/黄/黑球数量，以下任一情况回 `[N]`：

- 出现**敌方颜色**球（抓到对方球）；
- 黄球 > 1；
- 总数 > 3；
- 黄球 1 个且还有其他球（不能"黄球 + 任意球"混抓）。

并且要求目标距离 `length < 40` 才确认（球必须在爪中足够近）。第一轮要求"恰好 1 个己方球"，第二轮允许"1~3 个合法球"。

#### 6.7.6 串口协议（方案二）

| 方向 | 报文 | 含义 |
| :--- | :--- | :--- |
| 主控 → 视觉 | `[R]` / `[B]` | 我是红方 / 蓝方（启动握手） |
| 主控 → 视觉 | `[AA]` | 找球模式 |
| 主控 → 视觉 | `[CB]` | 检查爪中球颜色 |
| 主控 → 视觉 | `[FS]` | 找安全区 |
| 主控 → 视觉 | `[IS]` | 检查球是否入区 |
| 主控 → 视觉 | `[FB]` | 进入第二轮 |
| 主控 → 视觉 | `[SS]` | 倒数：再发 3 次后停 |
| 视觉 → 主控 | `[yaw,distance]` | 目标水平偏角(°)与距离 |
| 视觉 → 主控 | `[Y]` | 颜色正确 |
| 视觉 → 主控 | `[N]` | 颜色错误 / 抓了对方球 / 数量违规 |
| 视觉 → 主控 | `[T]` | 球已在安全区内 |
| 视觉 → 主控 | `[F]` | 球不在安全区 / 没找到安全区 |

> 找球时报文会做 `yaw - 3` 修正：机械爪实际夹取点比画面中心偏右约 3°，实测补偿后抓取成功率明显提升。

### 6.8 模型文件

| 文件 | 大小 | 说明 |
| :--- | ---: | :--- |
| `model/first/888.kmodel` | 10.55 MB | 早期 640×640 大模型，用于调试 |
| `model/second/last.kmodel` | 3.24 MB | 过渡版本 |
| `model/second/lastnew.kmodel` | 3.25 MB | **最终上板模型**（8 类，640×640，uint8） |

> `.kmodel` 是二进制、与 nncase 版本绑定；重新编译后请同步更新 `16K230.py` 里的 `kmodel_path`。

### 6.9 迭代历程（`test/01~16`）

| 版本 | 文件 | 关键变化 |
| :---: | :--- | :--- |
| 01 | `01length.py` | 单帧测距 + 偏角，`888.kmodel` 640×640 |
| 02 | `02uart.py` | 打通串口收发 |
| 03 | `03one_and_two.py` | 单球/双球判定，切 800×480 输入（`best800.kmodel`） |
| 04 | `04封装.py` | 封装 UART/FPIOA/初始化，4 类标签 |
| 05 | `05run.py` | 完整比赛主流程，6 类（加入 Safe），`yolo11s_det_640.kmodel` |
| 06 | `06safe.py` | 8 类（加入 Home），回到 `888.kmodel` |
| 07 | `07.py` | 流程细化 |
| 08 | `08roi.py` | 引入 ROI 过滤 |
| 09 | `09fantastic.py` | 策略优化 |
| 10 | `10safe_length.py` | 安全区分段测距标定 |
| 11 | `11studio.py` | 调试/可视化打磨 |
| 12 | `12outstangding.py` | `CB_ROI` 由 `(200,160,400,320)` 扩到 `(200,80,400,400)` |
| 13 | `13BYfirst.py` | 黄/黑球优先抓取（分值更高） |
| 14 | `14twoballs.py` | 支持多球，`FB_ROI` 收底到 420，`ball_in_safe` 接受列表 |
| 15 | `15check_in_safe.py` | 新增 `[IS]` 入区检查；置信度/NMS 由 0.8 调至 0.75 |
| 16 | `16K230.py` | 换用 `lastnew.kmodel`，最终版 |

---

## 7. 快速开始

### 7.1 训练环境

```bash
# Python 3.10 + CUDA 11.8 为例
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu118
pip install ultralytics onnx onnxslim
pip install nncase-2.11.0-cp310-cp310-win_amd64.whl
pip install nncase_kpu-2.11.0-py2.py3-none-win_amd64.whl
```

### 7.2 复现训练

```bash
cd 26.6.15recuse/ultralytics-main
# 1) 修改 pic.yaml 的 path / nc / names 指向你自己的数据集（见 §9）
# 2) 准备权重：把 best800.pt 放在当前目录（未入库，需自备）
python train.py
# 产物：runs/train/ball/weights/best.pt
```

电脑端实时验证（USB 摄像头）：

```bash
python testpt.py     # 修改 cam_index 为你的摄像头序号
```

### 7.3 转换 kmodel

```bash
cd 26.6.15recuse
python to_ONNX.py                                   # best.pt → best.onnx
python to_kmodel.py --model best.onnx \
                    --dataset ../calibration_data \
                    --input_width 640 --input_height 640
```

### 7.4 上板运行

1. 用 CanMV IDE 烧录 K230 固件（需支持 `libs.PipeLine`/`libs.YOLO`）；
2. 把 `lastnew.kmodel` 与 `test/16K230.py` 拷到 TF 卡 `/sdcard/`；
3. 接线：UART1 TX→GPIO3、RX→GPIO4，共地；LCD 用 ST7701 排线；
4. CanMV IDE 打开 `16K230.py` 运行，观察画面上的检测框；
5. 主控先发 `[R]`/`[B]`，再按流程发 `[AA]`/`[CB]`/`[FS]`/`[IS]`/`[FB]`。

---

## 8. 关键参数速查

| 参数 | 方案一 | 方案二 | 调参建议 |
| :--- | :---: | :---: | :--- |
| 距离系数 K | 1000 | 2600 | 用卷尺实测 2~3 个距离点线性拟合 |
| 置信度 | — | 0.75 | 误检多则上调，漏检多则下调 |
| NMS IoU | — | 0.75 | 球间距小时下调到 0.6 左右 |
| 最大框数 | — | 20 | 场上球 ≤ 6，20 足够 |
| 最小面积 | 500 px | — | 远处小球太小会被滤掉 |
| 圆度 | > 0.6 | — | 球体接近 1，可过滤反光碎片 |
| 安全区面积 | ≥ 9000 | — | 随场地大小现场调 |
| 检查距离门限 | 30 | 40 | 表示"已在爪中"的框尺寸/距离 |
| 偏角修正 | — | -3° | 爪子装配偏差，逐台标定 |

---

## 9. 已知问题与注意事项

1. **`pic.yaml` 是旧配置**：`path` 指向作者本机 `C:/Users/23311/Desktop/.../datasets/dataset/pic`（该目录不存在），且 `nc=6` 只有 6 类。**最终模型是 8 类**，重新训练前必须改成 `nc: 8` 与对应 `names`，`path` 指向本地 `datasets/dataset/second`。
2. **导出尺寸与部署尺寸不一致**：`to_ONNX.py` 用 `imgsz=(480, 800)`，而 `16K230.py` 的 `model_input_size=[640,640]`。若要严格复现最终模型，导出时应改为 `imgsz=(640, 640)`，并用同一尺寸做量化与校准。
3. **`to_kmodel.py` 的默认输入是 320×320**，必须显式传 `--input_width 640 --input_height 640`，否则量化出来的模型与端侧尺寸不匹配（K230 会报 shape 错误）。
4. **权重与数据不入库**：`*.pt`、`*.onnx`、`datasets/`、`venv/`、`runs/` 被 `ultralytics-main/.gitignore` 忽略。克隆后需要自备 `best800.pt` 与数据集；`.kmodel` 已入库可直接上板。
5. **路径硬编码**：`/sdcard/lastnew.kmodel`、`/sdcard/888.kmodel`、`C:/Users/23311/...` 等均为作者机器上的绝对路径，迁移时需逐处替换。
6. **`12.4change/001blue.py` 与 `first/001blue.py` 内容不同**（后者阈值更早、流程更冗长），`002red.py` 两者完全一致，属于重构时的留档。
7. **`ultralytics-main` 是完整的上游仓库**（约 900 个文件、36 MB），其中只有 `train.py`、`pic.yaml`、`testpt.py` 是项目改动；如果希望仓库更轻，可改为 `git submodule` 或只保留改动文件。
8. **串口文件名拼写**：`serial_commmunicator.py` 有 3 个 `m`（历史遗留），`main.py` 注释里写的是 `serial_comm.py`，以实际文件名为准。
9. **内存**：K230 内存有限，主循环每帧 `gc.collect()`；增加显示元素或缓存时注意 OOM。

---

## 10. 方案演进经验

- **为什么放弃纯阈值**：Lab 阈值对场馆灯光、白平衡、地面反光极其敏感，换场地就要重新手调 4 组阈值；而且无法区分"红球"与"红色安全区"这类同色不同语义的目标。比赛后期需要同时识别 8 类目标，阈值方案在结构上做不到。
- **为什么选 480×800 训练、640×640 部署**：训练时按摄像头真实比例（宽屏）训练可以减少 letterbox 损失，端侧则统一到 640×640 让 KPU 形状固定、量化更稳；代价是两次缩放，实测精度损失可接受。
- **为什么先黄黑后己方**：黄/黑球分值更高且数量稀少，第二轮优先抓取可以最大化得分；只有在没有黄/黑时才去抓己方球。
- **为什么要 ROI 和倒数**：ROI 解决"旁边的球干扰坐标"，倒数（`[SS]`）解决"主控已经松手/压线，视觉还在持续发坐标导致误动作"。
- **为什么把逻辑搬到端侧状态机**：早期把"第几轮、抓什么颜色"放在主控里，改动要两边同步；改成主控只发语义指令（找球/检查/找区）、端侧维护 `A`/`stage_r` 后，规则调整只改 `16K230.py` 一个文件。

---

## 11. 参考资料

- [Ultralytics YOLOv8 文档](https://docs.ultralytics.com/)
- [CanMV K230 文档](https://developer.canaan-creative.com/k230_canmv/main/index.html)
- [nncase 文档](https://github.com/kendryte/nncase)
- [OpenMV 文档（find_blobs / Lab 色彩空间）](https://docs.openmv.io/)
- [赛项相关：中国大学生工程实践与创新能力大赛 · 智能救援机器人](https://www.gcxl.edu.cn/)

---

## 许可证

仓库未附带开源许可证；如需复用代码，请先联系作者（DawnJuly）。数据集与比赛规则版权归各自所有者。
