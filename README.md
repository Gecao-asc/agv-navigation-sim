# AGV 自主导航仿真系统 — D1–D2 代码骨架
# 对应大纲 v1.1 §5 目录结构、§10 配置全集、§12 的 D1/D2 验收标准。
# 已完成：建仓骨架、config 加载、GridMap（含坐标变换与膨胀）、A* 基线。
# 待完成（按大纲天数填，不要提前跳步）：
#   D3 随机图 + 实验一脚本雏形；D4–D5 JPS（见 src/planner/jps.py 的 TODO）；
#   D6 smoother；D7 运动学 + Pure Pursuit；D8–D9 DWA；D10 动态行人；
#   D11 重规划状态机；D12 实验三、四；D13 界面 + 演示视频；D14 README 定稿。

## 快速开始（D1 第一步，先跑通环境再写算法）

```bash
# 1. 确认版本（期望 Python 3.10.x / 3.11.x，Git 2.30+）
python --version
git --version

# 2. 建虚拟环境并激活（Windows PowerShell / macOS-Linux 二选一）
python -m venv .venv
.venv\Scripts\Activate.ps1        # Windows PowerShell
# source .venv/bin/activate       # macOS / Linux

# 3. 一次装齐全部依赖
pip install -r requirements.txt

# 4. 验证 D1–D2：打印仓库图 ASCII + A* 跑通 + 扩展节点数
python check_setup.py

# 5. 跑单元测试（全绿才算 D1/D2 过关）
pytest -v
```

## D1 验收（对照大纲 §12）
- `pytest tests/test_grid_map.py tests/test_geometry.py` 全绿
- `python check_setup.py` 能打印仓库图 ASCII，起点/终点在膨胀后栅格上可通行

## D2 验收（对照大纲 §12）
- 空图与仓库图均能出路径；`expanded_nodes` 与 `planning_time_ms` 有输出
- `pytest tests/test_astar.py` 全绿（含对角不穿墙角、无解返回 `no_path`）

## 命名规矩（大纲 §5 + 之前约定）
- 文件夹、Python 文件：小写 + 下划线，如 `grid_map.py`
- 类名：大驼峰，如 `GridMap`；函数、变量：小写 + 下划线；常量：全大写
- 测试文件：`test_` 开头，和被测文件同名，如 `test_astar.py` 测 `astar.py`
- 不要用 `astar2.py`、`astar_final.py` 这种名字，版本靠 Git 提交记录

## 每日提交（VS Code 图形界面即可）
1. `Ctrl+S` 保存全部文件；2. 先跑 `pytest` 确认是绿的；
3. 左侧源代码管理（`Ctrl+Shift+G`）→ `+` 暂存 → 写提交信息，如
   `D2: 完成 A* 基线，仓库图可规划、扩展节点计数` → 点 ✓ 提交。
提交 = 存到自己电脑的 Git 里；推送到 GitHub 是另一件事，到 D14 再连。

## 锁死的规格（不要中途改）
- 地图 25m × 20m，100 × 80 栅格，分辨率 0.25m；膨胀半径 0.40m
- 机器人半径 0.30m，v_max 1.0m/s，控制周期 dt 0.1s
- 规划一律在膨胀后的栅格上做；坐标变换只允许出现在 `src/maps/grid_map.py`
- 全部参数进 `config/default.yaml`，代码里禁止硬编码参数
