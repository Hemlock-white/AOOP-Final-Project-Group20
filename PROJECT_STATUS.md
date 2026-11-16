# PROJECT STATUS — Spherical-Hexapod (ShellBot) Robot

> **Last audited:** 2026-05-29  
> **Auditor:** Claude Sonnet 4.6 (資深機器人軟體架構師角色)  
> **Platform:** ROS Noetic / Python 3.8 / Gazebo 11

---

## 1. 已完成進度 (Completed Work)

### 1.1 機械模型 (Mechanical Model)
| 項目 | 狀態 | 位置 |
|------|------|------|
| 完整 URDF/Xacro 模型 | ✅ Done | `shellbot_pkg/models/` |
| 6 底部腿 (4-DOF 各) + 6 上部腿 (2-DOF 各) = 36 關節 (仿真) / 31 (實體) | ✅ Done | `shell_robot*.urdf.xacro` |
| STL 網格 (組裝後 & 未組裝) | ✅ Done | `shellbot_pkg/meshes/` |
| SolidWorks 3D 模型 (Morphex 參考設計) | ✅ Done | `專題/Mophex_3D_SW/` |

### 1.2 運動學 (Kinematics)
| 項目 | 狀態 | 位置 |
|------|------|------|
| D-H 代數推導 (Mathematica) | ✅ Done | `Mathematica/D_H algebrico.nb` |
| D-H 數值推導 (Mathematica) | ✅ Done | `Mathematica/D_H numerico.nb` |
| 閉合形式逆運動學 (上部腿) | ✅ Done | `shellbot_kinematic_laws.py:168` |
| 雅可比矩陣推導 (Mathematica + Python) | ✅ Done | `Mathematica/Jacobiano.nb`, `shellbot_kinematic_laws.py:93` |
| 底部腿正運動學 `f_bottom()` | ✅ Done | `shellbot_kinematic_laws.py:53` |
| 上部腿正運動學 `f_upper()` | ✅ Done | `shellbot_kinematic_laws.py:66` |
| 球心位置正運動學 `f_center()` | ✅ Done | `shellbot_kinematic_laws.py:77` |

### 1.3 控制節點 (Control Nodes)
| 項目 | 狀態 | 位置 |
|------|------|------|
| CLIK 逆運動學伺服器 (底部腿尖端) | ✅ Done | `inverse_kinematic_server.py` |
| CLIK 逆運動學伺服器 (球心模式) | ✅ Done | `inverse_kinematic_server.py:105` |
| 軌跡規劃器 (六足步態) | ✅ Done | `trajectory_handler.py` |
| 模式切換: hexapod ↔ shell (變形程序) | ✅ Done | `trajectory_handler.py:770` |
| Yaw PID 漂移補償 | ✅ Done | `trajectory_handler.py:115` |
| 鍵盤遙控 `teleop_key.py` | ✅ Done | `src/shellbot_pkg/teleop_key.py` |

### 1.4 仿真環境 (Simulation)
| 項目 | 狀態 | 位置 |
|------|------|------|
| Gazebo 世界場景 | ✅ Done | `shellbot_pkg/worlds/` |
| RViz 配置 | ✅ Done | `nav_pkg/rviz/` |
| ROS 控制器 (joint position controller) | ✅ Done | `config/shellbot_control_simulated.yaml` |
| move_base 導航整合 | ✅ Done | `nav_pkg/`, `simulation.launch` |
| Odometry Broadcaster (odom→base_link TF) | ✅ Done | `odom_broadcaster.py` |
| 靜態地圖 | ✅ Done | `nav_pkg/maps/map.pgm` |

### 1.5 ROS Package 結構
- `shellbot_pkg`: 主控制 package，含自訂 `Pose.msg`
- `nav_pkg`: 導航 wrapper (costmap、move_base 參數)
- `setup.py` + `catkin_python_setup()` 正確配置 Python 模組安裝

---

## 2. 未完成進度 (Missing / Incomplete)

### 2.1 🔴 核心缺失：球型滾動控制 (Shell Rolling Control)
**問題**：機器人閉合成球形後，`trajectory_handler.py` 的 `"shell"` 模式僅讓所有腿維持靜止位置，**沒有任何滾動動作規劃**。

```python
# trajectory_handler.py:1074 - 目前 shell 模式只是站著不動
elif mode == "shell":
    for leg_j in range(1, 7):
        des_feet_position[(leg_j-1),:] = [0, 0, -72*pi/180 + (leg_j-1)*pi/3, 2*pi]
```

**需要實作**：
- 球形質心偏移控制 (CoM shifting for rolling)
- 腿部撥地產生滾動力矩的軌跡規劃
- 斜面滾動的靜態穩定性分析

### 2.2 🔴 核心缺失：變形控制的完整閉迴路 (Morphing Closed-Loop)
- `bottom_closure_positions()` 與 `bottom_opening_tiptoes()` 的座標系不一致（leg_j 索引混用 0-based 和 1-based）
- 實體機器人的傳動比 `transmission_rate = 1.0` 硬編碼，未填入實際值
- 球形閉合後，腿端到達目標位置的驗收條件缺失（無 convergence check）

### 2.3 🟡 進階控制演算法 (Advanced Control Algorithms)
- [ ] 全身動力學 (Whole-Body Dynamics / MPC)
- [ ] 接觸力感測與力控 (Force Control)
- [ ] 地形自適應 (Terrain Adaptation)
- [ ] 靜態穩定性支撐多邊形計算

### 2.4 🟡 強化學習環境 (Reinforcement Learning)
- [ ] Gym/Gymnasium 環境包裝
- [ ] 獎勵函數設計 (步態效率 + 變形成功率)
- [ ] 訓練流程 (PPO/SAC)
- [ ] Sim-to-Real 遷移管線

### 2.5 🟡 實體機器人介面 (Hardware Interface)
- `dynamixel_driver.py` 存在但未整合進主流程
- Jetson Nano Dynamixel 驅動 (`jetsonDynamixel/`) 僅為第三方示範程式碼
- 31-motor 路徑的傳動比計算未完成

### 2.6 🟢 文件缺失 (Documentation)
- [ ] 系統架構圖 (ROS 節點通訊拓撲)
- [ ] 運動學推導的 PDF 版本
- [ ] 硬體組裝手冊

---

## 3. 技術債與已知問題 (Technical Debt & Known Bugs)

### 🐛 Bug #1：不可達的 except 區塊 (Unreachable Exception Handler)
**位置**：`inverse_kinematic_server.py:161-166`
```python
except Exception as e:
    print(f"An error occurred: {e}")   # 捕獲所有 Exception
except ValueError as error:            # ← 永遠不會執行到這裡！
    print(" !! POSE NOT FEASABLE !! ERROR: ")
```
**影響**：ValueError（不可行姿態）被靜默吞掉，無法與其他錯誤區分。

### 🐛 Bug #2：gait_handler.py 的 dt 永遠為 0
**位置**：`gait_handler.py:222-224`
```python
actual_t = rospy.Time.now()
prev_t = actual_t          # ← 賦值後立即將 prev_t 設成與 actual_t 相同！
real_dt = (actual_t - prev_t).secs + ...   # 永遠 = 0
```
**影響**：`gait_handler.py` 的 tau 無法前進，步態永遠停在起點。（`trajectory_handler.py` 已修正此問題，`gait_handler.py` 是舊版廢棄節點）

### 🐛 Bug #3：off-by-one 索引錯誤 (gait_handler.py)
**位置**：`gait_handler.py:242`
```python
start_position[leg_j] = actual_feet_position(leg_j)   # leg_j = 1..6, 但陣列大小 6x3
```
**影響**：`start_position[6]` 索引越界 → IndexError。

### 🐛 Bug #4：f_center() 中的乘法符號錯誤
**位置**：`shellbot_kinematic_laws.py:83`
```python
z_feedback = l_o0_z+l_12_z*-yinf*cos(q3+q4)-...   # l_12_z*(-yinf) 語意不明確
```
**影響**：球心 Z 座標計算可能有誤，影響變形模式的精確度。

### 🐛 Bug #5：trajectory_handler.py 的全域 tau 作用域問題
**位置**：`trajectory_handler.py:566`
```python
is_moving = ... or (tau != 0)   # 但 tau 在 __main__ 才初始化，此處是模組層級
```
**影響**：若 `on_move_update` 在 `__main__` 區塊執行前被呼叫 → NameError。

### 🟡 技術債 #1：廢棄腳本散落在根目錄
以下檔案以 `#` 開頭命名，是舊版本但未整理進 `archive/` 或刪除：
- `shellbot_pkg/#trajectory_handler - old.py`
- `shellbot_pkg/#trajectory_handler - pid.py`
- `shellbot_pkg/#trajectory_handler - yaw_bar_feedback.py`
- `shellbot_pkg/inverse_kinematic_server-old.py`
- `shellbot_pkg/inverse_kinematic_server-yaw_bar_feedback.py`

### 🟡 技術債 #2：`__pycache__` 與 `.pyc` 進入 git
**位置**：`shellbot_pkg/src/__pycache__/`, `shellbot_pkg/src/shellbot_pkg/__pycache__/`  
**修復**：加入 `.gitignore`。

### 🟡 技術債 #3：Odometry 純積分漂移
**位置**：`odom_broadcaster.py`  
**問題**：純命令速度積分 (dead reckoning)，無 IMU、無腿端接觸感測融合，長距離導航會快速漂移。

### 🟡 技術債 #4：ROS 通訊 queue_size=1 導致舊訊息丟棄
**位置**：`inverse_kinematic_server.py:297-301`, `trajectory_handler.py:652-656`  
**問題**：所有 Publisher 的 queue_size=1，在系統負載高時會丟訊息，可能導致控制不連續。

### 🟡 技術債 #5：模組匯入路徑不一致
```python
import shellbot_kinematic_laws as kinematic_laws  # 某些檔案 (脆弱)
from shellbot_pkg.custom_iDynTree import vectorize  # 其他檔案 (正確)
```
依賴 catkin 的 PYTHONPATH 設定，在 conda 環境中直接執行時會失敗。

### 🟡 技術債 #6：硬編碼的物理參數散落各處
機器人幾何參數同時存在於：
- `shellbot_kinematic_laws.py`（主要來源）
- `models/variables.urdf.xacro`（URDF）
- `trajectory_handler.py`（部分重複匯入）

無單一 YAML 配置真值來源 (Single Source of Truth)。

---

## 4. ROS 節點通訊拓撲

```
teleop_key.py
    │ /cmd_vel (Twist)
    ▼
trajectory_handler.py ──── /gazebo/model_states → yaw 回授 (PID)
    │ /des_feet_position (Float64MultiArray 24)
    │ /des_feet_velocity (Float64MultiArray 24)
    │ /des_upper_positions (Float64MultiArray 2)
    │ /theta1 (Float64)
    │ /clik_index (Float64)
    ▼
inverse_kinematic_server.py ◄── /joint_states (JointState 36)
    │ /shellbot_legs_controller/command (Float64MultiArray 36)
    ▼
Gazebo ROS Control Plugin
    │ /actual_feet (Float64MultiArray 18) ──► trajectory_handler
    │ /actual_upper (Float64MultiArray 3) ──► trajectory_handler
```

---

## 5. 下一步建議 (Recommended Next Steps)

1. **修復 Bug #1~#5**（約 1 天）
2. **實作球形滾動控制**：設計 CoM 偏移軌跡生成器（約 2 週）
3. **建立 RL 環境**：使用 `rl_env/` 目錄，包裝 Gazebo 為 Gymnasium 環境
4. **統一參數管理**：將所有機器人參數遷移至 `config/robot_params.yaml`
5. **整合感測器融合**：IMU + 腿端接觸感測改善 Odometry
