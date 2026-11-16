# 目前已知的 Bug 與錯誤

> **盤點日期：** 2026-11-16（逐條對照本 repo 的 baseline 程式碼確認）
> **用途：** 開始期末專題（球型滾動控制）之前，先依下列順序除錯。
> 根目錄的 `PROJECT_STATUS.md` 是 2026-05-29 的舊稽核報告，部分內容已過時，以本文件為準。

## 建議除錯順序

- [ ] **S1–S4　球型模式（P0）：** 滾動控制必須建立在「能穩定閉合、保持、展開、再閉合」之上。
- [ ] **N1　Gazebo 中機器人無法移動（P1）：** 所有需要地面接觸的實驗都會受影響，包括滾動。
- [ ] **D1　Docker `shellbot-train` 服務（P1）：** 建立 RL 環境時一併處理。
- [ ] **T1–T7　技術債（P2）：** 可在重構成期末專題架構時順便解決。

---

## P0：球型模式（閉合 → 保持 → 展開 → 再閉合）

**來源：** 原專案的 `docs/ShellBot_sphere_mode_guide.html`（2026-11-04，未放入本 repo）。指南內附一個離線運動學測試台 `scripts/shell_bench.py`（尚未存進本 repo），執行方式：

```bash
python scripts/shell_bench.py shellbot_pkg/src/shellbot_pkg
```

**目前程式碼的測試結果：6 項檢查中 4 項 FAIL。** 指南中的 8 個修正（edit 1–8）都**尚未套用**：程式碼中找不到 `SHELL_TILT`、`shell_center_pose`、`closed_center`，`shell` 分支也沒有寫回 message。

| # | 問題 | 位置 | 測試台現象 | 指南章節 |
|---|------|------|-----------|---------|
| S1 | **Shell hold 不生效。** `shell` 分支只填了 `des_feet_position` / `des_feet_velocity`，沒有寫回 `des_feet_msg` / `des_feet_vel_msg`。迴圈因此一直發布閉合 step 4 的最後一幀（連同它的速度），球體停在偏 3° 的位置。 | `trajectory_handler.py:1078–1084`（發布在 1088–1089） | 保持 3 秒後中心誤差 xy 2.67 mm、θ 3.00° | 第 6 章（edit 3、4） |
| S2 | **閉合 step 4 關節跳變。** `bottom_closure_centers` 使用寫死的起始姿態，φ / θ 在 τ = 0 就直接跳到目標值，導致一個 tick（50 ms）內關節角變化 82.5°，且腿部接近 q3 = 0 奇異點（最近 7.6°）。 | `trajectory_handler.py:287`（`bottom_closure_centers`）、`:324`（`…_velocities`） | `to_shell:4` 單 tick 最大跳變 82.5° | 第 7 章（edit 5、6） |
| S3 | **IK 伺服器回報 `POSE NOT FEASABLE`。** 閉合過程中，球心模式的 CLIK 出現一次不可行姿態。 | `inverse_kinematic_server.py:108`（`clik_index == 1`）、`:164–165` | IK server error messages: 1 | 第 5 章（edit 1、2） |
| S4 | **無法第二次閉合。** `closure_step` / `opening_step` 只在主迴圈前初始化一次，狀態機結束後從未重設，第二次切到 shell 時整段閉合流程被直接跳過。 | `trajectory_handler.py:667–668` | 第二次閉合只花 0.05 s → SKIPPED，中心誤差 138.6 mm | 第 9 章（edit 8） |

另外，展開 step 1 雖然通過檢查，但腿部最近會到離 q3 = 0 奇異點 8.0° 的位置，餘裕偏小（套用修正後為 17.6°）。

**修正後的預期結果**（指南提供）：6 項全部 PASS。閉合誤差 1.17 mm / 0.17°，保持誤差 0.00，可以第二次閉合，IK 錯誤 0 次；加上 `--lag 0.05`、`--lag 0.1`、`--lag 0.05 --vmax 3` 也都通過。

> **注意：** 測試台只做運動學，沒有重力、地面接觸、力矩限制與殼片碰撞。PASS 代表指令平滑且一致，不保證在 Gazebo 中也正常。修完 S1–S4 後仍需在 Gazebo 驗證。

---

## P1：模擬與環境

### N1　Gazebo 中機器人原地踏步

- **現象：** 導航時 RViz 中的路徑與機器人姿態都正確更新，但 Gazebo 裡機身停在原地，只有腿在踏步。
- **原 README 的判斷：** 腿與地面之間的摩擦力不足。
- **疑點：** `shellbot_pkg/models/variables.urdf.xacro:225–226` 的摩擦係數已經是 `mu = 1000`、`mu2 = 1500`，但 `:238–239` 的接觸剛性只有 `kp = 10`、`kd = 2.5`，非常軟。**推測真正原因可能是接觸剛性過低，腳陷入地面而無法施力**，需要實驗驗證。
- **另一個要檢查的點：** CLIK 的收斂速度是否跟得上步態週期（原 README 的建議）。

### D1　Docker `shellbot-train` 服務會直接失敗

`docker/docker-compose.yml` 的 `shellbot-train` 執行 `/catkin_ws/src/rl_env/train.py`，但這個檔案還不存在。目前 `rl_env/` 是空資料夾（只有 `.gitkeep`）。等 RL 環境建立後補上 `train.py`，或在那之前先改掉這個服務的 `command`。

---

## P2：技術債

| # | 項目 | 位置 | 備註 |
|---|------|------|------|
| T1 | `transmission_rate = 1.0` 寫死 | `inverse_kinematic_server.py:142`、`inverse_kinematic_server_RT.py:131` | 只影響實體機器人（中央齒輪傳動比） |
| T2 | Odometry 只用 `cmd_vel` 死算 | `odom_broadcaster.py` | 長距離會漂移；球型滾動需要另外的里程估測 |
| T3 | 所有 publisher 的 `queue_size=1` | `inverse_kinematic_server.py:297–301`、`trajectory_handler.py:656–660` | 系統負載高時可能丟訊息 |
| T4 | 幾何參數分散在多處，沒有單一來源 | `shellbot_kinematic_laws.py`、`variables.urdf.xacro`、`trajectory_handler.py` | 可用期末專題規劃的 YAML 設定一併解決 |
| T5 | `gait_handler.py` 已廢棄但仍在 package 中 | `shellbot_pkg/src/shellbot_pkg/gait_handler.py` | 沒有任何 launch 檔使用，`trajectory_handler.py` 才是現行版本 |
| T6 | `f_center()` 的 z 分量需要驗證 | `shellbot_kinematic_laws.py:83` | 舊報告懷疑符號錯誤。目前已改成 `(-yinf)*cos(q3+q4)`，且與 x / y 分量的旋轉形式一致，應為正確。建議寫一個 FK 數值單元測試確認，可以當作第一個 pytest。 |
| T7 | README 仍是原專案的說明 | `README.md` | 路徑寫的是 `Topic-study/`，並連到未放入本 repo 的 `docs/ARCHITECTURE.md` |

---

## 已修復（2026-11-16 確認）

以下是舊稽核報告 `PROJECT_STATUS.md` 列出、但在目前程式碼中已經修好的項目：

| 舊報告項目 | 目前狀態 |
|-----------|---------|
| Bug #1　不可達的 `except ValueError` | 已移到 `except Exception` 之前（`inverse_kinematic_server.py:164–167`） |
| Bug #2　`gait_handler.py` 的 dt 永遠為 0 | `prev_t` 改為在更新前保存（`gait_handler.py:225–227`） |
| Bug #3　`gait_handler.py` 的 off-by-one | 改為 `start_position[leg_j - 1]`（`gait_handler.py:244`） |
| Bug #5　`tau` 的作用域 | `tau` 改為模組層級變數（`trajectory_handler.py:46`） |
| `nav.launch` 有兩個 `map→odom` 發布者（TF 衝突） | 目前只剩 `fake_localization`（`nav_pkg/launch/nav.launch:6`） |
| 模組匯入路徑不一致 | 統一為 `from shellbot_pkg ...`，並保留 `try/except ImportError` 後備 |
| 廢棄腳本散落在 package 根目錄 | 已移出 package（未放入本 repo） |
| `__pycache__` 進入 git | 已移除，並加入 `.gitignore` |

---

## 不是 bug：球型滾動尚未實作

`shell` 模式目前只維持靜止的閉合姿態，原專案與參考論文都沒有實作滾動。這正是本期末專題的主題，詳見提案。原專案的球型模式指南第 11 章說明了原因與所需的工作。
