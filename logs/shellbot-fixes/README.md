# ShellBot 修正紀錄

## 先看這三段

- [原版 Gazebo 鍵盤操作](../shellbot-baseline/02-teleop-gazebo.mp4)。取自原始錄影的 Gazebo 視窗，保留原速。
- [Gazebo 步態前後並排](07-gazebo-walk-comparison.mp4)。看機身與紅綠座標軸的交點。左右皆下 0.05 m/s 前進指令 12 個模擬秒。左側已換成真值里程計，步態仍是舊版。
- [修正後從原點導向 (1, 0) m](08-goal-from-origin.mp4)。左側 RViz 顯示規劃路徑，右側 Gazebo 顯示機身。Gazebo Δx +0.925 m、Δy −0.006 m，move_base 回報成功，目標誤差 0.076 m。[同一目標的舊展示](../shellbot-baseline/03-navigation.mp4)。

## 測量

| 六足前進測試 | Gazebo 機身淨位移 | /odom 淨位移 |
|---|---:|---:|
| 原版 | 3.32 cm | 60.50 cm |
| 改用 Gazebo 回授，保留舊步態 | 1.30 cm | 1.32 cm |
| 修正步幅、軸向、擺腳目標與速度 | 46.29 cm | 46.34 cm |

每次都重新啟動模擬。以上是起點至終點的平面直線距離；完整 Gazebo world、重力、控制器和原本的腳底摩擦均有保留。錄影使用固定觀察相機。導航的數值測試由終端送出 map 座標的 move_base goal。

## 其餘影片

| 項目 | 修前與修後 |
|---|---|
| Docker 啟動 | [訓練入口與建置錯誤](01-docker-before-after.mp4)、[Python 修前與修改](04-ros-python-before-edit.mp4)、[重建結果](04-ros-python-after.mp4) |
| 地圖與 TF | [修前](05-before-map-teleop.mp4)、[修後](05-after-map.mp4)、[VS Code](05-map-edit.mp4) |
| 關節回授與里程計 | [Docker 實測](06-feedback-walk.mp4)、[VS Code](06-feedback-edit.mp4) |
| 步態與導航 | [步態實測](07-gait-motion.mp4)、[步態修改](07-gait-edit.mp4)、[導航參數修改](08-planner-edit.mp4) |
| 球型運動學 | [修前](02-sphere-before-rviz.mp4)、[保持與第二次閉合](02-sphere-hold-repeat-after-rviz.mp4)、[平滑轉場](03-sphere-transition-after-rviz.mp4)、[第二次閉合並排](02-second-close-comparison.mp4)。這組是 RViz 關節軌跡回放，另有下方 Gazebo 物理實驗。 |
| 球型程式 | [第一組修改](pair1-sphere-edit.mp4)、[第二組修改](pair2-sphere-edit.mp4) |

## Gazebo 球型循環

[修前完整錄影](09-before-gazebo-shell.mp4) · [修後完整錄影](09-after-gazebo-shell.mp4) · [第二次閉合並排，3 倍速](09-gazebo-second-close-comparison.mp4)

同一個 world，從站姿依序下 `shell`、`hexapod`、`shell`，每次間隔 23 個模擬秒。從 Gazebo 的實際關節角計算六片下殼的中心，每次列出偏差最大值。

| 保持時量測 | 修前水平誤差 | 修後水平誤差 | 修前角度誤差 | 修後角度誤差 |
|---|---:|---:|---:|---:|
| 第一次閉合 | 73.65 mm | 1.07 mm | 23.44° | 0.65° |
| 第二次閉合 | 289.45 mm | 1.04 mm | 36.38° | 0.58° |

修正版初始站姿與重新展開後的機身高度都是 0.165 m。原版重新展開時高度為 0.126 m。離線的 6 項運動學檢查在原版只通過 2 項，修正版在標準、兩種延遲和限速條件下每組都通過 6 項。

[重新操作與除錯練習](../../doc/shellbot-debug-workbook.md)

## 其他步態方向

[Gazebo 側移、後退與兩向旋轉](10-gait-directions.mp4)。每種指令送 5 個模擬秒，位移換算至該次起始機身座標。左右側移各 +14.5／−14.6 cm，後退 −12.7 cm，正負旋轉 +0.682／−0.666 rad。
