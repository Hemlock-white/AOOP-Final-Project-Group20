# ShellBot baseline 重現步驟

我用 Ubuntu 20.04 WSL、ROS Noetic 和 Gazebo 11 重現舊版。原 repo 的程式沒改。我在 catkin 副本把 `map.yaml` 的舊路徑 `/home/hp/map.pgm` 改成 `map.pgm`，並補回舊版的固定 `map → odom`。環境補了導航套件和 SciPy，腿部控制器從 `ros-noetic-effort-controllers` 套件解壓後載入。錄影用 Xvfb，自己跑可以直接用 WSLg。

1. 在 Ubuntu 20.04 準備 ROS Noetic、Gazebo 11 和下列套件。已有的可以跳過。

   ```bash
   sudo apt install ros-noetic-move-base ros-noetic-map-server \
     ros-noetic-fake-localization ros-noetic-effort-controllers python3-scipy
   ```

2. 在 repo 根目錄執行以下指令。記下印出的 workspace 路徑，後面會用到。

   ```bash
   source /opt/ros/noetic/setup.bash
   ws=$(mktemp -d /var/tmp/shellbot-baseline.XXXXXX)
   mkdir -p "$ws/src"
   git archive 70d117efdf40 shellbot_pkg nav_pkg | tar -x -C "$ws/src/"
   sed -i 's|^image: /home/hp/map.pgm$|image: map.pgm|' "$ws/src/nav_pkg/maps/map.yaml"
   cd "$ws"
   catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
   echo "$ws"
   ```

3. 在同一個 terminal 建一個臨時 launch，把固定 TF 和模擬一起啟動。等 Gazebo、RViz 和控制器都載入。

   ```bash
   source "$ws/devel/setup.bash"
   cat > "$ws/baseline.launch" <<'LAUNCH'
   <launch>
     <include file="$(find shellbot_pkg)/launch/simulation.launch"/>
     <node pkg="tf" type="static_transform_publisher" name="historical_map_to_odom"
           args="0 0 0.2 0 0 0 map odom 10"/>
   </launch>
   LAUNCH
   roslaunch "$ws/baseline.launch"
   ```

4. 另開一個 Ubuntu 20.04 terminal。把下方的路徑換成第 2 步印出的路徑。啟動 teleop，按幾次 `8` 前進，按 `5` 停止，再按 `Esc` 退出。 [只看 Gazebo 的錄影（47 秒）](02-teleop-gazebo.mp4)

   ```bash
   source /var/tmp/shellbot-baseline.XXXXXX/devel/setup.bash
   roslaunch shellbot_pkg teleop_key.launch
   ```

5. 回第一個 terminal 按 Ctrl+C，再跑一次 `roslaunch "$ws/baseline.launch"`，讓里程計從零開始。等兩個視窗載入後，在第二個 terminal 執行：

   ```bash
   roslaunch nav_pkg init_pose.launch
   ```

6. 在 RViz 確認 Fixed Frame 是 `map`。點 **2D Nav Goal**，在空曠處選一個離開場位置約 1 m 的點，按住左鍵拖曳箭頭設定方向。放開後觀察 RViz 的路徑和 Gazebo 的機身位置。
