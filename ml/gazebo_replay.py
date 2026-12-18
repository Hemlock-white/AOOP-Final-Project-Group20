"""Bridge to Gazebo (proposal 5.4). Needs ROS + autonomous.launch running.

    rosrun / python3 ml/gazebo_replay.py --map test:7 --method bc

1. take the method's 2D rollout (list of cells + modes)
2. split it into segments of constant mode
3. for each segment: publish /desired_mode, wait for shell_state.settled,
   send the segment end as a move_base goal (map frame = cell * cell_size
   + origin), wait for the result
4. log Gazebo time and ground-truth path; compare with the 2D prediction
"""


def segments(states):
    raise NotImplementedError


def main():
    raise NotImplementedError


if __name__ == "__main__":
    main()
