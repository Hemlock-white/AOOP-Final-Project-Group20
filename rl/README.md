# RL navigation for the hexapod (work package D)

PPO learns body velocity commands (`/cmd_vel`: vx, vy, wz) for the existing tripod gait. It learns in a fast 2D
surrogate fitted to Gazebo and is then run in Gazebo next to move_base. It does not learn joint control.

```
rl/
  shellbot_rl/     package: obs, maps, robot, policies (pure numpy, also used by the ROS node in the container)
                   env (gymnasium), evaluate, export (torch / SB3); data/ = copy of nav_pkg/maps
  tests/           pytest unit tests
  train_bundle/    self-contained training: run.sh, train.py, hf_upload.py, requirements.txt, make_tar.sh
  eval/            fixed tasks, surrogate evaluation on them, Gazebo logs, tables.py
  measurements/    Gazebo response of the gait to /cmd_vel (shellbot_pkg/test/sim/cmd_probe.py)
  results/         the exported actor and logs of the brev run (checkpoints are on Hugging Face only)
```

## Local setup and tests
```bash
cd rl && uv venv --python 3.11 .venv
uv pip install --python .venv/bin/python --index-url https://pypi.org/simple \
  --extra-index-url https://download.pytorch.org/whl/cpu --index-strategy first-index \
  torch "stable-baselines3>=2.3,<2.5" "gymnasium>=0.29,<1.1" huggingface_hub numpy scipy pytest
env -u PYTHONPATH .venv/bin/python -m pytest -q tests      # ROS on PYTHONPATH breaks pytest plugins
```

## Training (any CPU machine)
```bash
train_bundle/make_tar.sh /tmp/bundle.tgz             # copy it to the machine and unpack
HF_REPO=<user>/shellbot-rl HF_TOKEN_FILE=~/.hf_token RUN_NAME=ppo1 N_ENVS=32 MAX_MIN=100 ./train_bundle/run.sh
```
`run.sh` installs a venv (CPU torch), trains, uploads to a private HF model repo every 20 min and at the end, and
exits non-zero if training or the verified upload fails. Laptop smoke run: `N_ENVS=2 TOTAL_STEPS=20000
SKIP_INSTALL=1 EXTRA_ARGS="--n-steps 256 --batch-size 512"`.

## Gazebo (container)
```bash
docker cp rl/shellbot_rl <container>:/opt/rl/shellbot_rl
docker cp rl/results/ppo_brev_cpu32/policy_actor.npz <container>:/opt/rl/policies/ppo_brev.npz
roslaunch shellbot_pkg rl_nav.launch policy:=/opt/rl/policies/ppo_brev.npz
python3 shellbot_pkg/test/sim/nav_compare.py rl /opt/rl/tasks.json /tmp/rl.jsonl /opt/rl
# move_base: roslaunch shellbot_pkg autonomous.launch hide_gazebo:=true rviz:=false auto_switch:=false use_imu:=false
#            [shellbot_pkg/test/sim/movebase_tuned.sh]  then nav_compare.py movebase ...
```
