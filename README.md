# Optimizer for Trajectories of Serial Manipulators

### Dependencies installation for new machines
```bash
sudo apt install ros-jazzy-eigen-stl-containers
rosdep update --rosdistro=$ROS_DISTRO
sudo apt-get update
rosdep install --from-paths src --ignore-src -r -y
sudo apt install ros-jazzy-pinocchio
```

### Add all subfolders to Python import
Open `~/.bashrc`:
```bash
nano ~/.bashrc
```
and add:
```bash
source /opt/ros/jazzy/setup.bash
for d in "$HOME/OTSM/src/my_code"/*/; do
    d="${d%/}"
    case "$(basename "$d")" in __pycache__|.*) continue ;; esac
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$d"
done
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$HOME/OTSM/src/my_code"
export PYTHONPATH="$PYTHONPATH:$HOME/OTSM/src"
export URDF=~/OTSM/src/fr5_full.urdf
export LIMITS=~/OTSM/src/frcobot_ros2/fairino5_v6_moveit2_config/config/joint_limits.yaml
```
Then reload it:
```bash
source ~/.bashrc
```

### Launching simulation environment
```bash
cd ROS2_BA
./run.sh
```

### Adding obstacles
```bash
python3 src/my_code/scenes/scene_loader.py stage_...
```

### OMPL planning
```bash
python3 src/my_code/OMPL_planning/plan_paths.py pick --n 10 --attempts 10
```

### Plotting OMPL planning
```bash
python3 src/my_code/OMPL_planning/plot_path.py latest --deg
```

### Creating B-splines
```bash
python3 src/my_code/b_splines/bspline_traj.py latest --safe $URDF $LIMITS
```

### Plotting B-splines
```bash
python3 src/my_code/b_splines/plot_traj.py latest --deg
```

### Optimization (New Terminal)
* **Create Virtual Environement:**
```bash
python3 -m venv --system-site-packages ~/nsga_venv
source ~/nsga_venv/bin/activate
python -m pip install pymoo "numpy<2"
```

* **Run a whole batch:**
```bash
python3 src/my_code/run_batch.py $URDF $LIMITS latest --pop 20 --gen 20 --kind positive
```

### Play the trajectory
```bash
python3 src/my_code/play.py
```

### Tests

### Test constraints checking
```bash
python3 src/my_code/Constraints/test_constraints.py $URDF $LIMITS "$(traj)"
```
### Test objective functions
* **Time:**
  ```bash
  python3 src/my_code/Objective_Functions/test_f1.py "$(traj)"
  ```
* **Energy:**
  ```bash
  python3 src/my_code/Objective_Functions/test_f2.py ~/ROS2_BA/src/frcobot_ros2/fairino_description/urdf/fairino5_v6.urdf "$(traj)"
  ```
* **Jerk:**
  ```bash
  python3 src/my_code/Objective_Functions/test_f3.py "$(traj)"
  ```

### Test evaluate function
```bash
python3 src/my_code/Evaluation/test_evaluate.py $URDF $LIMITS "$(traj)"
```
* **Run:**
```bash
python src/my_code/Optimization/run_nsga2.py $URDF $LIMITS "$(traj)" --pop 20 --gen 20
```