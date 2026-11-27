# Usage
## 1. Required Libraries 
* vtk (A dependency library for PCL installation, need to check Qt during compilation)
* PCL

## 2. Prerequisites
It might be due to some incorrect settings in my publish/subscribe configurations. Using ROS2's default FastDDS causes significant lag during program execution. The reason hasn't been identified yet. Please follow the steps below to change the DDS to cyclonedds.

### 2.1 Install cyclonedds
```
sudo apt install ros-humble-rmw-cyclonedds-cpp
```

### 2.2 Change default DDS
```
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc
source ~/.bashrc
```

### 2.3 Verify the change
```
ros2 doctor --report | grep "RMW middleware"
```
If the output shows rmw_cyclonedds_cpp, the modification is successful.

## 3. Running the Code
### 3.1 Launch Rviz
```
ros2 launch ego_planner rviz.launch.py 
```
### 3.2 Run the planning program
Open a new terminal and execute:
* Single drone
```
ros2 launch ego_planner single_run_in_sim.launch.py 
```
* swarm
```
ros2 launch ego_planner swarm.launch.py 
```
* large swarm
```
ros2 launch ego_planner swarm_large.launch.py  
```
* Additional parameters (optional):
    * use_mockamap:Map generation method. Default: False (uses Random Forest), True uses mockamap.
    * use_dynamic:Whether to consider dynamics. Default: False (disabled), True enables dynamics.
```
ros2 launch ego_planner single_run_in_sim.launch.py use_mockamap:=True use_dynamic:=False
```
# 使用方法
## 1. 需要的库 
* vtk(是安装PCL的依赖库，编译时需要勾选Qt)
* PCL

## 2. 前置条件
可能是我一些发布订阅的设置写的不太对，使用ROS2默认的FastDDS会导致程序运行很卡，目前还没找到原因，所以请按照下述方法将DDS修改为cyclonedds

### 2.1 安装cyclonedds
```
sudo apt install ros-humble-rmw-cyclonedds-cpp
```

### 2.2 修改默认的DDS
```
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc
source ~/.bashrc
```

### 2.3 检查是否修改成功
```
ros2 doctor --report | grep "RMW middleware"
```
输出显示rmw_cyclonedds_cpp则说明修改成功

## 3. 代码运行
### 3.1 运行Rviz
```
ros2 launch ego_planner rviz.launch.py 
```
### 3.2 运行规划程序
新开一个终端，输入以下指令
* 单机
```
ros2 launch ego_planner single_run_in_sim.launch.py 
```
* swarm
```
ros2 launch ego_planner swarm.launch.py 
```
* large swarm
```
ros2 launch ego_planner swarm_large.launch.py  
```
* 附加参数，可以选择地图生成模式以及是否考虑动力学
    * use_mockamap:地图生成方式，默认为False，False时使用Random Forest, True时使用mockamap
    * use_dynamic:是否考虑动力学，默认为False, False时不考虑, True时考虑
```
ros2 launch ego_planner single_run_in_sim.launch.py use_mockamap:=True use_dynamic:=False
```
## Fixed-goal PX4 execution

`optimization/fixed_terminal` defaults to `false`, preserving the free-end
receding-horizon planner. A complete fixed-goal executor can enable it to
freeze the final cubic control points. The manager applies the requested
terminal position/velocity and zero acceleration before rebound optimization,
reapplies that boundary after time reparameterization, and checks the complete
curve (including its endpoint) for occupancy before publication. No published
curve is modified by the executor. Occupied fixed goals are rejected.

`planning/cancel` (`std_msgs/msg/Empty`, reliable, volatile) clears the active
planner target and returns to `WAIT_TARGET` (or `INIT` before odometry). The
flight manager should cancel its execution lease and hold/land independently;
this notification only stops planning and never commands the flight controller.

Native terminal and complete-collision tests require only C++17 and Eigen3:

```bash
cmake -S src/planner/bspline_opt -B build/terminal_core \
  -DBSPLINE_TERMINAL_CORE_ONLY=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/terminal_core -j2
ctest --test-dir build/terminal_core --output-on-failure
```

Full ROS 2 optimizer, cancellation transport and hardware behavior require
validation in the deployment environment.

Fixed-goal validation reports `outside_map`, `occupied` or `inflation_only`,
with goal/vehicle coordinates, raw/inflated voxel values and map bounds.
Invalid targets return to waiting immediately instead of repeatedly running
the optimizer. `planning/rejected_goal` (`geometry_msgs/msg/PoseStamped`,
reliable/volatile) echoes the original request unchanged, so an owner can
match its timestamp, frame and position before cancelling an execution lease.
The map startup log prints effective dimensions, resolution and quantized
inflation extent; invalid base geometry fails explicitly at startup.
