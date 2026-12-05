机器人探索策略交接包

上传位置：将本目录中的 config、launch、models、scripts、worlds、results 和本说明直接放到仓库根目录。
基于 testing_evaluation 创建的 fuqing/frontier-search 分支使用本次文件；未列出的仓库现有文件保留，不要删除。
运行位置：克隆仓库后，在仓库根目录打开各个终端。
环境：Ubuntu 24.04 ARM64、ROS 2 Jazzy、Gazebo Harmonic。

终端1：
source /opt/ros/jazzy/setup.bash
ros2 launch ./launch/indoor.rotation_test.launch.py layout:=1

终端2：
source /opt/ros/jazzy/setup.bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:=$(pwd)/config/slam_rotation_test.yaml

终端3：
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true params_file:=$(pwd)/config/nav2.yaml

以上命令均在项目目录运行。确认小车出现，Nav2显示 Managed nodes are active。

终端4：
source /opt/ros/jazzy/setup.bash
python3 -u -m scripts.frontier_search --strategy nearest --rounds 100 --timeout 1200 --wall-timeout 3600 --results-dir "$HOME/Downloads/strategy_formal_layout1"

另一策略将 nearest 改为 most-visible，其余参数保持一致。

每次测试前：
停止探索、Nav2、SLAM和Gazebo，确认旧进程退出：
pgrep -af 'gz sim|gz-sim|indoor.rotation_test|frontier_search'
若有输出，确认并停止旧进程后再启动，避免连接旧世界。

只启动Gazebo后检查真实出生点：
timeout 2s gz topic -e -t /world/group6_indoor/dynamic_pose/info
junhui_robot应位于x=-3.5、y=-2.5，朝向约0。
随后启动SLAM、Nav2和探索，不要手动移动小车。

每种策略各测试3次，保留所有成功与失败结果。
出生点已发现红色正常，记录为0秒。
距离为/odom累计估计路程，不是Gazebo真实路程。
JSON记录仿真耗时、标记物接收时间和动作失败次数。

results/中仅收集strategy_formal_layout1目录及formal命名日志。
已确认的nearest首轮：成功，572.235秒，估计37.587862米。
结果有效性仍需逐次核对初始状态，失败记录不可删除。


本次整理范围：
仅包含12个当前运行所需的源码、模型、配置和场景文件，以及1份正式nearest结果JSON和对应日志。
未修改算法及运行配置；未包含旧before备份、早期调试配置和旧探索入口。
这是用于现有仓库的更新文件集合，不是清空仓库后重新替换整个项目。

已知限制：
当前启动文件仍会启动 scripts/ground_truth.py。
本机曾报告 ModuleNotFoundError: No module named 'gz'，真值节点可因此退出。
探索与本次mission_metrics使用/odom，不依赖该真值节点；本次路程不可称为真实路程。
组员环境需具备ROS/Gazebo及所需Python依赖；本次整理没有重新运行ROS仿真。
目前没有配套正式most-visible结果，重复对比仍待完成。
