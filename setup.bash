source /opt/ros/jazzy/setup.bash
source $HOME/ros2/ros2_sim_trial/install/setup.bash
export GZ_SIM_RESOURCE_PATH=$HOME/ros2/ros2_sim_trial/src/vehicle_simulator/models:$GZ_SIM_RESOURCE_PATH

ros2 daemon start
