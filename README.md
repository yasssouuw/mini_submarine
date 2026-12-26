# Robot de détection et de localisation des fuites dans les conduites 🤖
Simulation ROS 2 Jazzy + Gazebo Harmonic d'un robot d'inspection de canalisations.

## Lancer
Placer ce dossier dans `~/mini_sub_sim_ws/src/`, puis :

    cd ~/mini_sub_sim_ws
    source /opt/ros/jazzy/setup.bash
    colcon build
    source install/setup.bash
    ros2 launch mini_submarine simulation.launch.py

Les signaux acoustiques sont synthétiques.
