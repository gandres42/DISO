# DISO: Direct Imaging Sonar Odometry
![](img/1.gif)

Welcome to the **Direct Imaging Sonar Odometry (DISO)** system repository!

DISO is an advanced sonar odometry framework developed to enhance the accuracy and reliability of underwater navigation. It estimates the relative transformation between two sonar frames by minimizing aggregated sonar intensity errors at points with high intensity gradients. Key features include:
- **Diect Sonar Optimization**: Optimizes transformations between two sonar frames by minizing the overall acoustic intensity error.
- **Multi-sensor Window Optimization**: Optimizes transformations across multiple frames for robust trajectory estimation.
- **Data Association Strategy**: Efficiently matches corresponding sonar points to enhance accuracy.
- **Acoustic Intensity Outlier Rejection**: Filters out anomalous sonar readings for improved reliability.

## Linux Installation
DISO is a ROS 2 (ament_cmake) package. It depends on OpenCV 4, PCL, Eigen, fmt, g2o (`libg2o`) and Sophus, all of which can be installed with rosdep.

### DISO Installation
```bash
mkdir -p diso_ws/src
cd diso_ws/src
git clone https://github.com/SenseRoboticsLab/DISO.git
cd ..
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
ros2 launch direct_sonar_odometry aracati2017.launch.xml
```
You should have an RViz2 window jump out as follows:
![](img/2.png)

### Dataset Preparation
Thanks the authors of [Aracati2017](https://github.com/matheusbg8/aracati2017) dataset for releasing their data. We updated the plot function to visualize our results on the aerial images.

Download the bag file from [Aracati2017 google drive](https://drive.google.com/file/d/1dbpfd3jElTdHmnceKE5RL8hzU-BDYaW-/view?usp=sharing). It is a ROS 1 bag, so convert it to a ROS 2 bag first (for example with [rosbags](https://gitlab.com/ternaris/rosbags)), then play it while DISO is running:
```bash
pip install rosbags
rosbags-convert --src <aracati2017>.bag --dst aracati2017_ros2
ros2 bag play aracati2017_ros2
```
## Paper
For more information, please read our [paper](https://ieeexplore.ieee.org/document/10611064)

## Citation
```
@INPROCEEDINGS{10611064,
  author={Xu, Shida and Zhang, Kaicheng and Hong, Ziyang and Liu, Yuanchang and Wang, Sen},
  booktitle={2024 IEEE International Conference on Robotics and Automation (ICRA)}, 
  title={DISO: Direct Imaging Sonar Odometry}, 
  year={2024},
  pages={8573-8579},
  doi={10.1109/ICRA57147.2024.10611064}}

```

## License

DISO is released under a GPLv3 license. For commercial purposes of DISO , please contact: sen.wang@imperial.ac.uk