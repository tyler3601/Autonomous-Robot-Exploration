# Autonomous Robot Exploration

**Tyler Moran | Northwestern University | ME 450 Embedded Systems in Robotics**

## Overview

This project uses Nav2 and SLAM Toolbox to perform manual and
autonomous exploration of a simulated environment using the nubot robot.

## Build

From the workspace directory:

```bash
colcon build --symlink-install
source install/setup.bash
```

## Manual Exploration

Use:

```bash
ros2 launch nubot_nav manual_explore.launch.xml
```

Use the 2D Goal Pose tool in RViz to navigate the robot and explore
the environment.

Manual Video Demo:

https://github.com/user-attachments/assets/fc667075-1d81-411b-8e2f-2383263ea634


## Autonomous Exploration

```bash
ros2 launch nubot_nav explore.launch.xml
```

The explore node uses frontier-based exploration to autonomously
navigate and map the environment.

### Frontier Exploration Algorithm

The first step is to scan the entire occupancy grid to identify free cells
with at least one unknown neighboring cell. (These cells are considered
frontier cells.)

A breadth-first search algorithm, inspired by Keidar and Kaminka's
paper [Robot Exploration with Fast Frontier Detection: Theory and Experiments](https://u.cs.biu.ac.il/~kaminkg/Publications/papers/aamas12matan.pdf),
is then used to group neighboring frontier cells into distinct regions.
I used a marker in Rviz so that these can be visaulized.

Finally, the centroid of each region is calculated and the largest 
region is selected. I also filtered out small regions and goals
very close to the robot. At first I was selecting the frontier region that was 
closest but found better performance by selecting the region with 
with the most frontier points.

The goal pose is then sent to Nav2 and once the navigation finsishes, the process 
repeats using the new updated map.

Autonomous Video Demo:

https://github.com/user-attachments/assets/96febf20-8687-4c77-9627-09308cda032b








