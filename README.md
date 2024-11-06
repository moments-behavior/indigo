# indigo


A GUI-based C++ library for Robot Control

Contact [Jinyao Yan](yanj11@janelia.hhmi.org) if you have questions about the software



![gui](indigo_image.png)


## Video demo 
Please see this [link](https://youtu.be/AZHLENUmE8U) for a video demo of the app. 

## Main Dependencies
1. [ImGUI](https://github.com/ocornut/imgui)
2. [UR_RTDE](https://sdurobotics.gitlab.io/ur_rtde/)
3. [ENET](http://enet.bespin.org/Installation.html)
4. [MuJoCo](https://mujoco.org/)
5. [spdlog](https://github.com/gabime/spdlog)
6. [flatbuffer](https://github.com/google/flatbuffers)


The program is tested on Ubuntu Linux.
## Installation
### Install dependencies
1. Install UR_RTDE following [instruction](https://sdurobotics.gitlab.io/ur_rtde/installation/installation.html) for Linux/Ubuntu.
2. Install ENET following [instruction](http://enet.bespin.org/Installation.html).
3. Install MuJoCo using github [releases](https://github.com/google-deepmind/mujoco). Currently we are using `3.1.6` as in `build.sh` script.
4. Install spdlog compiled version following [instruction](https://github.com/gabime/spdlog).


### Clone the repo with submodules
The repo uses git large file storage for managing mesh objects. Before cloning the repo, make sure you have it [installed](https://git-lfs.com/). Otherwise, mesh objects like `.obj` in the assets folder won't be properly downloaded. 


```
git clone https://github.com/JohnsonLabJanelia/indigo.git
cd indigo
git submodule update --init --recursive
```


### Build the program
```
./build.sh
```
The build script assumes MuJoCo is located at `$HOME/build/mujoco-3.1.6`, if you installed MuJoCo in a different folder, please update the `DIR_MUJOCO` variable.


Note, in the `build.sh` script, line 5-11 is commented out for fast building. If it is your first time building the program, or `ImGUI` needs to be rebuilt, please uncomment line 5-11.


Once successfully compiled, the application can be found `./targets/indigo`.


### To run the program after building
```
./run.sh
```


The first time the program runs, it will create a root folder in the home directory `~/indigo_data`, and 3 sub-directories. `~/indigo_data/curriculum` will store saved curriculum binary files. A daily log is saved to `~/indigo_data/logs` for cross reference. The `~/indigo_data/programs` is mapped to a docker image for offline simulator UR Robots. UR Robot's scripts and installation files will be saved to this folder. Please copy `./programs/*` to folder `~/indigo_data/programs`. An offset of 245mm is used for the Robotiq gripper.


## Use the program
To use it with real robots, the program assumes the Universal Robots are in remote mode and are connected through the Internet to the computer box with ip 192.168.20.30, 192.168.20.31, 192.168.20.32. Please refer to the robot manual for instructions. 


To use it with offline simulators, please install docker, and run docker commands as in the `start_offline_robots.sh`. The ip for offline robots are 192.168.56.103, 192.168.56.102, 192.168.56.101, which are set when starting docker. One still needs to put the robots in offline mode with a simulator through the virtual tablets.

## Contribute

Please open an issue for bug fix or feature request. If you wish to make changes to the source code, you can fork the repo. To contribute to the project, please create a [pull request](https://docs.github.com/en/pull-requests/collaborating-with-pull-requests/proposing-changes-to-your-work-with-pull-requests/creating-a-pull-request).
