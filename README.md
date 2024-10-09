# indigo

A GUI-based C++ library for Robot Control

![gui](indigo_image.png)

## Main Dependencies
1. [ImGUI] (https://github.com/ocornut/imgui)
2. [UR_RTDE](https://sdurobotics.gitlab.io/ur_rtde/)
3. [ENET](http://enet.bespin.org/Installation.html)
4. [MuJoCo](https://mujoco.org/)
5. [spdlog] (https://github.com/gabime/spdlog)
6. [flatbuffer] (https://github.com/google/flatbuffers)

The program is tested on Unbutu Linux
## Install 
1. Install dependencies
Install UR_RTDE following [instructions](https://sdurobotics.gitlab.io/ur_rtde/installation/installation.html) for Linux/Ubuntu. 
Install ENET following [instruction](http://enet.bespin.org/Installation.html).
Install MuJoCo using github [releases] (https://github.com/google-deepmind/mujoco). Currently we are using `3.1.6` as in `build.sh` script. 
Intall spdlog compiled version following [instruction] (https://github.com/gabime/spdlog).

2. Clone the repo with submodules,
```
git clone https://github.com/JohnsonLabJanelia/indigo.git
cd indigo
git submodule update --init --recursive
```

3. Build the program,
```
./build.sh
```
The build script assuming MuJoCo is located at `$HOME/build/mujoco-3.1.6`, if you installed MuJoCo in a different folder, please update `DIR_MUJOCO` variable. 

Note, int the `build.sh` script, line 5-11 is comment out for fast building. If it is your first time building the program, or `ImGUI` needs rebuild, please uncomment line 5-11. 

The program is saved to `./targets/indigo`

4. To run the program without building, use `./run.sh`
