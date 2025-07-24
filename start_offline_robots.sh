# create network container
docker network create --subnet=192.168.56.0/24 ursim_net

docker run --rm -it -v "${HOME}/indigo_data/programs:/ursim/programs" --net ursim_net --ip 192.168.56.103 -e ROBOT_MODEL=UR10 universalrobots/ursim_e-series
docker run --rm -it -v "${HOME}/indigo_data/programs:/ursim/programs" --net ursim_net --ip 192.168.56.102 -e ROBOT_MODEL=UR10 universalrobots/ursim_e-series
docker run --rm -it -v "${HOME}/indigo_data/programs:/ursim/programs" --net ursim_net --ip 192.168.56.101 -e ROBOT_MODEL=UR10 universalrobots/ursim_e-series

# for test rig
docker run --rm -it -v "${HOME}/indigo_data/programs:/ursim/programs" --net ursim_net --ip 192.168.56.104 -e ROBOT_MODEL=UR3 universalrobots/ursim_e-series
