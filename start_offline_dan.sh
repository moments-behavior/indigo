# create network container
docker network create --subnet=192.168.56.0/24 ursim_net
docker run --rm -it -v "${HOME}/programs:/ursim/programs" --net ursim_net --ip 192.168.56.101 -e ROBOT_MODEL=UR5 universalrobots/ursim_e-series 
