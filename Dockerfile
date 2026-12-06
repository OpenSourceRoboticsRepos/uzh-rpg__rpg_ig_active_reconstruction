# ig_active_reconstruction (ICRA 2016, Isler et al.) - information-gain based next-best-view
# planning for volumetric (OctoMap) 3D reconstruction, with the Gazebo "flying stereo camera"
# example around the Stanford bunny.  Original code: Ubuntu 14.04 / ROS Indigo; here ROS Noetic
# (Gazebo 11, PCL 1.10, OctoMap 1.9) on Ubuntu 20.04, CPU only (software GL for the cameras).
#
# Build:
#   docker build --progress=plain -t osrr/uzh-rpg__rpg_ig_active_reconstruction:demo .
#
# Run the headless demo (gzserver, no RViz): for each IG formulation the whole stack is
# restarted, the planner selects N next-best views from the 48-view dome, and
# docker/eval_completeness.py measures surface coverage of the bunny (ground-truth mesh
# vertices within 1.5 voxels of an occupied voxel) after every view:
#   docker run --rm --name osrr_igar -e ROS_DOMAIN_ID=266 \
#       osrr/uzh-rpg__rpg_ig_active_reconstruction:demo
#   # options (env): IGS="OcclusionAwareIg UnobservedVoxelIg ..." MAX_CALLS=10
#   #   ROS_MASTER_PORT (default 11300+ROS_DOMAIN_ID), GAZEBO_PORT (default 11345+ROS_DOMAIN_ID)
#   # results: /results/<ig>.csv inside the container (mount -v $PWD/out:/results to keep)
#
# Ends with "[demo] RESULT: PASS" if every IG run produced >= 3 views and coverage grew.

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-catkin-tools git \
        python3-numpy python3-scipy psmisc \
    && rm -rf /var/lib/apt/lists/*

# copy the catkin packages first so that edits in docker/ do not trigger a rebuild
# The code uses the pre-1.8 OctoMap node API (node->getChild(), AbstractOcTreeNode::setValue);
# OctoMap >= 1.8 (the base image has Ubuntu liboctomap 1.9) moved child management into the tree
# -> build 1.7.2 (era of Indigo/Jade) into /usr/local and point octomap_DIR at it.
RUN git clone --depth 1 -b v1.7.2 https://github.com/OctoMap/octomap.git /tmp/octomap \
    && cmake -S /tmp/octomap/octomap -B /tmp/octomap/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
    && cmake --build /tmp/octomap/build -j3 && cmake --install /tmp/octomap/build && rm -rf /tmp/octomap && ldconfig

COPY movements /ws/src/rpg_ig_active_reconstruction/movements
COPY ig_active_reconstruction /ws/src/rpg_ig_active_reconstruction/ig_active_reconstruction
COPY ig_active_reconstruction_msgs /ws/src/rpg_ig_active_reconstruction/ig_active_reconstruction_msgs
COPY ig_active_reconstruction_ros /ws/src/rpg_ig_active_reconstruction/ig_active_reconstruction_ros
COPY ig_active_reconstruction_octomap /ws/src/rpg_ig_active_reconstruction/ig_active_reconstruction_octomap
COPY example /ws/src/rpg_ig_active_reconstruction/example
WORKDIR /ws
# upstream does list(APPEND CMAKE_CXX_FLAGS "-std=c++11 ...") (breaks if CMAKE_CXX_FLAGS is set);
# PCL 1.10 needs C++14 -> put it in CMAKE_CXX_FLAGS_RELEASE, which comes later on the command line.
# Silence the extensive deprecation noise of PCL/Boost.
RUN . /opt/ros/noetic/setup.sh && catkin config --extend /opt/ros/noetic \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -Doctomap_DIR=/usr/local/share/octomap -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -std=c++14 -w" \
    && catkin build -j3 --no-status --summarize

# gzserver needs an X display for OGRE camera rendering (no GPU here: Mesa llvmpipe under Xvfb)
RUN apt-get update && apt-get install -y --no-install-recommends xvfb && rm -rf /var/lib/apt/lists/*
COPY docker /ws/src/rpg_ig_active_reconstruction/docker
RUN chmod +x /ws/src/rpg_ig_active_reconstruction/docker/*.sh /ws/src/rpg_ig_active_reconstruction/docker/*.py \
    && /ws/src/rpg_ig_active_reconstruction/docker/make_urdf.sh
ENV GAZEBO_MODEL_PATH=/ws/src/rpg_ig_active_reconstruction/example/flying_gazebo_stereo_cam/model \
    LIBGL_ALWAYS_SOFTWARE=1
CMD ["/ws/src/rpg_ig_active_reconstruction/docker/run_demo.sh"]
