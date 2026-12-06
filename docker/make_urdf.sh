#!/bin/bash
# The example's xacro files use the pre-Jade un-prefixed syntax (<macro>, <box_inertia .../>)
# which Noetic's xacro no longer accepts. Patch a copy (upstream files untouched) and expand it
# once to /ws/flying_stereo_cam.urdf.
set -e
source /ws/devel/setup.bash
SRC=$(rospack find flying_gazebo_stereo_cam)/model
T=/ws/model_patched; rm -rf $T; mkdir -p $T; cp $SRC/*.xacro $SRC/*.gazebo $T/
sed -i 's|<robot>|<robot xmlns:xacro="http://www.ros.org/wiki/xacro">|; s|<macro |<xacro:macro |g; s|</macro>|</xacro:macro>|g; s|<\(box_inertia\|cylinder_inertia\|sphere_inertia\) |<xacro:\1 |g' $T/*.xacro $T/*.gazebo
sed -i "s|\$(find flying_gazebo_stereo_cam)/model|$T|g" $T/*.xacro
xacro $T/flying_stereo_cam.xacro > /ws/flying_stereo_cam.urdf
echo "generated /ws/flying_stereo_cam.urdf ($(grep -c '<link' /ws/flying_stereo_cam.urdf) links)"
