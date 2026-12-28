#!/bin/bash

ros2 run depth_image_proc point_cloud_xyzrgb_node --ros-args \
    -r depth_registered/image_rect:=/oak/stereo/image_rect \
    -r rgb/image_rect_color:=/oak/rgb/image_rect \
    -r rgb/camera_info:=/oak/rgb/camera_info \
    -r points:=/oak/points \
    -p use_sim_time:=true