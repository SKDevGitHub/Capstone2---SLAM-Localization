#!/bin/bash

# Create directory, copy files, and fix timestamps with a single password prompt
tar czf - -C unitree_lidar_streamer \
  Livox-SDK2 \
  CMakeLists.txt \
  config_pc2_to_mid360.json \
  LidarStreamer.h \
  main.cpp | \
  ssh unitree@192.168.0.66 \
    'mkdir -p /home/unitree/unitree_lidar_streamer && \
     cd /home/unitree/unitree_lidar_streamer && \
     tar xzf - && \
     cd build && \
     cmake .. && \
     make'