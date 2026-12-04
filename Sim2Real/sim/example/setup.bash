#!/usr/bin/env bash
# 在每个启动终端 source 本文件，让识别进程使用随包提供的固定模型缓存。
X02_EXAMPLE_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export X02_REPOSITORY_ROOT="$(dirname "$X02_EXAMPLE_ROOT")"
export HF_HUB_CACHE="$X02_EXAMPLE_ROOT/dependencies/huggingface/hub"
export HF_HUB_OFFLINE=1
export TRANSFORMERS_OFFLINE=1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-70}
export X02_SIM_DOMAIN_ID=${X02_SIM_DOMAIN_ID:-$ROS_DOMAIN_ID}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${X02_DDS_CONFIG:-$X02_EXAMPLE_ROOT/dds/cyclonedds.xml}"
export ROS_LOCALHOST_ONLY=0
