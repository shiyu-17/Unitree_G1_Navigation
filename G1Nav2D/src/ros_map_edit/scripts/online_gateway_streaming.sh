#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

env -u http_proxy -u https_proxy -u HTTP_PROXY -u HTTPS_PROXY -u ALL_PROXY -u all_proxy \
MODELSCOPE_CACHE="$PWD/models/modelscope_cache" \
HF_HOME="$PWD/models/huggingface_cache" \
A1_YOLO_POSE_MODEL="$PWD/models/yolo/yolov8n-pose.pt" \
FUNASR_STREAMING_MODEL=paraformer-zh-streaming \
FUNASR_STREAMING_CHUNK_SIZE=0,10,5 \
FUNASR_ENCODER_LOOK_BACK=4 \
FUNASR_DECODER_LOOK_BACK=1 \
A1_INTENT_ENV=a1_pipeline A1_YOLO_ENV=a1_pipeline \
conda run --no-capture-output -n a1_pipeline python online_camera_deployment/online_gateway_streaming.py \
  --camera http://10.113.54.197:18081/latest.jpg \
  --audio-stream-url http://10.113.54.197:18081/audio.pcm \
  --sample-rate 16000 \
  --asr-chunk-ms 600 \
  --public-host 219.223.206.35 \
  --port 18080 \
  --a2-scp-target unitree@192.168.1.118:/home/unitree/Unitree_G1_Navigation/submit.json \
  --speech-rms-threshold 80 \
  --speech-peak-threshold 300 \
  --speech-end-silence-ms 700 \
  --wake-on-recognized-task \
  --profile