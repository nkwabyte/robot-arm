# FEF-AI 4SD - ESP32-S3-CAM as a USB (UVC) webcam for the Raspberry Pi 5.
# Build: idf.py set-target esp32s3 && idf.py build   (ESP-IDF >= 5.1; see README.md)
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(fef_uvc_cam)
