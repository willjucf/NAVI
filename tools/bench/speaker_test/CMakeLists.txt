# Bench test for the speaker on the aux board (amplifier input on IO5).
#
# Build with:
#   idf.py set-target esp32
#   idf.py build flash monitor

cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(speaker_test)
