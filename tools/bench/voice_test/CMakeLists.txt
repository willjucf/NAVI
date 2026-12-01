# Voice test for the speaker on the aux board (IO5).
#
#   python3 make_voice.py "your sentence"   # optional, changes the clip
#   idf.py set-target esp32
#   idf.py build flash monitor

cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(voice_test)
