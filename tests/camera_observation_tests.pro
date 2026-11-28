QT += core
CONFIG += console c++17
CONFIG -= app_bundle
TEMPLATE = app
TARGET = camera_observation_tests
SOURCES += camera_observation_tests.cpp
include(vision_dependencies.pri)
