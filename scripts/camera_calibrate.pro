QT += core
CONFIG += console c++17
CONFIG -= app_bundle
TEMPLATE = app
TARGET = camera_calibrate
SOURCES += camera_calibrate.cpp
include(../tests/vision_dependencies.pri)
