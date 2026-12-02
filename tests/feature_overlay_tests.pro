QT += core gui widgets network printsupport
CONFIG += console c++17
CONFIG -= app_bundle
TEMPLATE = app
TARGET = feature_overlay_tests
SOURCES += feature_overlay_tests.cpp ../relay_station.cpp ../relay_core.cpp ../relay_runtime.cpp ../qcustomplot.cpp
HEADERS += ../relay_station.h ../relay_runtime.h ../qcustomplot.h ../camera_observation.h ../motion_depth.h
FORMS += ../relay_station.ui
RESOURCES += ../relay_station.qrc
include(vision_dependencies.pri)
