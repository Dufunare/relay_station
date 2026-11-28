isEmpty(OPENCV_ROOT): OPENCV_ROOT = D:/Environments/opencv-4.12.0
INCLUDEPATH += $$OPENCV_ROOT/build/include
LIBS += -L$$OPENCV_ROOT/build/x64/vc16/lib -lopencv_world4120
