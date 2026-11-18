QT += core gui opengl widgets openglwidgets

CONFIG += c++17

# amgl // visual // Conserva la ubicacion de los datos sin depender del directorio de ejecucion.
DEFINES += RRT_PROJECT_DIR=\\\"$$PWD\\\"


# para incluir PQP
# PQP_ROOT = /home/angelgl/PQP
# LIBS += $$PQP_ROOT/lib/libPQP.a
# PRE_TARGETDEPS += $$PQP_ROOT/lib/libPQP.a
# INCLUDEPATH += $$PQP_ROOT/src

# RUTA RELATIVA (REQUIERE /third_party/PQP )
PQP_ROOT = third_party/PQP
INCLUDEPATH += $$PQP_ROOT
SOURCES += \
    $$PQP_ROOT/Build.cpp \
    $$PQP_ROOT/BV.cpp \
    $$PQP_ROOT/PQP.cpp \
    $$PQP_ROOT/TriDist.cpp \
    src/VO.cpp \
    src/pruebas_rapido.cpp

DISTFILES += \
    .gitignore \
    README.md \
    Markdown.md \
    data/escenario1.in \
    data/obstaculos1.in \
    data/escenario2.in \
    data/obstaculos2.in \
    data/escenario3.in \
    data/obstaculos3.in \
    data/escenario5.in \
    data/obstaculos5.in \
    data/escenario6.in \
    data/obstaculos6.in \
    data/escenario7.in \
    data/obstaculos7.in \
    data/dataprueba/poligonos.in \
    data/dataprueba/escenario1_vo.in \
    data/dataprueba/escenario2_vo.in \
    data/dataprueba/escenario3_vo.in


INCLUDEPATH += include
SOURCES += \
    src/DemoScenario.cpp \
    src/PQPCollision.cpp \
    src/PolygonGeometry.cpp \
    src/main.cpp \
    src/widget.cpp \
    src/window.cpp \
    src/RRTPlanner.cpp \
    src/VelocityIntegrator.cpp \
    src/auxDraw.cpp \
    src/animmov.cpp \



HEADERS += \
    include/DemoScenario.h \
    include/IPlanner.h \
    include/Obstacle.h \
    include/PQPCollision.h \
    include/PolygonGeometry.h \
    include/logger.h \
    include/widget.h \
    include/window.h \
    include/Config.h \
    include/RRTPlanner.h \
    include/VelocityIntegrator.h \
    include/auxDraw.h \
    include/animmov.h \
    include/VO.h \
    include/pruebas_rapido.h
