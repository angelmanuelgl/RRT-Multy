QT += core gui opengl widgets openglwidgets

CONFIG += c++17

# Conserva la ubicacion de los datos sin depender del directorio de ejecucion.
DEFINES += RRT_PROJECT_DIR=\\\"$$PWD\\\"

# Ruta relativa hacia PQP dentro de third_party
PQP_ROOT = $$PWD/third_party/PQP
INCLUDEPATH += \
    $$PQP_ROOT \
    $$PWD/include

SOURCES += \
    $$PQP_ROOT/Build.cpp \
    $$PQP_ROOT/BV.cpp \
    $$PQP_ROOT/PQP.cpp \
    $$PQP_ROOT/TriDist.cpp \
    src/ORCA-VO/Orca.cpp \
    src/geometry/UtilsGeometry.cpp \
    src/geometry/PolygonGeometry.cpp \
    src/geometry/PQPCollision.cpp \
    src/main.cpp \
    src/ORCA-VO/VO.cpp \
    src/ORCA-VO/pruebas_rapido.cpp \
    src/draw/animmov.cpp \
    src/draw/auxDraw.cpp \
    src/RRT-multy/RRTPlanner.cpp \
    src/RRT-multy/VelocityIntegrator.cpp \
    src/widget/DemoScenario.cpp \
    src/widget/widget.cpp \
    src/widget/window.cpp

HEADERS += \
    include/ORCA-VO/Orca.h \
    include/ORCA-VO/VO.h \
    include/ORCA-VO/pruebas_rapido.h \
    include/core/logger.h \
    include/draw/animmov.h \
    include/draw/auxDraw.h \
    include/geometry/Obstacle.h \
    include/geometry/PolygonGeometry.h \
    include/geometry/PQPCollision.h \
    include/RRT-multy/IPlanner.h \
    include/RRT-multy/RRTPlanner.h \
    include/RRT-multy/VelocityIntegrator.h \
    include/geometry/UtilsGeometry.h \
    include/widget/Config.h \
    include/widget/DemoScenario.h \
    include/widget/widget.h \
    include/widget/window.h

DISTFILES += \
    README.md \
    Markdown.md \
    data/pruebaRRT/escenario0.in \
    data/pruebaRRT/obstaculos0.in \
    data/pruebaRRT/escenario1.in \
    data/pruebaRRT/obstaculos1.in \
    data/pruebaRRT/escenario2.in \
    data/pruebaRRT/obstaculos2.in \
    data/pruebaRRT/escenario3.in \
    data/pruebaRRT/obstaculos3.in \
    data/pruebaRRT/escenario4.in \
    data/pruebaRRT/obstaculos4.in \
    data/pruebaRRT/escenario5.in \
    data/pruebaRRT/obstaculos5.in \
    data/pruebaRRT/escenario6.in \
    data/pruebaRRT/obstaculos6.in \
    data/pruebaRRT/escenario7.in \
    data/pruebaRRT/obstaculos7.in \
    data/pruebaVO/poligonos.in \
    data/pruebaVO/escenario1_vo.in \
    data/pruebaVO/escenario2_vo.in \
    data/pruebaVO/escenario3_vo.in