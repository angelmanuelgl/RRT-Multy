#pragma once

// #include "IPlanner.h" //clase general // aqui esta el RTT
#include "VelocityIntegrator.h"
#include "animmov.h"
#include "Obstacle.h"

#include "widget.h"
#include "RRTPlanner.h"
#include "auxDraw.h"

#include "logger.h"

#include <QOpenGLFunctions>
#include <QComboBox>
#include <QFrame>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QPushButton>
#include <QResizeEvent>
#include <QShortcut>
#include <QKeySequence>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QtMath>
#include <cmath>
#include <QPainter>
#include <algorithm>
#include <cstddef>
#include <exception>
#include <QTextStream>
#include <tuple>
#include <utility>

#include <QElapsedTimer>
#include <QPoint>
#include <QTimer>
#include <memory>

class QComboBox;
class QFrame;
class QLabel;
class QKeyEvent;
class QMouseEvent;
class QPushButton;
class QResizeEvent;
class QWheelEvent;


//RRTWidget hereda QOpenGLWidget
class RRTWidget : public QOpenGLWidget {
    Q_OBJECT
public:
    static constexpr int defaultGrowIntervalMs = 30;
    static constexpr float eulerStepSeconds = 0.1f;
    RRTWidget(QWidget *parent = nullptr);//constructor, inicializa los graficos, el arbol y el temporizador
    void setPlanner(std::shared_ptr<IPlanner> planner);
    //QPointF ReadOriginTreePos() const {return QPointF(originX, originY, originTH);}
    //QPointF ReadGoalTreePos() const {return QPointF(goalX, goalY, goalTH);}
    int ReadTimeGrow() const{return timeGrowMs_;}

    // amgl // obstauclos
    void SetObstacles(const std::vector<PolygonObstacle>& obstacles);


    // amgl // visual // Detiene la planificacion y congela su analisis
    void StopPlanning();

    void OriginTreeWithRadii(std::vector<float>& x, std::vector<float>& y,
                             std::vector<float>& th, int Nrobots,
                             const std::vector<float>& radios);
    void GoalTreeWithRadii(std::vector<float>& x, std::vector<float>& y,
                           std::vector<float>& th, int Nrobots,
                           const std::vector<float>& radios);

    bool ActiveEuler=false;

public slots:
    void OriginTree(std::vector<float>& x, std::vector<float>& y, std::vector<float>& th,int Nrobots, float radio);
    void GoalTree(std::vector<float>& x, std::vector<float>& y, std::vector<float>& th,int Nrobots, float radio);
    void computeVelocities(float Tau, int Nrobots);
    void VelocitiesRobots(std::vector<float>& Vx, std::vector<float>& Vy, std::vector<float>& Wang, int Nrobots);//new
    void DrawMyNodes(bool All, bool FinalPath);
    void DistanceToTheGoal(float distance);
    void ParamsTreeRRT(float Step, int MaximalNodes);
    void SetTimeGrow(int Tgrow);
    void EulerMult(float DeltaT);//new

protected:
    void initializeGL() override;//se llama una sola vez para configurar el opengl
    void paintGL() override;//se dibuja todo (arbol, meta origen y camino final)
    void resizeGL(int w, int h) override;//ajuste de vista al cambiar el tamaño de ventana

    // amgl // INTERACTUAR

    // reajustas
    void resizeEvent(QResizeEvent *event) override;

    // zoom mediante la rueda del raton
    void wheelEvent(QWheelEvent *event) override;

    // atajos de teclado para pausa, paso y zoom
    void keyPressEvent(QKeyEvent *event) override;

    // inicia el desplazamiento de camara mediante arrastre
    void mousePressEvent(QMouseEvent *event) override;

    // acumula el desplazamiento de camara durante el arrastre
    void mouseMoveEvent(QMouseEvent *event) override;

    // finaliza el desplazamiento de camara mediante arrastre
    void mouseReleaseEvent(QMouseEvent *event) override;

private slots:
    void growTree();// se llama cada 30ms para controlar el crecimiento del arbol RRT

    // TIEMPO Y ZOOM
    // cambiar entre pausada y activa
    void togglePause();
    // ejecuta un unico paso // pone tambien la simulacion pausada
    void stepOnce();
    // aumenta escala
    void zoomIn();
    // reduce escala
    void zoomOut();
    // resetear escala
    void resetZoom();
    // aqui actualizamos las descricpiones de cada paso del RTT
    void sigueinteFase();

private:
    // el estado visual
    enum class VisualState {
        Preparing,
        Running,
        Paused,
        ManualStep,
        AnimatingPath,
        GoalReached,
        NodeLimitReached,
        PlanningFailed,
        InvalidConfiguration
    };

    // amgl // para interface

    // construye el panel HUD y conecta sus controles
    void createOverlayPanel();
    // sincroniza textos, contadores y botones del HUD
    void refreshOverlay();
    // coloca el HUD sobre el area OpenGL
    void positionOverlay();
    //  un ciclo de simulacion compartido por timer y paso manual
    void executeSimulationTick(bool manualStep);
    // una iteracion del planner y actualiza telemetria visual
    bool executePlannerIteration();
    //  reanuda la medicion de tiempo activo
    void startTiempo();
    //  congela tiempo activo
    void stopTiempo();
    //  tiempo acum en milisegundos
    qint64 tiempoEnMiliseg() const;
    //  estado global mostrado por el HUD
    void setVisualState(VisualState state);
    // a proyeccion respetando aspecto, centro y zoom
    void applyProjection(int w, int h);
    // s zoom dentro de limites seguros
    void setZoomFactor(float factor);
    //  movers el centro de la camara en coordenadas del mundo
    void moverCamara(float dx, float dy);
    //  checar configuracion observable antes de ejecutar el planner
    bool hasValidConfiguration() const;
    void toggleNodeHighlight(); // AMGL // resaltar nodo
    void moveHighlightedNode(int delta); // AMGL // navegar con A y D
    void clearNodeHighlight(); // AMGL // invalidar seleccion al reiniciar el arbol

    //AMGL// el estado del RTT es guardado aparte para separar  algoritmo de visualizacion
    std::shared_ptr<IPlanner> planner_; //RTT_planner // en general IPlaner

    // la idea es que este modulo podremos elegir que tipo es
    // avanzar en lineas rectas // metodo de euler // o
    VelocityIntegrator velocityIntegrator_;
    AnimMov finalAnimation_;

    // obstaculos
    std::vector<PolygonObstacle> obstacles_;

    QTimer timer_; //temporizador que activa el arbol
    QTimer phaseTimer_; // amgl // visual
    bool drawAllNodes_=true;
    bool drawFinalPath_=true;

    // amgl // visual // elementos qt
    QFrame *statusPanel_ = nullptr;
    QFrame *telemetryPanel_ = nullptr;
    QFrame *executionPanel_ = nullptr;
    QFrame *cameraPanel_ = nullptr;
    QLabel *stateLabel_ = nullptr;
    QLabel *phaseLabel_ = nullptr;
    QLabel *stepsLabel_ = nullptr;
    QLabel *nodesLabel_ = nullptr;
    QLabel *elapsedLabel_ = nullptr;
    QLabel *zoomLabel_ = nullptr;
    QPushButton *pauseButton_ = nullptr;
    QPushButton *stepButton_ = nullptr;
    QPushButton *highlightNodeButton_ = nullptr; // AMGL // resaltar nodo
    QComboBox *highlightRobotCombo_ = nullptr; // AMGL // seleccionar resaltado
    int highlightedRobot_ = -1; // -1 muestra todos los robots
    int highlightedNode_ = -1; // AMGL // -1 indica que no hay nodo seleccionado

    // amgl // visual // infor uitl
    VisualState visualState_ = VisualState::Preparing;
    int conceptualPhase_ = 0;
    quint64 executedSteps_ = 0;
    bool paused_ = false;
    float zoomFactor_ = 1.0f;
    float cameraCenterX_ = kWorldWidth * 0.5f;
    float cameraCenterY_ = kWorldHeight * 0.5f;
    bool panning_ = false;
    QPoint lastPanPosition_;
    QElapsedTimer activeClock_;
    QElapsedTimer animationClock_;
    qint64 accumulatedElapsedMs_ = 0;

    // param

    int timeGrowMs_ = defaultGrowIntervalMs;
    float originRadius_ = kDefaultRobotRadius;//radio del origen
};
