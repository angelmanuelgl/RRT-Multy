#include "widget/widget.h"

#include "RRT-multy/RRTPlanner.h"
#include "core/logger.h"
#include "draw/auxDraw.h"

#include <QComboBox>
#include <QFrame>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QKeySequence>
#include <QLabel>
#include <QMouseEvent>
#include <QOpenGLFunctions>
#include <QPainter>
#include <QPushButton>
#include <QResizeEvent>
#include <QShortcut>
#include <QTextStream>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QtMath>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <tuple>
#include <utility>



//Se inicializa el widget
RRTWidget::RRTWidget(QWidget *parent)
    : QOpenGLWidget(parent),
      planner_(std::make_shared<RRTPlanner>())
{
    //**opcional porque asi se inicializa con un robot********
    //verificar que la configuración de origen tenga al menos un robot

    const auto &originQ = planner_->getOrigin();



    const int numRobots = static_cast<int>(originQ.size());//revisamos el numero de robots de la configuracion inicial
    (void)numRobots;

    velocityIntegrator_.setState(originQ);

    // amgl // visual
    setFocusPolicy(Qt::StrongFocus);
    createOverlayPanel();
    phaseTimer_.setInterval(450);
    connect(&phaseTimer_, &QTimer::timeout,
            this, &RRTWidget::sigueinteFase);

    //cada timeGrow=30 ms nos conectamos al arbol llamando a growtree
    //para expandir el arbol
    connect(&timer_, &QTimer::timeout, this, &RRTWidget::growTree);
    // La ejecucion inicia cuando el escenario termina de configurarse. // amgl // visual
    refreshOverlay(); // amgl // visual
    LOG_SUCCESS("Widget de visualizacion inicializado: robots_predeterminados=",
                numRobots);
}

void RRTWidget::setPlanner(std::shared_ptr<IPlanner> planner)
{
    if (!planner) {
        LOG_FATAL("No se puede instalar un planner nulo en RRTWidget");
        qWarning("setPlanner: planner nulo");
        return;
    }

    // AMGL // obstaculos
    planner->setObstacles(obstacles_);
    planner_ = std::move(planner);
    finalAnimation_.clear();
    velocityIntegrator_.setState(planner_->getOrigin());
    LOG_SUCCESS("Planner instalado en RRTWidget: obstaculos=", obstacles_.size(),
                ", robots=", planner_->getNumRobots());
    // amgl // visual
    executedSteps_ = 0;
    conceptualPhase_ = 0;
    accumulatedElapsedMs_ = 0;
    paused_ = false;
    setVisualState(VisualState::Preparing);
    startTiempo();
    refreshOverlay();
    update();

}

//aqui inicializamos el opengl (solo se llama una vez) y se define el color de fondeo (blanco en este caso)
void RRTWidget::initializeGL() {
    // amgl // visual
    glClearColor(0.965f, 0.975f, 0.985f, 1.0f);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    LOG_SUCCESS("OpenGL inicializado");
}

void RRTWidget::OriginTree(std::vector<float>& x, std::vector<float>& y,
                           std::vector<float>& th, int Nrobots, float radio)
{
    const float fallbackRadius = std::isfinite(radio) && radio > 0.0f
        ? radio : kDefaultRobotRadius;
    OriginTreeWithRadii(x, y, th, Nrobots,
                        std::vector<float>(std::max(0, Nrobots), fallbackRadius));
}

void RRTWidget::OriginTreeWithRadii(std::vector<float>& x,
                                    std::vector<float>& y,
                                    std::vector<float>& th, int Nrobots,
                                    const std::vector<float>& radios)
{
    if (Nrobots <= 0)
    {
        LOG_ERROR("invalido ---  numero de robots=", Nrobots);
        // qWarning("OriginTree: NRobots <= 0");
        return;
    }
    if (x.size() < static_cast<std::size_t>(Nrobots)
        || y.size() < static_cast<std::size_t>(Nrobots)
        || th.size() < static_cast<std::size_t>(Nrobots)) {
        LOG_ERROR("Datos de origen insuficientes: robots=", Nrobots,
                  ", x=", x.size(), ", y=", y.size(), ", theta=", th.size());
        // qWarning("OriginTree: datos insuficientes");
        setVisualState(VisualState::InvalidConfiguration);
        return;
    }


    if (radios.size() < static_cast<std::size_t>(Nrobots)) {
        LOG_ERROR("Radios de origen insuficientes: robots=", Nrobots,
                  ", radios=", radios.size());
        setVisualState(VisualState::InvalidConfiguration);
        return;
    }

    //Actualizar numero de robots
    std::vector<Config> origin(Nrobots);

    //AMGL// Next y Curr estan en VelocityIntegrator

    //Tomando coordenadas de robots en la configuración origen
    for(int i=0;i<Nrobots; i++)
    {
        const float radius = std::isfinite(radios[i]) && radios[i] > 0.0f
            ? radios[i] : kDefaultRobotRadius;
        origin[i]={x[i],y[i],th[i],radius};
    }

    originRadius_ = origin.front().radius;

    velocityIntegrator_.setState(origin);
    finalAnimation_.clear();
    planner_->setNumRobots(Nrobots);
    planner_->setStart(origin, originRadius_);
    clearNodeHighlight();

    // AMGL // seleccionar resaltado: actualizar opciones para el escenario cargado.
    if (highlightRobotCombo_) {
        highlightRobotCombo_->clear();
        highlightRobotCombo_->addItem(QStringLiteral("Todos"), -1);
        for (int robot = 0; robot < Nrobots; ++robot)
            highlightRobotCombo_->addItem(
                QStringLiteral("Robot %1").arg(robot + 1), robot);
        highlightRobotCombo_->setCurrentIndex(0);
    }
    highlightedRobot_ = -1;

    // amgl // visual
    executedSteps_ = 0;
    conceptualPhase_ = 0;
    accumulatedElapsedMs_ = 0;
    paused_ = false;
    setVisualState(VisualState::Preparing);
    startTiempo();
    phaseTimer_.start();

    //Reset para la nueva posición de inicio (de otro modo lee la default)
    timer_.stop();
    timer_.start(timeGrowMs_); // mismo periodo que se usa ahora
    refreshOverlay(); // amgl // visual
    update();
    LOG_INFO("Origen enviado al planner: robots=", Nrobots);
    for (int i = 0; i < Nrobots; ++i)
        LOG_DEBUG("Radio fisico robot ", i, "=", origin[i].radius);
}

void RRTWidget::GoalTree(std::vector<float>& x, std::vector<float>& y,
                         std::vector<float>& th, int Nrobots, float radio)
{
    const float fallbackRadius = std::isfinite(radio) && radio > 0.0f
        ? radio : kDefaultRobotRadius;
    GoalTreeWithRadii(x, y, th, Nrobots,
                      std::vector<float>(std::max(0, Nrobots), fallbackRadius));
}

void RRTWidget::GoalTreeWithRadii(std::vector<float>& x,
                                  std::vector<float>& y,
                                  std::vector<float>& th, int Nrobots,
                                  const std::vector<float>& radios)
{
    if (Nrobots <= 0) {
        LOG_ERROR("Meta invalida: numero de robots=", Nrobots);
        qWarning("GoalTree: NRobots <= 0");
        return;
    }
    if (x.size() < static_cast<std::size_t>(Nrobots)
        || y.size() < static_cast<std::size_t>(Nrobots)
        || th.size() < static_cast<std::size_t>(Nrobots)) {
        LOG_ERROR("Datos de meta insuficientes: robots=", Nrobots,
                  ", x=", x.size(), ", y=", y.size(), ", theta=", th.size());
        qWarning("GoalTree: datos insuficientes");
        setVisualState(VisualState::InvalidConfiguration);
        return;
    }


    if (radios.size() < static_cast<std::size_t>(Nrobots)) {
        LOG_ERROR("Radios de meta insuficientes: robots=", Nrobots,
                  ", radios=", radios.size());
        setVisualState(VisualState::InvalidConfiguration);
        return;
    }
    std::vector<Config> goal(Nrobots);
    for(int i=0;i<Nrobots; i++)
    {
        const float radius = std::isfinite(radios[i]) && radios[i] > 0.0f
            ? radios[i] : kDefaultRobotRadius;
        goal[i]={x[i],y[i],th[i],radius};
    }
    planner_->setNumRobots(Nrobots);
    planner_->setGoal(goal, originRadius_);
    clearNodeHighlight();

    // amgl // visual
    setVisualState(hasValidConfiguration()
        ? VisualState::Running
        : VisualState::InvalidConfiguration);
    refreshOverlay();
    LOG_INFO("Meta enviada al planner: robots=", Nrobots);
}

void RRTWidget::computeVelocities(float Tau, int Nrobots)
{
    (void)Nrobots;
    LOG_DEBUG("Solicitud de calculo de velocidades: tau=", Tau,
              ", robots=", Nrobots);
    velocityIntegrator_.computeVelocities(Tau);
}


void RRTWidget::VelocitiesRobots(std::vector<float>& Vx,
                                 std::vector<float>& Vy,
                                 std::vector<float>& Wang,
                                 int Nrobots)
{
    if (Nrobots <= 0
        || Vx.size() < static_cast<std::size_t>(Nrobots)
        || Vy.size() < static_cast<std::size_t>(Nrobots)
        || Wang.size() < static_cast<std::size_t>(Nrobots)) {
        LOG_ERROR("Datos de velocidad insuficientes: robots=", Nrobots,
                  ", Vx=", Vx.size(), ", Vy=", Vy.size(),
                  ", Wang=", Wang.size());
        qWarning("VelocitiesRobots: datos insuficientes");
        setVisualState(VisualState::InvalidConfiguration);
        return;
    }

    std::vector<Velocities> velocities(Nrobots);
    for(int i=0;i<Nrobots; i++)
    {
        velocities[i]={Vx[i],Vy[i],Wang[i]};
    }
    velocityIntegrator_.setVelocities(velocities);
    LOG_DEBUG("Velocidades enviadas al integrador: robots=", Nrobots);
}

void RRTWidget::DrawMyNodes(bool All, bool FinalPath)
{
    drawAllNodes_=All;
    drawFinalPath_=FinalPath;
    LOG_DEBUG("Opciones de dibujo: arbol_completo=", All,
              ", ruta_final=", FinalPath);
}


void RRTWidget::DistanceToTheGoal(float distance)//Definimos la distancia a la meta que consideramos suficiente para conectarla al arbol
{
    planner_->setGoalTolerance(distance);
    LOG_DEBUG("Distancia de llegada configurada desde widget: ", distance);
}

void RRTWidget::ParamsTreeRRT(float Step, int MaximalNodes){//Definimos el tamaño de paso (step) y el numero maximo de nodos en el arbol
    planner_->setStepSize(Step);
    planner_->setMaxNodes(MaximalNodes);
    refreshOverlay(); // amgl // visual
    LOG_INFO("Parametros RRT configurados desde widget: paso=",
             planner_->getStepSize(),
             ", max_nodos=", planner_->getMaxNodes());
}

void RRTWidget::SetTimeGrow(int Tgrow){//Tiempo de crecimiento en cada iteracion del arbol
    timeGrowMs_=std::max(1, Tgrow); // amgl // visual
    timer_.start(timeGrowMs_);
    if (Tgrow < 1)
        LOG_WARN("Periodo ajustado a 1 ms; solicitado=", Tgrow);
    LOG_INFO("Temporizador de planificacion iniciado: periodo_ms=", timeGrowMs_);
}


//define el area de visualización y sistema de coordenadas
/*void RRTWidget::resizeGL(int w, int h) {
    glViewport(0, 0, w, h);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, w, h, 0, -1, 1);  // coordenadas origen arriba-izquierda
    glMatrixMode(GL_MODELVIEW);
}*/


// -- // -- // -- // -- // -- // -- // -- // -- // -- // -- -- // -- // -- // -- // -- // -- // -- // -- // -- // -- //
// //                                         // amgl // visual
//                                                Interface
// -- // -- // -- // -- // -- // -- // -- // -- // -- // -- -- // -- // -- // -- // -- // -- // -- // -- // -- // -- //

// con escalado de acuerdo al aspecto
void RRTWidget::resizeGL(int w, int h)
{

    applyProjection(w, h);
}

// reubica el panel superpuesto cuando cambia el tamano del widget
void RRTWidget::resizeEvent(QResizeEvent *event)
{
    QOpenGLWidget::resizeEvent(event);
    positionOverlay();
}

// controla el zoom mediante la rueda del raton
void RRTWidget::wheelEvent(QWheelEvent *event)
{
    if (event->angleDelta().y() > 0)
        zoomIn();
    else if (event->angleDelta().y() < 0)
        zoomOut();
    event->accept();
}

// atajos de teclado para pausa, paso y zoom
void RRTWidget::keyPressEvent(QKeyEvent *event)
{
    switch (event->key()) {
    case Qt::Key_Space:
        togglePause();
        return;
    case Qt::Key_Return:
    case Qt::Key_Enter:
        stepOnce();
        return;
    case Qt::Key_Left:
        moverCamara(-25.0f / zoomFactor_, 0.0f);
        return;
    case Qt::Key_Right:
        moverCamara(25.0f / zoomFactor_, 0.0f);
        return;
    case Qt::Key_Up:
        moverCamara(0.0f, -25.0f / zoomFactor_);
        return;
    case Qt::Key_Down:
        moverCamara(0.0f, 25.0f / zoomFactor_);
        return;
    case Qt::Key_Plus:
    case Qt::Key_Equal:
        zoomIn();
        return;
    case Qt::Key_Minus:
        zoomOut();
        return;
    case Qt::Key_0:
        resetZoom();
        return;
    default:
        QOpenGLWidget::keyPressEvent(event);
    }
}

// inicia el desplazamiento de camara mediante arrastre.
void RRTWidget::mousePressEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton
        || event->button() == Qt::MiddleButton
        || event->button() == Qt::RightButton) {
        panning_ = true;
        lastPanPosition_ = event->position().toPoint();
        setCursor(Qt::ClosedHandCursor);
        setFocus(Qt::MouseFocusReason);
        event->accept();
        return;
    }
    QOpenGLWidget::mousePressEvent(event);
}


// PARA MANTENER PRESIONADOS Y MOVER
// acumular el desplazamiento de camara durante el arrastre
void RRTWidget::mouseMoveEvent(QMouseEvent *event)
{
    if (!panning_ || width() <= 0 || height() <= 0) {
        QOpenGLWidget::mouseMoveEvent(event);
        return;
    }

    const QPoint currentPosition = event->position().toPoint();
    const QPoint pixelDelta = currentPosition - lastPanPosition_;
    lastPanPosition_ = currentPosition;

    const float baseVisibleWorld = kWorldWidth / zoomFactor_;
    const float aspect = static_cast<float>(width()) / static_cast<float>(height());
    const float visibleW = aspect > 1.0f
        ? baseVisibleWorld * aspect : baseVisibleWorld;

    //
    const float visibleH = aspect < 1.0f
        ? baseVisibleWorld / aspect : baseVisibleWorld;

    moverCamara(-pixelDelta.x() * visibleW / static_cast<float>(width()),
              -pixelDelta.y() * visibleH / static_cast<float>(height()));
    event->accept();
}

// finaliza el desplazamiento de camara mediante arrastre
void RRTWidget::mouseReleaseEvent(QMouseEvent *event)
{
    if (panning_ && (event->button() == Qt::LeftButton
                     || event->button() == Qt::MiddleButton
                     || event->button() == Qt::RightButton)) {
        panning_ = false;
        unsetCursor();
        event->accept();
        return;
    }
    QOpenGLWidget::mouseReleaseEvent(event);
}



// panel HUD y conectar sus controles
void RRTWidget::createOverlayPanel()
{
    // estulo visual
    const QString panelStyle = QStringLiteral(
        "QFrame[rrtPanel=\"true\"] { background: rgba(20, 29, 43, 205);"
        " border: 1px solid rgba(255,255,255,40); border-radius: 9px; }"
        "QLabel { color: #eaf2ff; background: transparent; font-size: 11px; }"
        "QLabel#rrtPhase { color: #8fd3ff; font-family: monospace; font-size: 10px; }"
        "QPushButton { color: #f7fbff; background: rgba(69,111,166,215);"
        " border: 1px solid rgba(255,255,255,40); border-radius: 6px;"
        " min-height: 24px; padding: 3px 9px; font-size: 11px; font-weight: 600; }"
        "QPushButton:hover { background: rgba(83,139,207,235); }"
        "QPushButton:pressed { background: rgba(46,83,132,240); }"
        "QPushButton:disabled { color: #8390a3; background: rgba(45,55,70,180); }");

    // para mas facil
    auto createPanel = [this, &panelStyle]() {
        auto *panel = new QFrame(this);
        panel->setProperty("rrtPanel", true);
        panel->setStyleSheet(panelStyle);
        return panel;
    };

    statusPanel_ = createPanel();
    telemetryPanel_ = createPanel();
    executionPanel_ = createPanel();
    cameraPanel_ = createPanel();

    auto *statusLayout = new QVBoxLayout(statusPanel_);
    statusLayout->setContentsMargins(10, 7, 10, 7);
    statusLayout->setSpacing(3);
    stateLabel_ = new QLabel(statusPanel_);
    phaseLabel_ = new QLabel(statusPanel_);
    phaseLabel_->setObjectName(QStringLiteral("rrtPhase"));
    phaseLabel_->setWordWrap(true);
    statusLayout->addWidget(stateLabel_);
    statusLayout->addWidget(phaseLabel_);

    auto *telemetryLayout = new QVBoxLayout(telemetryPanel_);
    telemetryLayout->setContentsMargins(10, 7, 10, 7);
    telemetryLayout->setSpacing(3);
    auto *metrics = new QHBoxLayout;
    stepsLabel_ = new QLabel(telemetryPanel_);
    nodesLabel_ = new QLabel(telemetryPanel_);
    elapsedLabel_ = new QLabel(telemetryPanel_);
    metrics->addWidget(stepsLabel_);
    metrics->addSpacing(10);
    metrics->addWidget(nodesLabel_);
    telemetryLayout->addLayout(metrics);
    telemetryLayout->addWidget(elapsedLabel_, 0, Qt::AlignRight);

    auto *executionLayout = new QHBoxLayout(executionPanel_);
    executionLayout->setContentsMargins(8, 6, 8, 6);
    executionLayout->setSpacing(5);
    pauseButton_ = new QPushButton(QStringLiteral("Pausar"), executionPanel_);
    stepButton_ = new QPushButton(QStringLiteral("Paso"), executionPanel_);
    executionLayout->addWidget(pauseButton_);
    executionLayout->addWidget(stepButton_);

    // AMGL // resaltar nodo: activar el ultimo nodo y mostrar el indice seleccionado.
    highlightNodeButton_ = new QPushButton(QStringLiteral("Resaltar Nodo"),
                                           executionPanel_);
    executionLayout->addWidget(highlightNodeButton_);

    // AMGL // seleccionar resaltado: elegir robot desde la interfaz.
    highlightRobotCombo_ = new QComboBox(executionPanel_);
    highlightRobotCombo_->addItem(QStringLiteral("Todos"), -1);
    executionLayout->addWidget(highlightRobotCombo_);

    auto *cameraLayout = new QHBoxLayout(cameraPanel_);
    cameraLayout->setContentsMargins(8, 6, 8, 6);
    cameraLayout->setSpacing(5);
    auto *zoomOutButton = new QPushButton(QStringLiteral("Zoom -"), cameraPanel_);
    auto *zoomInButton = new QPushButton(QStringLiteral("Zoom +"), cameraPanel_);
    auto *zoomResetButton = new QPushButton(QStringLiteral("Restablecer"), cameraPanel_);
    zoomLabel_ = new QLabel(cameraPanel_);
    zoomLabel_->setMinimumWidth(36);
    zoomLabel_->setAlignment(Qt::AlignCenter);
    cameraLayout->addWidget(zoomOutButton);
    cameraLayout->addWidget(zoomInButton);
    cameraLayout->addWidget(zoomResetButton);
    cameraLayout->addWidget(zoomLabel_);

    connect(pauseButton_, &QPushButton::clicked, this, &RRTWidget::togglePause);
    connect(stepButton_, &QPushButton::clicked, this, &RRTWidget::stepOnce);
    connect(highlightNodeButton_, &QPushButton::clicked,
            this, &RRTWidget::toggleNodeHighlight);

    // AMGL // resaltar nodo: usar A y D dentro del widget sin interferir con flechas de camara.
    auto *previousNodeShortcut = new QShortcut(QKeySequence(Qt::Key_A), this);
    previousNodeShortcut->setContext(Qt::WidgetWithChildrenShortcut);
    connect(previousNodeShortcut, &QShortcut::activated,
            this, [this]() { moveHighlightedNode(-1); });
    auto *nextNodeShortcut = new QShortcut(QKeySequence(Qt::Key_D), this);
    nextNodeShortcut->setContext(Qt::WidgetWithChildrenShortcut);
    connect(nextNodeShortcut, &QShortcut::activated,
            this, [this]() { moveHighlightedNode(1); });

    connect(highlightRobotCombo_, qOverload<int>(&QComboBox::currentIndexChanged),
            this, [this](int index) {
                // AMGL // seleccionar resaltado: actualizar el robot visible en primer plano.
                highlightedRobot_ = highlightRobotCombo_->itemData(index).toInt();
                update();
            });
    connect(zoomOutButton, &QPushButton::clicked, this, &RRTWidget::zoomOut);
    connect(zoomInButton, &QPushButton::clicked, this, &RRTWidget::zoomIn);
    connect(zoomResetButton, &QPushButton::clicked, this, &RRTWidget::resetZoom);

    statusPanel_->raise();
    telemetryPanel_->raise();
    executionPanel_->raise();
    cameraPanel_->raise();
    positionOverlay();
}

// PARA SINCRONIZAR LA INTERFACE
// textos, contadores y botones
void RRTWidget::refreshOverlay()
{
    if (!statusPanel_ || !telemetryPanel_
        || !executionPanel_ || !cameraPanel_)
        return;

    QString stateText;
    switch (visualState_) {
    case VisualState::Preparing: stateText = QStringLiteral("Preparando escenario"); break;
    case VisualState::Running: stateText = QStringLiteral("Ejecutando"); break;
    case VisualState::Paused: stateText = QStringLiteral("Pausado"); break;
    case VisualState::ManualStep: stateText = QStringLiteral("Ejecutando paso manual"); break;
    case VisualState::AnimatingPath: stateText = QStringLiteral("Animando ruta final"); break;
    case VisualState::GoalReached: stateText = QStringLiteral("Meta alcanzada"); break;
    case VisualState::NodeLimitReached: stateText = QStringLiteral("Límite de nodos alcanzado"); break;
    case VisualState::PlanningFailed: stateText = QStringLiteral("Búsqueda finalizada sin solución"); break;
    case VisualState::InvalidConfiguration: stateText = QStringLiteral("Configuración inválida"); break;
    }

    static const char *const etapas[] = {
        "Muestreando:   q_rand <- RANDOM_STATE()",
        "Vecino:        q_near <- NEAREST_NEIGHBOR(q_rand, T)",
        "entrada:       u   <- SELECT_INPUT_RECTA(q_rand, q_near)",
        "Steer:         q_new <- FINAL_DE_LA_RECTA(q_near, u, dt)",
        "Actualizacion: T.ADD_VERTEX(q_new) & T.ADD_EDGE(q_near, q_new, u)"
    };

    stateLabel_->setText(QStringLiteral("Estado: %1").arg(stateText));
    phaseLabel_->setText(QString::fromUtf8(etapas[conceptualPhase_]));
    stepsLabel_->setText(QStringLiteral("Pasos: %1").arg(executedSteps_));

    const int nodes = planner_ ? static_cast<int>(planner_->getTree().size()) : 0;
    const int maxNodes = planner_ ? planner_->getMaxNodes() : 0;
    nodesLabel_->setText(maxNodes > 0
        ? QStringLiteral("Nodos: %1 / %2").arg(nodes).arg(maxNodes)
        : QStringLiteral("Nodos: %1").arg(nodes));

    const qint64 elapsed = tiempoEnMiliseg();
    const qint64 minutes = elapsed / 60000;
    const qint64 seconds = (elapsed / 1000) % 60;
    const qint64 centiseconds = (elapsed / 10) % 100;
    elapsedLabel_->setText(QStringLiteral("Tiempo: %1:%2.%3")
        .arg(minutes, 2, 10, QLatin1Char('0'))
        .arg(seconds, 2, 10, QLatin1Char('0'))
        .arg(centiseconds, 2, 10, QLatin1Char('0')));

    zoomLabel_->setText(QStringLiteral("%1%").arg(qRound(zoomFactor_ * 100.0f)));
    pauseButton_->setText(paused_ ? QStringLiteral("Continuar") : QStringLiteral("Pausar"));
    const bool finished = visualState_ == VisualState::GoalReached
        || visualState_ == VisualState::NodeLimitReached
        || visualState_ == VisualState::PlanningFailed
        || visualState_ == VisualState::InvalidConfiguration;
    const bool presentingManualStep = visualState_ == VisualState::ManualStep;
    const bool animationActive = finalAnimation_.isActive();
    pauseButton_->setEnabled((!finished || animationActive)
                             && !presentingManualStep);
    stepButton_->setEnabled(!finished && !presentingManualStep
                            && !animationActive);
}

// colocar el HUD sobre el area OpenGL
void RRTWidget::positionOverlay()
{
    if (!statusPanel_ || !telemetryPanel_
        || !executionPanel_ || !cameraPanel_)
        return;

    // aa
    const int margin = 10;
    const int gap = 10;
    const int elWidthDisponible = std::max(260, width() - 2 * margin);
    const int widhtDeEsquina = std::max(125, (elWidthDisponible - gap) / 2);

    statusPanel_->setFixedWidth(widhtDeEsquina);
    telemetryPanel_->setMaximumWidth(widhtDeEsquina);
    statusPanel_->adjustSize();
    telemetryPanel_->adjustSize();
    executionPanel_->adjustSize();
    cameraPanel_->adjustSize();

    statusPanel_->move(margin, margin);
    telemetryPanel_->move(width() - margin - telemetryPanel_->width(), margin);
    executionPanel_->move(margin,
                          height() - margin - executionPanel_->height());
    cameraPanel_->move(width() - margin - cameraPanel_->width(),
                       height() - margin - cameraPanel_->height());

    statusPanel_->raise();
    telemetryPanel_->raise();
    executionPanel_->raise();
    cameraPanel_->raise();
}

//TIEMPOO
// iniciar
void RRTWidget::startTiempo()
{
    if (!activeClock_.isValid())
        activeClock_.start();
}

// congelar y acuular
void RRTWidget::stopTiempo()
{
    if (activeClock_.isValid()) {
        accumulatedElapsedMs_ += activeClock_.elapsed();
        activeClock_.invalidate();
    }
}

// tiempo activo acumulado
// milisegundos
qint64 RRTWidget::tiempoEnMiliseg() const
{
    return accumulatedElapsedMs_
        + (activeClock_.isValid() ? activeClock_.elapsed() : 0);
}

// el paso en el que vamos
void RRTWidget::setVisualState(VisualState state)
{
    visualState_ = state;
    refreshOverlay();
}

// proyectar
void RRTWidget::applyProjection(int w, int h)
{
    if (w <= 0 || h <= 0)
        return;

    glViewport(0, 0, w, h);
    const float baseWorld = kWorldWidth;
    const float visibleWorld = baseWorld / zoomFactor_;
    const float aspect = static_cast<float>(w) / static_cast<float>(h);
    float visibleW = visibleWorld;
    float visibleH = visibleWorld;
    if (aspect > 1.0f)
        visibleW *= aspect;
    else
        visibleH /= aspect;

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(cameraCenterX_ - visibleW * 0.5f,
            cameraCenterX_ + visibleW * 0.5f,
            cameraCenterY_ + visibleH * 0.5f,
            cameraCenterY_ - visibleH * 0.5f, -1, 1);
    glMatrixMode(GL_MODELVIEW);
}

// ;limites de oom
void RRTWidget::setZoomFactor(float factor)
{
    const float previousZoom = zoomFactor_;
    zoomFactor_ = std::clamp(factor, 0.35f, 5.0f);
    if (zoomFactor_ != factor)
        LOG_WARN("Zoom ajustado al limite permitido: zoom=", factor,
                 ", aplicado=", zoomFactor_);
    LOG_DEBUG("Zoom actualizado: anterior=", previousZoom,
              ", actual=", zoomFactor_);
    refreshOverlay();
    update();
}

// aumenta la escala visual del escenario
void RRTWidget::zoomIn()
{
    setZoomFactor(zoomFactor_ * 1.2f);
}

// reduce scala visual del escenario
void RRTWidget::zoomOut()
{
    setZoomFactor(zoomFactor_ / 1.2f);
}

// resetar
void RRTWidget::resetZoom()
{
    // centrar tambine
    cameraCenterX_ = kWorldWidth * 0.5f;
    cameraCenterY_ = kWorldHeight * 0.5f;
    LOG_INFO("Camara restablecida al centro y zoom predeterminado");
    setZoomFactor(1.0f);
}

// mover el centro de la camara
void RRTWidget::moverCamara(float dx, float dy)
{
    cameraCenterX_ += dx;
    cameraCenterY_ += dy;
    LOG_TRACE("Desplazamiento de camara: dx=", dx, ", dy=", dy,
              ", centro=(", cameraCenterX_, ",", cameraCenterY_, ")");
    update();
}

// avanza la etapa
void RRTWidget::sigueinteFase()
{
    if (visualState_ == VisualState::ManualStep) {
        if (conceptualPhase_ < 4) {
            ++conceptualPhase_;
            refreshOverlay();
            return;
        }

        phaseTimer_.stop();
        startTiempo();
        executeSimulationTick(true);
        stopTiempo();
        phaseTimer_.setInterval(450);
        if (visualState_ != VisualState::GoalReached
            && visualState_ != VisualState::NodeLimitReached
            && visualState_ != VisualState::PlanningFailed
            && visualState_ != VisualState::InvalidConfiguration) {
            setVisualState(VisualState::Paused);
        }
        update();
        return;
    }

    if (!paused_ && visualState_ == VisualState::Running) {
        conceptualPhase_ = (conceptualPhase_ + 1) % 5;
        refreshOverlay();
    }
}

//comprueba la configuracion observable antes de ejecutar el planner.
bool RRTWidget::hasValidConfiguration() const
{
    if (!planner_ || planner_->getNumRobots() <= 0)
        return false;
    const auto &origin = planner_->getOrigin();
    const auto &goal = planner_->getGoal();
    return !origin.empty() && origin.size() == goal.size()
        && static_cast<int>(origin.size()) == planner_->getNumRobots();
}




// -- // -- // -- // -- // -- // -- // -- // -- // -- // -- -- // -- // -- // -- // -- // -- // -- // -- // -- // -- //
// //
//                                                DIBUJAR ARBOLES
// -- // -- // -- // -- // -- // -- // -- // -- // -- // -- -- // -- // -- // -- // -- // -- // -- // -- // -- // -- //
// esto ya estaba solo hice ligeras modificaciones


// Aqui se redibuja el arbol
void RRTWidget::paintGL()
{   

    // amgl // visual
    const qreal devicePixelRatio = this->devicePixelRatioF();
    applyProjection(qRound(width() * devicePixelRatio),
                    qRound(height() * devicePixelRatio));
    glClear(GL_COLOR_BUFFER_BIT);
    glLoadIdentity();
    auxDraw::drawGrid();
    auxDraw::drawObstacles(obstacles_); // obstaculos bajo el arbol y los robots
    refreshOverlay();

    const auto& tree = planner_->getTree();
    const auto& goalQ = planner_->getGoal();
    const auto& originQ = planner_->getOrigin();

    // aqui se dibuja todo
    auxDraw::drawGoalRegions(goalQ, planner_->getGoalTolerance());
    if (finalAnimation_.hasPath()) {
        // auxDraw::drawTree(tree, drawAllNodes_, 0.10f, highlightedRobot_,
                          // highlightedNode_);
        auxDraw::drawPath(tree, planner_->getPath(), drawFinalPath_,
                          highlightedRobot_, 0.10f, 0.30f);
        auxDraw::drawRobotState(finalAnimation_.state(), highlightedRobot_);
    }
    else if (!ActiveEuler) {
        auxDraw::drawTree(tree, drawAllNodes_, 0.48f, highlightedRobot_,
                          highlightedNode_);
        auxDraw::drawPath(tree, planner_->getPath(), drawFinalPath_,
                          highlightedRobot_);
        auxDraw::drawOriginRegions(originQ, originRadius_);
    }
    else {
        auxDraw::drawTree(tree, false, 0.45f, highlightedRobot_,
                          highlightedNode_);
        auxDraw::drawEulerSegment(velocityIntegrator_.getPrevious(),
                                  velocityIntegrator_.getNext());
        auxDraw::drawOriginRegions(originQ, 2.0f);
    }
    // amgl // llamar a las funciones ya implementadas
    statusPanel_->raise();
    telemetryPanel_->raise();
    executionPanel_->raise();
    cameraPanel_->raise();
}


void RRTWidget::EulerMult(float DeltaT)
{
    velocityIntegrator_.advance(DeltaT);
}


// -- // -- // -- // -- // -- // -- // -- // -- // -- // -- -- // -- // -- // -- // -- // -- // -- // -- // -- // -- //
// //
//                       PARA PODER HACER PASO A PASO Y ALTENRAR ENTRE PAUSA Y SIMULACION
// -- // -- // -- // -- // -- // -- // -- // -- // -- // -- -- // -- // -- // -- // -- // -- // -- // -- // -- // -- //
// esto ya estaba solo hice ligeras modificaciones


// alterna la ejecucion entre pausada y activa
void RRTWidget::togglePause()
{
    const bool finished = visualState_ == VisualState::GoalReached
        || visualState_ == VisualState::NodeLimitReached
        || visualState_ == VisualState::PlanningFailed
        || visualState_ == VisualState::InvalidConfiguration;
    if (finished && !finalAnimation_.isActive())
        return;

    paused_ = !paused_;
    if (paused_) {
        timer_.stop();
        phaseTimer_.stop();
        animationClock_.invalidate();
        stopTiempo();
        setVisualState(VisualState::Paused);
        LOG_INFO("pausaaaa: pasos=", executedSteps_,
                 ", nodos=", planner_->getTree().size());
    } else {
        timer_.start(timeGrowMs_);
        if (finalAnimation_.isActive()) {
            animationClock_.start();
            setVisualState(VisualState::AnimatingPath);
        } else {
            phaseTimer_.start();
            startTiempo();
            setVisualState(VisualState::Running);
        }
        LOG_INFO("reanudadoo: periodo_ms=", timeGrowMs_);
    }
    update();
}

// un unico avance manteniendo la simulacion pausada
void RRTWidget::stepOnce()
{
    const bool finished = visualState_ == VisualState::GoalReached
        || visualState_ == VisualState::NodeLimitReached
        || visualState_ == VisualState::PlanningFailed
        || visualState_ == VisualState::InvalidConfiguration;
    if (finished || finalAnimation_.isActive())
        return;

    paused_ = true;
    timer_.stop();
    phaseTimer_.stop();
    stopTiempo();
    conceptualPhase_ = 0;
    setVisualState(VisualState::ManualStep);
    phaseTimer_.setInterval(180);
    phaseTimer_.start();
    update();
    LOG_DEBUG("paso manual     siguiente_paso=", executedSteps_ + 1);
}

// una iteracion del planner y actualiza
bool RRTWidget::executePlannerIteration()
{
    if (!hasValidConfiguration()) {
        timer_.stop();
        phaseTimer_.stop();
        stopTiempo();
        setVisualState(VisualState::InvalidConfiguration);
        LOG_ERROR("aaaaaa NO se puede ejecutar el planner: configuracion observable invalida");
        return false;
    }

    const int maxNodes = planner_->getMaxNodes();
    if (maxNodes > 0
        && static_cast<int>(planner_->getTree().size()) >= maxNodes) {
        timer_.stop();
        phaseTimer_.stop();
        stopTiempo();
        setVisualState(VisualState::NodeLimitReached);
        LOG_ERROR("LIMITE DE NODOS ALCANZADO        nodos=",
                  planner_->getTree().size(), ", limite=", maxNodes);
        return false;
    }

    ++executedSteps_;
    bool reachedGoal = false;
    try {
        reachedGoal = planner_->step();
    } catch (const std::exception& ex) {
        timer_.stop();
        phaseTimer_.stop();
        stopTiempo();
        setVisualState(VisualState::PlanningFailed);
        LOG_ERROR("planificacion interrumpida ", ex.what());
        return false;
    }

    if (reachedGoal) {
        timer_.stop();
        phaseTimer_.stop();
        animationClock_.invalidate();
        stopTiempo();
        LOG_SUCCESS("meta alcanzada   pasos=", executedSteps_,
                    ", nodos=", planner_->getTree().size());
        if (finalAnimation_.setPath(planner_->getTree(), planner_->getPath())
            && finalAnimation_.start()) {
            if (paused_) {
                setVisualState(VisualState::Paused);
            } else {
                animationClock_.start();
                timer_.start(timeGrowMs_);
                setVisualState(VisualState::AnimatingPath);
            }
        } else {
            setVisualState(VisualState::GoalReached);
        }
        return true;
    }

    // intento rechazado por colision // aveces no inserta un nodo // notar que  no es un error
    if( planner_->isDone() ){
        timer_.stop();
        phaseTimer_.stop();
        stopTiempo();
        const int maxNodes = planner_->getMaxNodes();
        const bool hitNodeLimit = maxNodes > 0
            && static_cast<int>(planner_->getTree().size()) >= maxNodes;
        setVisualState(hitNodeLimit
            ? VisualState::NodeLimitReached
            : VisualState::PlanningFailed);
        LOG_ERROR("Planificacion finalizada sin ruta: pasos=", executedSteps_,
                  ", nodos=", planner_->getTree().size(),
                  ", limite_nodos=", hitNodeLimit);
        return false;
    }

    refreshOverlay();
    return false;
}

// ciclo de simulacion compartido por timer y paso manual
void RRTWidget::executeSimulationTick(bool manualStep)
{
    if (finalAnimation_.isActive()) {
        if (manualStep) {
            finalAnimation_.advance(timeGrowMs_ / 1000.0f);
        } else {
            const float deltaTime = animationClock_.isValid()
                ? animationClock_.restart() / 1000.0f
                : timeGrowMs_ / 1000.0f;
            finalAnimation_.advance(deltaTime);
        }
        if (finalAnimation_.isFinished()) {
            timer_.stop();
            animationClock_.invalidate();
            paused_ = true;
            setVisualState(VisualState::GoalReached);
            LOG_SUCCESS("Animacion finalizada: tramos_completados");
        } else if (!paused_) {
            setVisualState(VisualState::AnimatingPath);
        }
        update();
        return;
    }

    setVisualState(manualStep ? VisualState::ManualStep : VisualState::Running);

    if (!ActiveEuler) {
        executePlannerIteration();
        update();
        return;
    }

    if (velocityIntegrator_.needsSegment()) {
        const std::size_t previousTreeSize = planner_->getTree().size();
        const bool reachedGoal = executePlannerIteration();
        if (reachedGoal) {
            update();
            return;
        }
        const auto &tree = planner_->getTree();

        if (!reachedGoal && tree.size() > previousTreeSize) {
            const auto &newNode = tree[previousTreeSize];
            if (newNode.parent >= 0
                && newNode.parent < static_cast<int>(tree.size())) {
                const auto &qNear = tree[newNode.parent].q;
                const auto &qNew = newNode.q;
                velocityIntegrator_.beginSegment(qNear, qNew, 1.0f);
            }
        }
    }

    EulerMult(eulerStepSeconds);
    update();
}

// wsta funcion se llama cada 30 ms en RRTWidget por default
// pero toma el valor segun la función SetTimeGrow
void RRTWidget::growTree()
{
    // amgl // visual
    if (paused_)
        return;
    executeSimulationTick(false);
}

// AMGL // resaltar nodo: activar/desactivar el resaltado del nodo actual.
void RRTWidget::toggleNodeHighlight()
{
    if (highlightedNode_ >= 0) {
        LOG_INFO("Resaltado de nodo desactivado: nodo=", highlightedNode_);
        clearNodeHighlight();
        update();
        return;
    }

    const auto& tree = planner_->getTree();
    if (tree.empty()) {
        LOG_WARN("No se puede resaltar un nodo: el arbol RRT esta vacio");
        return;
    }

    highlightedNode_ = static_cast<int>(tree.size()) - 1;
    highlightNodeButton_->setText(
        QStringLiteral("Un-select: %1").arg(highlightedNode_));
    LOG_INFO("Nodo RRT resaltado: indice=", highlightedNode_);
    update();
}

// AMGL // resaltar nodo: recorrer los indices sin modificar el planner.
void RRTWidget::moveHighlightedNode(int delta)
{
    if (highlightedNode_ < 0)
        return;

    const auto& tree = planner_->getTree();
    if (tree.empty()) {
        clearNodeHighlight();
        update();
        return;
    }

    const int lastNode = static_cast<int>(tree.size()) - 1;
    const int nextNode = std::clamp(highlightedNode_ + delta, 0, lastNode);
    if (nextNode == highlightedNode_)
        return;

    highlightedNode_ = nextNode;
    highlightNodeButton_->setText(
        QStringLiteral("Un-select: %1").arg(highlightedNode_));
    update();
}

// AMGL // resaltar nodo: limpiar el indice al desactivar o reiniciar el arbol.
void RRTWidget::clearNodeHighlight()
{
    highlightedNode_ = -1;
    if (highlightNodeButton_)
        highlightNodeButton_->setText(QStringLiteral("Resaltar Nodo"));
}

// dsetiene la planificacion y pausa su analisis
void RRTWidget::StopPlanning()
{
    timer_.stop();
    phaseTimer_.stop();
    animationClock_.invalidate();
    finalAnimation_.clear();
    stopTiempo();
    paused_ = true;
    setVisualState(VisualState::Paused);
    update();
    LOG_INFO("detenida: pasos=", executedSteps_,
             ", nodos=", planner_ ? planner_->getTree().size() : 0);
}

// configura los obstaculos sin dejar un estado visual parcial
void RRTWidget::SetObstacles(const std::vector<PolygonObstacle>& obstacles)
{
    LOG_INFO("configurando obstaculos en el widget: total=", obstacles.size());
    timer_.stop();
    phaseTimer_.stop();
    stopTiempo();

    // primero configurar PQP // Si falla, no cambiar la imagen
    planner_->setObstacles(obstacles);
    animationClock_.invalidate();
    finalAnimation_.clear();
    clearNodeHighlight();
    obstacles_ = obstacles;

    velocityIntegrator_.setState(planner_->getOrigin());
    setVisualState(VisualState::Preparing);
    update();
    LOG_SUCCESS("obstaculos configurados en el widget: total=", obstacles_.size());
}
