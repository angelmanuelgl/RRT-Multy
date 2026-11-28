#include "pruebas_rapido.h"

#include "widget/DemoScenario.h"
#include "core/logger.h"
#include "draw/auxDraw.h"

#include <QFile>
#include <QTextStream>
#include <QString>
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace {
PolygonObstacle defaultAgentShape(int k = 4) {
    PolygonObstacle shape;
    shape.name = "agente_k" + std::to_string(k);
    const double radius = 15.0;
    for (int i = 0; i < k; ++i) {
        const double angle = 2.0 * 3.14159265358979323846 * i / k;
        shape.vertices.push_back({radius * std::cos(angle),
                                  radius * std::sin(angle)});
    }
    return shape;
}
}

PruebasRapido::PruebasRapido(QWidget* parent) : QOpenGLWidget(parent) {
    const QString path = QString::fromStdString(encontrarPath("data/pruebaVO/escenario2_vo.in"));
    QFile file(path);
    std::vector<AgentState> agents;
    if (file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        QTextStream in(&file);
        int count = 0;
        in >> count;
        for (int i = 0; i < count; ++i) {
            AgentState agent;
            in >> agent.position.x >> agent.position.y
               >> agent.velocity.x >> agent.velocity.y;
            if (in.status() != QTextStream::Ok)
                break;
            agent.shape = defaultAgentShape(3+2*i);
            agents.push_back(std::move(agent));
        }
    } else {
        LOG_ERROR("No se pudo abrir escenario VO: ", path.toStdString());
    }
    planner_.updateAgents(agents);
    connect(&timer_, &QTimer::timeout, this, &PruebasRapido::advanceSimulation);
    timer_.start(16);
    clock_.start();
}

void PruebasRapido::advanceSimulation() {
    const double dt = std::min(0.05, clock_.restart() / 1000.0);
    planner_.step(dt);
    update();
}

void PruebasRapido::initializeGL() {
    initializeOpenGLFunctions();
    glClearColor(0.97f, 0.98f, 0.99f, 1.0f);
}

void PruebasRapido::resizeGL(int width, int height) {
    glViewport(0, 0, width, height);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0.0, 500.0, 0.0, 500.0, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
}

void PruebasRapido::paintGL() {
    glClear(GL_COLOR_BUFFER_BIT);
    glLoadIdentity();
    const auto& agents = planner_.agents();
    const float agentColors[][4] = {
        {0.15f, 0.45f, 0.85f, 0.8f},
        {0.90f, 0.20f, 0.18f, 0.8f},
        {0.20f, 0.65f, 0.35f, 0.8f},
        {0.95f, 0.60f, 0.10f, 0.8f},
        {0.60f, 0.30f, 0.75f, 0.8f},
        {0.10f, 0.70f, 0.75f, 0.8f},
        {0.85f, 0.40f, 0.55f, 0.8f},
        {0.45f, 0.55f, 0.20f, 0.8f}
    };

    // Cada cono se dibuja en la posición de A y toma el color de B.
    for (std::size_t a = 0; a < agents.size(); ++a) {
        for (const auto& vo : planner_.computeVO_AB(a)) {
            if (vo.originInside)
                continue;
            constexpr double rayLength = 90.0;
            const auto& center = agents[a].position;
            PolygonObstacle cone;
            cone.vertices = {
                {center.x, center.y},
                {center.x + vo.leftRay.x * rayLength,
                 center.y + vo.leftRay.y * rayLength},
                {center.x + vo.rightRay.x * rayLength,
                 center.y + vo.rightRay.y * rayLength}
            };
            cone.triangles.push_back({cone.vertices[0], cone.vertices[1], cone.vertices[2]});
            const auto& rgba = agentColors[vo.agentB % (sizeof(agentColors) / sizeof(agentColors[0]))];

            auxDraw::drawObstacle(cone, {rgba[0], rgba[1], rgba[2], 0.5f});
        }
    }

    for( std::size_t i = 0; i < agents.size(); ++i) {
        const auto& agent = agents[i];

        glColor4fv(agentColors[i % (sizeof(agentColors) / sizeof(agentColors[0]))]);
        glBegin(GL_POLYGON);
        for (const auto& point : agent.shape.vertices)
            glVertex2d(point.x + agent.position.x, point.y + agent.position.y);
        glEnd();


        glColor4f(0.08f, 0.10f, 0.14f, 1.0f);
        glBegin(GL_LINE_LOOP);
        for (const auto& point : agent.shape.vertices)
            glVertex2d(point.x + agent.position.x, point.y + agent.position.y);
        glEnd();


        glBegin(GL_LINES);
        glVertex2d(agent.position.x, agent.position.y);
        glVertex2d(agent.position.x + agent.velocity.x * 2.0,
                   agent.position.y + agent.velocity.y * 2.0);
        glEnd();

    }
}
