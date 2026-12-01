#include "ORCA-VO/pruebas_rapido.h"

#include "core/logger.h"
#include "draw/auxDraw.h"
#include "widget/DemoScenario.h"

#include <QFile>
#include <QString>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace {
GEO::myPolygon defaultAgentShape(int k = 4) {
    GEO::myPolygon shape;
    const double radius = 15.0;
    for (int i = 0; i < k; ++i) {
        const double angle = 2.0 * 3.14159265358979323846 * i / k;
        shape.vertices.push_back({radius * std::cos(angle),
                                  radius * std::sin(angle)});
    }
    return shape;
}
} // namespace

PruebasRapido::PruebasRapido(QWidget* parent) : QOpenGLWidget(parent) {
    const QString path = QString::fromStdString(encontrarPath("data/pruebaVO/escenario1_vo.in"));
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
            if (in.status() != QTextStream::Ok) {
                break;
            }
            agent.shape = defaultAgentShape(3 + 2 * i);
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

namespace {
constexpr double kVelScale = 2.0;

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
void drawAgentsBase(const std::vector<AgentState>& agents,
                    std::size_t numColors) {
    for (std::size_t i = 0; i < agents.size(); ++i) {
        const auto& agent = agents[i];

        glColor4fv(agentColors[i % numColors]);
        glBegin(GL_POLYGON);
        for (const auto& point : agent.shape.vertices) {
            glVertex2d(point.x + agent.position.x, point.y + agent.position.y);
        }
        glEnd();

        glColor4f(0.08f, 0.10f, 0.14f, 1.0f);
        glBegin(GL_LINE_LOOP);
        for (const auto& point : agent.shape.vertices) {
            glVertex2d(point.x + agent.position.x, point.y + agent.position.y);
        }
        glEnd();
    }
}
} // namespace

// --- OPCIÓN A: Cono VOt en marco relativo + vectores de velocidad relativa v_A - v_B ---
void PruebasRapido::paintGL() {
    glClear(GL_COLOR_BUFFER_BIT);
    glLoadIdentity();
    const auto& agents = planner_.agents();
    constexpr std::size_t numColors = sizeof(agentColors) / sizeof(agentColors[0]);

    for (std::size_t a = 0; a < agents.size(); ++a) {
        const auto vos = planner_.computeVO_AB(a);
        const auto& center = agents[a].position;

        for (std::size_t idx = 0; idx < vos.size(); ++idx) {
            const std::size_t b = (idx < a) ? idx : (idx + 1);
            const auto& vot = vos[idx].getVOt();
            if (vot.vertices.size() < 3) {
                continue;
            }

            PolygonObstacle voPoly;
            voPoly.vertices.reserve(vot.vertices.size());
            for (const auto& pt : vot.vertices) {
                voPoly.vertices.push_back({center.x + pt.x, center.y + pt.y});
            }
            for (std::size_t i = 1; i + 1 < voPoly.vertices.size(); ++i) {
                voPoly.triangles.push_back({voPoly.vertices[0], voPoly.vertices[i], voPoly.vertices[i + 1]});
            }

            const auto& rgba = agentColors[a % numColors];
            auxDraw::drawObstacle(voPoly, {rgba[0], rgba[1], rgba[2], 0.5f});
        }
    }

    drawAgentsBase(agents, numColors);

    // Vectores de velocidad relativa v_A - v_B para cada pareja (a, b), con origen en A
    for (std::size_t a = 0; a < agents.size(); ++a) {
        const auto& posA = agents[a].position;
        const auto& velA = agents[a].velocity;

        for (std::size_t b = 0; b < agents.size(); ++b) {
            if (a == b) {
                continue;
            }
            const double relVx = velA.x - agents[b].velocity.x;
            const double relVy = velA.y - agents[b].velocity.y;

            const auto& rgba = agentColors[b % numColors];
            glColor4f(rgba[0], rgba[1], rgba[2], 1.0f);
            glBegin(GL_LINES);
            glVertex2d(posA.x, posA.y);
            glVertex2d(posA.x + relVx * kVelScale,
                       posA.y + relVy * kVelScale);
            glEnd();
        }
    }
}


// --- Cono VOt desplazado por v_B + vectores de velocidad normal v_i ---
// void PruebasRapido::paintGL() {
//     glClear(GL_COLOR_BUFFER_BIT);
//     glLoadIdentity();
//     const auto& agents = planner_.agents();
//     const float agentColors[][4] = {
//         {0.15f, 0.45f, 0.85f, 0.8f},
//         {0.90f, 0.20f, 0.18f, 0.8f},
//         {0.20f, 0.65f, 0.35f, 0.8f},
//         {0.95f, 0.60f, 0.10f, 0.8f},
//         {0.60f, 0.30f, 0.75f, 0.8f},
//         {0.10f, 0.70f, 0.75f, 0.8f},
//         {0.85f, 0.40f, 0.55f, 0.8f},
//         {0.45f, 0.55f, 0.20f, 0.8f}
//     };
//     constexpr std::size_t numColors = sizeof(agentColors) / sizeof(agentColors[0]);

//     for (std::size_t a = 0; a < agents.size(); ++a) {
//         const auto vos = planner_.computeVO_AB(a);
//         const auto& center = agents[a].position;

//         for (std::size_t idx = 0; idx < vos.size(); ++idx) {
//             const std::size_t b = (idx < a) ? idx : (idx + 1);
//             const auto& vot = vos[idx].getVOt();
//             if (vot.vertices.size() < 3) {
//                 continue;
//             }

//             const double shiftX = agents[b].velocity.x * kVelScale;
//             const double shiftY = agents[b].velocity.y * kVelScale;

//             PolygonObstacle voPoly;
//             voPoly.vertices.reserve(vot.vertices.size());
//             for (const auto& pt : vot.vertices) {
//                 voPoly.vertices.push_back({center.x + pt.x + shiftX,
//                                            center.y + pt.y + shiftY});
//             }
//             for (std::size_t i = 1; i + 1 < voPoly.vertices.size(); ++i) {
//                 voPoly.triangles.push_back({voPoly.vertices[0], voPoly.vertices[i], voPoly.vertices[i + 1]});
//             }

//             const auto& rgba = agentColors[a % numColors];
//             auxDraw::drawObstacle(voPoly, {rgba[0], rgba[1], rgba[2], 0.5f});
//         }
//     }

//     drawAgentsBase(agents, numColors);

//     // Velocidades normales de cada agente desde su posición
//     for (std::size_t i = 0; i < agents.size(); ++i) {
//         const auto& agent = agents[i];
//         glColor4f(0.08f, 0.10f, 0.14f, 1.0f);
//         glBegin(GL_LINES);
//         glVertex2d(agent.position.x, agent.position.y);
//         glVertex2d(agent.position.x + agent.velocity.x * kVelScale,
//                    agent.position.y + agent.velocity.y * kVelScale);
//         glEnd();
//     }
// }