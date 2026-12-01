#include "ORCA-VO/Orca.h"

#include <algorithm>
#include <utility>

namespace {
bool samePolygon(const GEO::myPolygon& a, const GEO::myPolygon& b) {
    if (a.vertices.size() != b.vertices.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.vertices.size(); ++i) {
        if (!GEO::samePoint(a.vertices[i], b.vertices[i])) {
            return false;
        }
    }
    return true;
}
} // namespace

ORCA::ORCA(std::vector<PolygonObstacle> staticObstacles)
    : staticObstacles_(std::move(staticObstacles)) {}

void ORCA::setAgentShapes(const std::vector<GEO::myPolygon>& shapes) {
    agentShapes_ = shapes;
    const std::size_t n = shapes.size();
    relativeShapes_.assign(n, std::vector<VelocityObstacle2D>(n));

    for (std::size_t a = 0; a < n; ++a) {
        AgentState dummyA;
        dummyA.shape = shapes[a];
        for (std::size_t b = 0; b < n; ++b) {
            AgentState dummyB;
            dummyB.shape = shapes[b];
            relativeShapes_[a][b] = VelocityObstacle2D(dummyA, dummyB);
        }
    }
}

void ORCA::updateAgents(const std::vector<AgentState>& agents) {
    agents_ = agents;
    std::vector<GEO::myPolygon> shapes;
    agentShapeIndices_.clear();
    agentShapeIndices_.reserve(agents_.size());

    for (const auto& agent : agents_) {
        auto it = std::find_if(shapes.begin(), shapes.end(), [&](const GEO::myPolygon& shape) {
            return samePolygon(shape, agent.shape);
        });
        if (it == shapes.end()) {
            shapes.push_back(agent.shape);
            agentShapeIndices_.push_back(shapes.size() - 1);
        } else {
            agentShapeIndices_.push_back(static_cast<std::size_t>(it - shapes.begin()));
        }
    }

    const bool changed = shapes.size() != agentShapes_.size()
                         || !std::equal(shapes.begin(), shapes.end(), agentShapes_.begin(), samePolygon);
    if (changed) {
        setAgentShapes(shapes);
    }
}

VelocityObstacle2D ORCA::VO_AB(std::size_t agentA, std::size_t agentB) const {
    VelocityObstacle2D vo = (agentA < agentShapeIndices_.size() && agentB < agentShapeIndices_.size())
    ? relativeShapes_[agentShapeIndices_[agentA]][agentShapeIndices_[agentB]]
    : VelocityObstacle2D(agents_[agentA], agents_[agentB]);

    vo.buildCone(agents_[agentA], agents_[agentB]);
    return vo;
}

std::vector<VelocityObstacle2D> ORCA::computeVO_AB(std::size_t agentIdx) const {
    std::vector<VelocityObstacle2D> vos;
    if (agentIdx >= agents_.size()) {
        LOG_ERROR("Índice de agente fuera de rango en computeVO_AB: ", agentIdx);
        return vos;
    }

    vos.reserve(agents_.size() > 0 ? agents_.size() - 1 : 0);
    for (std::size_t b = 0; b < agents_.size(); ++b) {
        if (b == agentIdx) {
            continue;
        }
        vos.push_back(VO_AB(agentIdx, b));
    }
    return vos;
}

void ORCA::step(double deltaSeconds) {
    if (deltaSeconds <= 0.0) {
        return;
    }
    for (auto& agent : agents_) {
        agent.position += agent.velocity * deltaSeconds;
    }
}