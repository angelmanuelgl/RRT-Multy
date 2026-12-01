#ifndef ORCA_H
#define ORCA_H

#include "ORCA-VO/VO.h"
#include "core/logger.h"

#include <cstddef>
#include <vector>

class LocalPlanner {
public:
    virtual ~LocalPlanner() = default;
    virtual void updateAgents(const std::vector<AgentState>& agents) = 0;
    virtual std::vector<VelocityObstacle2D>
    computeVO_AB(std::size_t agentIdx) const = 0;
    virtual void step(double deltaSeconds) = 0;
};

class ORCA : public LocalPlanner {
public:
    explicit ORCA(std::vector<PolygonObstacle> staticObstacles = {});

    void setAgentShapes(const std::vector<GEO::myPolygon>& shapes);

    void updateAgents(const std::vector<AgentState>& agents) override;

    std::vector<VelocityObstacle2D>
    computeVO_AB(std::size_t agentIdx) const override;

    void step(double deltaSeconds) override;

    const std::vector<AgentState>& agents() const {
        return agents_;
    }

    const std::vector<PolygonObstacle>& staticObstacles() const {
        return staticObstacles_;
    }

private:
    VelocityObstacle2D VO_AB(std::size_t agentA, std::size_t agentB) const;

    std::vector<PolygonObstacle> staticObstacles_;
    std::vector<AgentState> agents_;
    std::vector<std::vector<VelocityObstacle2D>> relativeShapes_;

    std::vector<GEO::myPolygon> agentShapes_;
    std::vector<std::size_t> agentShapeIndices_;
};

#endif // ORCA_H