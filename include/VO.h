#pragma once

#include "geometry/Obstacle.h"

#include <cstddef>
#include <vector>

struct Vector2D {
    double x = 0.0;
    double y = 0.0;
};

struct AgentState {
    PolygonObstacle shape; // Geometria centrada en (0, 0)
    Vector2D position;
    Vector2D velocity;
};

struct VelocityObstacle2D {
    std::size_t agentA = 0;
    std::size_t agentB = 0;
    Vector2D apex; // v_B
    Vector2D leftRay;
    Vector2D rightRay;
    Point2D leftTangent;
    Point2D rightTangent;
    std::vector<Point2D> translatedPolygon;
    bool originInside = false;
};

// Calcula la envolvente convexa de A + B. A y B deben ser convexos.
PolygonObstacle minkowskiSum(const PolygonObstacle& a,
                             const PolygonObstacle& b);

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

    void setAgentShapes(const std::vector<PolygonObstacle>& shapes);
    void updateAgents(const std::vector<AgentState>& agents) override;
    std::vector<VelocityObstacle2D>
    computeVO_AB(std::size_t agentIdx) const override;
    void step(double deltaSeconds) override;

    const std::vector<AgentState>& agents() const { return agents_; }
    const std::vector<PolygonObstacle>& staticObstacles() const {
        return staticObstacles_;
    }

private:
    VelocityObstacle2D VO_AB(std::size_t agentA, std::size_t agentB) const;

    std::vector<PolygonObstacle> staticObstacles_;
    std::vector<AgentState> agents_;
    std::vector<PolygonObstacle> agentShapes_;
    std::vector<std::size_t> agentShapeIndices_;
    std::vector<std::vector<PolygonObstacle>> relativeShapes_;
};
