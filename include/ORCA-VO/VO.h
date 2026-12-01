#pragma once

#include "geometry/Obstacle.h"
#include "geometry/UtilsGeometry.h"
#include "core/logger.h"

#include <cstddef>
#include <vector>

struct AgentState {
    GEO::myPolygon shape; // Geometria centrada en (0, 0)
    GEO::Vector2D position;
    GEO::Vector2D velocity;
};

class VelocityObstacle2D{
    double tau = 0.5;

    // suma de minkosi
    GEO::myPolygon minkowskisum_ab;
    // traslacion
    GEO::myPolygon  translatedPolygon;

    // ionfo adiconal
    bool originInside = false;

    // velocity obtacle
    GEO::myPolygon VOt;
    // rayos y tangencia del VO
    GEO::Vector2D leftRay;
    GEO::Vector2D rightRay;
    GEO::Point2D leftTangent;
    GEO::Point2D rightTangent;


    public:
    const GEO::myPolygon& getVOt() const { return VOt; }
    // inicializar suma de minkoski
    VelocityObstacle2D() = default;
    VelocityObstacle2D(const AgentState& A, const AgentState& B):
        minkowskisum_ab( (1.0 / tau) * GEO::minkowskiSum(A.shape, B.shape) )
    {
        if( tau <= 0.0 )LOG_FATAL("tau debe ser estrictamente positivo");
    }

    // constrir VO para tiempo tau
    void buildCone(const AgentState& a, const AgentState& b);
};


