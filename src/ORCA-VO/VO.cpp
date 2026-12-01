#include "ORCA-VO/VO.h"
#include "geometry/UtilsGeometry.h"
#include <algorithm>
#include <cmath>
#include <vector>


void VelocityObstacle2D::buildCone(const AgentState& a, const AgentState& b) {

    const GEO::Vector2D offset = (1.0/ tau) * (b.position - a.position);
    translatedPolygon = minkowskisum_ab + offset;


    originInside = translatedPolygon.containsOrigin();
    if (originInside) {
        VOt.vertices.clear();
        leftTangent = {};
        rightTangent = {};
        leftRay = {0.0, 1.0};
        rightRay = {0.0, -1.0};
        return;
    }

    struct PolarVertex {
        double angle;
        GEO::Point2D pt;
    };

    std::vector<PolarVertex> polar;
    polar.reserve(translatedPolygon.size());

    for (const auto& pt : translatedPolygon.vertices) {
        double ang = std::atan2(pt.y, pt.x);
        if (ang < 0.0) {
            ang += 2.0 * M_PI;
        }
        polar.push_back({ang, pt});
    }

    std::sort(polar.begin(), polar.end(),
              [](const PolarVertex& lhs, const PolarVertex& rhs) {
                  return lhs.angle < rhs.angle;
              });

    std::size_t gapAfter = 0;
    double maxGap = -1.0;
    for (std::size_t i = 0; i < polar.size(); ++i) {
        const std::size_t next = (i + 1) % polar.size();
        double gap = polar[next].angle - polar[i].angle;
        if (next == 0) {
            gap += 2.0 * M_PI;
        }
        if (gap > maxGap) {
            maxGap = gap;
            gapAfter = i;
        }
    }

    rightTangent = polar[(gapAfter + 1) % polar.size()].pt;
    leftTangent = polar[gapAfter].pt;
    rightRay = GEO::unit(rightTangent);
    leftRay = GEO::unit(leftTangent);

    // --- cosnturir poligono ---
    VOt.vertices.clear();
    constexpr double kRayFarDistance = 1e6; // Ajustar a la escala de tu mundo

    // recuperar indices
    std::size_t startIdx = 0;
    std::size_t endIdx = 0;
    for (std::size_t i = 0; i < translatedPolygon.size(); ++i) {
        if( GEO::samePoint(translatedPolygon[i], rightTangent)) startIdx = i;
        if( GEO::samePoint(translatedPolygon[i], leftTangent))  endIdx = i;
    }

    // GEO::myPolygon VOt;

    const std::size_t n = translatedPolygon.size();

    // Recorrer de startIdx a endIdx por uno de los dos caminos circulares;
    // aquí se elige el camino que NO pasa por el hueco libre (es decir, el lado del cono).
    std::size_t cur = startIdx;
    while( true ){
        VOt.vertices.push_back(translatedPolygon[cur]);
        if (cur == endIdx) break;
        cur = (cur - 1 + n) % n;
    }

    // Cerrar el polígono con dos puntos alejados a lo largo de leftRay y rightRay
    VOt.vertices.push_back({
        leftTangent.x + leftRay.x * kRayFarDistance,
        leftTangent.y + leftRay.y * kRayFarDistance
    });
    VOt.vertices.push_back({
        rightTangent.x + rightRay.x * kRayFarDistance,
        rightTangent.y + rightRay.y * kRayFarDistance
    });
}