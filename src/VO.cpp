#include "VO.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace {

double cross(const Point2D& o, const Point2D& a, const Point2D& b) {
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

Vector2D unit(const Point2D& point) {
    const double length = std::hypot(point.x, point.y);
    return length > 0.0 ? Vector2D{point.x / length, point.y / length}
                        : Vector2D{};
}

bool containsOrigin(const std::vector<Point2D>& polygon) {
    if (polygon.size() < 3)
        return false;
    bool positive = false;
    bool negative = false;
    const Point2D origin{};
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const double side = cross(polygon[i], polygon[(i + 1) % polygon.size()], origin);
        positive = positive || side > 1e-10;
        negative = negative || side < -1e-10;
    }
    return !(positive && negative);
}

} // namespace

PolygonObstacle minkowskiSum(const PolygonObstacle& a,
                             const PolygonObstacle& b) {
    std::vector<Point2D> sums;
    sums.reserve(a.vertices.size() * b.vertices.size());
    for (const auto& pa : a.vertices)
        for (const auto& pb : b.vertices)
            sums.push_back({pa.x + pb.x, pa.y + pb.y});

    std::sort(sums.begin(), sums.end(), [](const Point2D& p, const Point2D& q) {
        return p.x < q.x || (p.x == q.x && p.y < q.y);
    });
    sums.erase(std::unique(sums.begin(), sums.end(), [](const Point2D& p, const Point2D& q) {
        return p.x == q.x && p.y == q.y;
    }), sums.end());

    PolygonObstacle result;
    result.name = a.name + "_mas_" + b.name;
    if (sums.size() < 3) {
        result.vertices = std::move(sums);
        return result;
    }

    std::vector<Point2D> hull;
    for (const auto& point : sums) {
        while (hull.size() >= 2
               && cross(hull[hull.size() - 2], hull.back(), point) <= 0.0)
            hull.pop_back();
        hull.push_back(point);
    }
    const std::size_t lowerSize = hull.size();
    for (auto it = sums.rbegin() + 1; it != sums.rend(); ++it) {
        while (hull.size() > lowerSize
               && cross(hull[hull.size() - 2], hull.back(), *it) <= 0.0)
            hull.pop_back();
        hull.push_back(*it);
    }
    hull.pop_back();
    result.vertices = std::move(hull);
    return result;
}

ORCA::ORCA(std::vector<PolygonObstacle> staticObstacles)
    : staticObstacles_(std::move(staticObstacles)) {}

void ORCA::setAgentShapes(const std::vector<PolygonObstacle>& shapes) {
    agentShapes_ = shapes;
    relativeShapes_.assign(shapes.size(), std::vector<PolygonObstacle>(shapes.size()));
    for (std::size_t a = 0; a < shapes.size(); ++a) {
        PolygonObstacle negativeA = shapes[a];
        negativeA.name = "-" + negativeA.name;
        for (auto& point : negativeA.vertices) {
            point.x = -point.x;
            point.y = -point.y;
        }
        for (std::size_t b = 0; b < shapes.size(); ++b)
            relativeShapes_[a][b] = minkowskiSum(shapes[b], negativeA);
    }
}

void ORCA::updateAgents(const std::vector<AgentState>& agents) {
    agents_ = agents;
    std::vector<PolygonObstacle> shapes;
    agentShapeIndices_.clear();
    for (const auto& agent : agents_) {
        auto it = std::find_if(shapes.begin(), shapes.end(), [&](const auto& shape) {
            return shape.name == agent.shape.name;
        });
        if (it == shapes.end()) {
            shapes.push_back(agent.shape);
            agentShapeIndices_.push_back(shapes.size() - 1);
        } else {
            agentShapeIndices_.push_back(static_cast<std::size_t>(it - shapes.begin()));
        }
    }
    const bool changed = shapes.size() != agentShapes_.size()
        || !std::equal(shapes.begin(), shapes.end(), agentShapes_.begin(),
            [](const auto& a, const auto& b) {
                if (a.name != b.name || a.vertices.size() != b.vertices.size())
                    return false;
                for (std::size_t i = 0; i < a.vertices.size(); ++i)
                    if (a.vertices[i].x != b.vertices[i].x
                        || a.vertices[i].y != b.vertices[i].y)
                        return false;
                return true;
            });
    if (changed)
        setAgentShapes(shapes);
}

VelocityObstacle2D ORCA::VO_AB(std::size_t agentA, std::size_t agentB) const {
    VelocityObstacle2D vo;
    vo.agentA = agentA;
    vo.agentB = agentB;
    const auto& a = agents_[agentA];
    const auto& b = agents_[agentB];
    vo.apex = b.velocity;

    const std::size_t shapeA = agentShapeIndices_[agentA];
    const std::size_t shapeB = agentShapeIndices_[agentB];
    const auto& base = relativeShapes_[shapeA][shapeB];
    vo.translatedPolygon.reserve(base.vertices.size());
    const double dx = b.position.x - a.position.x;
    const double dy = b.position.y - a.position.y;
    for (const auto& point : base.vertices)
        vo.translatedPolygon.push_back({point.x + dx, point.y + dy});

    if (vo.translatedPolygon.size() < 2)
        return vo;
    vo.originInside = containsOrigin(vo.translatedPolygon);
    if (vo.originInside) {
        vo.leftRay = {0.0, 1.0};
        vo.rightRay = {0.0, -1.0};
        return vo;
    }

    struct AngularVertex { double angle; Point2D point; };
    std::vector<AngularVertex> angular;
    for (const auto& point : vo.translatedPolygon) {
        double angle = std::atan2(point.y, point.x);
        if (angle < 0.0) angle += 2.0 * M_PI;
        angular.push_back({angle, point});
    }
    std::sort(angular.begin(), angular.end(), [](const auto& l, const auto& r) {
        return l.angle < r.angle;
    });

    std::size_t gapAfter = 0;
    double largestGap = -1.0;
    for (std::size_t i = 0; i < angular.size(); ++i) {
        const std::size_t next = (i + 1) % angular.size();
        double gap = angular[next].angle - angular[i].angle;
        if (next == 0) gap += 2.0 * M_PI;
        if (gap > largestGap) {
            largestGap = gap;
            gapAfter = i;
        }
    }
    const std::size_t rightIndex = (gapAfter + 1) % angular.size();
    const std::size_t leftIndex = gapAfter;
    vo.rightTangent = angular[rightIndex].point;
    vo.leftTangent = angular[leftIndex].point;
    vo.rightRay = unit(vo.rightTangent);
    vo.leftRay = unit(vo.leftTangent);
    return vo;
}

std::vector<VelocityObstacle2D> ORCA::computeVO_AB(std::size_t agentIdx) const {
    std::vector<VelocityObstacle2D> result;
    if (agentIdx >= agents_.size())
        return result;
    for (std::size_t other = 0; other < agents_.size(); ++other)
        if (other != agentIdx)
            result.push_back(VO_AB(agentIdx, other));
    return result;
}

void ORCA::step(double deltaSeconds) {
    if (!(deltaSeconds > 0.0) || !std::isfinite(deltaSeconds))
        return;
    for (auto& agent : agents_) {
        agent.position.x += agent.velocity.x * deltaSeconds;
        agent.position.y += agent.velocity.y * deltaSeconds;
    }
}
