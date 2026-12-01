#include "geometry/UtilsGeometry.h"

namespace GEO{
    constexpr double lengthEps = 1e-9;

    // --- --- ---- BASICOS --- --- ----
    bool samePoint(const Vec2& a, const Vec2& b){
        return std::hypot(a.x - b.x, a.y - b.y) <= lengthEps;
    }

    double cross(const Vec2& o, const Vec2& a, const Vec2& b) {
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    }

    Vec2 unit(const Vec2& point) {
        const double length = std::hypot(point.x, point.y);
        return length > 0.0 ? Vec2{point.x / length, point.y / length}
                            : Vec2{};
    }



    // --- --- ---- SUMA DE MINKSOWSI --- --- --- ---

    // En UtilsGeometry.cpp, dentro de GEO::minkowskiSum:
#include <algorithm>
#include <cmath>

    myPolygon minkowskiSum(const myPolygon& a,
                           const myPolygon& b) {
        std::vector<Vec2> sums;
        sums.reserve(a.vertices.size() * b.vertices.size());
        for (const auto& pa : a.vertices) {
            for (const auto& pb : b.vertices) {
                sums.push_back({pa.x + pb.x, pa.y + pb.y});
            }
        }

        std::sort(sums.begin(), sums.end(), [](const Vec2& p, const Vec2& q) {
            return p.x < q.x || (p.x == q.x && p.y < q.y);
        });

        sums.erase(std::unique(sums.begin(), sums.end(), [](const Vec2& p, const Vec2& q) {
                       return samePoint(p, q);
                   }), sums.end());

        myPolygon result;
        if (sums.size() < 3) {
            result.vertices = std::move(sums);
            return result;
        }

        std::vector<Vec2> lower;
        lower.reserve(sums.size());
        for (const auto& p : sums) {
            while (lower.size() >= 2 && cross(lower[lower.size() - 2], lower.back(), p) <= lengthEps) {
                lower.pop_back();
            }
            lower.push_back(p);
        }

        std::vector<Vec2> upper;
        upper.reserve(sums.size());
        for (auto it = sums.rbegin(); it != sums.rend(); ++it) {
            while (upper.size() >= 2 && cross(upper[upper.size() - 2], upper.back(), *it) <= lengthEps) {
                upper.pop_back();
            }
            upper.push_back(*it);
        }

        lower.pop_back();
        upper.pop_back();
        lower.insert(lower.end(), upper.begin(), upper.end());

        if (lower.size() >= 3) {
            result.vertices = std::move(lower);
        }
        return result;
    }

} // namespace GEO