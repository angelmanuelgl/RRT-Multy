#ifndef UTILSGEOMETRY_H
#define UTILSGEOMETRY_H

#include "core/logger.h"
#include <array>
#include <string>
#include <vector>


namespace GEO{
    // --- --- ---- --- --- BASICOS --- --- --- ---- ---



    // --- --- --- PUNTOS --- --- ---
    struct Vec2 {
        double x = 0.0;
        double y = 0.0;

        constexpr Vec2& operator*=(double scalar) noexcept {
            x *= scalar;
            y *= scalar;
            return *this;
        }

        constexpr Vec2& operator+=(const Vec2& other) noexcept {
            x += other.x;
            y += other.y;
            return *this;
        }
        constexpr Vec2& operator-=(const Vec2& other) noexcept {
            x -= other.x;
            y -= other.y;
            return *this;
        }

        constexpr Vec2 operator-() const noexcept {
            return Vec2{-x, -y};
        }
    };

    constexpr Vec2 operator*(double scalar, Vec2 pt) noexcept {
        pt *= scalar;
        return pt;
    }

    constexpr Vec2 operator*(Vec2 pt, double scalar) noexcept {
        return scalar * pt;
    }

    constexpr Vec2 operator+(Vec2 lhs, const Vec2& rhs) noexcept {
        lhs += rhs;
        return lhs;
    }
    constexpr Vec2 operator-(Vec2 lhs, const Vec2& rhs) noexcept {
        lhs -= rhs;
        return lhs;
    }

    // --- operadores ---
    double cross(const Vec2& o, const Vec2& a, const Vec2& b);
    Vec2 unit(const Vec2& point);
    bool samePoint(const Vec2& a, const Vec2& b);

    // -- nombres ---
    using Point2D = Vec2;
    using Vector2D = Vec2;





    // --- POLIGONOS ---
    struct myPolygon{
        std::vector<Vec2> vertices;
        // -- usar como vector --
        constexpr std::size_t size() const noexcept {
            return vertices.size();
        }
        Vec2& operator[](std::size_t index) noexcept {
            if( index >= vertices.size() ) LOG_ERROR("mal acceso de memoria en myPolygon, indice fuera de rango");
            return vertices[index];
        }

        const Vec2& operator[](std::size_t index) const noexcept {
            if( index >= vertices.size() ) LOG_ERROR("mal acceso de memoria en myPolygon, indice fuera de rango");
            return vertices[index];
        }

        // --- oepradores ---
        myPolygon& operator*=(double scalar) {
            for (auto& v : vertices) {
                v *= scalar;
            }
            return *this;
        }

        myPolygon& operator+=(const Vec2& offset) {
            for (auto& v : vertices) {
                v += offset;
            }
            return *this;
        }
        bool containsOrigin(void){
            if( vertices.size() < 3)
                return false;
            bool positive = false;
            bool negative = false;
            const Vec2 origin{};
            for (std::size_t i = 0; i < vertices.size(); ++i) {
                const double side = cross(vertices[i], vertices[(i + 1) % vertices.size()], origin);
                positive = positive || side > 1e-10;
                negative = negative || side < -1e-10;
            }
            return !(positive && negative);
        }

    };
    inline myPolygon operator*(double scalar, myPolygon poly) {
        poly *= scalar;
        return poly;
    }

    inline myPolygon operator*(myPolygon poly, double scalar) {
        poly *= scalar;
        return poly;
    }
    inline myPolygon operator+(myPolygon poly, const Vec2& offset) {
        poly += offset;
        return poly;
    }
    inline myPolygon operator+(const Vec2& offset, myPolygon poly) {
        poly += offset;
        return poly;
    }




    // --- --- ---- SUMA DE MINKSOWSI --- --- --- ---

    myPolygon minkowskiSum(const myPolygon& a,
                           const myPolygon& b);


}
#endif // UTILSGEOMETRY_H
