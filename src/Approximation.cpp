#include "Shape.h"

namespace shaperesolver {
namespace {
struct D {
    double x, y;
    D operator+(D b) const { return {x + b.x, y + b.y}; }
    D operator-(D b) const { return {x - b.x, y - b.y}; }
    D operator*(double k) const { return {x * k, y * k}; }
    double length() const { return std::hypot(x, y); }
    Point rounded() const { return {float(x), float(y)}; }
};
D precise(Point p) {
    return {p.x, p.y};
}

struct Approximation {
    Shape &out;
    double tolerance;

    // Bernstein basis functions are nonnegative and sum to one. Include
    // rounding of the output control polygon in the geometric error bound.
    Result emit(D a, D b, D c, double bound) {
        Point q[] = {b.rounded(), c.rounded()};
        double rounding =
            std::max((precise(out.points.back()) - a).length(),
                     std::max((precise(q[0]) - b).length(), (precise(q[1]) - c).length()));
        if (bound + rounding > tolerance)
            return SHAPERESOLVER_OPERATION_FAILED;
        return out.append(SHAPERESOLVER_QUAD, q);
    }
    Result conic(D a, D b, D c, double w, int depth) {
        // Difference from the polynomial quadratic is
        // 2t(1-t)(w-1)(b-Q(t)) / (1+2t(1-t)(w-1)).
        double bound = std::abs(w - 1) / (1 + w) * std::max((b - a).length(), (c - b).length());
        if (bound <= tolerance && emit(a, b, c, bound) == SHAPERESOLVER_SUCCESS)
            return SHAPERESOLVER_SUCCESS;
        if (!depth)
            return SHAPERESOLVER_OPERATION_FAILED;
        D ab = (a + b * w) * (1 / (1 + w)), bc = (c + b * w) * (1 / (1 + w)), m = (ab + bc) * .5;
        double next = std::sqrt((1 + w) * .5);
        Result r = conic(a, ab, m, next, depth - 1);
        return r == SHAPERESOLVER_SUCCESS ? conic(m, bc, c, next, depth - 1) : r;
    }
    Result cubic(D a, D b, D c, D d, int depth) {
        D q = ((b + c) * 3 - (a + d)) * .25;
        // Elevate the candidate quadratic and compare cubic control points.
        double bound =
            std::max((b - (a + q * 2) * (1. / 3)).length(), (c - (d + q * 2) * (1. / 3)).length());
        if (bound <= tolerance && emit(a, q, d, bound) == SHAPERESOLVER_SUCCESS)
            return SHAPERESOLVER_SUCCESS;
        if (!depth)
            return SHAPERESOLVER_OPERATION_FAILED;
        D ab = (a + b) * .5, bc = (b + c) * .5, cd = (c + d) * .5;
        D left = (ab + bc) * .5, right = (bc + cd) * .5, m = (left + right) * .5;
        Result r = cubic(a, ab, left, m, depth - 1);
        return r == SHAPERESOLVER_SUCCESS ? cubic(m, right, cd, d, depth - 1) : r;
    }
};

Result simplifyCurves(Shape *dst, const Shape *src, float tolerance, Verb target) {
    if (!dst || !src || !(tolerance > 0) || !std::isfinite(tolerance))
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&]() -> Result {
        Shape result(src->fill);
        Approximation approx = {result, tolerance};
        shaperesolver_Iterator it = shaperesolver_iterate(src);
        Segment edge;
        while (shaperesolver_next(&it, &edge)) {
            Point *p = edge.points;
            Result r;
            if (edge.verb != target)
                r = result.append(edge.verb, p + (edge.verb != SHAPERESOLVER_MOVE), edge.weight);
            else if (target == SHAPERESOLVER_CONIC)
                r = approx.conic(precise(p[0]), precise(p[1]), precise(p[2]), edge.weight, 20);
            else
                r = approx.cubic(precise(p[0]), precise(p[1]), precise(p[2]), precise(p[3]), 20);
            if (r != SHAPERESOLVER_SUCCESS)
                return r;
        }
        *dst = std::move(result);
        return SHAPERESOLVER_SUCCESS;
    });
}
} // namespace
} // namespace shaperesolver
shaperesolver_Result shaperesolver_simplifyConics(shaperesolver::Shape *dst, const shaperesolver::Shape *src,
                                                  float tolerance) {
    return shaperesolver::simplifyCurves(dst, src, tolerance, SHAPERESOLVER_CONIC);
}
shaperesolver_Result shaperesolver_simplifyCubics(shaperesolver::Shape *dst, const shaperesolver::Shape *src,
                                                  float tolerance) {
    return shaperesolver::simplifyCurves(dst, src, tolerance, SHAPERESOLVER_CUBIC);
}
