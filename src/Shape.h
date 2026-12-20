#pragma once
#include "shaperesolver.h"
#include "pathops/Base.h"

namespace shaperesolver {
typedef shaperesolver_Result Result;
typedef shaperesolver_Point Point;
typedef shaperesolver_Segment Segment;
typedef shaperesolver_Shape Shape;
typedef shaperesolver_Verb Verb;
inline bool finitePoint(Point p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}
inline bool same(Point a, Point b) {
    return a.x == b.x && a.y == b.y;
}
inline int count(Verb v) {
    static const int counts[] = {1, 1, 2, 2, 3, 0};
    return counts[v];
}
template <class F> Result guard(F fn) {
#if defined(__EXCEPTIONS) || defined(_CPPUNWIND)
    try {
        return fn();
    } catch (const std::bad_alloc &) {
        return SHAPERESOLVER_OUT_OF_MEMORY;
    } catch (...) {
        return SHAPERESOLVER_OPERATION_FAILED;
    }
#else
    return fn();
#endif
}
SkPath toPath(const Shape &shape);
Result fromPath(Shape &shape, const SkPath &path);
} // namespace shaperesolver

struct shaperesolver_Shape {
    std::vector<shaperesolver::Verb> verbs;
    std::vector<shaperesolver::Point> points;
    std::vector<float> weights;
    shaperesolver_FillRule fill;
    explicit shaperesolver_Shape(shaperesolver_FillRule rule = SHAPERESOLVER_FILL_NONZERO)
        : fill(rule) {}
    bool active() const { return !verbs.empty() && verbs.back() != SHAPERESOLVER_CLOSE; }
    shaperesolver::Result append(shaperesolver::Verb verb, const shaperesolver::Point *p, float weight = 1);
};
