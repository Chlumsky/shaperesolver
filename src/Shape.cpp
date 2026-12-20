#include "Shape.h"

namespace shaperesolver {
template <class T> static void reserveExtra(std::vector<T> &v, size_t extra) {
    if (v.capacity() - v.size() < extra)
        v.reserve(std::max(v.size() + extra, 2 * v.capacity() + 8));
}

SkPath toPath(const Shape &s) {
    SkPath p(s.fill == SHAPERESOLVER_FILL_NONZERO ? SkPathFillType::kWinding
                                                  : SkPathFillType::kEvenOdd);
    p.verbs = s.verbs;
    p.weights = s.weights;
    p.pts.reserve(s.points.size());
    for (Point a : s.points)
        p.pts.push_back({a.x, a.y});
    return p;
}

Result fromPath(Shape &dst, const SkPath &p) {
    if (!p.isFinite())
        return SHAPERESOLVER_OPERATION_FAILED;
    Shape s(p.fill == SkPathFillType::kEvenOdd ? SHAPERESOLVER_FILL_EVEN_ODD
                                               : SHAPERESOLVER_FILL_NONZERO);
    s.verbs = p.verbs;
    s.weights = p.weights;
    s.points.reserve(p.pts.size());
    for (SkPoint a : p.pts)
        s.points.push_back({a.fX, a.fY});
    dst = std::move(s);
    return SHAPERESOLVER_SUCCESS;
}
} // namespace shaperesolver

using namespace shaperesolver;

Result Shape::append(Verb v, const Point *p, float weight) {
    if (v != SHAPERESOLVER_MOVE && !active())
        return SHAPERESOLVER_INVALID_GEOMETRY;
    int n = count(v);
    for (int i = 0; i < n; ++i)
        if (!finitePoint(p[i]))
            return SHAPERESOLVER_INVALID_GEOMETRY;
    if (v == SHAPERESOLVER_CONIC) {
        if (!std::isfinite(weight) || weight <= 0)
            return SHAPERESOLVER_INVALID_GEOMETRY;
        if (weight == 1)
            v = SHAPERESOLVER_QUAD;
    }
    if (v == SHAPERESOLVER_MOVE && active() && verbs.back() == v) {
        points.back() = *p;
        return SHAPERESOLVER_SUCCESS;
    }
    reserveExtra(verbs, 1);
    reserveExtra(points, n);
    if (v == SHAPERESOLVER_CONIC)
        weights.push_back(weight);
    verbs.push_back(v);
    if (n)
        points.insert(points.end(), p, p + n);
    return SHAPERESOLVER_SUCCESS;
}

Shape *shaperesolver_create(shaperesolver_FillRule rule) {
    if (rule != SHAPERESOLVER_FILL_EVEN_ODD && rule != SHAPERESOLVER_FILL_NONZERO)
        return nullptr;
    Shape *shape = nullptr;
    guard([&] {
        shape = new (std::nothrow) Shape(rule);
        return shape ? SHAPERESOLVER_SUCCESS : SHAPERESOLVER_OUT_OF_MEMORY;
    });
    return shape;
}
void shaperesolver_destroy(Shape *s) {
    delete s;
}
void shaperesolver_clear(Shape *s) {
    if (s) {
        s->verbs.clear();
        s->weights.clear();
        s->points.clear();
    }
}
Result shaperesolver_copy(Shape *dst, const Shape *src) {
    if (!dst || !src)
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&]() -> Result {
        if (dst != src)
            *dst = Shape(*src);
        return SHAPERESOLVER_SUCCESS;
    });
}
shaperesolver_FillRule shaperesolver_getFillRule(const Shape *s) {
    return s ? s->fill : SHAPERESOLVER_FILL_NONZERO;
}
void shaperesolver_setFillRule(Shape *s, shaperesolver_FillRule rule) {
    if (s && (rule == SHAPERESOLVER_FILL_NONZERO || rule == SHAPERESOLVER_FILL_EVEN_ODD))
        s->fill = rule;
}
static Result add(Shape *s, Verb v, const Point *p, float w = 1) {
    if (!s)
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&] { return s->append(v, p, w); });
}
Result shaperesolver_moveTo(Shape *s, float x, float y) {
    Point p = {x, y};
    return add(s, SHAPERESOLVER_MOVE, &p);
}
Result shaperesolver_lineTo(Shape *s, float x, float y) {
    Point p = {x, y};
    return add(s, SHAPERESOLVER_LINE, &p);
}
Result shaperesolver_quadTo(Shape *s, float a, float b, float x, float y) {
    Point p[] = {{a, b}, {x, y}};
    return add(s, SHAPERESOLVER_QUAD, p);
}
Result shaperesolver_conicTo(Shape *s, float a, float b, float x, float y, float weight) {
    Point p[] = {{a, b}, {x, y}};
    return add(s, SHAPERESOLVER_CONIC, p, weight);
}
Result shaperesolver_cubicTo(Shape *s, float a, float b, float c, float d, float x, float y) {
    Point p[] = {{a, b}, {c, d}, {x, y}};
    return add(s, SHAPERESOLVER_CUBIC, p);
}
Result shaperesolver_close(Shape *s) {
    return add(s, SHAPERESOLVER_CLOSE, nullptr);
}

shaperesolver_PathData shaperesolver_getPathData(const Shape *s) {
    if (!s)
        return {};
    return {s->verbs.data(),  s->verbs.size(),   s->points.data(),
            s->points.size(), s->weights.data(), s->weights.size()};
}
shaperesolver_Iterator shaperesolver_iterate(const Shape *s) {
    shaperesolver_Iterator it = {};
    it.data = shaperesolver_getPathData(s);
    return it;
}
int shaperesolver_next(shaperesolver_Iterator *it, Segment *seg) {
    if (!it || !seg || it->verbIndex >= it->data.verbCount)
        return 0;
    *seg = Segment();
    Verb v = it->data.verbs[it->verbIndex++];
    seg->verb = v;
    seg->weight = v == SHAPERESOLVER_CONIC ? it->data.weights[it->weightIndex++] : 1;
    seg->points[0] = it->current;
    if (v == SHAPERESOLVER_MOVE) {
        it->start = it->current = seg->points[0] = it->data.points[it->pointIndex++];
    } else if (v == SHAPERESOLVER_CLOSE) {
        it->current = seg->points[1] = it->start;
    } else {
        for (int i = 1; i <= count(v); ++i)
            seg->points[i] = it->data.points[it->pointIndex++];
        it->current = seg->points[count(v)];
    }
    return 1;
}

Result shaperesolver_op(Shape *dst, const Shape *a, const Shape *b, shaperesolver_Operation op) {
    if (!dst || !a || !b || unsigned(op) > SHAPERESOLVER_XOR)
        return SHAPERESOLVER_INVALID_ARGUMENT;
    static const SkPathOp mapping[] = {kUnion_SkPathOp, kIntersect_SkPathOp, kDifference_SkPathOp,
                                       kReverseDifference_SkPathOp, kXOR_SkPathOp};
    return guard([&]() -> Result {
        PathResult result = Op(toPath(*a), toPath(*b), mapping[op]);
        return result ? fromPath(*dst, *result) : SHAPERESOLVER_OPERATION_FAILED;
    });
}
