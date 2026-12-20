#include "Shape.h"
#include "pathops/SkPathOpsCurve.h"
#include <map>

namespace shaperesolver {
namespace {
struct Edge {
    SkPoint p[4];
    size_t index;
    Verb verb;
    float w;
    int n;
    float left, right, top, bottom;

    Edge(const Segment &s, size_t index)
        : p(), index(index), verb(s.verb == SHAPERESOLVER_CLOSE ? Verb(SHAPERESOLVER_LINE) : s.verb),
          w(s.weight), n(count(verb)), left(s.points[0].x), right(left), top(s.points[0].y),
          bottom(top) {
        for (int i = 0; i <= n; ++i) {
            p[i] = {s.points[i].x, s.points[i].y};
            left = std::min(left, p[i].fX);
            right = std::max(right, p[i].fX);
            top = std::min(top, p[i].fY);
            bottom = std::max(bottom, p[i].fY);
        }
    }
    SkDPoint at(double t) const { return CurveDPointAtT[verb](p, w, t); }
    bool loop() const {
        if (verb != SHAPERESOLVER_CUBIC || p[0] == p[3])
            return false;
        double t[2], s[2];
        if (SkClassifyCubic(p, t, s) != SkCubicType::kLoop || !s[0] || !s[1])
            return false;
        double a = t[0] / s[0], b = t[1] / s[1];
        return a >= 0 && a < b && b <= 1;
    }
};

struct Ring {
    std::vector<Edge> edges;
    double probeX, probeY;
    double low, high;
    int sign, depth;
    bool implicit;
    Ring() : probeX(0), probeY(0), low(DBL_MAX), high(-DBL_MAX), sign(0), depth(0), implicit(false) {}
};

// A crossing left by rounded subdivision can lie within a few float ULPs
// of two different endpoints. Only weld an endpoint pair implicated in
// an actual intersection, then rebuild the topology with the even-odd rule.
struct Repair {
    SkPoint from, to;
    size_t first, second;
    bool found;
    Repair() : first(0), second(0), found(false) {}
    void record(const Edge &a, const Edge &b, double t, double u) {
        SkPoint x = a.p[t < .5 ? 0 : a.n], y = b.p[u < .5 ? 0 : b.n];
        SkDPoint hit = a.at(t);
        if (x != y && AlmostEqualUlps(x.fX, y.fX) && AlmostEqualUlps(x.fY, y.fY) &&
            AlmostEqualUlps(x.fX, float(hit.fX)) && AlmostEqualUlps(x.fY, float(hit.fY))) {
            found = true;
            from = x;
            to = y;
        } else if (a.n == 1 && b.n == 1) {
            // Give both lines the same explicit vertex, including closing
            // lines. This also handles a residual bow tie of arbitrary size.
            first = std::min(a.index, b.index);
            second = std::max(a.index, b.index);
            to = hit.asSkPoint();
        }
    }
    void apply(SkPath &path) const {
        if (second) {
            size_t p = 0;
            for (size_t i = 0; i < first; ++i)
                p += count(path.verbs[i]);
            size_t q = p;
            for (size_t i = first; i < second; ++i)
                q += count(path.verbs[i]);
            path.verbs.insert(path.verbs.begin() + second, SkPath::kLine_Verb);
            path.pts.insert(path.pts.begin() + q, to);
            path.verbs.insert(path.verbs.begin() + first, SkPath::kLine_Verb);
            path.pts.insert(path.pts.begin() + p, to);
            return;
        }
        if (!found)
            return;
        size_t index = 0;
        for (Verb v : path.verbs) {
            index += count(v);
            if (v != SHAPERESOLVER_CLOSE && path.pts[index - 1] == from)
                path.pts[index - 1] = to;
        }
    }
};

bool crosses(const Edge &a, const Edge &b, Repair *repair) {
    if (a.verb < b.verb)
        return crosses(b, a, repair);
    if (a.n == 1) {
        // Evaluate proper crossings before Path Ops' near-point snapping.
        const auto side = [](const Edge &e, SkPoint p) -> double {
            return (double(e.p[1].fX) - e.p[0].fX) * (double(p.fY) - e.p[0].fY) -
                   (double(e.p[1].fY) - e.p[0].fY) * (double(p.fX) - e.p[0].fX);
        };
        double u = side(a, b.p[0]), v = side(a, b.p[1]), s = side(b, a.p[0]), t = side(b, a.p[1]);
        if (!u && !v && !s && !t)
            return std::max(a.left, b.left) < std::min(a.right, b.right) ||
                   std::max(a.top, b.top) < std::min(a.bottom, b.bottom);
        if (u * v >= 0 || s * t >= 0)
            return false;
        if (repair)
            repair->record(a, b, s / (s - t), u / (u - v));
        return true;
    }
    SkIntersections hits;
    hits.allowNear(false);
    hits.setMax(9);
    SkDQuad q1, q2;
    SkDConic r1, r2;
    SkDCubic c1, c2;
    if (b.n == 1) {
        if (a.n == 3)
            hits.cubicLine(a.p, b.p);
        else if (a.verb == SHAPERESOLVER_CONIC)
            hits.conicLine(a.p, a.w, b.p);
        else
            hits.quadLine(a.p, b.p);
    } else if (a.n == 3) {
        if (b.n == 3)
            hits.intersect(c1.set(a.p), c2.set(b.p));
        else if (b.verb == SHAPERESOLVER_CONIC)
            hits.intersect(c1.set(a.p), r2.set(b.p, b.w));
        else
            hits.intersect(c1.set(a.p), q2.set(b.p));
    } else if (a.verb == SHAPERESOLVER_CONIC) {
        if (b.verb == SHAPERESOLVER_CONIC)
            hits.intersect(r1.set(a.p, a.w), r2.set(b.p, b.w));
        else
            hits.intersect(r1.set(a.p, a.w), q2.set(b.p));
    } else
        hits.intersect(q1.set(a.p), q2.set(b.p));
    for (int i = 0; i < hits.used(); ++i) {
        double u = hits[0][i], v = hits[1][i];
        if (hits.isCoincident(i) || (u > 0 && u < 1 && v > 0 && v < 1)) {
            if (repair)
                repair->record(a, b, u, v);
            return true;
        }
    }
    return false;
}

bool hasCrossings(const std::vector<Ring> &rings, Repair *repair = nullptr) {
    std::vector<const Edge *> sorted;
    for (const Ring &ring : rings)
        for (const Edge &e : ring.edges) {
            if (e.loop())
                return true;
            sorted.push_back(&e);
        }
    std::sort(sorted.begin(), sorted.end(),
              [](const Edge *a, const Edge *b) { return a->left < b->left; });
    for (size_t i = 0; i < sorted.size(); ++i) {
        const Edge &a = *sorted[i];
        for (size_t j = i + 1; j < sorted.size() && sorted[j]->left <= a.right; ++j) {
            const Edge &b = *sorted[j];
            if (b.bottom < a.top || b.top > a.bottom)
                continue;
            if (crosses(a, b, repair))
                return true;
        }
    }
    return false;
}

// Split a walk at repeated vertices. A figure eight with a shared vertex
// becomes two rings without changing any control points or conic weights.
void splitWalk(std::vector<Ring> &rings, Ring &walk) {
    typedef std::pair<float, float> Key;
    std::map<Key, size_t> seen;
    std::vector<Edge> stack;
    for (const Edge &e : walk.edges) {
        seen[Key(e.p[0].fX, e.p[0].fY)] = stack.size();
        stack.push_back(e);
        std::map<Key, size_t>::iterator it = seen.find(Key(e.p[e.n].fX, e.p[e.n].fY));
        if (it == seen.end())
            continue;
        size_t from = it->second;
        Ring ring;
        for (size_t i = from; i < stack.size(); ++i) {
            seen.erase(Key(stack[i].p[0].fX, stack[i].p[0].fY));
            ring.edges.push_back(stack[i]);
        }
        stack.erase(stack.begin() + from, stack.end());
        ring.implicit = walk.implicit && &e == &walk.edges.back();
        if (ring.edges.size() > 2 || (ring.edges.size() == 1 && e.n == 3) ||
            (ring.edges.size() == 2 && (e.n > 1 || ring.edges.front().n > 1)))
            rings.push_back(std::move(ring));
    }
}

bool collect(const Shape &input, bool resolve, std::vector<Ring> &rings) {
    shaperesolver_Iterator it = shaperesolver_iterate(&input);
    Segment s;
    Ring walk;
    while (shaperesolver_next(&it, &s)) {
        if (s.verb == SHAPERESOLVER_MOVE) {
            if (!walk.edges.empty())
                return false;
            continue;
        }
        if (s.verb == SHAPERESOLVER_CLOSE) {
            if (!same(s.points[0], s.points[1])) {
                walk.edges.push_back(Edge(s, it.verbIndex - 1));
                walk.implicit = true;
            }
            if (resolve)
                splitWalk(rings, walk);
            else if (!walk.edges.empty())
                rings.push_back(std::move(walk));
            else
                return false;
            walk = Ring();
        } else {
            Edge e(s, it.verbIndex - 1);
            if (!resolve || e.left != e.right || e.top != e.bottom)
                walk.edges.push_back(e);
        }
    }
    return walk.edges.empty();
}

// Split at Y extrema. Each interval then contributes at most one hit.
// The half-open test counts shared vertices once and cancels local extrema.
struct Scan {
    double first;
    int sign, inside;
    Scan() : first(DBL_MAX), sign(0), inside(0) {}
};
Scan scan(const Ring &ring, double y, double query) {
    Scan hits;
    for (const Edge &e : ring.edges) {
        if (y < e.top || y >= e.bottom)
            continue;
        double t[4] = {}, coord[7] = {};
        for (int i = 0; i <= e.n; ++i)
            coord[2 * i] = e.p[i].fY;
        int n = 0;
        if (e.n == 3)
            n = SkDCubic::FindExtrema(coord, t + 1);
        else if (e.verb == SHAPERESOLVER_CONIC)
            n = SkDConic::FindExtrema(coord, e.w, t + 1);
        else if (e.n == 2)
            n = SkDQuad::FindExtrema(coord, t + 1);
        if (n == 2 && t[1] > t[2])
            std::swap(t[1], t[2]);
        t[n + 1] = 1;
        double a = e.p[0].fY;
        for (int i = 0; i <= n; ++i) {
            double lo = t[i], hi = t[i + 1], b = e.at(hi).fY;
            if ((a > y) != (b > y)) {
                double x;
                if (e.n == 1)
                    x = e.p[0].fX + (y - a) / (b - a) * (double(e.p[1].fX) - e.p[0].fX);
                else {
                    for (int step = 0; step < 54; ++step) {
                        double mid = (lo + hi) * .5;
                        if ((e.at(mid).fY > y) == (a > y))
                            lo = mid;
                        else
                            hi = mid;
                    }
                    x = e.at((lo + hi) * .5).fX;
                }
                if (x < hits.first) {
                    hits.first = x;
                    hits.sign = b < a ? 1 : -1;
                } else if (x == hits.first)
                    hits.sign = 0;
                if (x < query)
                    hits.inside ^= 1;
            }
            a = b;
        }
    }
    return hits;
}

bool classify(std::vector<Ring> &rings) {
    for (Ring &r : rings)
        for (const Edge &e : r.edges) {
            // Interior samples also cover a loop with identical endpoints.
            for (int i = 0; i <= 3; ++i) {
                double y = e.at(i / 3.).fY;
                r.low = std::min(r.low, y);
                r.high = std::max(r.high, y);
            }
        }
    for (Ring &r : rings) {
        for (int attempt = 0; attempt < 8 && !r.sign; ++attempt) {
            double y = r.low + (r.high - r.low) * ((attempt * 5 + 3) % 8 + .5) / 8;
            Scan own = scan(r, y, 0);
            if (!own.sign)
                continue;
            r.sign = own.sign;
            r.probeX = own.first;
            r.probeY = y;
            r.depth = 0;
            for (const Ring &other : rings) {
                if (&r == &other)
                    continue;
                Scan s = scan(other, y, own.first);
                if (s.first == own.first) {
                    r.sign = 0;
                    break;
                }
                r.depth += s.inside;
            }
        }
        if (!r.sign)
            return false;
    }
    return true;
}

Result orientRings(Shape &dst, std::vector<Ring> &rings, shaperesolver_FillRule fill, int outer) {
    if (!classify(rings))
        return SHAPERESOLVER_INVALID_GEOMETRY;
    Shape out;
    for (Ring &r : rings) {
        int sign = r.sign;
        if (fill == SHAPERESOLVER_FILL_EVEN_ODD)
            sign *= r.depth % 2 ? -1 : 1;
        else if (r.depth) {
            // Reuse the same non-ambiguous scanline that established nesting.
            sign = 0;
            for (const Ring &root : rings)
                if (!root.depth) {
                    if (scan(root, r.probeY, r.probeX).inside) {
                        sign = root.sign;
                        break;
                    }
                }
            if (!sign)
                return SHAPERESOLVER_INVALID_GEOMETRY;
        }
        bool reverse = sign != outer;
        size_t n = r.edges.size() - r.implicit;
        if (!n)
            return SHAPERESOLVER_INVALID_GEOMETRY;
        const Edge &last = r.edges[n - 1];
        SkPoint start = reverse ? last.p[last.n] : r.edges.front().p[0];
        Point move = {start.fX, start.fY};
        out.append(SHAPERESOLVER_MOVE, &move);
        for (size_t i = 0; i < n; ++i) {
            const Edge &e = r.edges[reverse ? n - 1 - i : i];
            Point p[3];
            for (int j = 0; j < e.n; ++j) {
                SkPoint q = e.p[reverse ? e.n - 1 - j : j + 1];
                p[j] = {q.fX, q.fY};
            }
            Result status = out.append(e.verb, p, e.w);
            if (status != SHAPERESOLVER_SUCCESS)
                return status;
        }
        out.append(SHAPERESOLVER_CLOSE, nullptr);
    }
    dst = std::move(out);
    return SHAPERESOLVER_SUCCESS;
}

// Equivalent input with traversal reversed. Used only after a failed
// simplification. Reversing all subpaths preserves the nonzero filled set.
SkPath reversed(const SkPath &path) {
    SkPath out(path.fill), part;
    SkPath::Iter it(path);
    while (it.next()) {
        if (it.fVerb == SkPath::kMove_Verb) {
            SkPathPriv::ReverseAddPath(&out, part);
            part.reset();
        }
        part.verbs.push_back(it.fVerb);
        const SkPoint *p = it.fPoints + (it.fVerb != SkPath::kMove_Verb);
        part.pts.insert(part.pts.end(), p, p + count(it.fVerb));
        if (it.weight)
            part.weights.push_back(*it.weight);
    }
    SkPathPriv::ReverseAddPath(&out, part);
    return out;
}

void closeOpen(SkPath &path) {
    std::vector<unsigned char> closed;
    closed.reserve(path.verbs.size() + 1);
    bool active = false;
    for (unsigned char v : path.verbs) {
        if (v == SkPath::kMove_Verb && active)
            closed.push_back(SkPath::kClose_Verb);
        closed.push_back(v);
        active = v != SkPath::kClose_Verb;
    }
    if (active)
        closed.push_back(SkPath::kClose_Verb);
    path.verbs.swap(closed);
}
} // namespace
} // namespace shaperesolver

using namespace shaperesolver;
Result shaperesolver_orient(Shape *shape, shaperesolver_Orientation outer) {
    if (!shape || (outer != 1 && outer != -1))
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&]() -> Result {
        std::vector<Ring> rings;
        if (!collect(*shape, false, rings) || shape->active() || hasCrossings(rings))
            return SHAPERESOLVER_INVALID_GEOMETRY;
        return orientRings(*shape, rings, shape->fill, outer);
    });
}

Result shaperesolver_resolve(Shape *dst, const Shape *src, shaperesolver_Orientation outer) {
    if (!dst || !src || (outer != 1 && outer != -1))
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&]() -> Result {
        SkPath input = toPath(*src);
        for (int attempt = 0; attempt < 8; ++attempt) {
            PathResult simplified = Simplify(input);
            if (!simplified)
                simplified = Simplify(reversed(input));
            if (!simplified) {
                // Swapping axes changes sweep order without rounding any coordinates.
                // Reflection preserves both fill rules. Restore axes before orientation.
                for (SkPoint &p : input.pts)
                    std::swap(p.fX, p.fY);
                simplified = Simplify(input);
                if (!simplified)
                    return SHAPERESOLVER_OPERATION_FAILED;
                for (SkPoint &p : simplified.path.pts)
                    std::swap(p.fX, p.fY);
            }
            input = std::move(*simplified);
            closeOpen(input);
            Shape shape;
            Result result = fromPath(shape, input);
            if (result != SHAPERESOLVER_SUCCESS)
                return result;
            std::vector<Ring> rings;
            if (!collect(shape, true, rings))
                return SHAPERESOLVER_OPERATION_FAILED;
            Repair repair;
            if (!hasCrossings(rings, &repair))
                return orientRings(*dst, rings, SHAPERESOLVER_FILL_EVEN_ODD, outer);
            repair.apply(input);
            // Reprocess surviving crossings under the even-odd rule. A
            // persistent numerical ambiguity must never replace the destination.
        }
        return SHAPERESOLVER_OPERATION_FAILED;
    });
}
