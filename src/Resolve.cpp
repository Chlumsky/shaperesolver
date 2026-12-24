#include "Shape.h"
#include "pathops/SkPathOpsCurve.h"
#include "pathops/SkPathOpsRect.h"
#include <array>
#include <map>

namespace shaperesolver {
namespace {
// Skia's thresholds suit coordinates between about ten and ten thousand, not far
// from the origin relative to the size of the outline. Get there with a translation
// and a scale by a power of two, neither of which rounds.
class Frame {
    float offset[2];
    int exponent;

  public:
    explicit Frame(const std::vector<SkPoint> &points) : offset(), exponent(0) {
        double low[2] = {DBL_MAX, DBL_MAX}, high[2] = {-DBL_MAX, -DBL_MAX};
        for (const SkPoint &p : points)
            for (int axis = 0; axis < 2; ++axis) {
                low[axis] = std::min(low[axis], double(axis ? p.fY : p.fX));
                high[axis] = std::max(high[axis], double(axis ? p.fY : p.fX));
            }
        if (points.empty())
            return;
        const double extent = std::max(high[0] - low[0], high[1] - low[1]);
        double size = 0;
        for (int axis = 0; axis < 2; ++axis) {
            const bool negative = -low[axis] > high[axis];
            double furthest = negative ? -low[axis] : high[axis];
            if (extent * 64 < furthest) {
                offset[axis] = float(negative ? high[axis] : low[axis]);
                furthest = extent;
            }
            size = std::max(size, furthest);
        }
        if (size > 0 && (size < 8 || size >= 8192))
            exponent = 9 - std::ilogb(size);
    }
    void enter(SkPath &path) const {
        for (SkPoint &p : path.pts)
            p = {std::ldexp(p.fX - offset[0], exponent), std::ldexp(p.fY - offset[1], exponent)};
    }
    void leave(SkPath &path) const {
        for (SkPoint &p : path.pts)
            p = {std::ldexp(p.fX, -exponent) + offset[0], std::ldexp(p.fY, -exponent) + offset[1]};
    }
    // The original origin. Coordinates are rounded in proportion to the distance to it.
    SkDPoint origin() const {
        return {-std::ldexp(double(offset[0]), exponent), -std::ldexp(double(offset[1]), exponent)};
    }
};

bool before(SkPoint p, SkPoint q) {
    return p.fX < q.fX || (p.fX == q.fX && p.fY < q.fY);
}

// Skia's intersections depend slightly on the direction and order of the edges. The
// geometry is always stored in the same direction, whichever way a contour traverses
// it, so that the analysis of a contour does not depend on its orientation.
struct Edge {
    SkPoint p[4];
    Verb verb;
    bool backward; // traversed from the last point to the first
    int n;
    float w;
    float left, right, top, bottom;
    SkDPoint origin;
    double tolerance; // differences that rounding of the coordinates accounts for

    Edge(const SkPoint *points, Verb v, float weight, SkDPoint origin)
        : p(), verb(v), backward(false), n(count(v)), w(weight), left(points[0].fX),
          right(left), top(points[0].fY), bottom(top), origin(origin) {
        std::copy(points, points + n + 1, p);
        for (int i = 1; i <= n; ++i) {
            left = std::min(left, p[i].fX);
            right = std::max(right, p[i].fX);
            top = std::min(top, p[i].fY);
            bottom = std::max(bottom, p[i].fY);
        }
        for (int i = 0, j = n; i < j && !backward && !before(p[i], p[j]); ++i, --j)
            backward = before(p[j], p[i]);
        if (backward)
            std::reverse(p, p + n + 1);
        const auto distance = [&](SkDPoint q) {
            return std::max(std::max(std::abs(left - q.fX), std::abs(right - q.fX)),
                            std::max(std::abs(top - q.fY), std::abs(bottom - q.fY)));
        };
        // Skia computes with these coordinates. The original ones are only rounded.
        tolerance = FLT_EPSILON * std::max(16 * distance({0, 0}), 4 * distance(origin));
    }
    // Ends in the order of traversal.
    SkPoint start() const { return p[backward ? n : 0]; }
    SkPoint end() const { return p[backward ? 0 : n]; }
    double extent() const { return std::max(double(right) - left, double(bottom) - top); }
    // Whether a point is inside the bounds or within the tolerance of them.
    bool isAround(SkDPoint q) const {
        return q.fX >= left - tolerance && q.fX <= right + tolerance && q.fY >= top - tolerance &&
               q.fY <= bottom + tolerance;
    }
    SkDPoint at(double t) const { return CurveDPointAtT[verb](p, w, t); }
    // The coordinate along a scanline, or across it with the opposite argument.
    double at(double t, bool vertical) const { return vertical ? at(t).fY : at(t).fX; }
    SkDVector tangent(double t) const {
        SkDVector v = CurveDSlopeAtT[verb](p, w, t);
        v.normalize();
        return v;
    }
    // Replace the points of a part of this edge, given in the order in which it is stored.
    // Its precision depends on the points it was computed from.
    Edge with(const SkPoint *points, float weight) const {
        Edge e(points, verb, weight, origin);
        e.backward = e.backward != backward;
        e.tolerance = tolerance;
        return e;
    }
    // The part between two parameters, with exact ends.
    Edge part(double t0, double t1, SkPoint from, SkPoint to) const {
        SkPoint q[4] = {from, to};
        float weight = 1;
        if (n == 3) {
            SkDCubic curve;
            curve = curve.set(p).subDivide(t0, t1);
            q[1] = curve[1].asSkPoint();
            q[2] = curve[2].asSkPoint();
        } else if (verb == SHAPERESOLVER_CONIC) {
            SkDConic curve;
            curve = curve.set(p, w).subDivide(t0, t1);
            q[1] = curve[1].asSkPoint();
            weight = curve.fWeight;
        } else if (n == 2) {
            SkDQuad curve;
            curve = curve.set(p).subDivide(t0, t1);
            q[1] = curve[1].asSkPoint();
        }
        q[n] = to;
        return with(q, weight);
    }
    // Find the parameters where a cubic crosses itself.
    bool loop(double t[2]) const {
        double s[2];
        if (verb != SHAPERESOLVER_CUBIC || p[0] == p[3] ||
            SkClassifyCubic(p, t, s) != SkCubicType::kLoop || !s[0] || !s[1])
            return false;
        t[0] /= s[0];
        t[1] /= s[1];
        return t[0] >= 0 && t[0] < t[1] && t[1] <= 1;
    }
    // Find the parameters, in order, of the extrema in the direction of a scanline, or
    // across it with the opposite argument.
    int extrema(bool vertical, double t[2]) const {
        double coord[7] = {};
        for (int i = 0; i <= n; ++i)
            coord[2 * i] = vertical ? p[i].fY : p[i].fX;
        const int found = n == 3                         ? SkDCubic::FindExtrema(coord, t)
                          : verb == SHAPERESOLVER_CONIC ? SkDConic::FindExtrema(coord, w, t)
                          : n == 2                      ? SkDQuad::FindExtrema(coord, t)
                                                        : 0;
        if (found == 2 && t[0] > t[1])
            std::swap(t[0], t[1]);
        return found;
    }
    // The direction in which the edge as a whole crosses a scanline when traversed, or 0.
    int crossing(double y, bool vertical) const {
        const SkPoint a = start(), b = end();
        return ((vertical ? b.fX : b.fY) > y) - ((vertical ? a.fX : a.fY) > y);
    }
    // Find where the edge crosses scanlines, which are vertical if so specified. Calls
    // back with the index of the scanline, the parameter, and whether the edge crosses
    // in the positive direction as it is stored. Scanlines have to be in order.
    // The half-open test counts shared vertices once and cancels local extrema.
    template <class F>
    void scan(const double *y, int lines, bool vertical, double error, F found) const {
        const float low = vertical ? left : top, high = vertical ? right : bottom;
        const int first = int(std::lower_bound(y, y + lines, double(low)) - y);
        if (first == lines || y[first] >= high)
            return;
        // Split at extrema. Each interval then contributes at most one hit.
        double t[4] = {};
        const int splits = extrema(!vertical, t + 1);
        t[splits + 1] = 1;
        double a = vertical ? p[0].fX : p[0].fY;
        for (int i = 0; i <= splits; ++i) {
            const double b = i < splits ? at(t[i + 1], !vertical) : vertical ? p[n].fX : p[n].fY;
            for (int line = first; line < lines && y[line] < high; ++line)
                if ((a > y[line]) != (b > y[line]))
                    found(line,
                          solve(y[line], vertical, error, t[i], t[i + 1], a - y[line], b - y[line]),
                          b > y[line]);
            a = b;
        }
    }
    template <class F> void scan(double y, bool vertical, F found) const {
        scan(&y, 1, vertical, 1e-13 * std::abs(y),
             [&](int, double t, bool positive) { found(t, positive); });
    }

  private:
    // Regula falsi. Reducing the weight of a persistent end keeps it from stalling.
    double solve(double y, bool vertical, double error, double lo, double hi, double a,
                 double b) const {
        if (n == 1)
            return a / (a - b);
        double x = lo;
        for (int step = 0, last = 0; step < 100 && hi - lo > 1e-15; ++step) {
            x = lo + (hi - lo) * (a / (a - b));
            if (!(x > lo && x < hi))
                break;
            const double c = at(x, !vertical) - y;
            if (std::abs(c) <= error)
                break;
            if ((c > 0) == (a > 0)) {
                lo = x;
                a = c;
                b *= last > 0 ? .5 : 1;
                last = 1;
            } else {
                hi = x;
                b = c;
                a *= last < 0 ? .5 : 1;
                last = -1;
            }
        }
        return x;
    }
};

struct Ring {
    SkPoint start; // of the contour
    std::vector<Edge> edges;
    std::vector<size_t> enclosing; // indices of the rings around this one
    int sign;
    bool implicit; // whether the last edge is implied by closing the contour
    Ring() : start(), sign(0), implicit(false) {}
};
typedef std::vector<Ring> Rings;
// Vertices to insert into edges, by parameter. The order of the edges is arbitrary.
typedef std::map<const Edge *, std::map<double, SkPoint>> Cuts;

// Conics with an extreme weight almost follow their control polygon or their chord, and
// turn abruptly. Skia cannot resolve them. Subdivision makes the weight moderate.
bool isModerate(float weight) {
    return weight >= 1.f / 256 && weight <= 256;
}
void addConic(SkPath &path, const SkConic &conic) {
    const float limit = 1 << 24;
    SkConic halves[2];
    if (isModerate(conic.fW))
        path.conicTo(conic.fPts[1], conic.fPts[2], conic.fW);
    else if (conic.fW > 1 / limit && conic.fW < limit && conic.chopAt(.5f, halves)) {
        addConic(path, halves[0]);
        addConic(path, halves[1]);
    } else {
        if (conic.fW > 1)
            path.lineTo(conic.fPts[1]);
        path.lineTo(conic.fPts[2]);
    }
}
SkPath limitWeights(const SkPath &path) {
    if (std::all_of(path.weights.begin(), path.weights.end(), isModerate))
        return path;
    SkPath out(path.fill);
    SkPath::Iter it(path);
    while (it.next())
        if (it.fVerb == SkPath::kConic_Verb)
            addConic(out, SkConic(it.fPoints, *it.weight));
        else {
            const SkPoint *p = it.fPoints + (it.fVerb != SkPath::kMove_Verb);
            out.verbs.push_back(it.fVerb);
            out.pts.insert(out.pts.end(), p, p + count(it.fVerb));
        }
    return out;
}

// Split a walk at repeated vertices. A figure eight with a shared vertex
// becomes two rings without changing any control points or conic weights.
void splitWalk(Rings &rings, Ring &walk) {
    std::vector<SkPoint> starts;
    for (const Edge &e : walk.edges)
        starts.push_back(e.start());
    std::sort(starts.begin(), starts.end(), before);
    if (walk.edges.size() > 2 && std::adjacent_find(starts.begin(), starts.end()) == starts.end()) {
        rings.push_back(std::move(walk));
        return;
    }
    typedef std::pair<float, float> Key;
    std::map<Key, size_t> seen;
    std::vector<Edge> stack;
    for (const Edge &e : walk.edges) {
        seen[Key(e.start().fX, e.start().fY)] = stack.size();
        stack.push_back(e);
        std::map<Key, size_t>::iterator it = seen.find(Key(e.end().fX, e.end().fY));
        if (it == seen.end())
            continue;
        const size_t from = it->second;
        Ring ring;
        for (size_t i = from; i < stack.size(); ++i) {
            seen.erase(Key(stack[i].start().fX, stack[i].start().fY));
            ring.edges.push_back(stack[i]);
        }
        stack.erase(stack.begin() + from, stack.end());
        ring.implicit = walk.implicit && &e == &walk.edges.back();
        if (ring.edges.size() > 2 || (ring.edges.size() == 1 && e.n == 3) ||
            (ring.edges.size() == 2 && (e.n > 1 || ring.edges.front().n > 1)))
            rings.push_back(std::move(ring));
    }
}

// Which rings to turn a contour into: one with all its edges, one without the edges that
// have no extent, such as between repeated points, or simple ones without them.
enum class Detail { kAll, kSolid, kSimple };

// Turn closed contours into rings. Returns false if a contour is open.
bool collect(const SkPath &path, SkDPoint origin, Detail detail, Rings &rings) {
    SkPath::Iter it(path);
    SkPoint start = {};
    Ring walk;
    bool open = false, valid = true;
    while (it.next()) {
        if (it.fVerb == SkPath::kMove_Verb) {
            valid = valid && !open;
            start = it.fPoints[0];
            open = true;
        } else if (it.fVerb == SkPath::kClose_Verb) {
            const SkPoint line[] = {it.fPoints[0], start};
            if (line[0] != start) {
                walk.edges.push_back(Edge(line, SHAPERESOLVER_LINE, 1, origin));
                walk.implicit = true;
            }
            // Relative coordinates accumulate the rounding of a contour up to the origin.
            double most = 0;
            for (const Edge &e : walk.edges)
                most = std::max(most, e.tolerance);
            for (Edge &e : walk.edges)
                e.tolerance = std::max(e.tolerance, most / 4);
            if (detail == Detail::kSimple)
                splitWalk(rings, walk);
            else {
                walk.start = start;
                rings.push_back(std::move(walk));
            }
            walk = Ring();
            open = false;
        } else {
            const Edge e(it.fPoints, it.fVerb, it.weight ? *it.weight : 1, origin);
            if (detail == Detail::kAll || e.extent() > 0)
                walk.edges.push_back(e);
        }
    }
    return valid && !open;
}

// The order in which to intersect two edges, as Skia requires it for different verbs.
bool precedes(const Edge &a, const Edge &b) {
    if (a.verb != b.verb)
        return a.verb > b.verb;
    return std::lexicographical_compare(a.p, a.p + 4, b.p, b.p + 4, before);
}

bool isNear(SkPoint p, SkDPoint q, double tolerance) {
    return std::abs(q.fX - p.fX) <= tolerance && std::abs(q.fY - p.fY) <= tolerance;
}

// The end of an edge from which it cannot be told apart at a parameter, if any. An edge
// can also return to its end.
const SkPoint *nearEnd(const Edge &e, double t) {
    if (isNear(e.p[0], e.at(t), e.tolerance) && isNear(e.p[0], e.at(t * .5), e.tolerance))
        return e.p;
    if (isNear(e.p[e.n], e.at(t), e.tolerance) && isNear(e.p[e.n], e.at((1 + t) * .5), e.tolerance))
        return e.p + e.n;
    return nullptr;
}

// Find where an edge passes a point within the tolerance. Close to the point, at least
// one scanline crosses the edge steeply.
template <class F> void pass(const Edge &e, SkDPoint q, F found) {
    if (!e.isAround(q))
        return;
    for (bool vertical : {false, true})
        e.scan(vertical ? q.fX : q.fY, vertical, [&](double t, bool) {
            if (std::abs(e.at(t, vertical) - (vertical ? q.fY : q.fX)) <= e.tolerance)
                found(t);
        });
}

// Parameters to test an edge at.
const double probes[] = {.4437, .2718, .7391};

// Whether an edge stays within the tolerance of another.
bool coincide(const Edge &a, const Edge &b) {
    return std::all_of(std::begin(probes), std::end(probes), [&](double t) {
        const SkDPoint q = a.at(t);
        bool close = isNear(b.p[0], q, b.tolerance) || isNear(b.p[b.n], q, b.tolerance);
        pass(b, q, [&](double) { close = true; });
        return close;
    });
}

// Find where an edge meets a ray, as a signed distance from the ray's origin.
// An intersection further than the limit from the previous one belongs to another
// part of the edge. Skia also extends lines, and moves parameters just past the end
// of a curve onto the end, which may be far from the ray if a conic's weight is large.
bool follow(const Edge &e, const SkDLine &ray, double limit, double &distance) {
    SkIntersections hits;
    (*CurveIntersectRay[e.verb])(e.p, e.w, ray, &hits);
    const double previous = distance;
    bool found = false;
    for (int i = 0; i < hits.used(); ++i) {
        if (hits[0][i] < 0 || hits[0][i] > 1)
            continue;
        const SkDVector direction = ray[1] - ray[0], offset = e.at(hits[0][i]) - ray[0];
        const double d = offset.dot(direction);
        const double beside = offset.fX * direction.fY - offset.fY * direction.fX;
        if (std::abs(d - previous) <= limit && std::abs(beside) <= limit / 8) {
            limit = std::abs(d - previous);
            distance = d;
            found = true;
        }
    }
    return found;
}

// The side of a on which b continues past a common point. Zero means that one
// of them ends before the distance between them exceeds the tolerance.
int side(const Edge &a, const Edge &b, double t, double u, bool parallel, int direction) {
    const double tolerance = std::max(a.tolerance, b.tolerance);
    SkDVector x = a.tangent(t), y = b.tangent(u);
    // Both are functions of the bisector's direction, however steep the crossing.
    const double sign = parallel ? 1 : -1;
    x = {x.fX + sign * y.fX, x.fY + sign * y.fY};
    x.normalize();
    if (!x.isFinite())
        return 0;
    const SkDPoint origin = a.at(t);
    double p = 0, q = 0;
    for (double step = direction * tolerance;; step *= 2) {
        const SkDPoint from = {origin.fX + step * x.fX, origin.fY + step * x.fY};
        const SkDLine ray = {{from, {from.fX - x.fY, from.fY + x.fX}}};
        const double limit = 4 * std::abs(step);
        if (!follow(a, ray, limit, p) || !follow(b, ray, limit, q))
            return 0;
        if (std::abs(q - p) > tolerance)
            return q > p ? 1 : -1;
    }
}

// Whether two edges cross inside both, either at a point or along a common part.
bool cross(const Edge &a, const Edge &b, double t0, double u0, double t1, double u1) {
    const bool parallel = (t0 != t1 && u0 != u1 ? (t1 - t0) * (u1 - u0)
                                                : a.tangent(t0).dot(b.tangent(u0))) >= 0;
    const SkPoint *start = parallel ? b.p : b.p + b.n, *end = parallel ? b.p + b.n : b.p;
    if (nearEnd(a, t0) == a.p || nearEnd(a, t1) == a.p + a.n || nearEnd(b, u0) == start ||
        nearEnd(b, u1) == end)
        return false;
    return side(a, b, t0, u0, parallel, -1) * side(a, b, t1, u1, parallel, 1) < 0;
}

// Whether the part of two edges between common points is common to both. It continues up
// to an end of one of them, unlike where they are only tangent to each other. Around a
// common vertex, any two edges are within the tolerance of each other.
bool share(const Edge &a, const Edge &b, double t0, double u0, double t1, double u1) {
    if ((!nearEnd(a, t0) && !nearEnd(b, u0)) || (!nearEnd(a, t1) && !nearEnd(b, u1)))
        return false;
    const Edge part = a.part(t0, t1, a.at(t0).asSkPoint(), a.at(t1).asSkPoint());
    return part.extent() > 4 * std::max(a.tolerance, b.tolerance) && coincide(part, b);
}

// Report the parameters of all common points. Return whether the edges cross inside
// both or share a part, as opposed to contact without a change of sides or within the
// tolerance, such as between edges tangent at a shared vertex. Crossings at vertices take
// more than two edges to recognize.
template <class F> bool meet(const Edge &a, const Edge &b, F found) {
    if (a.n == 1) {
        const auto offset = [](const Edge &e, SkPoint q) -> double {
            return (double(e.p[1].fX) - e.p[0].fX) * (double(q.fY) - e.p[0].fY) -
                   (double(e.p[1].fY) - e.p[0].fY) * (double(q.fX) - e.p[0].fX);
        };
        const double p = offset(a, b.p[0]), q = offset(a, b.p[1]), r = offset(b, a.p[0]),
                     s = offset(b, a.p[1]);
        if (!p && !q && !r && !s) {
            // Collinear lines overlap if an end of one is inside the other.
            const bool vertical = a.bottom - a.top > a.right - a.left;
            const auto along = [&](SkPoint q) { return double(vertical ? q.fY : q.fX); };
            const double from = along(a.p[0]), length = along(a.p[1]) - from;
            const double t = (along(b.p[0]) - from) / length, u = (along(b.p[1]) - from) / length;
            if (std::max(t, u) <= 0 || std::min(t, u) >= 1)
                return false;
            found(t, 0);
            found(u, 1);
            found(0, t / (t - u));
            found(1, (t - 1) / (t - u));
            const double overlap = std::min(std::max(t, u), 1.) - std::max(std::min(t, u), 0.);
            return overlap * std::abs(length) > std::max(a.tolerance, b.tolerance);
        }
        if (p * q > 0 || r * s > 0 || p == q || r == s)
            return false;
        const double t = r / (r - s), u = p / (p - q);
        found(t, u);
        return cross(a, b, t, u, t, u);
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
    bool crossing = false;
    for (int i = 0; i < hits.used(); ++i) {
        const int first = i;
        found(hits[0][i], hits[1][i]);
        while (hits.isCoincident(first) && i + 1 < hits.used() && hits.isCoincident(i + 1)) {
            ++i;
            found(hits[0][i], hits[1][i]);
        }
        crossing = crossing || cross(a, b, hits[0][first], hits[1][first], hits[0][i], hits[1][i]) ||
                   share(a, b, hits[0][first], hits[1][first], hits[0][i], hits[1][i]);
    }
    return crossing;
}

// An approximation of an edge within its tolerance, if possible, with the bounds of groups
// of chords.
struct Chords {
    enum { most = 256, size = 8 };
    int n;
    std::vector<SkDPoint> p;
    std::vector<SkDRect> bounds;
    explicit Chords(const Edge &e) : n(1) {
        // The error is a fraction of the second derivative, over the number squared.
        double bend = 0;
        for (int i = 1; i < e.n; ++i)
            bend = std::max(bend, std::hypot(double(e.p[i - 1].fX) - 2. * e.p[i].fX + e.p[i + 1].fX,
                                             double(e.p[i - 1].fY) - 2. * e.p[i].fY + e.p[i + 1].fY));
        if (e.n > 1)
            n = size;
        while (n < most && double(n) * n * 8 * e.tolerance < e.n * (e.n - 1) * bend)
            n *= 2;
        p.reserve(n + 1);
        for (int i = 0; i <= n; ++i)
            p.push_back(e.at(double(i) / n));
        for (int i = 0; i < n; i += size) {
            SkDRect rect;
            rect.set(p[i]);
            for (int j = 1; j <= size && i + j <= n; ++j)
                rect.add(p[i + j]);
            bounds.push_back(rect);
        }
    }
};

// Intersect the lines through two chords. The parameters are relative to their length.
bool intersect(SkDPoint a0, SkDPoint a1, SkDPoint b0, SkDPoint b1, double &t, double &u) {
    const SkDVector x = a1 - a0, y = b1 - b0, z = b0 - a0;
    const double area = x.fX * y.fY - x.fY * y.fX;
    t = (z.fX * y.fY - z.fY * y.fX) / area;
    u = (z.fX * x.fY - z.fY * x.fX) / area;
    return area != 0;
}

// Skia can miss crossings of curves that stay close to each other. Search for them with
// chords.
template <class F>
void search(const Edge &a, const Chords &p, const Edge &b, const Chords &q, F found) {
    const double tolerance = std::max(a.tolerance, b.tolerance);
    const auto refine = [&](double t, double u) {
        double x, y;
        for (double step = 1; step > 1e-7; step /= 8) {
            // At first, the length of a chord to both sides.
            const double dt = step / p.n, du = step / q.n;
            const double t0 = std::max(t - dt, 0.), t1 = std::min(t + dt, 1.);
            const double u0 = std::max(u - du, 0.), u1 = std::min(u + du, 1.);
            if (!intersect(a.at(t0), a.at(t1), b.at(u0), b.at(u1), x, y))
                break;
            t = SkTPin(t0 + x * (t1 - t0), 0., 1.);
            u = SkTPin(u0 + y * (u1 - u0), 0., 1.);
        }
        const SkDVector error = a.at(t) - b.at(u);
        if (std::max(std::abs(error.fX), std::abs(error.fY)) <= tolerance)
            found(t, u);
    };
    const int size = Chords::size;
    for (int k = 0; k < p.n; k += size)
        for (int l = 0; l < q.n; l += size) {
            if (!p.bounds[k / size].intersects(q.bounds[l / size]))
                continue;
            for (int i = k; i < std::min(k + size, p.n); ++i)
                for (int j = l; j < std::min(l + size, q.n); ++j) {
                    double x, y;
                    if (intersect(p.p[i], p.p[i + 1], q.p[j], q.p[j + 1], x, y) && x >= 0 && x <= 1 &&
                        y >= 0 && y <= 1)
                        refine((i + x) / p.n, (j + y) / q.n);
                }
        }
}

// Whether a line separates two edges, except for a common vertex. Try the direction
// that suits the control points best.
bool areSeparate(const Edge &a, const Edge &b, double margin) {
    const SkPoint *common = nullptr;
    for (int i : {0, a.n})
        for (int j : {0, b.n})
            if (a.p[i] == b.p[j]) {
                if (common)
                    return false;
                common = a.p + i;
            }
    // Average the directions to the points of each edge from the common vertex.
    SkDVector toward[2] = {};
    for (int i = 0; i < 2; ++i) {
        const Edge &e = i ? b : a;
        for (int j = 0; j <= e.n; ++j) {
            toward[i].fX += double(e.p[j].fX) - (common ? common->fX : 0);
            toward[i].fY += double(e.p[j].fY) - (common ? common->fY : 0);
        }
        if (common)
            toward[i].normalize();
        else
            toward[i] = {toward[i].fX / (e.n + 1), toward[i].fY / (e.n + 1)};
    }
    SkDVector normal = {toward[1].fX - toward[0].fX, toward[1].fY - toward[0].fY};
    normal.normalize();
    if (!normal.isFinite())
        return false;
    double high = -DBL_MAX, low = DBL_MAX;
    for (int i = 0; i < 2; ++i) {
        const Edge &e = i ? b : a;
        for (int j = 0; j <= e.n; ++j)
            if (!common || e.p[j] != *common) {
                const double d = e.p[j].fX * normal.fX + e.p[j].fY * normal.fY;
                i ? low = std::min(low, d) : high = std::max(high, d);
            }
    }
    if (!common)
        return low > high + margin;
    const double d = common->fX * normal.fX + common->fY * normal.fY;
    return high < d - margin && low > d + margin;
}

void cut(Cuts &cuts, const Edge &e, double t, SkPoint vertex) {
    if (t > 0 && t < 1)
        cuts[&e][t] = vertex;
}

// Skia can miss a vertex that is on an edge except for rounding.
void touch(Cuts &cuts, const Edge &e, SkPoint q) {
    pass(e, {q.fX, q.fY}, [&](double t) {
        if (!nearEnd(e, t))
            cut(cuts, e, t, q);
    });
}

// Whether the points of an edge are on a line, and its direction.
bool isFlat(const Edge &e, SkDVector &along) {
    const auto from = [&](int i) -> SkDVector {
        return {double(e.p[i].fX) - e.p[0].fX, double(e.p[i].fY) - e.p[0].fY};
    };
    along = {};
    for (int i = 1; i <= e.n; ++i)
        if (from(i).lengthSquared() > along.lengthSquared())
            along = from(i);
    along.normalize();
    for (int i = 1; i <= e.n; ++i)
        if (!(std::abs(from(i).fX * along.fY - from(i).fY * along.fX) <= e.tolerance))
            return false;
    return true;
}

// A flat curve covers a part of the line twice if it turns around. Cut it there. Returns
// the length of that part.
double unfold(Cuts &cuts, const Edge &e) {
    double t[2], length = 0;
    SkDVector along;
    if (e.n == 1 || !isFlat(e, along))
        return 0;
    SkDPoint last = e.at(0);
    const auto advance = [&](SkDPoint q) {
        length += (q - last).length();
        last = q;
    };
    for (int i = 0, n = e.extrema(std::abs(along.fY) > std::abs(along.fX), t); i < n; ++i) {
        cut(cuts, e, t[i], e.at(t[i]).asSkPoint());
        advance(e.at(t[i]));
    }
    advance(e.at(1));
    return (length - (last - e.at(0)).length()) / 2;
}

// Finds edges that a scanline can cross, or come within the tolerance of.
class Index {
    struct Item {
        size_t id;
        const Edge *edge;
    };
    std::vector<Item> items;
    struct Axis {
        double low, scale;
        std::vector<size_t> starts; // of each bin
        std::vector<Item> bins;
        size_t bin(double y) const {
            return size_t(SkTPin((y - low) * scale, 0., double(starts.size() - 2)));
        }
    } axes[2];

  public:
    void add(size_t id, const Edge &e) { items.push_back({id, &e}); }
    void build() {
        for (bool vertical : {false, true}) {
            Axis &axis = axes[vertical];
            const auto from = [=](const Item &i) {
                return (vertical ? i.edge->left : i.edge->top) - i.edge->tolerance;
            };
            const auto to = [=](const Item &i) {
                return (vertical ? i.edge->right : i.edge->bottom) + i.edge->tolerance;
            };
            double high = -DBL_MAX, total = 0;
            axis.low = DBL_MAX;
            for (const Item &item : items) {
                axis.low = std::min(axis.low, from(item));
                high = std::max(high, to(item));
                total += to(item) - from(item);
            }
            // Edges can be in several bins, but only in two on average.
            const double size = high - axis.low, n = double(items.size());
            const double count = total > 0 ? std::ceil(n * std::min(size / total, 1.)) : 1;
            axis.scale = total > 0 ? count / size : 0;
            axis.starts.assign(size_t(count) + 1, 0);
            for (const Item &item : items)
                for (size_t i = axis.bin(from(item)); i <= axis.bin(to(item)); ++i)
                    ++axis.starts[i];
            for (size_t i = 1; i < axis.starts.size(); ++i)
                axis.starts[i] += axis.starts[i - 1];
            axis.bins.resize(axis.starts.back());
            for (size_t k = items.size(); k-- > 0;)
                for (size_t i = axis.bin(from(items[k])); i <= axis.bin(to(items[k])); ++i)
                    axis.bins[--axis.starts[i]] = items[k];
        }
    }
    template <class F> void find(double y, bool vertical, F found) const {
        const Axis &axis = axes[vertical];
        const size_t bin = axis.bin(y);
        for (size_t i = axis.starts[bin]; i < axis.starts[bin + 1]; ++i)
            found(axis.bins[i].id, *axis.bins[i].edge);
    }
};

// Returns whether any edges cross. If thorough, finds all contact between edges, and the
// cuts that turn it into common vertices.
bool intersect(const Rings &rings, Cuts &cuts, bool thorough) {
    std::vector<const Edge *> edges;
    std::map<const Edge *, Chords> chords;
    const auto chordsOf = [&](const Edge *e) -> const Chords & {
        const std::map<const Edge *, Chords>::iterator it = chords.find(e);
        return it != chords.end() ? it->second : chords.insert({e, Chords(*e)}).first->second;
    };
    double coarsest = 0;
    bool crossing = false;
    for (const Ring &ring : rings)
        for (const Edge &e : ring.edges) {
            double t[2];
            if (e.loop(t)) {
                const SkPoint vertex = e.at(t[0]).asSkPoint();
                cut(cuts, e, t[0], vertex);
                cut(cuts, e, t[1], vertex);
                crossing = true;
            }
            // An edge that folds back shares that part with itself.
            crossing |= unfold(cuts, e) > 4 * e.tolerance;
            if (thorough && e.n > 1) {
                touch(cuts, e, e.p[0]);
                touch(cuts, e, e.p[e.n]);
            }
            edges.push_back(&e);
            coarsest = std::max(coarsest, e.tolerance);
        }
    std::sort(edges.begin(), edges.end(),
              [](const Edge *a, const Edge *b) { return a->left < b->left; });
    for (size_t i = 0; i < edges.size(); ++i)
        for (size_t j = i + 1; j < edges.size(); ++j) {
            if (crossing && !thorough)
                return true;
            const Edge *a = edges[i], *b = edges[j];
            const double margin = std::max(a->tolerance, b->tolerance);
            if (b->left > a->right + coarsest)
                break;
            if (b->left > a->right + margin || b->bottom < a->top - margin ||
                b->top > a->bottom + margin || areSeparate(*a, *b, margin))
                continue;
            for (int k : {0, 1}) {
                touch(cuts, *a, b->p[k * b->n]);
                touch(cuts, *b, a->p[k * a->n]);
            }
            if (precedes(*b, *a))
                std::swap(a, b);
            const auto found = [&](double t, double u) {
                // Skia can pair parameters of different points.
                if ((a->at(t) - b->at(u)).length() > 64 * margin)
                    return;
                const SkPoint rounded = a->at(t).asSkPoint(), *p = nearEnd(*a, t), *q = nearEnd(*b, u);
                if (!p)
                    cut(cuts, *a, t, q ? *q : rounded);
                if (!q)
                    cut(cuts, *b, u, p ? *p : rounded);
            };
            crossing |= meet(*a, *b, found);
            if (thorough)
                search(*a, chordsOf(a), *b, chordsOf(b), found);
            else if (!crossing && b->n > 1)
                search(*a, chordsOf(a), *b, chordsOf(b),
                       [&](double t, double u) { crossing |= cross(*a, *b, t, u, t, u); });
        }
    if (thorough) {
        // More than two edges can coincide. Cut all of them at the same vertices. The bounds
        // of short pieces tell which edges are close to a vertex.
        const int most = 16;
        SkDRect bounds;
        for (size_t i = 0; i < edges.size(); ++i)
            i ? bounds.add(edges[i]->at(0)) : bounds.set(edges[i]->at(0));
        std::vector<Edge> pieces;
        std::vector<size_t> owners;
        for (size_t i = 0; i < edges.size(); ++i) {
            const Edge &e = *edges[i];
            const double size = std::max(bounds.width(), bounds.height()) / most;
            const int count = e.extent() < most * size ? int(e.extent() / size) + 1 : most;
            for (int j = 0; j < count; ++j) {
                const double t0 = double(j) / count, t1 = double(j + 1) / count;
                pieces.push_back(e.part(t0, t1, e.at(t0).asSkPoint(), e.at(t1).asSkPoint()));
                owners.push_back(i);
            }
        }
        Index index;
        for (size_t i = 0; i < pieces.size(); ++i)
            index.add(owners[i], pieces[i]);
        index.build();
        std::vector<SkPoint> vertices;
        for (const Edge *e : edges) {
            const Cuts::const_iterator it = cuts.find(e);
            if (it != cuts.end())
                for (const std::pair<const double, SkPoint> &vertex : it->second)
                    vertices.push_back(vertex.second);
        }
        std::sort(vertices.begin(), vertices.end(), before);
        vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());
        for (SkPoint q : vertices)
            index.find(q.fY, false, [&](size_t i, const Edge &piece) {
                if (piece.isAround({q.fX, q.fY}))
                    touch(cuts, *edges[i], q);
            });
    }
    return crossing;
}

// A point on an edge and the scanline through it that crosses the edge more steeply.
struct Probe {
    const Edge &edge;
    double t;
    SkDVector direction;
    bool vertical;
    double x, y; // along and across the scanline
    Probe(const Edge &e, double t)
        : edge(e), t(t), direction(e.tangent(t)),
          vertical(std::abs(direction.fX) > std::abs(direction.fY)), x(e.at(t, vertical)),
          y(e.at(t, !vertical)) {}
    // Distance of an intersection of the scanline from the point.
    double distance(const Edge &e, double u) const {
        return &e == &edge && std::abs(u - t) < 1e-6 ? 0 : e.at(u, vertical) - x;
    }
    // The sign of the area enclosed by an outline that contains the edge and does or
    // does not contain the part of the scanline before the point.
    int sign(bool filledBefore) const {
        const bool positive = (vertical ? direction.fX > 0 : direction.fY < 0) != edge.backward;
        return filledBefore != positive ? 1 : -1;
    }
};

// Whether a point on an edge is clear of others, close to the opposite side of the same
// ring, or only close to another ring.
enum class Place { kClear, kNarrow, kShared };

// Find the orientation of a ring and the rings around it from a clear point on one of its
// edges.
Place locate(const Index &index, size_t ring, const Probe &probe, double tolerance, int &sign,
             std::vector<size_t> &enclosing) {
    bool filled = false, narrow = false, shared = false;
    std::vector<size_t> crossed;
    index.find(probe.y, probe.vertical, [&](size_t id, const Edge &e) {
        bool odd = false;
        if ((probe.vertical ? e.bottom : e.right) < probe.x - tolerance)
            odd = e.crossing(probe.y, probe.vertical) != 0;
        else if ((probe.vertical ? e.top : e.left) <= probe.x + tolerance)
            e.scan(probe.y, probe.vertical, [&](double t, bool) {
                const double distance = probe.distance(e, t);
                if (&e == &probe.edge && !distance)
                    return;
                if (std::abs(distance) <= tolerance)
                    (id == ring ? narrow : shared) = true;
                odd ^= distance < 0;
            });
        if (odd && id == ring)
            filled = !filled;
        else if (odd)
            crossed.push_back(id);
    });
    if (narrow || shared)
        return narrow ? Place::kNarrow : Place::kShared;
    sign = probe.sign(filled);
    // Crossing a ring twice leads out of it.
    enclosing.clear();
    std::sort(crossed.begin(), crossed.end());
    for (size_t id : crossed)
        if (!enclosing.empty() && enclosing.back() == id)
            enclosing.pop_back();
        else
            enclosing.push_back(id);
    return Place::kClear;
}

// Find the orientation of rings and the rings around them. All edges have to agree. If they
// do not, the ring crosses itself or another ring. The direction of an edge shorter than
// the tolerance does not mean anything. The result is clear if it could not be different
// for another start or orientation.
bool classify(Rings &rings, bool &clear) {
    std::vector<size_t> enclosing;
    Index index;
    for (size_t i = 0; i < rings.size(); ++i)
        for (const Edge &e : rings[i].edges)
            index.add(i, e);
    index.build();
    clear = true;
    for (size_t i = 0; i < rings.size(); ++i) {
        Ring &ring = rings[i];
        if (ring.edges.empty()) {
            ring.sign = 1;
            continue;
        }
        bool shared = false;
        for (const Edge &e : ring.edges) {
            if (e.extent() <= e.tolerance)
                continue;
            bool covered = true;
            for (double t : probes) {
                int sign;
                const Place place = locate(index, i, Probe(e, t), e.tolerance, sign, enclosing);
                covered = covered && place == Place::kShared;
                if (place != Place::kClear)
                    continue;
                if (!ring.sign) {
                    ring.sign = sign;
                    ring.enclosing = enclosing;
                } else if (sign != ring.sign || enclosing != ring.enclosing)
                    return false;
                break;
            }
            shared = shared || covered;
        }
        if (ring.sign)
            continue;
        // The nesting of rings that coincide is ambiguous.
        if (shared)
            return false;
        // The ring is too narrow to find a clear point, so any will do.
        clear = false;
        const SkDPoint origin = ring.edges[0].at(0);
        double area = 0;
        bool found = false;
        for (const Edge &e : ring.edges) {
            int sign;
            found = found ||
                    locate(index, i, Probe(e, .5), 0, sign, ring.enclosing) == Place::kClear;
            for (int k = 0; k < 8; ++k) {
                const SkDVector a = e.at(k / 8.) - origin, b = e.at((k + 1) / 8.) - origin;
                area += (a.fX * b.fY - a.fY * b.fX) * (e.backward ? -1 : 1);
            }
        }
        ring.sign = area < 0 ? -1 : 1;
    }
    return true;
}

// Orders edges around a common vertex by where they leave a circle around it. Unlike
// tangents, this also works for edges that are tangent to each other.
class Fan {
    static const int steps = 32;
    struct Side {
        const Edge *edge;
        bool out;     // whether the edge starts at the vertex
        double reach; // the size of the largest circle that the edge leaves only once
        double angle; // where it leaves the circle that is common to all edges
    };
    SkPoint center;
    double radius;
    std::vector<Side> sides;

    double distance(const Side &s, double t) const {
        const SkDPoint p = s.edge->at(s.out != s.edge->backward ? t : 1 - t);
        return (p - SkDPoint{center.fX, center.fY}).length();
    }
    double angle(const Side &s, double r) const {
        int i = 1;
        while (i < steps && distance(s, double(i) / steps) < r)
            ++i;
        double lo = double(i - 1) / steps, hi = double(i) / steps;
        for (int step = 0; step < 40; ++step) {
            const double mid = (lo + hi) * .5;
            (distance(s, mid) < r ? lo : hi) = mid;
        }
        const SkDPoint p = s.edge->at(s.out != s.edge->backward ? hi : 1 - hi);
        return std::atan2(p.fY - center.fY, p.fX - center.fX);
    }

  public:
    explicit Fan(SkPoint center) : center(center), radius(DBL_MAX) {}
    void add(const Edge &e, bool out) {
        Side side = {&e, out, 0, 0};
        for (int i = 1; i <= steps; ++i) {
            const double d = distance(side, double(i) / steps);
            if (d <= side.reach)
                break;
            side.reach = d;
        }
        radius = std::min(radius, side.reach / 2);
        sides.push_back(side);
    }
    void build() {
        for (Side &side : sides)
            side.angle = angle(side, radius);
    }
    // The angle between two edges by the order in which they were added, more than 0 and up
    // to a full turn. Close to the vertex, their order can be due to rounding.
    double turn(size_t from, size_t to) const {
        const Side &a = sides[from], &b = sides[to];
        const double tolerance = std::max(a.edge->tolerance, b.edge->tolerance);
        double turn = std::remainder(a.angle - b.angle, 2 * SK_DoublePI);
        for (double r = radius; r > 0 && r * 4 <= std::min(a.reach, b.reach) &&
                                std::abs(turn) * r <= tolerance;) {
            r *= 2;
            turn = std::remainder(angle(a, r) - angle(b, r), 2 * SK_DoublePI);
        }
        return turn > 0 ? turn : turn + 2 * SK_DoublePI;
    }
};

bool isFilled(int winding, bool evenOdd) {
    return evenOdd ? winding % 2 != 0 : winding != 0;
}

// Cut edges as specified, and join vertices that are within the tolerance of each other.
std::vector<Edge> divide(const Rings &rings, const Cuts &cuts) {
    std::vector<Edge> parts;
    for (const Ring &ring : rings)
        for (const Edge &e : ring.edges) {
            const Cuts::const_iterator it = cuts.find(&e);
            if (it == cuts.end()) {
                parts.push_back(e);
                continue;
            }
            double t = 0;
            SkPoint from = e.p[0];
            const auto cut = [&](double to, SkPoint vertex) {
                parts.push_back(e.part(t, to, from, vertex));
                t = to;
                from = vertex;
            };
            for (const std::pair<const double, SkPoint> &c : it->second)
                cut(c.first, c.second);
            cut(1, e.p[e.n]);
        }
    struct End {
        SkPoint point;
        size_t part;
        bool last;
    };
    std::vector<End> ends;
    for (size_t i = 0; i < parts.size(); ++i)
        for (bool last : {false, true})
            ends.push_back({parts[i].p[last ? parts[i].n : 0], i, last});
    // Ends at the same point have to stay together. One with a larger tolerance can always
    // follow the others.
    std::sort(ends.begin(), ends.end(), [&](const End &a, const End &b) {
        return a.point == b.point ? parts[a.part].tolerance < parts[b.part].tolerance
                                  : before(a.point, b.point);
    });
    for (size_t i = 0; i < ends.size(); ++i) {
        const double tolerance = parts[ends[i].part].tolerance;
        for (size_t j = i; j-- > 0 && ends[i].point.fX - ends[j].point.fX <= tolerance;)
            if (std::abs(ends[i].point.fY - ends[j].point.fY) <= tolerance) {
                ends[i].point = ends[j].point;
                break;
            }
    }
    std::vector<std::array<SkPoint, 2>> joined(parts.size());
    for (const End &end : ends)
        joined[end.part][end.last] = end.point;
    std::vector<Edge> result;
    for (size_t i = 0; i < parts.size(); ++i) {
        const Edge &e = parts[i];
        // What is left of an edge between two cuts at the same vertex can enclose nothing.
        SkDVector along;
        if (joined[i][0] == joined[i][1] && (e.extent() <= 4 * e.tolerance || isFlat(e, along)))
            continue;
        SkPoint q[4];
        std::copy(e.p, e.p + 4, q);
        q[0] = joined[i][0];
        q[e.n] = joined[i][1];
        result.push_back(e.with(q, e.w));
    }
    return result;
}

// Keep the parts of edges that bound the filled region, and link them so that they do
// not cross at vertices. The new rings have to be interpreted as even-odd.
bool link(Rings &rings, const std::vector<Edge> &parts, bool evenOdd) {
    typedef std::pair<float, float> Key;
    // Parts that coincide act as one, represented by the first.
    std::vector<size_t> group(parts.size());
    std::vector<std::vector<size_t>> members(parts.size());
    std::map<std::pair<Key, Key>, std::vector<size_t>> between;
    Index index;
    for (size_t i = 0; i < parts.size(); ++i) {
        const SkPoint from = parts[i].p[0], to = parts[i].p[parts[i].n];
        std::vector<size_t> &first = between[{{from.fX, from.fY}, {to.fX, to.fY}}];
        size_t k = 0;
        while (k < first.size() && !coincide(parts[first[k]], parts[i]))
            ++k;
        if (k == first.size())
            first.push_back(i);
        group[i] = first[k];
        members[group[i]].push_back(i);
        index.add(i, parts[i]);
    }
    index.build();
    std::vector<Edge> bounds;
    for (size_t i = 0; i < parts.size(); ++i) {
        if (group[i] != i)
            continue;
        // Decide where the closest other part is the furthest away.
        double clearance = -1;
        int sign = 0;
        for (double t : probes) {
            const Probe probe(parts[i], t);
            const bool positive = (probe.vertical ? probe.direction.fX : probe.direction.fY) > 0;
            int before = 0, across = 0;
            double closest = DBL_MAX;
            index.find(probe.y, probe.vertical, [&](size_t j, const Edge &part) {
                const double from = (probe.vertical ? part.top : part.left) - probe.x;
                const double to = (probe.vertical ? part.bottom : part.right) - probe.x;
                if (group[j] != i && (from > 0 || to < 0)) {
                    closest = std::min(closest, std::max(from, -to));
                    before += to < 0 ? part.crossing(probe.y, probe.vertical) : 0;
                    return;
                }
                // One intersection with each edge of the group is at the point itself.
                double own = group[j] == i ? DBL_MAX : 0;
                int ownDirection = 0;
                part.scan(probe.y, probe.vertical, [&](double u, bool up) {
                    double distance = probe.distance(part, u);
                    int direction = up != part.backward ? 1 : -1;
                    if (std::abs(distance) < std::abs(own)) {
                        std::swap(distance, own);
                        std::swap(direction, ownDirection);
                    }
                    if (!direction)
                        return;
                    closest = std::min(closest, std::abs(distance));
                    before += distance < 0 ? direction : 0;
                });
            });
            for (size_t j : members[i])
                across += positive != parts[j].backward ? 1 : -1;
            if (closest <= clearance)
                continue;
            clearance = closest;
            const bool filled = isFilled(before, evenOdd);
            sign = filled != isFilled(before + across, evenOdd) ? probe.sign(filled) : 0;
        }
        if (sign) {
            bounds.push_back(parts[i]);
            bounds.back().backward = parts[i].backward != (sign < 0);
        }
    }
    // The filled region is now on the same side of all edges. Continue each with the
    // one that bounds the same part of it, which is next to it around the vertex.
    struct Vertex {
        std::vector<size_t> in, out;
    };
    std::map<Key, Vertex> vertices;
    for (size_t i = 0; i < bounds.size(); ++i) {
        vertices[Key(bounds[i].start().fX, bounds[i].start().fY)].out.push_back(i);
        vertices[Key(bounds[i].end().fX, bounds[i].end().fY)].in.push_back(i);
    }
    // It can be wrong whether a part about as short as the tolerance bounds the region. Then,
    // the walk ends at one of its vertices and starts again at the other. Connect them.
    struct Gap {
        SkPoint point;
        double tolerance;
    };
    std::vector<Gap> ends, starts;
    for (const std::pair<const Key, Vertex> &v : vertices) {
        const std::vector<size_t> &in = v.second.in, &out = v.second.out;
        const SkPoint q = {v.first.first, v.first.second};
        for (size_t i = out.size(); i < in.size(); ++i)
            ends.push_back({q, bounds[in[i]].tolerance});
        for (size_t i = in.size(); i < out.size(); ++i)
            starts.push_back({q, bounds[out[i]].tolerance});
    }
    for (const Gap &end : ends) {
        size_t best = 0;
        double least = DBL_MAX;
        for (size_t i = 0; i < starts.size(); ++i) {
            const double d = std::max(std::abs(double(starts[i].point.fX) - end.point.fX),
                                      std::abs(double(starts[i].point.fY) - end.point.fY));
            if (d < least) {
                least = d;
                best = i;
            }
        }
        // Every part has a start and an end, so there are as many of both.
        const double tolerance = std::max(end.tolerance, starts[best].tolerance);
        if (least > 4 * tolerance)
            return false;
        const SkPoint line[] = {end.point, starts[best].point};
        vertices[Key(line[0].fX, line[0].fY)].out.push_back(bounds.size());
        vertices[Key(line[1].fX, line[1].fY)].in.push_back(bounds.size());
        bounds.push_back(Edge(line, SHAPERESOLVER_LINE, 1, parts[0].origin));
        bounds.back().tolerance = tolerance;
        starts.erase(starts.begin() + best);
    }
    std::vector<size_t> next(bounds.size());
    for (const std::pair<const Key, Vertex> &v : vertices) {
        const std::vector<size_t> &in = v.second.in, &out = v.second.out;
        if (in.size() == 1) {
            next[in[0]] = out[0];
            continue;
        }
        Fan fan({v.first.first, v.first.second});
        for (size_t i : in)
            fan.add(bounds[i], false);
        for (size_t i : out)
            fan.add(bounds[i], true);
        fan.build();
        std::vector<bool> used(out.size());
        for (size_t i = 0; i < in.size(); ++i) {
            size_t best = 0;
            double least = DBL_MAX;
            for (size_t j = 0; j < out.size(); ++j) {
                const double turn = fan.turn(i, in.size() + j);
                if (turn < least) {
                    least = turn;
                    best = j;
                }
            }
            if (used[best])
                return false;
            used[best] = true;
            next[in[i]] = out[best];
        }
    }
    rings.clear();
    std::vector<bool> done(bounds.size());
    for (size_t i = 0; i < bounds.size(); ++i) {
        Ring walk;
        for (size_t j = i; !done[j]; j = next[j]) {
            done[j] = true;
            walk.edges.push_back(bounds[j]);
        }
        splitWalk(rings, walk);
    }
    return true;
}

// Rebuild the boundary of the filled region from edges that can cross. Joining vertices
// moves edges, which can then cross others. In that case, start over with the parts. Give
// up if that results in many more, which means that it does not converge.
bool rebuild(Rings &rings, bool evenOdd, int passes) {
    for (int pass = 0; pass < passes; ++pass) {
        Cuts cuts;
        intersect(rings, cuts, true);
        const std::vector<Edge> parts = divide(rings, cuts);
        if (pass && parts.size() > 2 * rings[0].edges.size())
            return false;
        if (link(rings, parts, evenOdd))
            return true;
        rings.assign(1, Ring());
        rings[0].edges = parts;
    }
    return false;
}

// Assemble contours, the outermost with the given orientation. Rings that have not
// been classified keep their shape, but not their orientation.
SkPath outline(const Rings &rings, SkPathFillType fill, int outer) {
    SkPath out;
    for (const Ring &r : rings) {
        int sign = r.sign;
        size_t depth = r.enclosing.size();
        if (fill != SkPathFillType::kEvenOdd)
            // Follow the outermost enclosing contour.
            for (size_t i : r.enclosing)
                if (rings[i].enclosing.size() < depth) {
                    depth = rings[i].enclosing.size();
                    sign = rings[i].sign;
                }
        if (depth % 2)
            sign = -sign;
        const bool reverse = sign != outer;
        const size_t n = r.edges.size() - r.implicit;
        out.moveTo(!n ? r.start : reverse ? r.edges[n - 1].end() : r.edges[0].start());
        for (size_t i = 0; i < n; ++i) {
            const Edge &e = r.edges[reverse ? n - 1 - i : i];
            out.verbs.push_back(e.verb);
            for (int j = 1; j <= e.n; ++j)
                out.pts.push_back(e.p[reverse != e.backward ? e.n - j : j]);
            if (e.verb == SHAPERESOLVER_CONIC)
                out.weights.push_back(e.w);
        }
        out.close();
    }
    return out;
}

enum class Outcome { kInvalid, kRebuilt, kOriented, kClear };

// Orient closed contours that do not cross. Optionally, rebuild them if they do, so
// that another attempt can succeed.
Outcome orient(SkPath &path, int outer, bool mend) {
    SkPath test = limitWeights(path);
    const Frame frame(test.pts);
    frame.enter(test);
    Rings rings, original;
    Cuts cuts;
    bool clear = false;
    if (!path.isFinite())
        return Outcome::kInvalid;
    // Contours without extent do not affect others, but should not be in a new outline.
    const bool valid = collect(test, frame.origin(), Detail::kSolid, rings) &&
                       !(mend && std::any_of(rings.begin(), rings.end(),
                                             [](const Ring &r) { return r.edges.empty(); }));
    if (valid && !intersect(rings, cuts, false) && classify(rings, clear)) {
        collect(path, SkDPoint{0, 0}, mend ? Detail::kSolid : Detail::kAll, original);
        for (size_t i = 0; i < rings.size(); ++i) {
            original[i].sign = rings[i].sign;
            original[i].enclosing = rings[i].enclosing;
        }
        path = outline(original, path.fill, outer);
        return clear ? Outcome::kClear : Outcome::kOriented;
    }
    if (!mend)
        return Outcome::kInvalid;
    if (!rebuild(rings, path.fill == SkPathFillType::kEvenOdd, 4))
        return Outcome::kInvalid;
    path = outline(rings, SkPathFillType::kEvenOdd, outer);
    path.fill = SkPathFillType::kEvenOdd;
    frame.leave(path);
    return Outcome::kRebuilt;
}

// Repeat until orient accepts its own result.
bool settle(SkPath &path, int outer) {
    for (int pass = 0; pass < 8; ++pass) {
        const SkPath before = path;
        const Outcome outcome = orient(path, outer, true);
        if (outcome == Outcome::kInvalid)
            return false;
        if (outcome == Outcome::kClear ||
            (outcome == Outcome::kOriented && before.fill == path.fill && before.verbs == path.verbs &&
             before.pts == path.pts))
            return true;
    }
    return false;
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

// Compares filled regions along scanlines.
class Region {
    Rings rings;
    Index index;
    std::vector<const Edge *> edges; // in order
    bool evenOdd;
    double low[2], high[2], precision;

    struct Hit {
        double x;
        int winding[2];
        bool operator<(const Hit &b) const { return x < b.x; }
    };
    static bool inOrder(const Edge *a, const Edge *b) { return precedes(*a, *b); }
    // Call back with the intervals between hits that are filled in only one region.
    template <class F>
    void compare(const Region &other, std::vector<Hit> &hits, F found) const {
        std::sort(hits.begin(), hits.end());
        int winding[2] = {};
        for (size_t i = 0; i + 1 < hits.size(); ++i) {
            winding[0] += hits[i].winding[0];
            winding[1] += hits[i].winding[1];
            if (isFilled(winding[0], evenOdd) != isFilled(winding[1], other.evenOdd) &&
                hits[i + 1].x - hits[i].x > precision)
                found(hits[i].x, hits[i + 1].x);
        }
    }
    template <class F>
    void compare(const Region &other, const double *y, int lines, bool vertical, F found) const {
        std::vector<std::vector<Hit>> hits(lines);
        for (const Region *region : {this, &other})
            for (const Edge *e : region->edges)
                e->scan(y, lines, vertical, precision / 64, [&](int line, double t, bool positive) {
                    Hit hit = {e->at(t, vertical), {}};
                    hit.winding[region != this] = positive != e->backward ? 1 : -1;
                    hits[line].push_back(hit);
                });
        for (int line = 0; line < lines; ++line)
            compare(other, hits[line], [&](double x0, double x1) { found(y[line], x0, x1); });
    }
    // Compare a short part of a scanline.
    template <class F>
    void compare(const Region &other, double y, double x0, double x1, bool vertical, F found) const {
        std::vector<Hit> hits;
        Hit first = {x0, {}};
        for (const Region *region : {this, &other}) {
            const bool which = region != this;
            region->index.find(y, vertical, [&](size_t, const Edge &e) {
                if ((vertical ? e.bottom : e.right) < x0)
                    first.winding[which] += e.crossing(y, vertical);
                else if ((vertical ? e.top : e.left) <= x1)
                    e.scan(&y, 1, vertical, precision / 64, [&](int, double t, bool positive) {
                        Hit hit = {e.at(t, vertical), {}};
                        const int direction = positive != e.backward ? 1 : -1;
                        if (hit.x <= x0)
                            first.winding[which] += direction;
                        else if (hit.x < x1) {
                            hit.winding[which] = direction;
                            hits.push_back(hit);
                        }
                    });
            });
        }
        hits.push_back(first);
        hits.push_back({x1, {}});
        compare(other, hits, [&](double from, double to) { found(y, from, to); });
    }
    // Whether the regions also differ at a point of a scanline in the other direction.
    bool differs(const Region &other, double y, double x, bool vertical) const {
        bool result = false;
        compare(other, &x, 1, !vertical, [&](double, double y0, double y1) {
            result = result || (y > y0 && y < y1);
        });
        return result;
    }

  public:
    Region(const Region &) = delete; // Edges are referred to by address.
    Region(const SkPath &path, SkDPoint origin)
        : evenOdd(path.fill == SkPathFillType::kEvenOdd), low(), high(), precision(0) {
        collect(path, origin, Detail::kAll, rings);
        for (int axis = 0; axis < 2; ++axis) {
            low[axis] = DBL_MAX;
            high[axis] = -DBL_MAX;
        }
        for (const Ring &ring : rings)
            for (const Edge &e : ring.edges) {
                low[0] = std::min(low[0], double(e.left));
                low[1] = std::min(low[1], double(e.top));
                high[0] = std::max(high[0], double(e.right));
                high[1] = std::max(high[1], double(e.bottom));
                precision = std::max(precision, 4 * e.tolerance);
                index.add(0, e);
                edges.push_back(&e);
            }
        index.build();
        std::sort(edges.begin(), edges.end(), inOrder);
    }
    // Rounding can shift an edge far along a scanline that is almost parallel to it. A
    // difference has to be larger than the precision in both directions.
    bool matches(const Region &other) const {
        const int lines = 32;
        bool same = true;
        double step[2];
        for (bool vertical : {false, true}) {
            step[vertical] = (high[!vertical] - low[!vertical]) / lines;
            double even[lines];
            for (int i = 0; i < lines; ++i)
                even[i] = low[!vertical] + (i + .4142) * step[vertical];
            compare(other, even, lines, vertical, [&](double y, double x0, double x1) {
                same = same && !differs(other, y, (x0 + x1) * .5, vertical);
            });
        }
        // Small areas can be between these. Look on both sides of short edges, unless they
        // are in both regions.
        for (const Region *region : {this, &other}) {
            const std::vector<const Edge *> &known = (region == this ? other : *this).edges;
            for (const Edge *e : region->edges) {
                const double size = e->extent();
                if (!same || size <= precision || size >= std::max(step[0], step[1]) ||
                    std::binary_search(known.begin(), known.end(), e, inOrder))
                    continue;
                const Probe p(*e, .4142);
                compare(other, p.y, p.x - size, p.x + size, p.vertical,
                        [&](double y, double x0, double x1) {
                            same = same && !differs(other, y, (x0 + x1) * .5, p.vertical);
                        });
            }
        }
        return same;
    }
};

// Replace a path by simple oriented contours that fill the same region.
bool resolve(SkPath &path, int outer) {
    SkPath input = limitWeights(path);
    closeOpen(input);
    const Frame frame(input.pts);
    frame.enter(input);
    const Region expected(input, frame.origin());
    // Path Ops can fail or return a different region. Then, build the outline without it.
    // Fine details next to large edges can require a lower tolerance, and edges that are
    // almost the same a higher one. More passes take long for dense details, so they come
    // last.
    const struct {
        int passes;
        double scale;
    } attempts[] = {{0, 0}, {1, 1}, {1, .5}, {1, .25}, {1, .125}, {1, 2}, {4, 1}, {4, .5}, {4, 1. / 16}};
    for (const auto &attempt : attempts) {
        Rings rings;
        if (attempt.passes) {
            collect(input, frame.origin(), Detail::kSimple, rings);
            for (Ring &ring : rings)
                for (Edge &e : ring.edges)
                    e.tolerance *= attempt.scale;
            if (!rebuild(rings, input.fill == SkPathFillType::kEvenOdd, attempt.passes))
                continue;
        } else {
            PathResult simplified = Simplify(input);
            if (!simplified)
                continue;
            closeOpen(*simplified);
            collect(*simplified, frame.origin(), Detail::kSimple, rings);
        }
        path = outline(rings, SkPathFillType::kEvenOdd, outer);
        path.fill = SkPathFillType::kEvenOdd;
        frame.leave(path);
        // Settle the final coordinates, then make sure that they describe the input.
        if (!settle(path, outer))
            continue;
        SkPath result = path;
        frame.enter(result);
        if (expected.matches(Region(result, frame.origin())))
            return true;
    }
    return false;
}
} // namespace
} // namespace shaperesolver

using namespace shaperesolver;
Result shaperesolver_orient(Shape *shape, shaperesolver_Orientation outer) {
    if (!shape || (outer != 1 && outer != -1))
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&]() -> Result {
        SkPath path = toPath(*shape);
        if (orient(path, outer, false) == Outcome::kInvalid)
            return SHAPERESOLVER_INVALID_GEOMETRY;
        return fromPath(*shape, path);
    });
}

Result shaperesolver_resolve(Shape *dst, const Shape *src, shaperesolver_Orientation outer) {
    if (!dst || !src || (outer != 1 && outer != -1))
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&]() -> Result {
        SkPath path = toPath(*src);
        return resolve(path, outer) ? fromPath(*dst, path) : SHAPERESOLVER_OPERATION_FAILED;
    });
}
