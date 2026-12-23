// Copyright 2015 Google Inc.
// Arc conversion adapted from Skia SkPathBuilder.cpp. See LICENSE.
#include "Shape.h"
#include <sstream>
#include <iomanip>
#include <locale>

namespace shaperesolver {
namespace {
float snap(float x) {
    return std::abs(x) <= 1.f / 65536 ? 0 : x;
}
bool integral(float x) {
    return std::floor(x) == x;
}
Result arc(Shape &shape, float rx, float ry, float degrees, bool large, bool sweep, Point end) {
    if (!shape.active())
        return SHAPERESOLVER_INVALID_GEOMETRY;
    if (!finitePoint(end) || !SkIsFinite(rx, ry) || !std::isfinite(degrees))
        return SHAPERESOLVER_INVALID_GEOMETRY;
    Point start = shape.points.back();
    if (!rx || !ry || same(start, end))
        return shape.append(SHAPERESOLVER_LINE, &end);
    rx = std::abs(rx);
    ry = std::abs(ry);
    const float pi = float(SK_DoublePI);
    float angle = degrees * (pi / 180);
    float cs = snap(std::cos(angle)), sn = snap(std::sin(angle));
    float dx = (start.x - end.x) * .5f, dy = (start.y - end.y) * .5f;
    float x = dx * cs + dy * sn, y = dy * cs - dx * sn;
    float scale = x * x / (rx * rx) + y * y / (ry * ry);
    if (scale > 1) {
        scale = std::sqrt(scale);
        rx *= scale;
        ry *= scale;
    }
    // Work on a unit circle, then map each rational quadratic back.
    const auto unit = [&](Point p) -> Point {
        return {p.x * (cs * (1 / rx)) + p.y * (sn * (1 / rx)),
                p.y * (cs * (1 / ry)) - p.x * (sn * (1 / ry))};
    };
    Point a = unit(start), b = unit(end);
    dx = b.x - a.x;
    dy = b.y - a.y;
    float d = dx * dx + dy * dy;
    if (!(d > 0) || !std::isfinite(d))
        return SHAPERESOLVER_INVALID_GEOMETRY;
    float offset = std::sqrt(std::max(1 / d - .25f, 0.f)) * (large == sweep ? -1.f : 1.f);
    Point center = {(a.x + b.x) * .5f - dy * offset, (a.y + b.y) * .5f + dx * offset};
    float theta = std::atan2(a.y - center.y, a.x - center.x);
    float width = std::atan2(b.y - center.y, b.x - center.x) - theta;
    if (width < 0 && sweep)
        width += 2 * pi;
    if (width > 0 && !sweep)
        width -= 2 * pi;
    if (!std::isfinite(width))
        return SHAPERESOLVER_INVALID_GEOMETRY;
    if (std::abs(width) < pi / 1000000)
        return shape.append(SHAPERESOLVER_LINE, &end);
    int n = int(std::ceil(std::abs(width / (2 * pi / 3))));
    width /= n;
    float t = std::tan(width * .5f), w = std::sqrt(.5f + std::cos(width) * .5f);
    bool round = std::abs(pi / 2 - std::abs(width)) <= 1.f / 4096 && integral(rx) && integral(ry) &&
                 integral(end.x) && integral(end.y);
    Point points[8];
    for (int i = 0; i < n; ++i) {
        theta += width;
        float s = snap(std::sin(theta)), c = snap(std::cos(theta));
        for (int j = 0; j < 2; ++j) {
            float u = c + center.x + (j ? 0 : t * s), v = s + center.y - (j ? 0 : t * c);
            // Skia adds a zero translation, which removes negative zeros.
            Point p = {u * (cs * rx) - v * (sn * ry) + 0.f, u * (sn * rx) + v * (cs * ry) + 0.f};
            if (round)
                p = {float(std::floor(double(p.x) + .5)), float(std::floor(double(p.y) + .5))};
            if (!finitePoint(p))
                return SHAPERESOLVER_INVALID_GEOMETRY;
            points[i * 2 + j] = p;
        }
    }
    points[2 * n - 1] = end;
    shape.verbs.reserve(shape.verbs.size() + n);
    shape.points.reserve(shape.points.size() + 2 * n);
    shape.weights.reserve(shape.weights.size() + n);
    for (int i = 0; i < n; ++i)
        shape.append(SHAPERESOLVER_CONIC, points + 2 * i, w);
    return SHAPERESOLVER_SUCCESS;
}

// Convert a decimal number of the form [digits][.digits][e[sign]digits] the way
// Skia does, to the nearest double and then to float.
bool toFloat(const char *begin, const char *end, float &value) {
    uint64_t mantissa = 0;
    int exponent = 0, magnitude = 0;
    const char *p = begin;
    for (bool fraction = false; p != end && *p != 'e' && *p != 'E'; ++p) {
        if (*p == '.') {
            fraction = true;
            continue;
        }
        exponent -= fraction;
        if (mantissa < UINT64_MAX / 10 - 1)
            mantissa = 10 * mantissa + (*p - '0');
        else
            ++exponent;
    }
    if (p != end) {
        const bool negative = *++p == '-';
        int e = 0;
        for (p += negative || *p == '+'; p != end; ++p)
            e = std::min(10 * e + (*p - '0'), 100000000);
        exponent += negative ? -e : e;
    }
    for (uint64_t m = mantissa; m; m /= 10)
        ++magnitude;
    magnitude += exponent;
    // Below half of the smallest subnormal, and above the largest float.
    value = 0;
    if (!mantissa || magnitude < -45)
        return true;
    if (magnitude > 39)
        return false;
    static const double powers[] = {1e0,  1e1,  1e2,  1e3,  1e4,  1e5,  1e6,  1e7,
                                    1e8,  1e9,  1e10, 1e11, 1e12, 1e13, 1e14, 1e15,
                                    1e16, 1e17, 1e18, 1e19, 1e20, 1e21, 1e22};
    double x = double(mantissa);
    for (; exponent > 0; exponent -= std::min(exponent, 22))
        x *= powers[std::min(exponent, 22)];
    for (; exponent < 0; exponent += std::min(-exponent, 22))
        x /= powers[std::min(-exponent, 22)];
    // These few operations are accurate to several ULPs of double precision. Only
    // a value that close to halfway between two floats needs a full conversion.
    const double error = 8 * DBL_EPSILON;
    value = float(x * (1 - error));
    if (value != float(x * (1 + error))) {
        std::istringstream stream(std::string(begin, end));
        stream.imbue(std::locale::classic());
        stream >> x;
        value = float(x);
    }
    return std::isfinite(value);
}

bool digit(char c) {
    return c >= '0' && c <= '9';
}
bool letter(char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
}
struct Parser {
    const char *p;
    Shape &shape;
    void spaces() {
        while (*p == ' ' || *p == '\r' || *p == '\n' || *p == '\t' || *p == '\f')
            ++p;
    }
    bool number(float &value, bool comma, bool flag) {
        spaces();
        if (comma && *p == ',') {
            ++p;
            spaces();
        }
        if (flag) {
            if (*p != '0' && *p != '1')
                return false;
            value = float(*p++ - '0');
            return true;
        }
        const bool negative = *p == '-';
        if (negative || *p == '+')
            ++p;
        const char *begin = p;
        bool digits = digit(*p);
        while (digit(*p))
            ++p;
        if (*p == '.') {
            ++p;
            digits = digits || digit(*p);
            while (digit(*p))
                ++p;
        }
        if (!digits)
            return false;
        if (*p == 'e' || *p == 'E') {
            ++p;
            if (*p == '+' || *p == '-')
                ++p;
            if (!digit(*p))
                return false;
            while (digit(*p))
                ++p;
        }
        if (!toFloat(begin, p, value))
            return false;
        if (negative)
            value = -value;
        return true;
    }
    bool parse() {
        char cmd = 0, previous = 0;
        Point current = {}, start = {}, control = {};
        for (;;) {
            spaces();
            if (!*p)
                return true;
            bool repeat = !letter(*p);
            if (!repeat)
                cmd = *p++;
            if (!cmd)
                return false;
            bool rel = cmd >= 'a';
            char c = rel ? char(cmd - 'a' + 'A') : cmd;
            if (!previous && c != 'M')
                return false;
            if (c == 'Z') {
                if (shape.active())
                    shape.append(SHAPERESOLVER_CLOSE, nullptr);
                current = start;
                previous = c;
                cmd = 0;
                continue;
            }
            int n = 0;
            switch (c) {
            case 'H':
            case 'V':
                n = 1;
                break;
            case 'M':
            case 'L':
            case 'T':
                n = 2;
                break;
            case 'Q':
            case 'S':
                n = 4;
                break;
            case 'C':
                n = 6;
                break;
            case 'A':
                n = 7;
                break;
            default:
                return false;
            }
            float v[7] = {};
            for (int i = 0; i < n; ++i)
                if (!number(v[i], repeat || i != 0, c == 'A' && (i == 3 || i == 4)))
                    return false;
            if (c != 'M' && !shape.active())
                shape.append(SHAPERESOLVER_MOVE, &current);
            // Unlike zero, negative zero preserves the sign of a zero that is added to it.
            Point base = rel ? current : Point{-0.f, -0.f};
            Point end;
            if (c == 'H')
                end = {base.x + v[0], current.y};
            else if (c == 'V')
                end = {current.x, base.y + v[0]};
            else
                end = {base.x + v[n - 2], base.y + v[n - 1]};
            Point reflected = {2 * current.x - control.x, 2 * current.y - control.y};
            Point q[3] = {{base.x + v[0], base.y + v[1]}, {base.x + v[2], base.y + v[3]}, end};
            Result r;
            switch (c) {
            case 'M':
                start = end;
                cmd = rel ? 'l' : 'L';
                r = shape.append(SHAPERESOLVER_MOVE, &end);
                break;
            case 'T':
            case 'Q':
                if (c == 'T')
                    q[0] = previous == 'Q' || previous == 'T' ? reflected : current;
                control = q[0];
                q[1] = end;
                r = shape.append(SHAPERESOLVER_QUAD, q);
                break;
            case 'S':
            case 'C':
                if (c == 'S') {
                    q[1] = q[0];
                    q[0] = previous == 'C' || previous == 'S' ? reflected : current;
                }
                control = q[1];
                r = shape.append(SHAPERESOLVER_CUBIC, q);
                break;
            case 'A':
                r = arc(shape, v[0], v[1], v[2], v[3] != 0, v[4] != 0, end);
                break;
            default:
                r = shape.append(SHAPERESOLVER_LINE, &end);
            }
            if (r != SHAPERESOLVER_SUCCESS)
                return false;
            current = end;
            previous = c;
        }
    }
};
} // namespace
} // namespace shaperesolver
using namespace shaperesolver;
Result shaperesolver_arcTo(Shape *s, float rx, float ry, float angle, int large, int sweep, float x,
                           float y) {
    if (!s || unsigned(large) > 1 || unsigned(sweep) > 1)
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&] { return arc(*s, rx, ry, angle, large != 0, sweep != 0, {x, y}); });
}
Result shaperesolver_parseSVG(Shape *dst, const char *path) {
    if (!dst || !path)
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&]() -> Result {
        Shape result(dst->fill);
        Parser parser = {path, result};
        if (!parser.parse())
            return SHAPERESOLVER_PARSE_ERROR;
        *dst = std::move(result);
        return SHAPERESOLVER_SUCCESS;
    });
}
Result shaperesolver_writeSVG(const Shape *s, float tolerance, char *buffer, size_t capacity,
                              size_t *required) {
    if (!s || !required || (!buffer && capacity) || !(tolerance > 0) || !std::isfinite(tolerance))
        return SHAPERESOLVER_INVALID_ARGUMENT;
    return guard([&]() -> Result {
        Shape converted;
        if (!s->weights.empty()) {
            Result r = shaperesolver_simplifyConics(&converted, s, tolerance);
            if (r != SHAPERESOLVER_SUCCESS)
                return r;
            s = &converted;
        }
        std::ostringstream stream;
        stream.imbue(std::locale::classic());
        stream << std::setprecision(std::numeric_limits<float>::max_digits10);
        size_t i = 0;
        for (Verb v : s->verbs) {
            stream << "MLQ?CZ"[v];
            for (int j = 0; j < count(v); ++j) {
                Point p = s->points[i++];
                if (j)
                    stream << ' ';
                stream << p.x << ' ' << p.y;
            }
        }
        if (!stream)
            return SHAPERESOLVER_OPERATION_FAILED;
        std::string text = stream.str();
        *required = text.size() + 1;
        if (!buffer)
            return SHAPERESOLVER_SUCCESS;
        if (capacity < *required)
            return SHAPERESOLVER_BUFFER_TOO_SMALL;
        memcpy(buffer, text.c_str(), *required);
        return SHAPERESOLVER_SUCCESS;
    });
}
