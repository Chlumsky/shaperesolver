/*
 * Portions adapted from Skia SkPathPriv.cpp and SkGeometry.cpp.
 * Copyright 2025 Google LLC
 * Copyright 2006 The Android Open Source Project
 * See LICENSE.
 */
#include "Base.h"

namespace shaperesolver {
static SkPoint lerp(SkPoint a, SkPoint b, float t) {
    return a + (b - a) * t;
}

int SkChopQuadAtMaxCurvature(const SkPoint *p, SkPoint *dst) {
    float t = SkFindQuadMaxCurvature(p);
    if (!(t > 0 && t < 1)) {
        std::copy(p, p + 3, dst);
        return 1;
    }
    dst[0] = p[0];
    dst[1] = lerp(p[0], p[1], t);
    dst[3] = lerp(p[1], p[2], t);
    dst[2] = lerp(dst[1], dst[3], t);
    dst[4] = p[2];
    return 2;
}

bool SkConic::chopAt(float t, SkConic dst[2]) const {
    SkPoint a = lerp(fPts[0], fPts[1] * fW, t);
    SkPoint b = lerp(fPts[1] * fW, fPts[2], t);
    SkPoint c = lerp(a, b, t);
    float u = 1 + (fW - 1) * t, v = fW + (1 - fW) * t, w = u + (v - u) * t;
    dst[0].fPts[0] = fPts[0];
    dst[0].fPts[1] = {a.fX / u, a.fY / u};
    dst[0].fPts[2] = dst[1].fPts[0] = {c.fX / w, c.fY / w};
    dst[1].fPts[1] = {b.fX / v, b.fY / v};
    dst[1].fPts[2] = fPts[2];
    dst[0].fW = u / std::sqrt(w);
    dst[1].fW = v / std::sqrt(w);
    for (int i = 0; i < 2; ++i) {
        if (!std::isfinite(dst[i].fW))
            return false;
        for (SkPoint pt : dst[i].fPts)
            if (!SkIsFinite(pt.fX, pt.fY))
                return false;
    }
    return true;
}

bool SkPath::isFinite() const {
    for (SkPoint pt : pts)
        if (!SkIsFinite(pt.fX, pt.fY))
            return false;
    for (float w : weights)
        if (!std::isfinite(w))
            return false;
    return true;
}

bool SkPath::isConvex() const {
    size_t n = pts.size(), count = verbs.size();
    while (count && verbs[count - 1] == kMove_Verb) {
        --count;
        --n;
    }
    if (!count)
        return true;
    for (size_t i = 1; i < count; ++i)
        if (verbs[i] == kMove_Verb || (verbs[i] == kClose_Verb && i + 1 < count))
            return false;
    // Check direction changes independently on each axis before testing turns.
    int sx = 2, sy = 2, nx = 0, ny = 0, dir = 0, reversals = 0;
    SkPoint first = {}, last = {};
    for (size_t i = 1; i <= n + 1; ++i) {
        SkPoint v = i > n ? first : pts[i % n] - pts[i - 1];
        if (v.fX == 0 && v.fY == 0)
            continue;
        if (i <= n && n > 3) {
            nx += sx != (v.fX < 0);
            ny += sy != (v.fY < 0);
            sx = v.fX < 0;
            sy = v.fY < 0;
            if (nx > 3 || ny > 3)
                return false;
        }
        if (!first.fX && !first.fY) {
            first = last = v;
            continue;
        }
        float c = SkPoint::CrossProduct(last, v);
        if (!std::isfinite(c))
            return false;
        if (c == 0) {
            if (last.dot(v) >= 0)
                continue;
            if (++reversals >= 3)
                return false;
        } else {
            int turn = c > 0 ? 1 : -1;
            if (dir && turn != dir)
                return false;
            dir = turn;
        }
        last = v;
    }
    return true;
}

// Follows SkPathPriv::IsRectContour case by case. The accepted set matters
// because rectangle intersection bypasses the general algorithm.
bool SkPath::isRect(SkRect *out) const {
    if (pts.size() < 4 || verbs.size() < 4)
        return false;
    int corners = 0, directions[4] = {};
    SkPoint lineStart = {}, firstCorner = {}, thirdCorner = {};
    const SkPoint *next = pts.data(), *first = next, *last = next;
    bool closedOrMoved = false, autoClose = false;
    const auto closesDiagonally = [&] { return first->fX != last->fX && first->fY != last->fY; };
    for (unsigned char verb : verbs) {
        if (verb == kMove_Verb) {
            // Moves before the first side and after the last one are harmless.
            if (!corners)
                first = next;
            else if (closesDiagonally())
                return false;
            lineStart = *next++;
            closedOrMoved = true;
            continue;
        }
        if (verb != kLine_Verb && verb != kClose_Verb)
            return false;
        if (verb == kClose_Verb)
            autoClose = true;
        else
            last = next++;
        const SkPoint lineEnd = verb == kClose_Verb ? *first : *last;
        const SkPoint delta = lineEnd - lineStart;
        if ((delta.fX && delta.fY) || !SkIsFinite(delta.fX, delta.fY))
            return false;
        if (lineStart == lineEnd)
            continue;
        // Opposite directions differ by two.
        const int direction = (delta.fX != 0) + 2 * (delta.fX > 0 || delta.fY > 0);
        if (!corners) {
            directions[corners++] = direction;
            closedOrMoved = false;
            lineStart = lineEnd;
            continue;
        }
        if (closedOrMoved)
            return false;
        if (autoClose && direction == directions[0])
            continue;
        closedOrMoved = autoClose;
        if (direction != directions[corners - 1]) {
            if (corners == 4 || (corners > 1 && (directions[corners - 2] ^ direction) != 2))
                return false;
            directions[corners++] = direction;
            if (corners == 2)
                firstCorner = lineStart;
            else if (corners == 3)
                thirdCorner = lineEnd;
        } else if (corners == 3 && verb == kLine_Verb)
            thirdCorner = lineEnd;
        lineStart = lineEnd;
    }
    if (corners < 3 || closesDiagonally())
        return false;
    const SkPoint opposite[] = {firstCorner, thirdCorner};
    out->setBounds(opposite);
    return true;
}

SkPath SkPath::Rect(const SkRect &r) {
    SkPath p;
    p.moveTo({r.left(), r.top()});
    p.lineTo({r.right(), r.top()});
    p.lineTo({r.right(), r.bottom()});
    p.lineTo({r.left(), r.bottom()});
    p.close();
    return p;
}

void SkPath::addPath(const SkPath &path, AddPathMode mode) {
    if (path.isEmpty())
        return;
    bool extend = mode == kExtend_AddPathMode && !pts.empty();
    if (extend && pts.back() != path.pts.front())
        lineTo(path.pts.front());
    verbs.insert(verbs.end(), path.verbs.begin() + extend, path.verbs.end());
    pts.insert(pts.end(), path.pts.begin() + extend, path.pts.end());
    weights.insert(weights.end(), path.weights.begin(), path.weights.end());
}

void SkPathPriv::ReversePathTo(SkPath *dst, const SkPath &path) {
    size_t p = path.pts.size() - 1, w = path.weights.size();
    for (size_t i = path.verbs.size(); i; --i) {
        const SkPoint *end = &path.pts[p];
        switch (path.verbs[i - 1]) {
        case SkPath::kMove_Verb:
            return;
        case SkPath::kLine_Verb:
            dst->lineTo(end[-1]);
            --p;
            break;
        case SkPath::kQuad_Verb:
            dst->quadTo(end[-1], end[-2]);
            p -= 2;
            break;
        case SkPath::kConic_Verb:
            dst->conicTo(end[-1], end[-2], path.weights[--w]);
            p -= 2;
            break;
        case SkPath::kCubic_Verb:
            dst->cubicTo(end[-1], end[-2], end[-3]);
            p -= 3;
            break;
        }
    }
}

void SkPathPriv::ReverseAddPath(SkPath *dst, const SkPath &path) {
    if (path.pts.empty())
        return;
    dst->moveTo(path.pts.back());
    ReversePathTo(dst, path);
    if (path.verbs.back() == SkPath::kClose_Verb)
        dst->close();
}
} // namespace shaperesolver
