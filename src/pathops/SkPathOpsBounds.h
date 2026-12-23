/*
 * Copyright 2012 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#pragma once
#include "Base.h"
#include "SkPathOpsRect.h"

namespace shaperesolver {
// SkPathOpsBounds, unlike SkRect, does not consider a line to be empty.
struct SkPathOpsBounds : public SkRect {
    static bool Intersects(const SkPathOpsBounds &a, const SkPathOpsBounds &b) {
        return AlmostLessOrEqualUlps(a.fLeft, b.fRight) && AlmostLessOrEqualUlps(b.fLeft, a.fRight) &&
               AlmostLessOrEqualUlps(a.fTop, b.fBottom) && AlmostLessOrEqualUlps(b.fTop, a.fBottom);
    }

    // Note that add(), unlike SkRect::join() or SkRect::growToInclude()
    // does not treat the bounds of horizontal and vertical lines as
    // empty rectangles.
    void add(SkScalar left, SkScalar top, SkScalar right, SkScalar bottom) {
        if (left < fLeft)
            fLeft = left;
        if (top < fTop)
            fTop = top;
        if (right > fRight)
            fRight = right;
        if (bottom > fBottom)
            fBottom = bottom;
    }

    void add(const SkPathOpsBounds &toAdd) {
        add(toAdd.fLeft, toAdd.fTop, toAdd.fRight, toAdd.fBottom);
    }

    using INHERITED = SkRect;
};
} // namespace shaperesolver
