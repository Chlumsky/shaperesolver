/*
 * Copyright 2018 Google LLC
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#pragma once
#include "Base.h"
#include "SkPathOpsPoint.h"

namespace shaperesolver {
class SkArenaAlloc;
class SkIntersections;
struct SkDRect;

class SkTCurve {
  public:
    virtual const SkDPoint &operator[](int n) const = 0;
    virtual SkDPoint &operator[](int n) = 0;

    virtual bool collapsed() const = 0;
    virtual bool controlsInside() const = 0;
    virtual SkDVector dxdyAtT(double t) const = 0;
    virtual bool hullIntersects(const SkDQuad &, bool *isLinear) const = 0;
    virtual bool hullIntersects(const SkDConic &, bool *isLinear) const = 0;
    virtual bool hullIntersects(const SkDCubic &, bool *isLinear) const = 0;
    virtual bool hullIntersects(const SkTCurve &, bool *isLinear) const = 0;
    virtual int intersectRay(SkIntersections *i, const SkDLine &line) const = 0;
    virtual bool IsConic() const = 0;
    virtual SkTCurve *make(SkArenaAlloc &) const = 0;
    virtual int maxIntersections() const = 0;
    virtual void otherPts(int oddMan, const SkDPoint *endPt[2]) const = 0;
    virtual int pointCount() const = 0;
    virtual int pointLast() const = 0;
    virtual SkDPoint ptAtT(double t) const = 0;
    virtual void setBounds(SkDRect *) const = 0;
    virtual void subDivide(double t1, double t2, SkTCurve *curve) const = 0;
};
} // namespace shaperesolver
