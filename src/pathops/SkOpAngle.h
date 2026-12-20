/*
 * Copyright 2012 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#pragma once
#include "Base.h"
#include "SkLineParameters.h"
#include "SkPathOpsCurve.h"
#include "SkPathOpsTypes.h"

namespace shaperesolver {
class SkOpCoincidence;
class SkOpContour;
class SkOpPtT;
class SkOpSegment;
class SkOpSpan;
class SkOpSpanBase;
struct SkDPoint;
struct SkDVector;

class SkOpAngle {
  public:
    enum IncludeType {
        kUnaryWinding,
        kUnaryXor,
        kBinarySingle,
        kBinaryOpp,
    };

    double distEndRatio(double dist) const;
    // available to testing only

    SkOpSpanBase *end() const { return fEnd; }

    bool insert(SkOpAngle *);
    SkOpSpanBase *lastMarked() const;
    bool loopContains(const SkOpAngle *) const;
    int loopCount() const;

    SkOpAngle *next() const { return fNext; }

    SkOpAngle *previous() const;
    SkOpSegment *segment() const;
    void set(SkOpSpanBase *start, SkOpSpanBase *end);

    void setLastMarked(SkOpSpanBase *marked) { fLastMarked = marked; }

    SkOpSpanBase *start() const { return fStart; }

    SkOpSpan *starter();

    bool tangentsAmbiguous() const { return fTangentsAmbiguous; }

    bool unorderable() const { return fUnorderable; }

  private:
    bool after(SkOpAngle *test);
    void alignmentSameSide(const SkOpAngle *test, int *order) const;
    bool checkCrossesZero() const;
    bool checkParallel(SkOpAngle *);
    bool computeSector();
    int convexHullOverlaps(const SkOpAngle *);
    bool endToSide(const SkOpAngle *rh, bool *inside) const;
    bool endsIntersect(SkOpAngle *);
    int findSector(SkPath::Verb verb, double x, double y) const;
    SkOpGlobalState *globalState() const;
    int lineOnOneSide(const SkDPoint &origin, const SkDVector &line, const SkOpAngle *test,
                      bool useOriginal) const;
    int lineOnOneSide(const SkOpAngle *test, bool useOriginal);
    int linesOnOriginalSide(const SkOpAngle *test);
    bool merge(SkOpAngle *);
    double midT() const;
    bool midToSide(const SkOpAngle *rh, bool *inside) const;
    bool oppositePlanes(const SkOpAngle *rh) const;
    int orderable(SkOpAngle *rh); // false == this < rh ; true == this > rh; -1 == unorderable
    void setSector();
    void setSpans();
    bool tangentsDiverge(const SkOpAngle *rh, double s0xt0);

    SkDCurve fOriginalCurvePart; // the curve from start to end
    SkDCurveSweep fPart;         // the curve from start to end offset as needed
    double fSide;
    SkLineParameters fTangentHalf; // used only to sort a pair of lines or line-like sections
                                   // : Performance: +16.9%, +3.0%, +10.0%, +10.4%, +11.9% on
                                   // pathops_simplify_rects respectively.
    SkOpAngle *fNext;
    SkOpSpanBase *fLastMarked;
    SkOpSpanBase *fStart;
    SkOpSpanBase *fEnd;
    SkOpSpanBase *fComputedEnd;
    int fSectorMask;
    int8_t fSectorStart; // in 32nds of a circle
    int8_t fSectorEnd;
    bool fUnorderable;
    bool fComputeSector;
    bool fComputedSector;
    bool fCheckCoincidence;
    bool fTangentsAmbiguous;

    friend class PathOpsAngleTester;
};
} // namespace shaperesolver
