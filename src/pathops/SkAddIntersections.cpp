/*
 * Copyright 2012 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#include "Base.h"
#include "SkAddIntersections.h"
#include "SkIntersectionHelper.h"
#include "SkIntersections.h"
#include "SkOpCoincidence.h"
#include "SkOpContour.h"
#include "SkOpSegment.h"
#include "SkOpSpan.h"
#include "SkPathOpsBounds.h"
#include "SkPathOpsConic.h"
#include "SkPathOpsCubic.h"
#include "SkPathOpsPoint.h"
#include "SkPathOpsQuad.h"
#include "SkPathOpsTypes.h"

namespace shaperesolver {
bool AddIntersectTs(SkOpContour *test, SkOpContour *next, SkOpCoincidence *coincidence) {
    if (test != next) {
        if (AlmostLessUlps(test->bounds().fBottom, next->bounds().fTop)) {
            return false;
        }
        // OPTIMIZATION: outset contour bounds a smidgen instead?
        if (!SkPathOpsBounds::Intersects(test->bounds(), next->bounds())) {
            return true;
        }
    }
    SkIntersectionHelper wt;
    wt.init(test);
    do {
        SkIntersectionHelper wn;
        wn.init(next);
        if (test == next && !wn.startAfter(wt)) {
            continue;
        }
        do {
            if (!SkPathOpsBounds::Intersects(wt.bounds(), wn.bounds())) {
                continue;
            }
            int pts = 0;
            SkIntersections ts{};
            bool swap = false;
            SkDQuad quad1, quad2;
            SkDConic conic1, conic2;
            SkDCubic cubic1, cubic2;
            switch (wt.segmentType()) {
            case SkIntersectionHelper::kHorizontalLine_Segment:
                swap = true;
                switch (wn.segmentType()) {
                case SkIntersectionHelper::kHorizontalLine_Segment:
                case SkIntersectionHelper::kVerticalLine_Segment:
                case SkIntersectionHelper::kLine_Segment:
                    pts = ts.lineHorizontal(wn.pts(), wt.left(), wt.right(), wt.y(), wt.xFlipped());
                    break;
                case SkIntersectionHelper::kQuad_Segment:
                    pts = ts.quadHorizontal(wn.pts(), wt.left(), wt.right(), wt.y(), wt.xFlipped());
                    break;
                case SkIntersectionHelper::kConic_Segment:
                    pts = ts.conicHorizontal(wn.pts(), wn.weight(), wt.left(), wt.right(), wt.y(),
                                             wt.xFlipped());
                    break;
                case SkIntersectionHelper::kCubic_Segment:
                    pts = ts.cubicHorizontal(wn.pts(), wt.left(), wt.right(), wt.y(), wt.xFlipped());
                    break;
                default:
                    break;
                }
                break;
            case SkIntersectionHelper::kVerticalLine_Segment:
                swap = true;
                switch (wn.segmentType()) {
                case SkIntersectionHelper::kHorizontalLine_Segment:
                case SkIntersectionHelper::kVerticalLine_Segment:
                case SkIntersectionHelper::kLine_Segment: {
                    pts = ts.lineVertical(wn.pts(), wt.top(), wt.bottom(), wt.x(), wt.yFlipped());
                    break;
                }
                case SkIntersectionHelper::kQuad_Segment: {
                    pts = ts.quadVertical(wn.pts(), wt.top(), wt.bottom(), wt.x(), wt.yFlipped());
                    break;
                }
                case SkIntersectionHelper::kConic_Segment: {
                    pts = ts.conicVertical(wn.pts(), wn.weight(), wt.top(), wt.bottom(), wt.x(),
                                           wt.yFlipped());
                    break;
                }
                case SkIntersectionHelper::kCubic_Segment: {
                    pts = ts.cubicVertical(wn.pts(), wt.top(), wt.bottom(), wt.x(), wt.yFlipped());
                    break;
                }
                default:
                    break;
                }
                break;
            case SkIntersectionHelper::kLine_Segment:
                switch (wn.segmentType()) {
                case SkIntersectionHelper::kHorizontalLine_Segment:
                    pts = ts.lineHorizontal(wt.pts(), wn.left(), wn.right(), wn.y(), wn.xFlipped());
                    break;
                case SkIntersectionHelper::kVerticalLine_Segment:
                    pts = ts.lineVertical(wt.pts(), wn.top(), wn.bottom(), wn.x(), wn.yFlipped());
                    break;
                case SkIntersectionHelper::kLine_Segment:
                    pts = ts.lineLine(wt.pts(), wn.pts());
                    break;
                case SkIntersectionHelper::kQuad_Segment:
                    swap = true;
                    pts = ts.quadLine(wn.pts(), wt.pts());
                    break;
                case SkIntersectionHelper::kConic_Segment:
                    swap = true;
                    pts = ts.conicLine(wn.pts(), wn.weight(), wt.pts());
                    break;
                case SkIntersectionHelper::kCubic_Segment:
                    swap = true;
                    pts = ts.cubicLine(wn.pts(), wt.pts());
                    break;
                default:
                    break;
                }
                break;
            case SkIntersectionHelper::kQuad_Segment:
                switch (wn.segmentType()) {
                case SkIntersectionHelper::kHorizontalLine_Segment:
                    pts = ts.quadHorizontal(wt.pts(), wn.left(), wn.right(), wn.y(), wn.xFlipped());
                    break;
                case SkIntersectionHelper::kVerticalLine_Segment:
                    pts = ts.quadVertical(wt.pts(), wn.top(), wn.bottom(), wn.x(), wn.yFlipped());
                    break;
                case SkIntersectionHelper::kLine_Segment:
                    pts = ts.quadLine(wt.pts(), wn.pts());
                    break;
                case SkIntersectionHelper::kQuad_Segment: {
                    pts = ts.intersect(quad1.set(wt.pts()), quad2.set(wn.pts()));
                    break;
                }
                case SkIntersectionHelper::kConic_Segment: {
                    swap = true;
                    pts = ts.intersect(conic2.set(wn.pts(), wn.weight()), quad1.set(wt.pts()));
                    break;
                }
                case SkIntersectionHelper::kCubic_Segment: {
                    swap = true;
                    pts = ts.intersect(cubic2.set(wn.pts()), quad1.set(wt.pts()));
                    break;
                }
                default:
                    break;
                }
                break;
            case SkIntersectionHelper::kConic_Segment:
                switch (wn.segmentType()) {
                case SkIntersectionHelper::kHorizontalLine_Segment:
                    pts = ts.conicHorizontal(wt.pts(), wt.weight(), wn.left(), wn.right(), wn.y(),
                                             wn.xFlipped());
                    break;
                case SkIntersectionHelper::kVerticalLine_Segment:
                    pts = ts.conicVertical(wt.pts(), wt.weight(), wn.top(), wn.bottom(), wn.x(),
                                           wn.yFlipped());
                    break;
                case SkIntersectionHelper::kLine_Segment:
                    pts = ts.conicLine(wt.pts(), wt.weight(), wn.pts());
                    break;
                case SkIntersectionHelper::kQuad_Segment: {
                    pts = ts.intersect(conic1.set(wt.pts(), wt.weight()), quad2.set(wn.pts()));
                    break;
                }
                case SkIntersectionHelper::kConic_Segment: {
                    pts = ts.intersect(conic1.set(wt.pts(), wt.weight()),
                                       conic2.set(wn.pts(), wn.weight()));
                    break;
                }
                case SkIntersectionHelper::kCubic_Segment: {
                    swap = true;
                    pts = ts.intersect(cubic2.set(wn.pts()), conic1.set(wt.pts(), wt.weight()));
                    break;
                }
                }
                break;
            case SkIntersectionHelper::kCubic_Segment:
                switch (wn.segmentType()) {
                case SkIntersectionHelper::kHorizontalLine_Segment:
                    pts = ts.cubicHorizontal(wt.pts(), wn.left(), wn.right(), wn.y(), wn.xFlipped());
                    break;
                case SkIntersectionHelper::kVerticalLine_Segment:
                    pts = ts.cubicVertical(wt.pts(), wn.top(), wn.bottom(), wn.x(), wn.yFlipped());
                    break;
                case SkIntersectionHelper::kLine_Segment:
                    pts = ts.cubicLine(wt.pts(), wn.pts());
                    break;
                case SkIntersectionHelper::kQuad_Segment: {
                    pts = ts.intersect(cubic1.set(wt.pts()), quad2.set(wn.pts()));
                    break;
                }
                case SkIntersectionHelper::kConic_Segment: {
                    pts = ts.intersect(cubic1.set(wt.pts()), conic2.set(wn.pts(), wn.weight()));
                    break;
                }
                case SkIntersectionHelper::kCubic_Segment: {
                    pts = ts.intersect(cubic1.set(wt.pts()), cubic2.set(wn.pts()));
                    break;
                }
                default:
                    break;
                }
                break;
            default:
                break;
            }
            int coinIndex = -1;
            SkOpPtT *coinPtT[2];
            for (int pt = 0; pt < pts; ++pt) {
                // if t value is used to compute pt in addT, error may creep in and
                // rect intersections may result in non-rects. if pt value from intersection
                // is passed in, current tests break. As a workaround, pass in pt
                // value from intersection only if pt.x and pt.y is integral
                SkPoint iPt = ts.pt(pt).asSkPoint();
                bool iPtIsIntegral = iPt.fX == floor(iPt.fX) && iPt.fY == floor(iPt.fY);
                SkOpPtT *testTAt = iPtIsIntegral ? wt.segment()->addT(ts[swap][pt], iPt)
                                                 : wt.segment()->addT(ts[swap][pt]);
                SkOpPtT *nextTAt = iPtIsIntegral ? wn.segment()->addT(ts[!swap][pt], iPt)
                                                 : wn.segment()->addT(ts[!swap][pt]);
                if (!testTAt->contains(nextTAt)) {
                    SkOpPtT *oppPrev = testTAt->oppPrev(nextTAt); //  Returns nullptr if pair
                    if (oppPrev) {                                //  already share a pt-t loop.
                        testTAt->span()->mergeMatches(nextTAt->span());
                        testTAt->addOpp(nextTAt, oppPrev);
                    }
                    if (testTAt->fPt != nextTAt->fPt) {
                        testTAt->span()->unaligned();
                        nextTAt->span()->unaligned();
                    }
                }
                if (!ts.isCoincident(pt)) {
                    continue;
                }
                if (coinIndex < 0) {
                    coinPtT[0] = testTAt;
                    coinPtT[1] = nextTAt;
                    coinIndex = pt;
                    continue;
                }
                if (coinPtT[0]->span() == testTAt->span()) {
                    coinIndex = -1;
                    continue;
                }
                if (coinPtT[1]->span() == nextTAt->span()) {
                    coinIndex = -1; // coincidence span collapsed
                    continue;
                }
                if (swap) {
                    using std::swap;
                    swap(coinPtT[0], coinPtT[1]);
                    swap(testTAt, nextTAt);
                }

                if (coinPtT[0]->span()->deleted()) {
                    coinIndex = -1;
                    continue;
                }
                if (testTAt->span()->deleted()) {
                    coinIndex = -1;
                    continue;
                }
                coincidence->add(coinPtT[0], testTAt, coinPtT[1], nextTAt);
                coinIndex = -1;
            }
        } while (wn.advance());
    } while (wt.advance());
    return true;
}
} // namespace shaperesolver
