/*
 * Copyright 2012 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#include "Base.h"
#include "SkAddIntersections.h"
#include "SkOpAngle.h"
#include "SkOpCoincidence.h"
#include "SkOpContour.h"
#include "SkOpEdgeBuilder.h"
#include "SkOpSegment.h"
#include "SkOpSpan.h"
#include "SkPathOpsCommon.h"
#include "SkPathOpsTypes.h"
#include "SkPathWriter.h"

namespace shaperesolver {
static bool findChaseOp(SkTDArray<SkOpSpanBase *> &chase, SkOpSpanBase **startPtr,
                        SkOpSpanBase **endPtr, SkOpSegment **result) {
    while (!chase.empty()) {
        SkOpSpanBase *span = chase.back();
        chase.pop_back();
        // OPTIMIZE: prev makes this compatible with old code -- but is it necessary?
        *startPtr = span->ptT()->prev()->span();
        SkOpSegment *segment = (*startPtr)->segment();
        bool done = true;
        *endPtr = nullptr;
        if (SkOpAngle *last = segment->activeAngle(*startPtr, startPtr, endPtr, &done)) {
            *startPtr = last->start();
            *endPtr = last->end();
            *chase.append() = span;
            *result = last->segment();
            return true;
        }
        if (done) {
            continue;
        }
        int winding;
        bool sortable;
        const SkOpAngle *angle = AngleWinding(*startPtr, *endPtr, &winding, &sortable);
        if (!angle) {
            *result = nullptr;
            return true;
        }
        if (winding == SK_MinS32) {
            continue;
        }
        int sumMiWinding, sumSuWinding;
        if (sortable) {
            segment = angle->segment();
            sumMiWinding = segment->updateWindingReverse(angle);
            if (sumMiWinding == SK_MinS32) {
                *result = nullptr;
                return true;
            }
            sumSuWinding = segment->updateOppWindingReverse(angle);
            if (sumSuWinding == SK_MinS32) {
                *result = nullptr;
                return true;
            }
            if (segment->operand()) {
                using std::swap;
                swap(sumMiWinding, sumSuWinding);
            }
        }
        SkOpSegment *first = nullptr;
        const SkOpAngle *firstAngle = angle;
        while ((angle = angle->next()) != firstAngle) {
            segment = angle->segment();
            SkOpSpanBase *start = angle->start();
            SkOpSpanBase *end = angle->end();
            int maxWinding = 0, sumWinding = 0, oppMaxWinding = 0, oppSumWinding = 0;
            if (sortable) {
                segment->setUpWindings(start, end, &sumMiWinding, &sumSuWinding, &maxWinding,
                                       &sumWinding, &oppMaxWinding, &oppSumWinding);
            }
            if (!segment->done(angle)) {
                if (!first && (sortable || start->starter(end)->windSum() != SK_MinS32)) {
                    first = segment;
                    *startPtr = start;
                    *endPtr = end;
                }
                // OPTIMIZATION: should this also add to the chase?
                if (sortable) {
                    if (!segment->markAngle(maxWinding, sumWinding, oppMaxWinding, oppSumWinding, angle,
                                            nullptr)) {
                        return false;
                    }
                }
            }
        }
        if (first) {
            *chase.append() = span;
            *result = first;
            return true;
        }
    }
    *result = nullptr;
    return true;
}

static bool bridgeOp(SkOpContourHead *contourList, const SkPathOp op, const int xorMask,
                     const int xorOpMask, SkPathWriter *writer) {
    bool unsortable = false;
    bool lastSimple = false;
    bool simple = false;
    int64_t steps = StepLimit(contourList);
    do {
        SkOpSpan *span = FindSortableTop(contourList);
        if (!span) {
            break;
        }
        SkOpSegment *current = span->segment();
        SkOpSpanBase *start = span->next();
        SkOpSpanBase *end = span;
        SkTDArray<SkOpSpanBase *> chase;
        do {
            if (--steps < 0) {
                return false;
            }
            if (current->activeOp(start, end, xorMask, xorOpMask, op)) {
                do {
                    if (--steps < 0) {
                        return false;
                    }
                    if (!unsortable && current->done()) {
                        break;
                    }

                    SkOpSpanBase *nextStart = start;
                    SkOpSpanBase *nextEnd = end;
                    lastSimple = simple;
                    SkOpSegment *next = current->findNextOp(&chase, &nextStart, &nextEnd, &unsortable,
                                                            &simple, op, xorMask, xorOpMask);
                    if (!next) {
                        if (!unsortable && writer->hasMove() && current->verb() != SkPath::kLine_Verb &&
                            !writer->isClosed()) {
                            if (!current->addCurveTo(start, end, writer)) {
                                return false;
                            }
                        } else if (lastSimple) {
                            if (!current->addCurveTo(start, end, writer)) {
                                return false;
                            }
                        }
                        break;
                    }
                    if (!current->addCurveTo(start, end, writer)) {
                        return false;
                    }
                    current = next;
                    start = nextStart;
                    end = nextEnd;
                } while (!writer->isClosed() && (!unsortable || !start->starter(end)->done()));
                if (current->activeWinding(start, end) && !writer->isClosed()) {
                    SkOpSpan *spanStart = start->starter(end);
                    if (!spanStart->done()) {
                        if (!current->addCurveTo(start, end, writer)) {
                            return false;
                        }
                        current->markDone(spanStart);
                    }
                }
                writer->finishContour();
            } else {
                SkOpSpanBase *last;
                if (!current->markAndChaseDone(start, end, &last)) {
                    return false;
                }
                if (last && !last->chased()) {
                    last->setChased(true);

                    *chase.append() = last;
                }
            }
            if (!findChaseOp(chase, &start, &end, &current)) {
                return false;
            }

            if (!current) {
                break;
            }
        } while (true);
    } while (true);
    return true;
}

PathResult Op(const SkPath &one, const SkPath &two, SkPathOp op) {
    const SkPathFillType fillType = SkPathFillType::kEvenOdd;
    SkRect rect1, rect2;
    if (kIntersect_SkPathOp == op && one.isRect(&rect1) && two.isRect(&rect2)) {
        SkPath result = rect1.intersect(rect2) ? SkPath::Rect(rect1) : SkPath();
        return result.makeFillType(fillType);
    }
    if (one.isEmpty() || two.isEmpty()) {
        SkPath work;
        switch (op) {
        case kIntersect_SkPathOp:
            break;
        case kUnion_SkPathOp:
        case kXOR_SkPathOp:
            work = one.isEmpty() ? two : one;
            break;
        case kDifference_SkPathOp:
            if (!one.isEmpty()) {
                work = one;
            }
            break;
        case kReverseDifference_SkPathOp:
            if (!two.isEmpty()) {
                work = two;
            }
            break;
        default:
            return {};
        }
        return Simplify(work);
    }
    SkSTArenaAlloc<4096> allocator; // FIXME: add a constant expression here, tune
    SkOpContourHead contour;
    SkOpContourHead *contourList = &contour;
    SkOpGlobalState globalState(contourList, &allocator);
    SkOpCoincidence coincidence(&globalState);
    const SkPath *minuend = &one;
    const SkPath *subtrahend = &two;
    if (op == kReverseDifference_SkPathOp) {
        using std::swap;
        swap(minuend, subtrahend);
        op = kDifference_SkPathOp;
    }
    // turn path into list of segments
    SkOpEdgeBuilder builder(*minuend, contourList, &globalState);
    if (builder.unparseable()) {
        return {};
    }
    const int xorMask = builder.xorMask();
    builder.addOperand(*subtrahend);
    if (!builder.finish()) {
        return {};
    }

    const int xorOpMask = builder.xorMask();
    if (!SortContourList(&contourList, xorMask == kEvenOdd_PathOpsMask,
                         xorOpMask == kEvenOdd_PathOpsMask)) {
        return SkPath().makeFillType(fillType);
    }
    // find all intersections between segments
    SkOpContour *current = contourList;
    do {
        SkOpContour *next = current;
        while (AddIntersectTs(current, next, &coincidence) && (next = next->next())) {
        }
    } while ((current = current->next()));
    bool success = HandleCoincidence(contourList, &coincidence);
    if (!success) {
        return {};
    }
    // construct closed contours
    SkPathWriter wrapper(fillType);
    if (!bridgeOp(contourList, op, xorMask, xorOpMask, &wrapper)) {
        return {};
    }
    wrapper.assemble(); // if some edges could not be resolved, assemble remaining
    SkPath result = wrapper.nativePath();
    return result;
}
} // namespace shaperesolver
