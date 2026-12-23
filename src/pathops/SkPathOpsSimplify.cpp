/*
 * Copyright 2012 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#include "Base.h"
#include "SkAddIntersections.h"
#include "SkOpCoincidence.h"
#include "SkOpContour.h"
#include "SkOpEdgeBuilder.h"
#include "SkOpSegment.h"
#include "SkOpSpan.h"
#include "SkPathOpsCommon.h"
#include "SkPathOpsTypes.h"
#include "SkPathWriter.h"

namespace shaperesolver {
static bool bridgeWinding(SkOpContourHead *contourList, SkPathWriter *writer) {
    bool unsortable = false;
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
            if (current->activeWinding(start, end)) {
                do {
                    if (--steps < 0) {
                        return false;
                    }
                    if (!unsortable && current->done()) {
                        break;
                    }

                    SkOpSpanBase *nextStart = start;
                    SkOpSpanBase *nextEnd = end;
                    SkOpSegment *next =
                        current->findNextWinding(&chase, &nextStart, &nextEnd, &unsortable);
                    if (!next) {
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
            current = FindChase(&chase, &start, &end);

            if (!current) {
                break;
            }
        } while (true);
    } while (true);
    return true;
}

// returns true if all edges were processed
static bool bridgeXor(SkOpContourHead *contourList, SkPathWriter *writer) {
    bool unsortable = false;
    int safetyNet = 1000000;
    do {
        SkOpSpan *span = FindUndone(contourList);
        if (!span) {
            break;
        }
        SkOpSegment *current = span->segment();
        SkOpSpanBase *start = span->next();
        SkOpSpanBase *end = span;
        do {
            if (--safetyNet < 0) {
                return false;
            }
            if (!unsortable && current->done()) {
                break;
            }

            SkOpSpanBase *nextStart = start;
            SkOpSpanBase *nextEnd = end;
            SkOpSegment *next = current->findNextXor(&nextStart, &nextEnd, &unsortable);
            if (!next) {
                break;
            }
            if (!current->addCurveTo(start, end, writer)) {
                return false;
            }
            current = next;
            start = nextStart;
            end = nextEnd;
        } while (!writer->isClosed() && (!unsortable || !start->starter(end)->done()));
        if (!writer->isClosed()) {
            SkOpSpan *spanStart = start->starter(end);
            if (!spanStart->done()) {
                return false;
            }
        }
        writer->finishContour();
    } while (true);
    return true;
}

static bool path_is_trivial(const SkPath &path) {
    SkPath::Iter iter(path);

    class Trivializer {
        SkPoint prevPt{0, 0};
        SkVector prevVec{0, 0};

      public:
        void moveTo(const SkPoint &currPt) {
            prevPt = currPt;
            prevVec = {0, 0};
        }
        bool addTrivialContourPoint(const SkPoint &currPt) {
            if (currPt == prevPt) {
                return true;
            }
            // There are more numericaly stable ways of determining if many points are co-linear.
            // However, this mirrors SkPath's Convexicator for consistency.
            SkVector currVec = currPt - prevPt;
            if (SkPoint::CrossProduct(prevVec, currVec) != 0) {
                return false;
            }
            prevVec = currVec;
            prevPt = currPt;
            return true;
        }
    } triv;

    // Skia's iterator closes every contour with a line, explicit or not.
    // After rounding it can be the only line that is not collinear.
    SkPoint start = {}, last = {};
    const auto addClosingLine = [&] {
        return last == start ||
               (triv.addTrivialContourPoint(start) && triv.addTrivialContourPoint(last));
    };

    while (SkPath::Iter *rec = iter.next()) {
        const SkPoint *points = rec->fPoints;
        if (rec->fVerb == SkPath::kMove_Verb) {
            if (!addClosingLine())
                return false;
            triv.moveTo(points[0]);
            start = last = points[0];
        } else if (rec->fVerb != SkPath::kClose_Verb) {
            // Match Skia's endpoint-to-start order for all drawing verbs.
            const int end = SkPathOpsVerbToPoints(rec->fVerb);
            for (int i = end; i >= 0; --i) {
                if (!triv.addTrivialContourPoint(points[i]))
                    return false;
            }
            last = points[end];
        }
    }
    return addClosingLine();
}

PathResult Simplify(const SkPath &path) {
    const SkPathFillType fillType = SkPathFillType::kEvenOdd;
    if (path.isConvex()) {
        SkPath result;
        // If the path is trivially convex, simplify to empty, else copy
        if (!path_is_trivial(path)) {
            result = path;
        }
        return result.makeFillType(fillType);
    }
    // turn path into list of segments
    SkSTArenaAlloc<4096> allocator; // FIXME: constant-ize, tune
    SkOpContourHead contour;
    SkOpContourHead *contourList = &contour;
    SkOpGlobalState globalState(contourList, &allocator);
    SkOpCoincidence coincidence(&globalState);
    SkOpEdgeBuilder builder(path, contourList, &globalState);
    if (!builder.finish()) {
        return {};
    }
    if (!SortContourList(&contourList, false, false)) {
        return SkPath().makeFillType(fillType);
    }
    // find all intersections between segments
    SkOpContour *current = contourList;
    do {
        SkOpContour *next = current;
        while (AddIntersectTs(current, next, &coincidence) && (next = next->next()))
            ;
    } while ((current = current->next()));
    bool success = HandleCoincidence(contourList, &coincidence);
    if (!success) {
        return {};
    }
    // construct closed contours
    SkPathWriter wrapper(fillType);
    if (builder.xorMask() == kWinding_PathOpsMask ? !bridgeWinding(contourList, &wrapper)
                                                  : !bridgeXor(contourList, &wrapper)) {
        return {};
    }
    wrapper.assemble(); // if some edges could not be resolved, assemble remaining
    return wrapper.nativePath();
}
} // namespace shaperesolver
