/*
 * Copyright 2012 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#pragma once
#include "Base.h"
#include "SkPathOpsTypes.h"

namespace shaperesolver {
class SkOpAngle;
class SkOpCoincidence;
class SkOpContourHead;
class SkOpSegment;
class SkOpSpan;
class SkOpSpanBase;

template <typename T> class SkTDArray;

const SkOpAngle *AngleWinding(SkOpSpanBase *start, SkOpSpanBase *end, int *windingPtr, bool *sortable);
SkOpSegment *FindChase(SkTDArray<SkOpSpanBase *> *chase, SkOpSpanBase **startPtr,
                       SkOpSpanBase **endPtr);
SkOpSpan *FindSortableTop(SkOpContourHead *);
SkOpSpan *FindUndone(SkOpContourHead *);
bool SortContourList(SkOpContourHead **, bool evenOdd, bool oppEvenOdd);
bool HandleCoincidence(SkOpContourHead *, SkOpCoincidence *);
// Skia can repeat the same steps forever while it follows edges. Otherwise, each step
// completes a span or removes one from the chase, so there are far fewer than this.
int64_t StepLimit(SkOpContourHead *);
} // namespace shaperesolver
