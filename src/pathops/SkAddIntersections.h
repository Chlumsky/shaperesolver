/*
 * Copyright 2012 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#pragma once
#include "Base.h"

namespace shaperesolver {
class SkOpCoincidence;
class SkOpContour;

bool AddIntersectTs(SkOpContour *test, SkOpContour *next, SkOpCoincidence *coincidence);
} // namespace shaperesolver
