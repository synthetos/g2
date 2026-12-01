// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/* Optional settings sidecar. Main-record ordinals disambiguate changes sharing a DDA tick. */
#ifndef META_RECORD_H
#define META_RECORD_H
#include <cstdint>
#include <cstdio>
namespace meta_record {
void open(FILE *out);
void ready();
void poll();
void before_record();
void close();
// Internal interface between the snapshot and lifecycle observers.
FILE *file();
uint64_t next_record();
void observe();
void prepared();
void finish_motion();
}
#endif
