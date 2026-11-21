// SPDX-License-Identifier: GPL-3.0-only
// pgon.h -- Unions, cuts and common parts of plane polygons
// Copyright (c) 2026 Jakob Kastelic

// A set of polygons of the plane, with holes, in whole units of 0.1 um
// (PG_UNIT mm), as the lock rounds its numbers.  A point is inside a set
// where its rings wind round it other than zero times: a ring counted
// once counterclockwise, once less clockwise, so rings may overlap.  The
// sets pg_op makes are clean: their rings meet nowhere but at corners,
// each piece one counterclockwise outline and the clockwise rings of its
// holes after it.  An arc is drawn as chords outside it, at most
// PG_CHORD mm from it, so a shape grown by a distance is never smaller
// than it.  Coordinates must stay within 2e4 mm of the origin.

#ifndef PGON_H
#define PGON_H

#include <stddef.h>
#include <stdint.h>

#define PG_UNIT 1e-4 // One unit, in mm.
#define PG_CHORD 0.01 // How far a chord stands off its arc, at most, in mm.

struct pg_pt {
	int64_t x, y;
};

// A ring: its n points, closed from the last to the first, and its box
// (x0 y0 x1 y1); of a clean set, whether it bounds a hole, and the
// piece it bounds, from 0.
struct pg_ring {
	struct pg_pt *p;
	size_t n;
	int64_t box[4];
	int hole;
	size_t piece;
};

// The rings of a set, and of a clean set its pieces.
struct pg_set {
	struct pg_ring *r;
	size_t n, npiece;
};

enum { PG_UNION, PG_DIFF, PG_COMMON };

void pg_free(struct pg_set *s);
// Adds the polygon of the n points xy (mm, x and y by turns) to s,
// counterclockwise whichever way it is given.
void pg_poly(struct pg_set *s, const double *xy, size_t n);
// Adds the disk at (x, y) of radius r.
void pg_disk(struct pg_set *s, double x, double y, double r);
// Adds the segment xy (x0 y0 x1 y1) grown by r, a stadium.
void pg_stadium(struct pg_set *s, const double xy[4], double r);
// Adds the box c (x0 y0 x1 y1) grown by r, its corners round; a box of
// no width is a stadium, and nothing is added for r 0.
void pg_box(struct pg_set *s, const double c[4], double r);
// Adds the rings of o as they are.
void pg_add(struct pg_set *s, const struct pg_set *o);
// Adds the clean set o grown by r: its rings and a stadium along each
// of their edges.
void pg_grown(struct pg_set *s, const struct pg_set *o, double r);
// The clean set of a union, a less b, or a common part.
struct pg_set pg_op(const struct pg_set *a, const struct pg_set *b, int op);
// The piece of the clean set s that holds the point (x, y), mm, or -1.
long pg_piece_at(const struct pg_set *s, double x, double y);
// Whether the disk at (x, y) of radius r lies whole in a piece of the
// clean set s: its center in the piece and r or more from its rings.
int pg_holds(const struct pg_set *s, double x, double y, double r);
// Whether the point (x, y), mm, is inside ring r, by the even-odd rule.
int pg_in_ring(const struct pg_ring *r, double x, double y);
// The points of ring r in mm, closed: n + 1 of them, x and y by turns.
double *pg_ring_xy(const struct pg_ring *r);

#endif
