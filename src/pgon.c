// SPDX-License-Identifier: GPL-3.0-only
// pgon.c -- Unions, cuts and common parts of plane polygons
// Copyright (c) 2026 Jakob Kastelic

// See pgon.h.  An operation takes the edges of both sets and cuts them
// where they cross or touch, until no two cross: a crossing is rounded
// to the nearest unit, and then each edge that passes within half a
// unit of a rounded crossing or of a corner is cut through it (snap
// rounding), so rounding leaves no crossing behind; the pieces are
// tried again for an edge that now lies along another.  The edges two
// sets share join.  Each edge then knows how often each set winds round
// the side above it (or, of an upright edge, its right), by a ray from
// its middle across the edges it passes; that tells which side of it is
// inside the result, and so whether it bounds it and which way.  The
// edges that bound it join into rings, at each corner turning onto the
// next edge round the inside; a ring that comes back to a corner it
// passed splits there.  A ring counterclockwise is an outline,
// clockwise a hole, which belongs to the least outline round it.  All
// of it is exact in the units but the rounded points, each within a
// unit of where it was.  Its limits: the pairs of edges are tried by a
// sweep in x in bands of y and the rays in columns, so many long edges
// side by side, all in one band or column, are slow; the cutting stops
// after ROUNDS rounds, leaving what still crosses (none has yet); the
// result has no least width: a neck of it may be a unit wide.

#include "pgon.h"
#include "util.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define FULL_TURN (2 * PI)
#define HALF_TURN PI
#define QUARTER_TURN (PI / 2)
enum {
	MIN_DISK = 8, // The least chords of a circle.
	ROUNDS = 16, // How often the edges are cut, at most.
	EDGES_PER_COLUMN = 4, // About as many edges a column of the rays.
	MAX_COLUMNS = 4096,
	EDGES_PER_BAND = 32, // About as many edges a band of the sweep.
	MAX_BANDS = 1024
};

// An edge from a to b, a before b (in x, then y), and how many times
// each of the two sets runs along it from a to b, less from b to a.
struct edge {
	struct pg_pt a, b;
	int c[2];
	int fresh; // Made by the last round of cuts: to be tried again.
};

struct edges {
	struct edge *e;
	size_t n, cap;
};

static int64_t unit(double v)
{
	return (int64_t)llround(v / PG_UNIT);
}

static int pt_less(struct pg_pt p, struct pg_pt q)
{
	return p.x < q.x || (p.x == q.x && p.y < q.y);
}

static int pt_eq(struct pg_pt p, struct pg_pt q)
{
	return p.x == q.x && p.y == q.y;
}

static int pt_cmp(struct pg_pt p, struct pg_pt q)
{
	return pt_less(p, q) ? -1 : pt_less(q, p);
}

// The sign of the turn from a to b to p: 1 left, -1 right, 0 in line.
static int orient(struct pg_pt a, struct pg_pt b, struct pg_pt p)
{
	int64_t d = ((b.x - a.x) * (p.y - a.y)) - ((b.y - a.y) * (p.x - a.x));

	return (d > 0) - (d < 0);
}

static int64_t cross(struct pg_pt u, struct pg_pt v)
{
	return (u.x * v.y) - (u.y * v.x);
}

static struct pg_pt sub(struct pg_pt p, struct pg_pt q)
{
	struct pg_pt d = { p.x - q.x, p.y - q.y };

	return d;
}

void pg_free(struct pg_set *s)
{
	for (size_t i = 0; i < s->n; i++) {
		free(s->r[i].p);
	}
	free(s->r);
	s->r = NULL;
	s->n = s->npiece = 0;
}

static void ring_box(struct pg_ring *r)
{
	r->box[0] = r->box[2] = r->p[0].x;
	r->box[1] = r->box[3] = r->p[0].y;
	for (size_t i = 1; i < r->n; i++) {
		r->box[0] = r->p[i].x < r->box[0] ? r->p[i].x : r->box[0];
		r->box[1] = r->p[i].y < r->box[1] ? r->p[i].y : r->box[1];
		r->box[2] = r->p[i].x > r->box[2] ? r->p[i].x : r->box[2];
		r->box[3] = r->p[i].y > r->box[3] ? r->p[i].y : r->box[3];
	}
}

// Twice the area of the n points p, counterclockwise positive.
static long double ring_area(const struct pg_pt *p, size_t n)
{
	long double a = 0;

	for (size_t i = 1; i + 1 < n; i++) {
		a += (long double)cross(sub(p[i], p[0]), sub(p[i + 1], p[0]));
	}
	return a;
}

// Adds the ring of the n points p to s, its repeated points once; a ring
// of fewer than three points is none.  The points are s's then.
static void add_ring(struct pg_set *s, struct pg_pt *p, size_t n)
{
	size_t m = 0;

	for (size_t i = 0; i < n; i++) {
		if (!m || !pt_eq(p[i], p[m - 1])) {
			p[m++] = p[i];
		}
	}
	while (m > 1 && pt_eq(p[0], p[m - 1])) {
		m--;
	}
	if (m < 3) {
		free(p);
		return;
	}
	s->r = xrealloc(s->r, (s->n + 1) * sizeof *s->r);
	s->r[s->n].p = p;
	s->r[s->n].n = m;
	s->r[s->n].hole = 0;
	s->r[s->n].piece = 0;
	ring_box(&s->r[s->n]);
	s->n++;
}

void pg_poly(struct pg_set *s, const double *xy, size_t n)
{
	struct pg_pt *p = xmalloc((n + 1) * sizeof *p);

	for (size_t i = 0; i < n; i++) {
		p[i].x = unit(xy[2 * i]);
		p[i].y = unit(xy[(2 * i) + 1]);
	}
	if (ring_area(p, n) < 0) {
		for (size_t i = 0; i < n / 2; i++) {
			struct pg_pt t = p[i];

			p[i] = p[n - 1 - i];
			p[n - 1 - i] = t;
		}
	}
	add_ring(s, p, n);
}

// The chords of an arc of radius r through angle a: how many, so each
// stands off it by PG_CHORD at most.
static size_t chords(double r, double a)
{
	double most = 2 * acos(r / (r + PG_CHORD));
	double k = ceil((a / most) - 1e-9);

	return k < 1 ? 1 : (size_t)k;
}

// Takes into p (at *n) the arc of radius r about (x, y) from angle a0
// through a, counterclockwise, outside it: its two ends on it and the
// corners of the chords' tangents between.
static void arc(struct pg_pt *p, size_t *n, const double c[2], double r,
		double a0, double a)
{
	size_t k = chords(r, a);
	double d = a / (double)k;
	double out = r / cos(d / 2);

	p[(*n)++] = (struct pg_pt){ unit(c[0] + (r * cos(a0))),
				    unit(c[1] + (r * sin(a0))) };
	for (size_t i = 0; i < k; i++) {
		double t = a0 + (((double)i + 0.5) * d);

		p[(*n)++] = (struct pg_pt){ unit(c[0] + (out * cos(t))),
					    unit(c[1] + (out * sin(t))) };
	}
	p[(*n)++] = (struct pg_pt){ unit(c[0] + (r * cos(a0 + a))),
				    unit(c[1] + (r * sin(a0 + a))) };
}

void pg_disk(struct pg_set *s, double x, double y, double r)
{
	size_t k = chords(r, FULL_TURN);
	struct pg_pt *p = NULL;
	double out = 0;

	if (r <= 0) {
		return;
	}
	k = k < MIN_DISK ? MIN_DISK : k;
	out = r / cos(PI / (double)k);
	p = xmalloc((k + 1) * sizeof *p);
	for (size_t i = 0; i < k; i++) {
		double t = ((double)i + 0.5) * FULL_TURN / (double)k;

		p[i].x = unit(x + (out * cos(t)));
		p[i].y = unit(y + (out * sin(t)));
	}
	add_ring(s, p, k);
}

void pg_stadium(struct pg_set *s, const double xy[4], double r)
{
	double dx = xy[2] - xy[0];
	double dy = xy[3] - xy[1];
	double t = atan2(dy, dx);
	size_t k = chords(r, HALF_TURN);
	struct pg_pt *p = NULL;
	size_t n = 0;

	if (r <= 0) {
		return;
	}
	if (hypot(dx, dy) < PG_UNIT) {
		pg_disk(s, xy[0], xy[1], r);
		return;
	}
	p = xmalloc((2 * (k + 2)) * sizeof *p);
	arc(p, &n, &xy[2], r, t - QUARTER_TURN, HALF_TURN);
	arc(p, &n, xy, r, t + QUARTER_TURN, HALF_TURN);
	add_ring(s, p, n);
}

void pg_box(struct pg_set *s, const double c[4], double r)
{
	const double at[4][2] = {
		{ c[2], c[1] }, { c[2], c[3] }, { c[0], c[3] }, { c[0], c[1] }
	};
	size_t k = chords(r, QUARTER_TURN);
	struct pg_pt *p = NULL;
	size_t n = 0;

	if (c[2] < c[0] || c[3] < c[1] ||
	    (r <= 0 && (c[2] <= c[0] || c[3] <= c[1]))) {
		return;
	}
	p = xmalloc(4 * (k + 2) * sizeof *p);
	for (int i = 0; i < 4; i++) {
		if (r > 0) {
			arc(p, &n, at[i], r, ((i - 1) * QUARTER_TURN),
			    QUARTER_TURN);
		} else {
			p[n++] = (struct pg_pt){ unit(at[i][0]),
						 unit(at[i][1]) };
		}
	}
	add_ring(s, p, n);
}

void pg_add(struct pg_set *s, const struct pg_set *o)
{
	for (size_t i = 0; i < o->n; i++) {
		struct pg_pt *p = xmalloc((o->r[i].n + 1) * sizeof *p);

		memcpy(p, o->r[i].p, o->r[i].n * sizeof *p);
		add_ring(s, p, o->r[i].n);
	}
}

// Takes into s a stadium of radius r along each edge of the rings of o.
static void edge_stadiums(struct pg_set *s, const struct pg_set *o, double r)
{
	for (size_t i = 0; i < o->n; i++) {
		const struct pg_ring *g = &o->r[i];

		for (size_t j = 0; j < g->n; j++) {
			struct pg_pt u = g->p[j];
			struct pg_pt v = g->p[(j + 1) % g->n];
			const double xy[4] = { (double)u.x * PG_UNIT,
					       (double)u.y * PG_UNIT,
					       (double)v.x * PG_UNIT,
					       (double)v.y * PG_UNIT };

			pg_stadium(s, xy, r);
		}
	}
}

void pg_grown(struct pg_set *s, const struct pg_set *o, double r)
{
	pg_add(s, o);
	edge_stadiums(s, o, r);
}

static void push(struct edges *es, struct pg_pt p, struct pg_pt q,
		 const int c[2])
{
	struct edge e;

	if (pt_eq(p, q)) {
		return;
	}
	e.a = pt_less(p, q) ? p : q;
	e.b = pt_less(p, q) ? q : p;
	e.c[0] = pt_less(p, q) ? c[0] : -c[0];
	e.c[1] = pt_less(p, q) ? c[1] : -c[1];
	e.fresh = 1;
	if (es->n == es->cap) {
		es->cap = es->cap ? 2 * es->cap : 64;
		es->e = xrealloc(es->e, es->cap * sizeof *es->e);
	}
	es->e[es->n++] = e;
}

static void take(struct edges *es, const struct pg_set *s, int k)
{
	const int c[2] = { k == 0, k == 1 };

	for (size_t i = 0; i < s->n; i++) {
		const struct pg_ring *r = &s->r[i];

		for (size_t j = 0; j < r->n; j++) {
			push(es, r->p[j], r->p[(j + 1) % r->n], c);
		}
	}
}

// A point where edge e is to be cut.
struct cut {
	size_t e;
	struct pg_pt p;
};

struct cuts {
	struct cut *c;
	size_t n, cap;
	int rounded; // Whether a crossing was rounded.
};

static void add_cut(struct cuts *cs, size_t e, struct pg_pt p)
{
	if (cs->n == cs->cap) {
		cs->cap = cs->cap ? 2 * cs->cap : 64;
		cs->c = xrealloc(cs->c, cs->cap * sizeof *cs->c);
	}
	cs->c[cs->n].e = e;
	cs->c[cs->n].p = p;
	cs->n++;
}

// Whether p, in line with edge e, lies inside it, not at an end.
static int within(const struct edge *e, struct pg_pt p)
{
	return pt_less(e->a, p) && pt_less(p, e->b);
}

// The cuts edges i and j make in each other: at their crossing, rounded,
// or where an end of one lies on the other.
static void meet(struct cuts *cs, const struct edges *es, size_t i, size_t j)
{
	const struct edge *e = &es->e[i];
	const struct edge *f = &es->e[j];
	int o1 = orient(e->a, e->b, f->a);
	int o2 = orient(e->a, e->b, f->b);
	int o3 = orient(f->a, f->b, e->a);
	int o4 = orient(f->a, f->b, e->b);

	if (o1 * o2 < 0 && o3 * o4 < 0) {
		struct pg_pt d = sub(e->b, e->a);
		struct pg_pt g = sub(f->b, f->a);
		long double t = (long double)cross(sub(f->a, e->a), g) /
				(long double)cross(d, g);
		struct pg_pt x = {
			(int64_t)floorl((long double)e->a.x + (t * d.x) + 0.5L),
			(int64_t)floorl((long double)e->a.y + (t * d.y) + 0.5L)
		};

		if (!pt_eq(x, e->a) && !pt_eq(x, e->b)) {
			add_cut(cs, i, x);
		}
		cs->rounded = 1;
		if (!pt_eq(x, f->a) && !pt_eq(x, f->b)) {
			add_cut(cs, j, x);
		}
		return;
	}
	if (o1 == 0 && within(e, f->a)) {
		add_cut(cs, i, f->a);
	}
	if (o2 == 0 && within(e, f->b)) {
		add_cut(cs, i, f->b);
	}
	if (o3 == 0 && within(f, e->a)) {
		add_cut(cs, j, e->a);
	}
	if (o4 == 0 && within(f, e->b)) {
		add_cut(cs, j, e->b);
	}
}

static int64_t y_lo(const struct edge *e)
{
	return e->a.y < e->b.y ? e->a.y : e->b.y;
}

static int64_t y_hi(const struct edge *e)
{
	return e->a.y < e->b.y ? e->b.y : e->a.y;
}

static const struct edges *sort_es;

static int by_left(const void *p, const void *q)
{
	const struct edge *e = &sort_es->e[*(const size_t *)p];
	const struct edge *f = &sort_es->e[*(const size_t *)q];

	return (e->a.x > f->a.x) - (e->a.x < f->a.x);
}

// The cuts of every two edges whose boxes meet, one of them fresh: in
// bands across y, each swept in x, a pair tried in the band where the
// lower of their low ends lies.
static void find_cuts(const struct edges *es, struct cuts *cs)
{
	size_t nb = (es->n / EDGES_PER_BAND) + 1;
	int64_t lo = 0;
	int64_t hi = 0;
	int64_t tall = 1;
	size_t *at = NULL;
	size_t *idx = NULL;
	size_t *fill = NULL;
	size_t *live = xmalloc((es->n + 1) * sizeof *live);

	nb = nb > MAX_BANDS ? MAX_BANDS : nb;
	for (size_t i = 0; i < es->n; i++) {
		lo = i == 0 || y_lo(&es->e[i]) < lo ? y_lo(&es->e[i]) : lo;
		hi = i == 0 || y_hi(&es->e[i]) > hi ? y_hi(&es->e[i]) : hi;
	}
	tall = ((hi - lo) / (int64_t)nb) + 1;
	at = xcalloc(nb + 1, sizeof *at);
	for (size_t i = 0; i < es->n; i++) {
		for (int64_t b = (y_lo(&es->e[i]) - lo) / tall;
		     b <= (y_hi(&es->e[i]) - lo) / tall; b++) {
			at[b + 1]++;
		}
	}
	for (size_t b = 0; b < nb; b++) {
		at[b + 1] += at[b];
	}
	idx = xmalloc((at[nb] + 1) * sizeof *idx);
	fill = xcalloc(nb + 1, sizeof *fill);
	for (size_t i = 0; i < es->n; i++) {
		for (int64_t b = (y_lo(&es->e[i]) - lo) / tall;
		     b <= (y_hi(&es->e[i]) - lo) / tall; b++) {
			idx[at[b] + fill[b]++] = i;
		}
	}
	free(fill);
	sort_es = es;
	for (size_t b = 0; b < nb; b++) {
		size_t *order = &idx[at[b]];
		size_t n = at[b + 1] - at[b];
		size_t nlive = 0;

		qsort(order, n, sizeof *order, by_left);
		for (size_t k = 0; k < n; k++) {
			const struct edge *e = &es->e[order[k]];
			size_t m = 0;

			for (size_t l = 0; l < nlive; l++) {
				const struct edge *f = &es->e[live[l]];
				int64_t y0 = y_lo(e) > y_lo(f) ? y_lo(e) :
								 y_lo(f);

				if (f->b.x < e->a.x) {
					continue;
				}
				live[m++] = live[l];
				if ((e->fresh || f->fresh) && y0 <= y_hi(e) &&
				    y0 <= y_hi(f) &&
				    (size_t)((y0 - lo) / tall) == b) {
					meet(cs, es, live[l], order[k]);
				}
			}
			nlive = m;
			live[nlive++] = order[k];
		}
	}
	free(at);
	free(idx);
	free(live);
}

static int by_edge(const void *p, const void *q)
{
	const struct cut *c = p;
	const struct cut *d = q;

	return (c->e > d->e) - (c->e < d->e);
}

// The cuts of one edge, by how far along it.
static struct pg_pt along_from;
static struct pg_pt along_dir;

static int by_along(const void *p, const void *q)
{
	struct pg_pt u = sub(((const struct cut *)p)->p, along_from);
	struct pg_pt v = sub(((const struct cut *)q)->p, along_from);
	int64_t s = (u.x * along_dir.x) + (u.y * along_dir.y);
	int64_t t = (v.x * along_dir.x) + (v.y * along_dir.y);

	return (s > t) - (s < t);
}

static int by_pt(const void *p, const void *q)
{
	return pt_cmp(*(const struct pg_pt *)p, *(const struct pg_pt *)q);
}

// Whether edge e passes through the unit square round h, not at an end.
static int near_pixel(const struct edge *e, struct pg_pt h)
{
	struct pg_pt a = { 2 * e->a.x, 2 * e->a.y };
	struct pg_pt b = { 2 * e->b.x, 2 * e->b.y };
	int side = 0;

	if (pt_eq(h, e->a) || pt_eq(h, e->b) || h.x < e->a.x || h.x > e->b.x ||
	    h.y < y_lo(e) || h.y > y_hi(e)) {
		return 0;
	}
	for (int k = 0; k < 4; k++) {
		struct pg_pt c = { (2 * h.x) + (k % 2 ? 1 : -1),
				   (2 * h.y) + (k / 2 ? 1 : -1) };
		int o = orient(a, b, c);

		if (o == 0 || (side && o != side)) {
			return 1;
		}
		side = o;
	}
	return 0;
}

// Snap rounding: cuts each edge through every hot point it passes
// within half a unit of, the ends of the edges and the cuts so far, so
// no edge is left crossing another near a rounded point.  The points are
// found in a grid of cells, each edge looking in the cells of each
// column it spans that its stretch there reaches.
static void snap(const struct edges *es, struct cuts *cs)
{
	size_t n = 0;
	size_t m = 0;
	struct pg_pt *h = xmalloc(((2 * es->n) + cs->n + 1) * sizeof *h);
	int64_t box[4];
	int64_t side = 1;
	int64_t wide = 1;
	int64_t tall = 1;
	size_t *at = NULL;
	size_t *idx = NULL;
	size_t *fill = NULL;

	for (size_t i = 0; i < es->n; i++) {
		h[n++] = es->e[i].a;
		h[n++] = es->e[i].b;
	}
	for (size_t i = 0; i < cs->n; i++) {
		h[n++] = cs->c[i].p;
	}
	qsort(h, n, sizeof *h, by_pt);
	for (size_t i = 0; i < n; i++) {
		if (!m || !pt_eq(h[i], h[m - 1])) {
			h[m++] = h[i];
		}
	}
	n = m;
	box[0] = box[2] = h[0].x;
	box[1] = box[3] = h[0].y;
	for (size_t i = 1; i < n; i++) {
		box[1] = h[i].y < box[1] ? h[i].y : box[1];
		box[2] = h[i].x > box[2] ? h[i].x : box[2];
		box[3] = h[i].y > box[3] ? h[i].y : box[3];
	}
	while (side * side < (int64_t)n && side < MAX_COLUMNS) {
		side++;
	}
	wide = ((box[2] - box[0]) / side) + 1;
	tall = ((box[3] - box[1]) / side) + 1;
	at = xcalloc((size_t)(side * side) + 1, sizeof *at);
	fill = xcalloc((size_t)(side * side) + 1, sizeof *fill);
	for (size_t i = 0; i < n; i++) {
		at[(((h[i].x - box[0]) / wide) * side) +
		   ((h[i].y - box[1]) / tall) + 1]++;
	}
	for (int64_t c = 0; c < side * side; c++) {
		at[c + 1] += at[c];
	}
	idx = xmalloc((n + 1) * sizeof *idx);
	for (size_t i = 0; i < n; i++) {
		int64_t c = (((h[i].x - box[0]) / wide) * side) +
			    ((h[i].y - box[1]) / tall);

		idx[at[c] + fill[c]++] = i;
	}
	for (size_t i = 0, ne = es->n; i < ne; i++) {
		const struct edge *e = &es->e[i];
		int64_t c0 = (e->a.x - box[0]) / wide;
		int64_t c1 = (e->b.x - box[0]) / wide;

		for (int64_t cx = c0; cx <= c1; cx++) {
			// The stretch of e in this column, a unit more.
			double x0 = (double)(box[0] + (cx * wide)) - 1;
			double x1 = x0 + (double)wide + 2;
			double y0 = (double)y_lo(e) - 1;
			double y1 = (double)y_hi(e) + 1;
			int64_t r0 = 0;
			int64_t r1 = 0;

			if (e->b.x > e->a.x) {
				double k = (double)(e->b.y - e->a.y) /
					   (double)(e->b.x - e->a.x);
				double ya = (double)e->a.y +
					    (k * (fmax(x0, (double)e->a.x) -
						  (double)e->a.x));
				double yb = (double)e->a.y +
					    (k * (fmin(x1, (double)e->b.x) -
						  (double)e->a.x));

				y0 = fmax(y0, fmin(ya, yb) - 1);
				y1 = fmin(y1, fmax(ya, yb) + 1);
			}
			r0 = ((int64_t)floor(y0) - box[1]) / tall;
			r1 = ((int64_t)ceil(y1) - box[1]) / tall;
			r0 = r0 < 0 ? 0 : r0;
			r1 = r1 >= side ? side - 1 : r1;
			for (int64_t cy = r0; cy <= r1; cy++) {
				int64_t c = (cx * side) + cy;

				for (size_t k = at[c]; k < at[c + 1]; k++) {
					if (near_pixel(e, h[idx[k]])) {
						add_cut(cs, i, h[idx[k]]);
					}
				}
			}
		}
	}
	free(h);
	free(at);
	free(fill);
	free(idx);
}

// Cuts the edges of es until no two cross: whether it came to that.
static int cut_all(struct edges *es)
{
	for (int round = 0; round < ROUNDS; round++) {
		struct cuts cs = { NULL, 0, 0, 0 };
		struct edges out = { NULL, 0, 0 };
		size_t k = 0;

		find_cuts(es, &cs);
		if (cs.rounded) {
			snap(es, &cs);
		}
		if (!cs.n) {
			return 1;
		}
		qsort(cs.c, cs.n, sizeof *cs.c, by_edge);
		for (size_t i = 0; i < es->n; i++) {
			const struct edge *e = &es->e[i];
			struct pg_pt from = e->a;
			size_t k0 = k;

			while (k < cs.n && cs.c[k].e == i) {
				k++;
			}
			along_from = e->a;
			along_dir = sub(e->b, e->a);
			qsort(&cs.c[k0], k - k0, sizeof *cs.c, by_along);
			for (size_t j = k0; j < k; j++) {
				push(&out, from, cs.c[j].p, e->c);
				from = cs.c[j].p;
			}
			push(&out, from, e->b, e->c);
			out.e[out.n - 1].fresh = k > k0;
		}
		free(cs.c);
		free(es->e);
		*es = out;
	}
	return 0;
}

static int by_ends(const void *p, const void *q)
{
	const struct edge *e = p;
	const struct edge *f = q;
	int c = pt_cmp(e->a, f->a);

	return c ? c : pt_cmp(e->b, f->b);
}

// Joins the edges that run between the same two points, and drops those
// no set runs along at all.
static void join_same(struct edges *es)
{
	size_t m = 0;

	// Of two empty sets there is no edge, and no array to sort.
	if (!es->n) {
		return;
	}
	qsort(es->e, es->n, sizeof *es->e, by_ends);
	for (size_t i = 0; i < es->n; i++) {
		if (m && pt_eq(es->e[m - 1].a, es->e[i].a) &&
		    pt_eq(es->e[m - 1].b, es->e[i].b)) {
			es->e[m - 1].c[0] += es->e[i].c[0];
			es->e[m - 1].c[1] += es->e[i].c[1];
		} else {
			es->e[m++] = es->e[i];
		}
	}
	es->n = 0;
	for (size_t i = 0; i < m; i++) {
		if (es->e[i].c[0] || es->e[i].c[1]) {
			es->e[es->n++] = es->e[i];
		}
	}
}

// The edges in columns along one axis (x for k 0, y for 1): column c
// holds those that span part of it, from at[c] to at[c + 1] in idx.
struct columns {
	int64_t lo, wide;
	size_t n;
	size_t *at, *idx;
};

static int64_t lo_of(const struct edge *e, int k)
{
	if (k == 0) {
		return e->a.x;
	}
	return e->a.y < e->b.y ? e->a.y : e->b.y;
}

static int64_t hi_of(const struct edge *e, int k)
{
	if (k == 0) {
		return e->b.x;
	}
	return e->a.y < e->b.y ? e->b.y : e->a.y;
}

// Half of v, rounded down.
static int64_t half_down(int64_t v)
{
	return v >= 0 ? v / 2 : -((1 - v) / 2);
}

static size_t column(const struct columns *cl, int64_t v)
{
	int64_t c = (v - cl->lo) / cl->wide;

	if (c < 0) {
		return 0;
	}
	return (size_t)c >= cl->n ? cl->n - 1 : (size_t)c;
}

// The columns of the edges that span some of axis k, each the units
// from its low end up to (not at) its high end.
static struct columns make_columns(const struct edges *es, int k)
{
	struct columns cl = { 0, 1, 1, NULL, NULL };
	int64_t hi = 0;
	size_t total = 0;

	for (size_t i = 0; i < es->n; i++) {
		int64_t l = lo_of(&es->e[i], k);
		int64_t h = hi_of(&es->e[i], k);

		cl.lo = i == 0 || l < cl.lo ? l : cl.lo;
		hi = i == 0 || h > hi ? h : hi;
	}
	cl.n = (es->n / EDGES_PER_COLUMN) + 1;
	cl.n = cl.n > MAX_COLUMNS ? MAX_COLUMNS : cl.n;
	cl.wide = ((hi - cl.lo) / (int64_t)cl.n) + 1;
	cl.at = xcalloc(cl.n + 1, sizeof *cl.at);
	for (int pass = 0; pass < 2; pass++) {
		size_t *fill = pass ? xcalloc(cl.n + 1, sizeof *fill) : NULL;

		for (size_t i = 0; i < es->n; i++) {
			const struct edge *e = &es->e[i];

			if (lo_of(e, k) == hi_of(e, k)) {
				continue;
			}
			for (size_t c = column(&cl, lo_of(e, k)),
				    c1 = column(&cl, hi_of(e, k) - 1);
			     c <= c1; c++) {
				if (pass) {
					cl.idx[cl.at[c] + fill[c]++] = i;
				} else {
					cl.at[c + 1]++;
				}
			}
		}
		if (!pass) {
			for (size_t c = 0; c < cl.n; c++) {
				cl.at[c + 1] += cl.at[c];
			}
			total = cl.at[cl.n];
			cl.idx = xmalloc((total + 1) * sizeof *cl.idx);
		}
		free(fill);
	}
	return cl;
}

static void free_columns(struct columns *cl)
{
	free(cl->at);
	free(cl->idx);
}

// How often each set winds round the side above edge e (its left), of
// an edge not upright: the edges across the ray up from its middle.
static void wind_above(const struct edges *es, const struct columns *cl,
		       size_t i, int w[2])
{
	const struct edge *e = &es->e[i];
	struct pg_pt m = { e->a.x + e->b.x, e->a.y + e->b.y };
	size_t c = column(cl, half_down(m.x));

	w[0] = w[1] = 0;
	for (size_t k = cl->at[c]; k < cl->at[c + 1]; k++) {
		const struct edge *f = &es->e[cl->idx[k]];
		struct pg_pt a = { 2 * f->a.x, 2 * f->a.y };
		struct pg_pt b = { 2 * f->b.x, 2 * f->b.y };

		if (cl->idx[k] == i || a.x > m.x || b.x <= m.x) {
			continue;
		}
		if (orient(a, b, m) < 0) {
			w[0] -= f->c[0];
			w[1] -= f->c[1];
		}
	}
}

// How often each set winds round the side right of the upright edge e:
// the edges across the ray right from its middle.
static void wind_right(const struct edges *es, const struct columns *cl,
		       size_t i, int w[2])
{
	const struct edge *e = &es->e[i];
	struct pg_pt m = { e->a.x + e->b.x, e->a.y + e->b.y };
	size_t c = column(cl, half_down(m.y));

	w[0] = w[1] = 0;
	for (size_t k = cl->at[c]; k < cl->at[c + 1]; k++) {
		const struct edge *f = &es->e[cl->idx[k]];
		int up = f->a.y < f->b.y;
		struct pg_pt a = { 2 * (up ? f->a.x : f->b.x),
				   2 * (up ? f->a.y : f->b.y) };
		struct pg_pt b = { 2 * (up ? f->b.x : f->a.x),
				   2 * (up ? f->b.y : f->a.y) };

		if (cl->idx[k] == i || a.y > m.y || b.y <= m.y) {
			continue;
		}
		if (orient(a, b, m) > 0) {
			w[0] += up ? f->c[0] : -f->c[0];
			w[1] += up ? f->c[1] : -f->c[1];
		}
	}
}

static int inside(int op, const int w[2])
{
	int a = w[0] != 0;
	int b = w[1] != 0;

	if (op == PG_UNION) {
		return a || b;
	}
	return op == PG_DIFF ? a && !b : a && b;
}

// An edge of the result, the inside on its left.
struct arrow {
	struct pg_pt from, to;
};

static int by_from(const void *p, const void *q)
{
	return pt_cmp(((const struct arrow *)p)->from,
		      ((const struct arrow *)q)->from);
}

// The edges of es that bound the result of op, the inside on the left.
static struct arrow *bounds(const struct edges *es, int op, size_t *n)
{
	struct columns cx = make_columns(es, 0);
	struct columns cy = make_columns(es, 1);
	struct arrow *ar = xmalloc((es->n + 1) * sizeof *ar);

	*n = 0;
	for (size_t i = 0; i < es->n; i++) {
		const struct edge *e = &es->e[i];
		int l[2];
		int r[2];

		if (e->a.x != e->b.x) {
			wind_above(es, &cx, i, l);
			r[0] = l[0] - e->c[0];
			r[1] = l[1] - e->c[1];
		} else {
			wind_right(es, &cy, i, r);
			l[0] = r[0] + e->c[0];
			l[1] = r[1] + e->c[1];
		}
		if (inside(op, l) && !inside(op, r)) {
			ar[(*n)++] = (struct arrow){ e->a, e->b };
		} else if (inside(op, r) && !inside(op, l)) {
			ar[(*n)++] = (struct arrow){ e->b, e->a };
		}
	}
	free_columns(&cx);
	free_columns(&cy);
	qsort(ar, *n, sizeof *ar, by_from);
	return ar;
}

// Whether v turns less far counterclockwise from r than u does, in
// [0, 2 pi).
static int half(struct pg_pt r, struct pg_pt v)
{
	int64_t c = cross(r, v);

	return !(c > 0 || (c == 0 && (r.x * v.x) + (r.y * v.y) > 0));
}

static int ccw_less(struct pg_pt r, struct pg_pt u, struct pg_pt v)
{
	int hu = half(r, u);
	int hv = half(r, v);

	return hu != hv ? hu < hv : cross(u, v) > 0;
}

// The first edge from p in ar (sorted by from), or n.
static size_t first_from(const struct arrow *ar, size_t n, struct pg_pt p)
{
	size_t lo = 0;
	size_t hi = n;

	while (lo < hi) {
		size_t mid = lo + ((hi - lo) / 2);

		if (pt_less(ar[mid].from, p)) {
			lo = mid + 1;
		} else {
			hi = mid;
		}
	}
	return lo;
}

// Drops the corners of the n points p where the ring runs straight on.
static size_t straighten(struct pg_pt *p, size_t n)
{
	int again = 1;

	while (again && n >= 3) {
		size_t m = 0;

		again = 0;
		for (size_t i = 0; i < n; i++) {
			struct pg_pt a = m ? p[m - 1] : p[n - 1];
			struct pg_pt c = p[(i + 1) % n];

			if (orient(a, p[i], c) == 0) {
				again = 1;
			} else {
				p[m++] = p[i];
			}
		}
		n = m;
	}
	return n;
}

// Takes ring p of n points (room for them) into s as rings that pass no
// point twice, each loop between two passes its own ring.
static void add_loops(struct pg_set *s, struct pg_pt *p, size_t n)
{
	for (size_t i = 1; i < n; i++) {
		for (size_t j = 0; j < i; j++) {
			if (pt_eq(p[i], p[j])) {
				struct pg_pt *loop =
					xmalloc((i - j + 1) * sizeof *loop);

				memcpy(loop, &p[j], (i - j) * sizeof *loop);
				add_loops(s, loop, i - j);
				memmove(&p[j], &p[i], (n - i) * sizeof *p);
				add_loops(s, p, n - (i - j));
				return;
			}
		}
	}
	add_ring(s, p, straighten(p, n));
}

static int by_point(const void *p, const void *q)
{
	return pt_cmp(*(const struct pg_pt *)p, *(const struct pg_pt *)q);
}

// Whether the n points p pass a point twice.
static int repeats(const struct pg_pt *p, size_t n)
{
	struct pg_pt *q = xmalloc((n + 1) * sizeof *q);
	int twice = 0;

	memcpy(q, p, n * sizeof *q);
	qsort(q, n, sizeof *q, by_point);
	for (size_t i = 1; !twice && i < n; i++) {
		twice = pt_eq(q[i], q[i - 1]);
	}
	free(q);
	return twice;
}

// The rings the edges ar make, each turning at a corner onto the next
// edge round the inside.
static void link(struct pg_set *s, const struct arrow *ar, size_t n)
{
	char *used = xcalloc(n + 1, 1);
	struct pg_pt *p = xmalloc((n + 1) * sizeof *p);

	for (size_t i0 = 0; i0 < n; i0++) {
		size_t cur = i0;
		size_t m = 0;

		if (used[i0]) {
			continue;
		}
		used[i0] = 1;
		for (;;) {
			struct pg_pt back = sub(ar[cur].from, ar[cur].to);
			size_t best = n;

			p[m++] = ar[cur].from;
			for (size_t j = first_from(ar, n, ar[cur].to);
			     j < n && pt_eq(ar[j].from, ar[cur].to); j++) {
				if ((!used[j] || j == i0) &&
				    (best == n ||
				     ccw_less(back,
					      sub(ar[best].to, ar[best].from),
					      sub(ar[j].to, ar[j].from)))) {
					best = j;
				}
			}
			if (best == n || best == i0) {
				break;
			}
			used[best] = 1;
			cur = best;
		}
		m = straighten(p, m);
		if (m >= 3) {
			struct pg_pt *q = xmalloc((m + 1) * sizeof *q);

			memcpy(q, p, m * sizeof *q);
			if (repeats(q, m)) {
				add_loops(s, q, m);
			} else {
				add_ring(s, q, m);
			}
		}
	}
	free(used);
	free(p);
}

// Whether the point m, in units doubled, is inside ring r (the even-odd
// rule), of a point on none of its edges.
static int ring_holds(const struct pg_ring *r, struct pg_pt m)
{
	int in = 0;

	if (m.x < 2 * r->box[0] || m.x > 2 * r->box[2] || m.y < 2 * r->box[1] ||
	    m.y > 2 * r->box[3]) {
		return 0;
	}
	for (size_t i = 0; i < r->n; i++) {
		struct pg_pt a = { 2 * r->p[i].x, 2 * r->p[i].y };
		struct pg_pt b = { 2 * r->p[(i + 1) % r->n].x,
				   2 * r->p[(i + 1) % r->n].y };

		if ((a.y > m.y) != (b.y > m.y)) {
			int o = orient(a, b, m);

			if (b.y > a.y ? o > 0 : o < 0) {
				in = !in;
			}
		}
	}
	return in;
}

static const struct pg_set *sort_set;

static int by_place(const void *p, const void *q)
{
	const struct pg_ring *a = &sort_set->r[*(const size_t *)p];
	const struct pg_ring *b = &sort_set->r[*(const size_t *)q];

	if (a->box[1] != b->box[1]) {
		return (a->box[1] > b->box[1]) - (a->box[1] < b->box[1]);
	}
	return (a->box[0] > b->box[0]) - (a->box[0] < b->box[0]);
}

// Orders the rings of s as pieces: each outline, from the lowest, and
// after it the holes it holds, each in the least outline round it.
static void pieces(struct pg_set *s)
{
	size_t n = s->n;
	size_t *order = xmalloc((n + 1) * sizeof *order);
	size_t *owner = xmalloc((n + 1) * sizeof *owner);
	long double *area = xmalloc((n + 1) * sizeof *area);
	struct pg_ring *r = xmalloc((n + 1) * sizeof *r);
	size_t m = 0;

	for (size_t i = 0; i < n; i++) {
		order[i] = i;
		area[i] = ring_area(s->r[i].p, s->r[i].n);
		s->r[i].hole = area[i] < 0;
		owner[i] = n;
	}
	sort_set = s;
	qsort(order, n, sizeof *order, by_place);
	for (size_t i = 0; i < n; i++) {
		const struct pg_ring *h = &s->r[i];
		struct pg_pt mid = { h->p[0].x + h->p[1].x,
				     h->p[0].y + h->p[1].y };

		for (size_t j = 0; h->hole && j < n; j++) {
			if (!s->r[j].hole && ring_holds(&s->r[j], mid) &&
			    (owner[i] == n || area[j] < area[owner[i]])) {
				owner[i] = j;
			}
		}
	}
	s->npiece = 0;
	for (size_t k = 0; k < n; k++) {
		size_t o = order[k];

		if (s->r[o].hole) {
			continue;
		}
		r[m] = s->r[o];
		r[m++].piece = s->npiece;
		for (size_t l = 0; l < n; l++) {
			size_t h = order[l];

			if (s->r[h].hole && owner[h] == o) {
				r[m] = s->r[h];
				r[m++].piece = s->npiece;
			}
		}
		s->npiece++;
	}
	for (size_t i = 0; i < n; i++) {
		if (s->r[i].hole && owner[i] == n) {
			free(s->r[i].p);
		}
	}
	free(s->r);
	s->r = r;
	s->n = m;
	free(order);
	free(owner);
	free(area);
}

struct pg_set pg_op(const struct pg_set *a, const struct pg_set *b, int op)
{
	struct edges es = { NULL, 0, 0 };
	struct pg_set s = { NULL, 0, 0 };
	struct arrow *ar = NULL;
	size_t n = 0;

	take(&es, a, 0);
	take(&es, b, 1);
	(void)cut_all(&es);
	join_same(&es);
	ar = bounds(&es, op, &n);
	link(&s, ar, n);
	free(ar);
	free(es.e);
	pieces(&s);
	return s;
}

static struct pg_pt doubled(double x, double y)
{
	struct pg_pt m = { (int64_t)llround(2 * x / PG_UNIT),
			   (int64_t)llround(2 * y / PG_UNIT) };

	return m;
}

long pg_piece_at(const struct pg_set *s, double x, double y)
{
	struct pg_pt m = doubled(x, y);
	size_t i = 0;

	while (i < s->n) {
		size_t j = i + 1;
		int in = ring_holds(&s->r[i], m);

		for (; j < s->n && s->r[j].hole; j++) {
			in = in && !ring_holds(&s->r[j], m);
		}
		if (in) {
			return (long)s->r[i].piece;
		}
		i = j;
	}
	return -1;
}

// How far (x, y) is from the segment of ring r from its point j, in mm.
static double seg_dist(const struct pg_ring *r, size_t j, double x, double y)
{
	double ax = (double)r->p[j].x * PG_UNIT;
	double ay = (double)r->p[j].y * PG_UNIT;
	double dx = ((double)r->p[(j + 1) % r->n].x * PG_UNIT) - ax;
	double dy = ((double)r->p[(j + 1) % r->n].y * PG_UNIT) - ay;
	double l = (dx * dx) + (dy * dy);
	double t = l > 0 ? (((x - ax) * dx) + ((y - ay) * dy)) / l : 0;

	t = t < 0 ? 0 : t > 1 ? 1 : t;
	return hypot(x - ax - (t * dx), y - ay - (t * dy));
}

int pg_holds(const struct pg_set *s, double x, double y, double r)
{
	long p = pg_piece_at(s, x, y);

	for (size_t i = 0; p >= 0 && i < s->n; i++) {
		const struct pg_ring *g = &s->r[i];
		int apart = x + r < (double)g->box[0] * PG_UNIT ||
			    x - r > (double)g->box[2] * PG_UNIT ||
			    y + r < (double)g->box[1] * PG_UNIT ||
			    y - r > (double)g->box[3] * PG_UNIT;

		if (g->piece != (size_t)p || (g->hole && apart)) {
			continue;
		}
		for (size_t j = 0; j < g->n; j++) {
			if (seg_dist(g, j, x, y) < r) {
				return 0;
			}
		}
	}
	return p >= 0;
}

int pg_in_ring(const struct pg_ring *r, double x, double y)
{
	return ring_holds(r, doubled(x, y));
}

double *pg_ring_xy(const struct pg_ring *r)
{
	double *xy = xmalloc((2 * (r->n + 1)) * sizeof *xy);

	for (size_t i = 0; i <= r->n; i++) {
		xy[2 * i] = (double)r->p[i % r->n].x * PG_UNIT;
		xy[(2 * i) + 1] = (double)r->p[i % r->n].y * PG_UNIT;
	}
	return xy;
}
