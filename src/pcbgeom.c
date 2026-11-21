// SPDX-License-Identifier: GPL-3.0-only
// pcbgeom.c -- The shapes of copper and the rules between them
// Copyright (c) 2026 Jakob Kastelic

#include "pcbgeom.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { BOX = 4, BOX_XY = 2 * BOX };
// Beyond what any rule reaches past the copper, in mm: a mask opening
// past its pad, a drill's wall inside its ring.
#define REACH 1.0
#define ZONE_STEP 0.05 // The least step along a track that tests it in a zone.

// The piece of pad k of placed part q, but for its net (-1).
static struct pcb_piece pad_shape(const struct pcb *b, size_t q, size_t k)
{
	struct pcb_piece it;
	struct pcb_spot s;

	pcb_spot(b, &b->part[q], k, &s);
	memset(&it, 0, sizeof it);
	it.net = -1;
	it.layer = s.layer;
	it.part = (long)q;
	it.pad = (long)k;
	it.link = -1;
	it.what = b->part[q].name;
	if (s.shape == PAD_CIRCLE) {
		it.ax = it.bx = s.x;
		it.ay = it.by = s.y;
		it.r = s.w / 2;
	} else {
		it.rect = 1;
		it.ax = s.x - (s.w / 2);
		it.ay = s.y - (s.h / 2);
		it.bx = s.x + (s.w / 2);
		it.by = s.y + (s.h / 2);
	}
	return it;
}

struct pcb_piece pcb_pad_piece(const struct pcb *b, size_t q, size_t k)
{
	struct pcb_piece it = pad_shape(b, q, k);

	it.net = pcb_net_of(b, q, k);
	return it;
}

struct pcb_piece pcb_new_piece(int n, int l, struct pcb_seg s, double w)
{
	struct pcb_piece it;

	memset(&it, 0, sizeof it);
	it.net = n;
	it.layer = l;
	it.via = l < 0;
	it.ax = s.a.x;
	it.ay = s.a.y;
	it.bx = s.b.x;
	it.by = s.b.y;
	it.r = w / 2;
	it.part = it.pad = it.link = -1;
	return it;
}

struct pcb_piece pcb_seg_piece(const struct pcb *b, const struct pcb_track *t,
			       size_t j)
{
	struct pcb_seg s = { { t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
			     { t->xy[2 * j], t->xy[(2 * j) + 1] } };
	struct pcb_piece it = pcb_new_piece(t->net, t->layer, s, t->w);

	it.what = t->net >= 0 ? b->net[t->net].name : "a track";
	it.link = t->link;
	return it;
}

struct pcb_piece pcb_via_piece(const struct pcb *b, const struct pcb_via *v)
{
	struct pcb_seg s = { { v->x, v->y }, { v->x, v->y } };
	struct pcb_piece it = pcb_new_piece(v->net, -1, s, v->dia);

	(void)b;
	it.what = "a via";
	it.link = v->link;
	return it;
}

double pcb_seg_seg(const struct pcb_seg st[2])
{
	double ax = st[0].a.x;
	double ay = st[0].a.y;
	double bx = st[0].b.x;
	double by = st[0].b.y;
	double cx = st[1].a.x;
	double cy = st[1].a.y;
	double dx = st[1].b.x;
	double dy = st[1].b.y;
	double d = fmin(fmin(pcb_seg_dist(st[0].a, st[1]),
			     pcb_seg_dist(st[0].b, st[1])),
			fmin(pcb_seg_dist(st[1].a, st[0]),
			     pcb_seg_dist(st[1].b, st[0])));
	double d1 = ((bx - ax) * (cy - ay)) - ((by - ay) * (cx - ax));
	double d2 = ((bx - ax) * (dy - ay)) - ((by - ay) * (dx - ax));
	double d3 = ((dx - cx) * (ay - cy)) - ((dy - cy) * (ax - cx));
	double d4 = ((dx - cx) * (by - cy)) - ((dy - cy) * (bx - cx));

	return d1 * d2 < 0 && d3 * d4 < 0 ? 0 : d;
}

double pcb_box_gap(const double *a, const double *c)
{
	return hypot(fmax(0, fmax(c[0] - a[2], a[0] - c[2])),
		     fmax(0, fmax(c[1] - a[3], a[1] - c[3])));
}

// The gap from the segment s, grown by its radius, to the box r.
static double seg_box(const struct pcb_piece *r, const struct pcb_piece *s)
{
	const double c[BOX_XY] = { r->ax, r->ay, r->bx, r->ay,
				   r->bx, r->by, r->ax, r->by };
	double d = INFINITY;

	if ((s->ax >= r->ax && s->ax <= r->bx && s->ay >= r->ay &&
	     s->ay <= r->by) ||
	    (s->bx >= r->ax && s->bx <= r->bx && s->by >= r->ay &&
	     s->by <= r->by)) {
		return 0;
	}
	for (size_t i = 0; i < BOX; i++) {
		struct pcb_seg st[2] = { { { s->ax, s->ay }, { s->bx, s->by } },
					 { { c[2 * i], c[(2 * i) + 1] },
					   { c[((2 * i) + 2) % BOX_XY],
					     c[((2 * i) + 3) % BOX_XY] } } };

		d = fmin(d, pcb_seg_seg(st));
	}
	return fmax(d - s->r, 0);
}

double pcb_gap(const struct pcb_piece *a, const struct pcb_piece *b)
{
	if (a->rect && b->rect) {
		const double p[4] = { a->ax, a->ay, a->bx, a->by };
		const double q[4] = { b->ax, b->ay, b->bx, b->by };

		return pcb_box_gap(p, q);
	}
	if (a->rect || b->rect) {
		return a->rect ? seg_box(a, b) : seg_box(b, a);
	}
	{
		const struct pcb_seg st[2] = {
			{ { a->ax, a->ay }, { a->bx, a->by } },
			{ { b->ax, b->ay }, { b->bx, b->by } }
		};

		return fmax(pcb_seg_seg(st) - a->r - b->r, 0);
	}
}

int pcb_same_layer(const struct pcb_piece *a, const struct pcb_piece *b)
{
	return a->layer < 0 || b->layer < 0 || a->layer == b->layer;
}

// The box of piece p, grown by d.
static void piece_box(const struct pcb_piece *p, double d, double c[4])
{
	double g = (p->rect ? 0 : p->r) + d;

	c[0] = fmin(p->ax, p->bx) - g;
	c[1] = fmin(p->ay, p->by) - g;
	c[2] = fmax(p->ax, p->bx) + g;
	c[3] = fmax(p->ay, p->by) + g;
}

// How far past a piece of copper a rule reaches, the farthest, in mm.
static double reach(const struct pcb *b)
{
	return fmax(fmax(b->clearance, b->viagap),
		    fmax(b->maskweb, b->drillgap)) +
	       REACH;
}

// The gap between the boxes of pieces p and o.
// The gap between the boxes of pieces p and o along x or y, the
// larger: no more than the gap between the pieces.
static double box_gap(const struct pcb_piece *p, const struct pcb_piece *o)
{
	double c[4];
	double e[4];
	double g = 0;

	piece_box(p, 0, c);
	piece_box(o, 0, e);
	for (int i = 0; i < 2; i++) {
		double d = e[i] - c[i + 2] > c[i] - e[i + 2] ? e[i] - c[i + 2] :
							       c[i] - e[i + 2];

		g = d > g ? d : g;
	}
	return g;
}

static double rule_reach(const struct pcb *b);

// Whether piece o is farther from p than any rule reaches.
static int out_of_reach(const struct pcb *b, const struct pcb_piece *p,
			const struct pcb_piece *o)
{
	double d = rule_reach(b);
	double c[4];
	double e[4];

	piece_box(p, d, c);
	piece_box(o, 0, e);
	return e[0] > c[2] || c[0] > e[2] || e[1] > c[3] || c[1] > e[3];
}

// The index of the copper (pcbgeom.h): a grid of cells, IX_SIDE a side
// at most, each at least IX_CELL mm wide, and in each the pads, the
// segments of tracks and the vias whose boxes reach into it; an item
// whose box is no box (not finite) is in every look.
#define IX_CELL 1.0
// How far a look gathers past the reach of its piece, in mm, so the
// looks of the next pieces near it (the steps of a search along a way)
// find their items among those gathered already.
#define IX_GROW 1.0
enum { IX_PAD, IX_SEG, IX_VIA, IX_KINDS, IX_SIDE = 512, IX_MARGIN = 5 };

struct ix_list {
	size_t *id;
	size_t n, cap;
};

// A pad: its part and pad, its net and its shape.
struct ix_pad {
	size_t q, k;
	int net;
	struct pcb_piece shape;
	double box[4];
};

// A track as it was indexed, to tell that it changed.
struct ix_track {
	int net, layer;
	double w;
	size_t n;
	const double *xy;
	double *copy;
};

struct pcb_index {
	double x0, y0, cell;
	double reach; // Of the rules (reach).
	size_t nx, ny;
	struct ix_list *cells[IX_KINDS];
	struct ix_list always[IX_KINDS];
	struct ix_pad *pad;
	size_t npad;
	// The parts with keep-outs (pcb_keepout), in order.
	size_t *keep;
	size_t nkeep;
	// Of each segment its track and its point (from point j - 1 to j),
	// and its box.
	size_t (*seg)[2];
	double (*segbox)[4];
	size_t nseg, capseg;
	struct ix_track *track;
	size_t ntrack, captrack;
	struct pcb_via *via;
	double (*viabox)[4];
	size_t nvia, capvia;
	int stale;
	// The look an item was last found in, of each kind.
	unsigned *stamp[IX_KINDS];
	size_t nstamp[IX_KINDS];
	unsigned now;
	// The items of the last look, of each kind, in order, gathered from
	// the cells of box, while have.
	struct ix_list hit[IX_KINDS];
	double box[4];
	int have;
	// The box of the last look's piece, grown by the reach.
	double q[4];
};

// reach, of the index if b has one.
static double rule_reach(const struct pcb *b)
{
	return b->index ? b->index->reach : reach(b);
}

// Room in p (of *cap items of size) for item n.
static void *ix_room(void *p, size_t n, size_t *cap, size_t size)
{
	if (n < *cap) {
		return p;
	}
	*cap = *cap ? 2 * *cap : (size_t)16;
	p = realloc(p, *cap * size);
	if (!p) {
		pcb_die("out of memory");
	}
	return p;
}

static void ix_push(struct ix_list *l, size_t id)
{
	l->id = ix_room(l->id, l->n, &l->cap, sizeof *l->id);
	l->id[l->n++] = id;
}

static int ix_finite(const double c[4])
{
	return isfinite(c[0]) && isfinite(c[1]) && isfinite(c[2]) &&
	       isfinite(c[3]);
}

// The cells of box c, i0 j0 i1 j1, into r: the grid's nearest for a box
// off it, so two boxes that overlap share a cell.
static void ix_span(const struct pcb_index *ix, const double c[4], size_t r[4])
{
	for (int i = 0; i < BOX; i++) {
		double o = i % 2 ? ix->y0 : ix->x0;
		double last = (double)((i % 2 ? ix->ny : ix->nx) - 1);
		double v = floor((c[i] - o) / ix->cell);

		r[i] = (size_t)fmax(0, fmin(v, last));
	}
}

// Lists item id of kind in the cells of box c.
static void ix_put(struct pcb_index *ix, int kind, size_t id, const double c[4])
{
	size_t r[4];

	if (!ix_finite(c)) {
		ix_push(&ix->always[kind], id);
		return;
	}
	ix_span(ix, c, r);
	for (size_t j = r[1]; j <= r[3]; j++) {
		for (size_t i = r[0]; i <= r[2]; i++) {
			ix_push(&ix->cells[kind][(j * ix->nx) + i], id);
		}
	}
}

static void ix_add_track(struct pcb_index *ix, const struct pcb *b)
{
	size_t i = ix->ntrack;
	const struct pcb_track *t = &b->track_[i];
	struct ix_track *s = NULL;

	ix->track = ix_room(ix->track, ix->ntrack, &ix->captrack,
			    sizeof *ix->track);
	s = &ix->track[ix->ntrack++];
	s->net = t->net;
	s->layer = t->layer;
	s->w = t->w;
	s->n = t->n;
	s->xy = t->xy;
	s->copy = pcb_alloc(((2 * t->n) + 1) * sizeof *s->copy);
	if (t->n) {
		memcpy(s->copy, t->xy, 2 * t->n * sizeof *s->copy);
	}
	for (size_t j = 1; j < t->n; j++) {
		struct pcb_piece o = pcb_seg_piece(b, t, j);
		double c[4];

		piece_box(&o, 0, c);
		if (ix->nseg == ix->capseg) {
			size_t cap = ix->capseg;

			ix->segbox = ix_room(ix->segbox, ix->nseg, &cap,
					     sizeof *ix->segbox);
		}
		ix->seg = ix_room(ix->seg, ix->nseg, &ix->capseg,
				  sizeof *ix->seg);
		memcpy(ix->segbox[ix->nseg], c, sizeof c);
		ix->seg[ix->nseg][0] = i;
		ix->seg[ix->nseg][1] = j;
		ix_put(ix, IX_SEG, ix->nseg++, c);
	}
}

static void ix_add_via(struct pcb_index *ix, const struct pcb *b)
{
	struct pcb_piece o = pcb_via_piece(b, &b->via[ix->nvia]);
	double c[4];

	if (ix->nvia == ix->capvia) {
		size_t cap = ix->capvia;

		ix->viabox =
			ix_room(ix->viabox, ix->nvia, &cap, sizeof *ix->viabox);
	}
	ix->via = ix_room(ix->via, ix->nvia, &ix->capvia, sizeof *ix->via);
	ix->via[ix->nvia] = b->via[ix->nvia];
	piece_box(&o, 0, c);
	memcpy(ix->viabox[ix->nvia], c, sizeof c);
	ix_put(ix, IX_VIA, ix->nvia++, c);
}

static int ix_same_track(const struct pcb_index *ix, const struct pcb *b,
			 size_t i)
{
	const struct ix_track *s = &ix->track[i];
	const struct pcb_track *t = &b->track_[i];

	return i < b->ntrack && s->net == t->net && s->layer == t->layer &&
	       !memcmp(&s->w, &t->w, sizeof s->w) && s->n == t->n &&
	       s->xy == t->xy &&
	       (!t->n || !memcmp(s->copy, t->xy, 2 * t->n * sizeof *t->xy));
}

static int ix_same_via(const struct pcb_index *ix, const struct pcb *b,
		       size_t i)
{
	const struct pcb_via *u = &ix->via[i];
	const struct pcb_via *v = &b->via[i];

	return i < b->nvia && u->net == v->net &&
	       !memcmp(&u->x, &v->x, sizeof u->x) &&
	       !memcmp(&u->y, &v->y, sizeof u->y) &&
	       !memcmp(&u->dia, &v->dia, sizeof u->dia) &&
	       !memcmp(&u->drill, &v->drill, sizeof u->drill);
}

// Indexes the tracks and vias of b anew.
static void ix_anew(struct pcb_index *ix, const struct pcb *b)
{
	for (size_t c = 0; c < ix->nx * ix->ny; c++) {
		ix->cells[IX_SEG][c].n = 0;
		ix->cells[IX_VIA][c].n = 0;
	}
	ix->always[IX_SEG].n = ix->always[IX_VIA].n = 0;
	for (size_t i = 0; i < ix->ntrack; i++) {
		free(ix->track[i].copy);
	}
	ix->ntrack = ix->nseg = ix->nvia = 0;
	ix->have = 0;
	while (ix->ntrack < b->ntrack) {
		ix_add_track(ix, b);
	}
	while (ix->nvia < b->nvia) {
		ix_add_via(ix, b);
	}
	ix->stale = 0;
}

// Brings the index to the copper of b: the copper added since indexed,
// or, with copper taken off or changed, all of it anew; then the items
// gathered are no more.
static void ix_sync(struct pcb_index *ix, const struct pcb *b)
{
	if (ix->stale || b->ntrack < ix->ntrack || b->nvia < ix->nvia ||
	    (ix->ntrack && !ix_same_track(ix, b, ix->ntrack - 1)) ||
	    (ix->nvia && !ix_same_via(ix, b, ix->nvia - 1))) {
		ix_anew(ix, b);
		return;
	}
	ix->have = ix->have && ix->ntrack == b->ntrack && ix->nvia == b->nvia;
	while (ix->ntrack < b->ntrack) {
		ix_add_track(ix, b);
	}
	while (ix->nvia < b->nvia) {
		ix_add_via(ix, b);
	}
}

static int ix_order(const void *a, const void *c)
{
	size_t x = *(const size_t *)a;
	size_t y = *(const size_t *)c;

	return (x > y) - (x < y);
}

// The items of kind (n of them) whose boxes reach into the cells of box
// c, into ix->hit[kind], in order, each once.
static void ix_gather(struct pcb_index *ix, int kind, size_t n,
		      const double c[4])
{
	struct ix_list *h = &ix->hit[kind];
	unsigned *st = NULL;
	size_t r[4];

	if (ix->nstamp[kind] < n) {
		ix->stamp[kind] =
			realloc(ix->stamp[kind], n * sizeof *ix->stamp[kind]);
		if (!ix->stamp[kind]) {
			pcb_die("out of memory");
		}
		memset(ix->stamp[kind] + ix->nstamp[kind], 0,
		       (n - ix->nstamp[kind]) * sizeof *ix->stamp[kind]);
		ix->nstamp[kind] = n;
	}
	st = ix->stamp[kind];
	h->n = 0;
	if (!ix_finite(c)) {
		for (size_t i = 0; i < n; i++) {
			ix_push(h, i);
		}
		return;
	}
	ix_span(ix, c, r);
	for (size_t j = r[1]; j <= r[3]; j++) {
		for (size_t i = r[0]; i <= r[2]; i++) {
			const struct ix_list *l =
				&ix->cells[kind][(j * ix->nx) + i];

			for (size_t k = 0; k < l->n; k++) {
				if (st[l->id[k]] != ix->now) {
					st[l->id[k]] = ix->now;
					ix_push(h, l->id[k]);
				}
			}
		}
	}
	for (size_t k = 0; k < ix->always[kind].n; k++) {
		if (st[ix->always[kind].id[k]] != ix->now) {
			st[ix->always[kind].id[k]] = ix->now;
			ix_push(h, ix->always[kind].id[k]);
		}
	}
	if (h->n > 1) {
		qsort(h->id, h->n, sizeof *h->id, ix_order);
	}
}

// Whether the tracks and vias of the last look are as indexed.
static int ix_valid(const struct pcb_index *ix, const struct pcb *b)
{
	for (size_t i = 0; i < ix->hit[IX_SEG].n; i++) {
		if (!ix_same_track(ix, b, ix->seg[ix->hit[IX_SEG].id[i]][0])) {
			return 0;
		}
	}
	for (size_t i = 0; i < ix->hit[IX_VIA].n; i++) {
		if (!ix_same_via(ix, b, ix->hit[IX_VIA].id[i])) {
			return 0;
		}
	}
	return 1;
}

// Finds the pads, segments and vias of b whose boxes may come within
// reach of piece p (out_of_reach), into ix->hit: those gathered for an
// earlier look if its box holds p's reach, else those of the cells of
// that reach grown by IX_GROW.
static void ix_look(struct pcb_index *ix, const struct pcb *b,
		    const struct pcb_piece *p)
{
	double c[4];

	piece_box(p, ix->reach, c);
	memcpy(ix->q, c, sizeof c);
	ix_sync(ix, b);
	if (ix->have && c[0] >= ix->box[0] && c[1] >= ix->box[1] &&
	    c[2] <= ix->box[2] && c[3] <= ix->box[3]) {
		return;
	}
	piece_box(p, ix->reach + IX_GROW, ix->box);
	memcpy(c, ix->box, sizeof c);
	ix->have = 1;
	for (int again = 0; again < 2; again++) {
		if (!++ix->now) {
			for (int k = 0; k < IX_KINDS; k++) {
				if (ix->nstamp[k]) {
					memset(ix->stamp[k], 0,
					       ix->nstamp[k] *
						       sizeof *ix->stamp[k]);
				}
			}
			ix->now = 1;
		}
		ix_gather(ix, IX_PAD, ix->npad, c);
		ix_gather(ix, IX_SEG, ix->nseg, c);
		ix_gather(ix, IX_VIA, ix->nvia, c);
		if (again || ix_valid(ix, b)) {
			return;
		}
		ix_anew(ix, b);
		ix->have = 1;
	}
}

// Whether box e, an item's, may come within reach of the piece of the
// last look (out_of_reach).
static int ix_near(const struct pcb_index *ix, const double e[4])
{
	const double *c = ix->q;

	return !(e[0] > c[2] || c[0] > e[2] || e[1] > c[3] || c[1] > e[3]);
}

// Tells br the rule broken at the point of p nearest the piece o (NULL:
// p's first end); returns 0.
static int breach(struct pcb_breach *br, const char *rule, double limit,
		  double d, const struct pcb_piece *p,
		  const struct pcb_piece *o)
{
	struct pcb_seg s = { { p->ax, p->ay }, { p->bx, p->by } };
	double dx = s.b.x - s.a.x;
	double dy = s.b.y - s.a.y;
	double len = (dx * dx) + (dy * dy);
	double t = 0;

	if (!br) {
		return 0;
	}
	if (o && len > 0) {
		t = ((((o->ax + o->bx) / 2) - s.a.x) * dx +
		     (((o->ay + o->by) / 2) - s.a.y) * dy) /
		    len;
		t = fmin(fmax(t, 0), 1);
	}
	br->rule = rule;
	br->limit = limit;
	br->d = fmax(d, 0);
	br->at[0] = s.a.x + (t * dx);
	br->at[1] = s.a.y + (t * dy);
	return 0;
}

// Names pad o in br: the part as the router names what is in the way,
// the pad as a fault does.
static void name_pad(const struct pcb *b, const struct pcb_piece *o,
		     struct pcb_breach *br)
{
	const struct pcb_part *q = &b->part[o->part];

	if (br) {
		(void)snprintf(br->who, sizeof br->who, "%s (%s)", q->name,
			       pcb_ref(q));
		(void)snprintf(br->what, sizeof br->what, "pad %s.%s (%s)",
			       q->name, q->fp->pad[o->pad].name, pcb_ref(q));
	}
}

// Piece p, a via, against pad o: the via gap from the pads of its net
// soldered, the mask web from every opening soldered, the web of board
// from a hole.
static int via_by_pad(const struct pcb *b, const struct pcb_piece *p,
		      const struct pcb_piece *o, double g,
		      struct pcb_breach *br)
{
	const struct pcb_part *q = &b->part[o->part];
	struct pcb_end at = { (size_t)o->part, (size_t)o->pad };
	int sold = pcb_soldered(q, at.pad);
	struct pcb_spot s;
	double c[4];

	if (o->net == p->net && sold && g < b->viagap - PCB_SLACK) {
		name_pad(b, o, br);
		return breach(br, "viagap", b->viagap, g, p, o);
	}
	for (int side = 0; sold && side < 2; side++) {
		double web = NAN;

		if (!pcb_opening(b, at, side, c)) {
			continue;
		}
		web = pcb_box_disk_gap(c, p->ax, p->ay, p->r);
		if (web < b->maskweb - PCB_SLACK) {
			name_pad(b, o, br);
			return breach(br, "maskweb", b->maskweb, web, p, o);
		}
	}
	pcb_spot(b, q, at.pad, &s);
	if (s.drill > 0 &&
	    hypot(s.x - p->ax, s.y - p->ay) - (s.drill / 2) - (b->via_drill / 2) <
		    b->drillgap - PCB_SLACK) {
		name_pad(b, o, br);
		return breach(br, "drillgap", b->drillgap,
			      hypot(s.x - p->ax, s.y - p->ay) - (s.drill / 2) -
				      (b->via_drill / 2),
			      p, o);
	}
	return 1;
}

// Piece p against pad k of part q, of net n: the clearance from a pad
// of another net on its layer; of a via, via_by_pad.
static int pad_legal(const struct pcb *b, const struct pcb_piece *p,
		     const struct pcb_piece *pad, int n, struct pcb_breach *br)
{
	struct pcb_piece o = *pad;
	double g = NAN;

	if (out_of_reach(b, p, &o)) {
		return 1;
	}
	o.net = n;
	// The gap of the boxes is no more than the gap, and past both rules
	// that measure it stands for it.
	g = box_gap(p, &o);
	if (!(g > fmax(b->clearance, b->viagap))) {
		g = pcb_gap(p, &o);
	}
	if (o.net != p->net && pcb_same_layer(p, &o) &&
	    g < b->clearance - PCB_SLACK) {
		name_pad(b, &o, br);
		return breach(br, "clearance", b->clearance, g, p, &o);
	}
	return !p->via || via_by_pad(b, p, &o, g, br);
}

// Piece p against the pads of the board (pad_legal): those the index
// finds about it, or every pad.
static int pads_legal(const struct pcb *b, const struct pcb_piece *p,
		      struct pcb_breach *br)
{
	const struct pcb_index *ix = b->index;

	for (size_t i = 0; ix && i < ix->hit[IX_PAD].n; i++) {
		const struct ix_pad *d = &ix->pad[ix->hit[IX_PAD].id[i]];

		if (ix_near(ix, d->box) &&
		    !pad_legal(b, p, &d->shape, d->net, br)) {
			return 0;
		}
	}
	for (size_t q = 0; !ix && q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_piece o = pad_shape(b, q, k);

			if (!out_of_reach(b, p, &o) &&
			    !pad_legal(b, p, &o, pcb_net_of(b, q, k), br)) {
				return 0;
			}
		}
	}
	return 1;
}

// Names the copper o of net in br, a track or a via.
static int name_copper(const struct pcb *b, const char *what,
		       const struct pcb_piece *o, struct pcb_breach *br)
{
	if (br) {
		(void)snprintf(br->who, sizeof br->who, "%s",
			       b->net[o->net].name);
		(void)snprintf(br->what, sizeof br->what, "%s of %s", what,
			       b->net[o->net].name);
	}
	return 0;
}

// Piece p against segment j of track t, of another net.
static int seg_legal(const struct pcb *b, const struct pcb_piece *p,
		     const struct pcb_track *t, size_t j, struct pcb_breach *br)
{
	struct pcb_piece o = pcb_seg_piece(b, t, j);
	double g = NAN;

	if (!pcb_same_layer(p, &o) || out_of_reach(b, p, &o) ||
	    box_gap(p, &o) > b->clearance) {
		return 1;
	}
	g = pcb_gap(p, &o);
	if (g < b->clearance - PCB_SLACK) {
		breach(br, "clearance", b->clearance, g, p, &o);
		return name_copper(b, "a track", &o, br);
	}
	return 1;
}

// Piece p against via v: the clearance from it, of another net; of a
// via, the web of board from its drill.
static int via_legal(const struct pcb *b, const struct pcb_piece *p,
		     const struct pcb_via *v, struct pcb_breach *br)
{
	struct pcb_piece o = pcb_via_piece(b, v);
	double g = NAN;
	double far = hypot(v->x - p->ax, v->y - p->ay);

	if (out_of_reach(b, p, &o)) {
		return 1;
	}
	g = pcb_gap(p, &o);
	if (o.net != p->net && g < b->clearance - PCB_SLACK) {
		breach(br, "clearance", b->clearance, g, p, &o);
		return name_copper(b, "a via", &o, br);
	}
	// Not itself: a via kept that stands there.
	if (p->via && far > PCB_TOUCH &&
	    far - (v->drill / 2) - (b->via_drill / 2) <
		    b->drillgap - PCB_SLACK) {
		breach(br, "drillgap", b->drillgap,
		       far - (v->drill / 2) - (b->via_drill / 2), p, &o);
		return name_copper(b, "a via", &o, br);
	}
	return 1;
}

// Piece p against the tracks and vias of other nets (seg_legal,
// via_legal): those the index finds about it, or all.
static int copper_legal(const struct pcb *b, const struct pcb_piece *p,
			struct pcb_breach *br)
{
	const struct pcb_index *ix = b->index;

	for (size_t i = 0; ix && i < ix->hit[IX_SEG].n; i++) {
		const size_t *sg = ix->seg[ix->hit[IX_SEG].id[i]];
		const struct pcb_track *t = &b->track_[sg[0]];

		if (t->net != p->net &&
		    ix_near(ix, ix->segbox[ix->hit[IX_SEG].id[i]]) &&
		    !seg_legal(b, p, t, sg[1], br)) {
			return 0;
		}
	}
	for (size_t i = 0; !ix && i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = 1; t->net != p->net && j < t->n; j++) {
			if (!seg_legal(b, p, t, j, br)) {
				return 0;
			}
		}
	}
	for (size_t i = 0; ix && i < ix->hit[IX_VIA].n; i++) {
		size_t v = ix->hit[IX_VIA].id[i];

		if (ix_near(ix, ix->viabox[v]) &&
		    !via_legal(b, p, &b->via[v], br)) {
			return 0;
		}
	}
	for (size_t i = 0; !ix && i < b->nvia; i++) {
		if (!via_legal(b, p, &b->via[i], br)) {
			return 0;
		}
	}
	return 1;
}

int pcb_track_keepout(const struct pcb *b, const struct pcb_piece *p,
		      char *why, size_t n, double at[2])
{
	struct pcb_seg s = { { p->ax, p->ay }, { p->bx, p->by } };
	const struct pcb_index *ix = b->index;
	size_t m = ix ? ix->nkeep : b->npart;

	if (p->via || p->rect || (p->layer != 0 && p->layer + 1 != (int)b->nlayer)) {
		return 0;
	}
	for (size_t i = 0; i < m; i++) {
		size_t q = ix ? ix->keep[i] : i;
		const struct pcb_part *o = &b->part[q];

		for (size_t k = 0; o->placed && o->fp && k < o->fp->npad; k++) {
			struct pcb_disk d;
			struct pcb_pt c;

			if (!pcb_keepout(b, o, k, &d) ||
			    pcb_net_of(b, q, k) == p->net) {
				continue;
			}
			c.x = d.x;
			c.y = d.y;
			if (pcb_seg_dist(c, s) < d.r + p->r - PCB_SLACK) {
				struct pcb_piece h = pad_shape(b, q, k);
				struct pcb_breach br;

				breach(&br, "keepout", 0, 0, p, &h);
				memcpy(at, br.at, sizeof br.at);
				(void)snprintf(why, n, "%s.%s (%s)", o->name,
					       o->fp->pad[k].name, pcb_ref(o));
				return (int)q + 1;
			}
		}
	}
	return 0;
}

// Piece p, a via, against the keep-outs of the holes, whatever its net;
// a track on an outer layer, against those of the holes of other nets.
static int keepouts_legal(const struct pcb *b, const struct pcb_piece *p,
			  struct pcb_breach *br)
{
	const struct pcb_index *ix = b->index;
	size_t m = ix ? ix->nkeep : b->npart;
	char hole[sizeof br->what];
	double at[2];
	int h = pcb_track_keepout(b, p, hole, sizeof hole, at);

	if (h) {
		if (br) {
			(void)snprintf(br->who, sizeof br->who, "%s (%s)",
				       b->part[h - 1].name,
				       pcb_ref(&b->part[h - 1]));
			(void)snprintf(br->what, sizeof br->what,
				       "the keep-out of hole %.1100s", hole);
		}
		breach(br, "keepout", 0, 0, p, NULL);
		if (br) {
			memcpy(br->at, at, sizeof br->at);
		}
		return 0;
	}
	for (size_t i = 0; p->via && i < m; i++) {
		const struct pcb_part *o = &b->part[ix ? ix->keep[i] : i];
		char why[sizeof br->what];

		if (pcb_keeps(b, o, p->ax, p->ay, p->r, why, sizeof why)) {
			if (br) {
				(void)snprintf(br->who, sizeof br->who,
					       "%s (%s)", o->name, pcb_ref(o));
				(void)snprintf(br->what, sizeof br->what, "%s",
					       why);
			}
			return breach(br, "keepout", 0, 0, p, NULL);
		}
	}
	return 1;
}

int pcb_piece_legal(const struct pcb *b, const struct pcb_piece *p, int edge,
		    struct pcb_breach *br)
{
	const double s[4] = { p->ax, p->ay, p->bx, p->by };
	const struct pcb_closed *c = NULL;
	double at[2] = { p->ax, p->ay };
	double d = NAN;

	if (b->index) {
		ix_look(b->index, b, p);
	}
	if (!pads_legal(b, p, br) || !copper_legal(b, p, br) ||
	    !keepouts_legal(b, p, br)) {
		return 0;
	}
	d = edge ? pcb_edge_dist(b, 0, s, p->r, at) : INFINITY;
	if (d < b->edge - PCB_SLACK) {
		breach(br, "edge", b->edge, d, p, NULL);
		if (br) {
			(void)snprintf(br->who, sizeof br->who, "the edge");
			(void)snprintf(br->what, sizeof br->what, "the edge");
			memcpy(br->at, at, sizeof br->at);
		}
		return 0;
	}
	c = p->via ? NULL : pcb_in_closed(b, p->net, p->layer, s, p->r, at);
	if (c) {
		breach(br, "strip", 0, 0, p, NULL);
		if (br) {
			(void)snprintf(br->who, sizeof br->who, "%s", c->by);
			(void)snprintf(br->what, sizeof br->what,
				       "line %d (%s)", c->line, c->by);
			memcpy(br->at, at, sizeof br->at);
		}
		return 0;
	}
	return 1;
}

// Whether the segment s, w wide, lies whole in piece p of the set c: a
// disk of its width at every step of half its width along it.
static int seg_in_piece(const struct pg_set *c, long p, const double *s,
			double w)
{
	double len = hypot(s[2] - s[0], s[3] - s[1]);
	int n = 1 + (int)(len / fmax(w / 2, ZONE_STEP));

	for (int k = 0; k <= n; k++) {
		double x = s[0] + ((s[2] - s[0]) * k / n);
		double y = s[1] + ((s[3] - s[1]) * k / n);

		if (pg_piece_at(c, x, y) != p || !pg_holds(c, x, y, w / 2)) {
			return 0;
		}
	}
	return 1;
}

int pcb_zone_here(const struct pcb *b, size_t l)
{
	const struct pcb_region *r = &b->region[l];
	size_t n = b->group ? strlen(b->group) : 0;

	for (size_t k = 0; b->group && k < r->nthing; k++) {
		if (strncmp(r->thing[k], b->group, n) != 0 ||
		    r->thing[k][n] != '.') {
			return 0;
		}
	}
	return 1;
}

const struct pcb_region *pcb_track_zoned(const struct pcb *b,
					 const struct pcb_area *a,
					 const struct pcb_track *t, size_t *j)
{
	for (*j = 1; !pcb_is_neck(b, t->link) && *j < t->n; (*j)++) {
		const double *s = t->xy + (2 * *j) - 2;

		for (size_t l = 0; l < b->nregion; l++) {
			long p = b->region[l].net == t->net &&
					 b->region[l].layer == t->layer &&
					 a[l].kept && pcb_zone_here(b, l) ?
				 pg_piece_at(&a[l].cut, s[0], s[1]) :
				 -1;

			if (p >= 0 && a[l].kept[p] &&
			    seg_in_piece(&a[l].cut, p, s, t->w)) {
				return &b->region[l];
			}
		}
	}
	return NULL;
}

int pcb_link_legal(const struct pcb *b, long l, int edge, struct pcb_breach *br)
{
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = 1; t->link == l && j < t->n; j++) {
			struct pcb_piece p = pcb_seg_piece(b, t, j);

			if (!pcb_piece_legal(b, &p, edge, br)) {
				return 0;
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		struct pcb_piece p = pcb_via_piece(b, &b->via[i]);

		if (b->via[i].link == l && !pcb_piece_legal(b, &p, edge, br)) {
			return 0;
		}
	}
	return 1;
}

void pcb_breach_text(const struct pcb_breach *br, char *buf, size_t n)
{
	if (!strcmp(br->rule, "keepout")) {
		(void)snprintf(buf, n, "is in %s at %.3f %.3f", br->what,
			       br->at[0], br->at[1]);
	} else if (!strcmp(br->rule, "strip")) {
		(void)snprintf(buf, n, "runs where %s lets none at %.3f %.3f",
			       br->what, br->at[0], br->at[1]);

	} else {
		(void)snprintf(buf, n,
			       "comes %.3f mm from %s at %.3f %.3f, under "
			       "rule %s %.3f",
			       br->d, br->what, br->at[0], br->at[1], br->rule,
			       br->limit);
	}
}

int pcb_is_neck(const struct pcb *b, long l)
{
	return l >= 0 && (size_t)l < b->nlink &&
	       (!strcmp(b->link[l].b, "via") || !strcmp(b->link[l].b, "plane"));
}

// Grows box c over box e.
static void ix_over(double c[4], const double e[4])
{
	if (!ix_finite(e)) {
		return;
	}
	c[0] = fmin(c[0], e[0]);
	c[1] = fmin(c[1], e[1]);
	c[2] = fmax(c[2], e[2]);
	c[3] = fmax(c[3], e[3]);
}

void pcb_index_build(struct pcb *b)
{
	struct pcb_index *ix = pcb_alloc(sizeof *ix);
	double c[4] = { INFINITY, INFINITY, -INFINITY, -INFINITY };
	double side = 0;
	size_t cap = 0;

	pcb_index_free(b);
	memset(ix, 0, sizeof *ix);
	ix->reach = reach(b);
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];
		int keep = 0;

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct ix_pad *d = NULL;
			double e[4];

			ix->pad = ix_room(ix->pad, ix->npad, &cap,
					  sizeof *ix->pad);
			d = &ix->pad[ix->npad++];
			d->q = q;
			d->k = k;
			d->net = pcb_net_of(b, q, k);
			d->shape = pad_shape(b, q, k);
			piece_box(&d->shape, 0, e);
			memcpy(d->box, e, sizeof e);
			ix_over(c, e);
			keep |= pt->fp->pad[k].hole && pt->fp->pad[k].keep > 0;
		}
		if (keep) {
			ix->keep =
				pcb_grow(ix->keep, ix->nkeep, sizeof *ix->keep);
			ix->keep[ix->nkeep++] = q;
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		for (size_t j = 1; j < b->track_[i].n; j++) {
			struct pcb_piece o = pcb_seg_piece(b, &b->track_[i], j);
			double e[4];

			piece_box(&o, 0, e);
			ix_over(c, e);
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		struct pcb_piece o = pcb_via_piece(b, &b->via[i]);
		double e[4];

		piece_box(&o, 0, e);
		ix_over(c, e);
	}
	if (!(c[0] <= c[2])) {
		c[0] = c[1] = c[2] = c[3] = 0;
	}
	side = fmax(c[2] - c[0], c[3] - c[1]) + (2 * IX_MARGIN);
	ix->cell = fmax(IX_CELL, side / IX_SIDE);
	ix->x0 = c[0] - IX_MARGIN;
	ix->y0 = c[1] - IX_MARGIN;
	ix->nx = (size_t)ceil((c[2] - c[0] + (2 * IX_MARGIN)) / ix->cell) + 1;
	ix->ny = (size_t)ceil((c[3] - c[1] + (2 * IX_MARGIN)) / ix->cell) + 1;
	for (int k = 0; k < IX_KINDS; k++) {
		ix->cells[k] =
			pcb_alloc(ix->nx * ix->ny * sizeof *ix->cells[k]);
		memset(ix->cells[k], 0, ix->nx * ix->ny * sizeof *ix->cells[k]);
	}
	for (size_t i = 0; i < ix->npad; i++) {
		double e[4];

		piece_box(&ix->pad[i].shape, 0, e);
		ix_put(ix, IX_PAD, i, e);
	}
	ix_anew(ix, b);
	b->index = ix;
}

void pcb_index_stale(const struct pcb *b)
{
	if (b->index) {
		b->index->stale = 1;
	}
}

void pcb_index_free(struct pcb *b)
{
	struct pcb_index *ix = b->index;

	if (!ix) {
		return;
	}
	for (int k = 0; k < IX_KINDS; k++) {
		for (size_t c = 0; c < ix->nx * ix->ny; c++) {
			free(ix->cells[k][c].id);
		}
		free(ix->cells[k]);
		free(ix->always[k].id);
		free(ix->stamp[k]);
		free(ix->hit[k].id);
	}
	for (size_t i = 0; i < ix->ntrack; i++) {
		free(ix->track[i].copy);
	}
	free(ix->pad);
	free(ix->keep);
	free(ix->seg);
	free(ix->segbox);
	free(ix->track);
	free(ix->via);
	free(ix->viabox);
	free(ix);
	b->index = NULL;
}
