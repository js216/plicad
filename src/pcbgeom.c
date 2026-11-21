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

// Whether piece o is farther from p than any rule reaches.
static int out_of_reach(const struct pcb *b, const struct pcb_piece *p,
			const struct pcb_piece *o)
{
	double d = fmax(fmax(b->clearance, b->viagap),
			fmax(b->maskweb, b->drillgap)) +
		   REACH;
	double c[4];
	double e[4];

	piece_box(p, d, c);
	piece_box(o, 0, e);
	return e[0] > c[2] || c[0] > e[2] || e[1] > c[3] || c[1] > e[3];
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

// Piece p against the pads of the board: the clearance from those of
// other nets on its layer; of a via, via_by_pad.
static int pads_legal(const struct pcb *b, const struct pcb_piece *p,
		      struct pcb_breach *br)
{
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_piece o = pad_shape(b, q, k);
			double g = NAN;

			if (out_of_reach(b, p, &o)) {
				continue;
			}
			o.net = pcb_net_of(b, q, k);
			g = pcb_gap(p, &o);
			if (o.net != p->net && pcb_same_layer(p, &o) &&
			    g < b->clearance - PCB_SLACK) {
				name_pad(b, &o, br);
				return breach(br, "clearance", b->clearance, g,
					      p, &o);
			}
			if (p->via && !via_by_pad(b, p, &o, g, br)) {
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

// Piece p against the tracks and vias of other nets; of a via, the web
// of board from the drill of every other via.
static int copper_legal(const struct pcb *b, const struct pcb_piece *p,
			struct pcb_breach *br)
{
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = 1; t->net != p->net && j < t->n; j++) {
			struct pcb_piece o = pcb_seg_piece(b, t, j);
			double g = NAN;

			if (!pcb_same_layer(p, &o) || out_of_reach(b, p, &o)) {
				continue;
			}
			g = pcb_gap(p, &o);
			if (g < b->clearance - PCB_SLACK) {
				breach(br, "clearance", b->clearance, g, p, &o);
				return name_copper(b, "a track", &o, br);
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		struct pcb_piece o = pcb_via_piece(b, v);
		double g = NAN;
		double far = hypot(v->x - p->ax, v->y - p->ay);

		if (out_of_reach(b, p, &o)) {
			continue;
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
			       far - (v->drill / 2) - (b->via_drill / 2), p,
			       &o);
			return name_copper(b, "a via", &o, br);
		}
	}
	return 1;
}

int pcb_track_keepout(const struct pcb *b, const struct pcb_piece *p,
		      char *why, size_t n, double at[2])
{
	struct pcb_seg s = { { p->ax, p->ay }, { p->bx, p->by } };

	if (p->via || p->rect || (p->layer != 0 && p->layer + 1 != (int)b->nlayer)) {
		return 0;
	}
	for (size_t q = 0; q < b->npart; q++) {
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
	for (size_t q = 0; p->via && q < b->npart; q++) {
		const struct pcb_part *o = &b->part[q];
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
