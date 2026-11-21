// SPDX-License-Identifier: GPL-3.0-only
// router4k.c -- Place and route one group of a board, dumbly
// Copyright (c) 2026 Jakob Kastelic

// Usage: router4k [-L LIB]... GROUP board.pcb [lock] > new.lock
//
// One round (router4k(1)): the group's own parts placed, its children
// moved in whole, its connections routed by one A* search each over a
// grid of fixed size, and its section of the lock written anew.

#include "r4k.h"
#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>

#define USAGE "usage: router4k [-v] [-L LIB]... GROUP board.pcb [lock]"
#define CELL 0.05 // The side of a cell, mm.
#define STEP 0.036 // Half a cell's diagonal and the rounding.
#define SLIDE 0.025 // The step of a slide across the way.
#define PUSH 0.1 // The step of a push, and of near.
#define FAR_OUT 200.0 // How far a push goes in a frame.
#define MARGIN 2.0 // Round the parts of a frame's grid.
#define VIA_FAR 3.0 // How far a via goes from its pad.
#define ZONEGAP 0.5 // Between regions of planes of two nets.
#define BUDGET 2.0 // The CPU seconds of a round.
#define EPS 1e-6

enum {
	GW = 4096, // The grid: 204.8 by 153.6 mm,
	GH = 3072,
	GL = 2, // of 2 signal layers at most.
	HEAP = 1 << 22, // The open list of a search, and the cells it
	TOUCH = 1 << 22, // may visit,
	WALL = 20000, // and the cells round a target walled in.
	ITEMS = 4096, // The things a round places.
	NODES = 4096, // The pads of a net.
	BOXES = 256, // The boxes a pass or clear statement closes.
	FREE = 0xffff, // The net of a cell no copper is near,
	EDGE = 0xfffe, // the edge,
	NONET = 0xfffd // a pad of no net.
};

enum { W_RIGHT, W_UP, W_LEFT, W_DOWN, W_NONE };
static const char *const way_name[] = { "right", "up", "left", "down" };
static const int wdx[] = { 1, 0, -1, 0 };
static const int wdy[] = { 0, 1, 0, -1 };

static const char *G; // The group of the round.
static int onboard; // The round stands on the board.
static int nprev; // The sections before it.
static int timeout;
static int verbose; // -v: each connection told, with its time.

static double cpu(void)
{
	return (double)clock() / CLOCKS_PER_SEC;
}

static int late(void)
{
	if (!timeout && cpu() > BUDGET) {
		timeout = 1;
		fault("%s: the round took over %.0f s: the rest is not laid", G,
		      BUDGET);
	}
	return timeout;
}

static double dmin(double a, double b)
{
	return a < b ? a : b;
}

static double dmax(double a, double b)
{
	return a > b ? a : b;
}

// ---- Geometry ----------------------------------------------------

static double seg_dist(double px, double py, const double s[4])
{
	double dx = s[2] - s[0];
	double dy = s[3] - s[1];
	double l = dx * dx + dy * dy;
	double t = l > 0 ? ((px - s[0]) * dx + (py - s[1]) * dy) / l : 0;

	t = dmax(0, dmin(1, t));
	return hypot(px - s[0] - t * dx, py - s[1] - t * dy);
}

static double box_dist(double px, double py, const double c[4])
{
	double dx = dmax(dmax(c[0] - px, px - c[2]), 0);
	double dy = dmax(dmax(c[1] - py, py - c[3]), 0);

	return hypot(dx, dy);
}

static int boxes_meet(const double a[4], const double c[4], double grow)
{
	return a[0] < c[2] + grow && c[0] < a[2] + grow && a[1] < c[3] + grow &&
	       c[1] < a[3] + grow;
}

// A piece of copper: a box, or a segment grown by r; its layer (-1
// every layer), net (-1 none), and what it is of: a part (and pad), or
// a connection.
struct piece {
	int box, layer, net, part, pad, link, via;
	double s[4], r;
};

static double piece_dist(const struct piece *p, double x, double y)
{
	return p->box ? box_dist(x, y, p->s) : seg_dist(x, y, p->s) - p->r;
}

static struct piece pad_piece(int q, int k)
{
	struct spot s;
	struct piece p;

	spot(q, k, &s);
	memset(&p, 0, sizeof p);
	p.layer = s.layer;
	p.net = bd.part[q].net[k];
	p.part = q;
	p.pad = k;
	p.link = -1;
	p.box = s.shape != SH_CIRCLE;
	if (p.box) {
		p.s[0] = s.x - s.w / 2;
		p.s[1] = s.y - s.h / 2;
		p.s[2] = s.x + s.w / 2;
		p.s[3] = s.y + s.h / 2;
	} else {
		p.s[0] = p.s[2] = s.x;
		p.s[1] = p.s[3] = s.y;
		p.r = s.w / 2;
	}
	return p;
}

static struct piece seg_piece(int t, int j)
{
	const struct track *tr = &bd.track[t];
	struct piece p;

	memset(&p, 0, sizeof p);
	p.layer = tr->layer;
	p.net = bd.link[tr->link].net;
	p.part = -1;
	p.link = tr->link;
	memcpy(p.s, tr->xy + 2 * (j - 1), 4 * sizeof *p.s);
	p.r = tr->w / 2;
	return p;
}

static struct piece via_piece(int v)
{
	const struct via *vi = &bd.via[v];
	struct piece p;

	memset(&p, 0, sizeof p);
	p.layer = -1;
	p.net = bd.link[vi->link].net;
	p.part = -1;
	p.link = vi->link;
	p.s[0] = p.s[2] = vi->x;
	p.s[1] = p.s[3] = vi->y;
	p.r = vi->dia / 2;
	p.via = 1;
	return p;
}

static double cross(const double *o, const double *a, const double *c)
{
	return (a[0] - o[0]) * (c[1] - o[1]) - (a[1] - o[1]) * (c[0] - o[0]);
}

// The distance between segments s and t.
static double seg_seg(const double s[4], const double t[4])
{
	double d1 = cross(s, s + 2, t);
	double d2 = cross(s, s + 2, t + 2);
	double d3 = cross(t, t + 2, s);
	double d4 = cross(t, t + 2, s + 2);

	if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
	    ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) {
		return 0;
	}
	return dmin(dmin(seg_dist(t[0], t[1], s), seg_dist(t[2], t[3], s)),
		    dmin(seg_dist(s[0], s[1], t), seg_dist(s[2], s[3], t)));
}

// The gap between two pieces, 0 where they meet.
static double piece_gap(const struct piece *a, const struct piece *c)
{
	const struct piece *b = a->box ? a : c;
	const struct piece *g = a->box ? c : a;
	const double *x = b->s;
	double e[4][4] = { { x[0], x[1], x[2], x[1] },
			   { x[2], x[1], x[2], x[3] },
			   { x[2], x[3], x[0], x[3] },
			   { x[0], x[3], x[0], x[1] } };
	double d = INFINITY;

	if (a->box && c->box) {
		return hypot(
			dmax(dmax(a->s[0] - c->s[2], c->s[0] - a->s[2]), 0),
			dmax(dmax(a->s[1] - c->s[3], c->s[1] - a->s[3]), 0));
	}
	if (!b->box) {
		return dmax(0, seg_seg(a->s, c->s) - a->r - c->r);
	}
	if (box_dist(g->s[0], g->s[1], x) == 0 ||
	    box_dist(g->s[2], g->s[3], x) == 0) {
		return 0;
	}
	for (int i = 0; i < 4; i++) {
		d = dmin(d, seg_seg(e[i], g->s));
	}
	return dmax(0, d - g->r);
}

static int layers_meet(int a, int c)
{
	return a < 0 || c < 0 || a == c;
}

// ---- Things named, and the statements that place ------------------

static int way_of(const char *w)
{
	for (int i = 0; i < 4; i++) {
		if (!strcmp(w, way_name[i])) {
			return i;
		}
	}
	return !strcmp(w, "above") ? W_UP :
	       !strcmp(w, "below") ? W_DOWN :
				     W_NONE;
}

static int seen(int q)
{
	const struct part *p = &bd.part[q];

	return p->placed && p->fp &&
	       (onboard || p->role == R_LOOSE || p->role == R_CHILD);
}

static void grow_box(double c[4], const double d[4], int *any)
{
	for (int j = 0; j < 4; j++) {
		c[j] = !*any ? d[j] :
		       j < 2 ? dmin(c[j], d[j]) :
			       dmax(c[j], d[j]);
	}
	*any = 1;
}

// The box of a thing as it stands: a part's courtyard, a group's box of
// its parts' courtyards, a pin's pads, cutout [N], the edge; 0 if it has
// no place in the round.
static int thing_box(const char *s, const char *nth, double c[4])
{
	long q = find_part(s);
	int pq = 0;
	int pk = 0;
	int any = 0;

	if (!strcmp(s, "cutout")) {
		int i = nth ? atoi(nth) : 1;

		if (!onboard || i < 1 || i > bd.ncut) {
			return 0;
		}
		memcpy(c, bd.cut[i - 1], 4 * sizeof *c);
		return 1;
	}
	if (!strcmp(s, "edge")) {
		memcpy(c, bd.box, 4 * sizeof *c);
		return onboard;
	}
	if (q >= 0) {
		if (seen((int)q)) {
			court_box((int)q, c);
		}
		return seen((int)q);
	}
	if (find_pin(s, &pq, &pk)) {
		const struct fp *f = bd.part[pq].fp;

		for (int k = 0; seen(pq) && k < f->npad; k++) {
			struct piece p = pad_piece(pq, k);
			double d[4] = { p.s[0] - p.r, p.s[1] - p.r,
					p.s[2] + p.r, p.s[3] + p.r };

			if (!strcmp(f->pad[k].name, f->pad[pk].name)) {
				grow_box(c, d, &any);
			}
		}
		return any;
	}
	for (int i = 0; i < bd.npart; i++) {
		double d[4];

		if (!in_group(bd.part[i].name, s) || !bd.part[i].fp) {
			continue;
		}
		if (!seen(i)) {
			return 0;
		}
		court_box(i, d);
		grow_box(c, d, &any);
	}
	return any;
}

// The part a thing names, of a pin its part; -1 for a group, a cutout.
static long thing_part(const char *s)
{
	int q = 0;
	int k = 0;
	long p = find_part(s);

	return p >= 0 ? p : find_pin(s, &q, &k) ? q : -1;
}

// Whether the thing is of the round's group, and not fixed outside it.
static int thing_inside(const char *s)
{
	long q = thing_part(s);

	if (!strcmp(s, "edge") || !strcmp(s, "cutout")) {
		return 0;
	}
	return q >= 0 ? in_group(bd.part[q].name, G) : in_group(s, G);
}

// A statement of placing: its form, way, thing (N of a cutout), gap,
// rot (-1 for none), side, by pin, offset.
enum { F_NONE, F_FIX, F_OF, F_FROM, F_NEAR, F_AT, F_BAD };
struct how {
	int form, way, rot, bottom, st;
	const char *thing, *nth, *by;
	double gap, dx, dy;
};

static int rot_of(const char *s)
{
	int r = atoi(s);

	return r == 0 || r == 90 || r == 180 || r == 270 ? r : -2;
}

static struct how read_how(int si)
{
	struct how h = { F_NONE, W_NONE, -1, 0, si, NULL, NULL, NULL, 0, 0, 0 };
	char **w = si >= 0 ? bd.st[si].w : NULL;
	int n = si >= 0 ? bd.st[si].n : 0;
	int i = 3;

	if (si < 0) {
		return h;
	}
	h.form = F_BAD;
	if (!strcmp(w[0], "fix") && n >= 5 && !strcmp(w[2], "at")) {
		h.form = F_FIX;
		h.dx = strtod(w[3], NULL);
		h.dy = strtod(w[4], NULL);
		h.rot = 0;
		for (i = 5; i < n; i++) {
			if (!strcmp(w[i], "rot") && i + 1 < n) {
				h.rot = rot_of(w[++i]);
			}
			h.bottom |= !strcmp(w[i], "bottom");
		}
		h.form = h.rot < 0 ? F_BAD : F_FIX;
		return h;
	}
	if (n < 4) {
		return h;
	}
	if (!strcmp(w[2], "at") && n >= 7) {
		h.form = F_AT;
		h.dx = strtod(w[3], NULL);
		h.dy = strtod(w[4], NULL);
		i = 5;
	} else if (!strcmp(w[2], "near")) {
		h.form = F_NEAR;
		h.thing = w[3];
		i = 4;
		if (i < n && !strcmp(h.thing, "cutout") &&
		    isdigit((unsigned char)*w[i])) {
			h.nth = w[i++];
		}
		if (i < n && way_of(w[i]) != W_NONE) {
			h.way = way_of(w[i++]);
		}
		if (i < n && strcmp(w[i], "rot") != 0) {
			h.gap = strtod(w[i++], NULL);
		}
	} else if (way_of(w[2]) != W_NONE && n >= 5 &&
		   (!strcmp(w[3], "of") || !strcmp(w[3], "from"))) {
		h.form = !strcmp(w[3], "of") ? F_OF : F_FROM;
		h.way = way_of(w[2]);
		h.thing = w[4];
		i = 5;
		if (i < n && !strcmp(h.thing, "cutout") &&
		    isdigit((unsigned char)*w[i]) && strlen(w[i]) < 3) {
			h.nth = w[i++];
		}
		if (h.form == F_OF && i < n && strcmp(w[i], "rot") != 0 &&
		    strcmp(w[i], "by") != 0) {
			h.gap = strtod(w[i++], NULL);
		}
	} else {
		return h;
	}
	for (; i < n; i++) {
		if (!strcmp(w[i], "rot") && i + 1 < n) {
			h.rot = rot_of(w[++i]);
		} else if (!strcmp(w[i], "by") && i + 1 < n && h.form == F_OF) {
			h.by = w[++i];
		} else if (!strcmp(w[i], "of") && i + 1 < n && h.form == F_AT) {
			h.thing = w[++i];
		} else {
			h.rot = -2;
		}
	}
	if (h.rot == -2 || (h.form == F_AT && !h.thing)) {
		h.form = F_BAD;
	}
	return h;
}

// The last place or fix statement of a name, or -1.
static int placing(const char *name)
{
	int at = -1;

	for (int i = 0; i < bd.nst; i++) {
		const struct stmt *st = &bd.st[i];

		if ((!strcmp(st->w[0], "place") || !strcmp(st->w[0], "fix")) &&
		    st->n >= 2 && !strcmp(st->w[1], name)) {
			at = i;
		}
	}
	return at;
}

// The statement a part is placed by, as the lock tells it: its own, else
// the first placing a group of it whole.
static int part_stmt(int q)
{
	int s = placing(bd.part[q].name);

	for (int i = 0; s < 0 && i < bd.nst; i++) {
		const struct stmt *st = &bd.st[i];

		if (!strcmp(st->w[0], "place") && st->n >= 2 &&
		    find_part(st->w[1]) < 0 &&
		    in_group(bd.part[q].name, st->w[1])) {
			s = i;
		}
	}
	return s;
}

// ---- The round's world: its items, children and what stands round --

// A child group: its section, name, and how far it moved.
struct kid {
	int sec, placed;
	const char *name;
	double dx, dy;
};
static struct kid kid[N_SEC];
static int nkid;

// A thing of the round to place: a loose part (part >= 0) or a child.
struct item {
	int part, kid, placed;
	struct how how;
};
static struct item item[ITEMS];
static int nitem;
static int root = -1; // The item of the root, of a round in a frame.

// The scratch of the tests and the ways: pieces of the body, of the
// world, of a connection; the points of a way.
enum { NP = 16384, NPATH = 8192 };
static struct piece wp[NP], bp[NP], lp[NP];
static double way_pts[2 * NPATH];

// The child a connection was read from, of the round's children, or -1.
static int link_kid[N_LINK];

// Whether the item of child k stands placed.
static int item_placed(int k)
{
	for (int i = 0; i < nitem; i++) {
		if (item[i].kid == k) {
			return item[i].placed > 0 ||
			       (i == root && item[i].placed);
		}
	}
	return 0;
}

static int link_seen(int l);

static int body_link(int i, int l)
{
	return link_kid[l] >= 0 && (i < 0 || item[i].kid == link_kid[l]);
}

// The child of the round that holds a part, into buf; NULL for none.
static const char *child_of(const char *name, char *buf, size_t n)
{
	const char *dot = NULL;
	size_t at = 0;

	if (!strcmp(G, "board")) {
		dot = strchr(name, '.');
		dot = dot ? strchr(dot + 1, '.') : NULL;
	} else if (in_group(name, G)) {
		dot = strchr(name + strlen(G) + 1, '.');
	}
	at = dot ? (size_t)(dot - name) : 0;
	if (!dot || at >= n) {
		return NULL;
	}
	memcpy(buf, name, at);
	buf[at] = 0;
	return buf;
}

// The statement placing a section's group whole: one naming it, else
// its root's (of a root that is a group, that group's).
static int group_stmt(const char *name)
{
	int s = placing(name);
	long sec = find_sec(name);
	const char *r = sec >= 0 ? bd.sec[sec].root : "-";

	if (s >= 0 || !strcmp(r, "-")) {
		return s;
	}
	return find_part(r) >= 0 ? placing(r) : group_stmt(r);
}

// The part a section's root comes to, or -1.
static long root_part(const char *name)
{
	long sec = find_sec(name);
	const char *r = sec >= 0 ? bd.sec[sec].root : "-";

	if (!strcmp(r, "-")) {
		return -1;
	}
	return find_part(r) >= 0 ? find_part(r) : root_part(r);
}

static int below(const char *name)
{
	return strcmp(name, G) != 0 && in_group(name, G);
}

// Loads what stands round the round: the sections on the board before
// it, not in it nor round it, the largest of them, with their copper,
// and the parts fixed outside it.
static void load_outside(void)
{
	for (int i = 0; i < nprev; i++) {
		const char *n = bd.sec[i].name;
		int top = bd.sec[i].onboard && !below(n) && !in_group(G, n);

		for (int j = 0; top && j < nprev; j++) {
			const char *o = bd.sec[j].name;

			top = j == i || !bd.sec[j].onboard || below(o) ||
			      in_group(G, o) || !in_group(n, o);
		}
		if (top) {
			load_sec(i, 0, 0, R_LOCKED, -1, 1, 0);
		}
	}
	for (int q = 0; q < bd.npart; q++) {
		struct part *p = &bd.part[q];
		struct how h = read_how(p->fix);

		if (p->fix >= 0 && !p->role && p->fp && h.form == F_FIX) {
			p->x = h.dx;
			p->y = h.dy;
			p->rot = h.rot;
			p->bottom = h.bottom;
			p->placed = 1;
			p->role = R_FIXED;
		}
	}
}

// Whether a thing outside the round stands on the board: the edge, a
// cutout, a part fixed or locked, or a group of such.
static int known(const char *s)
{
	long q = thing_part(s);

	if (!strcmp(s, "edge") || !strcmp(s, "cutout")) {
		return 1;
	}
	if (q >= 0) {
		return bd.part[q].role >= R_FIXED;
	}
	for (int k = 0; k < bd.npart; k++) {
		if (in_group(bd.part[k].name, s) &&
		    bd.part[k].role >= R_FIXED) {
			return 1;
		}
	}
	return 0;
}

static void stop(void)
{
	die("%s: %s: the round is not laid out", bd.file, G);
}

// Takes the round's parts: its children each from its section, its
// loose parts; and on the board what stands round it.
static void world(void)
{
	char buf[1024];

	for (int q = 0; q < bd.npart; q++) {
		struct part *p = &bd.part[q];
		const char *c = child_of(p->name, buf, sizeof buf);
		long sec = c ? find_sec(c) : -1;
		int k = 0;

		if (!p->fp || !in_group(p->name, G)) {
			continue;
		}
		if (!c) {
			if (nitem >= ITEMS) {
				die("router4k: more parts in a round than it holds");
			}
			item[nitem].part = q;
			item[nitem++].kid = -1;
			p->role = R_LOOSE;
			continue;
		}
		while (k < nkid && strcmp(kid[k].name, c) != 0) {
			k++;
		}
		if (k < nkid) {
			continue;
		}
		if (sec < 0 || sec >= nprev) {
			fault("%s: its group %s is not laid out before it: run "
			      "router4k %s first",
			      G, c, c);
			stop();
		}
		kid[nkid].sec = (int)sec;
		kid[nkid].name = bd.sec[sec].name;
		{
			int l0 = bd.nlink;

			load_sec((int)sec, 0, 0, R_CHILD, nkid, 1, 1);
			for (int l = l0; l < bd.nlink; l++) {
				link_kid[l] = nkid;
			}
		}
		if (bd.sec[sec].onboard) {
			onboard = 1;
			kid[nkid].placed = 1;
		} else {
			item[nitem].part = -1;
			item[nitem++].kid = nkid;
		}
		nkid++;
	}
	for (int i = 0; i < nitem; i++) {
		int q = item[i].part;

		item[i].how =
			read_how(q >= 0 ? placing(bd.part[q].name) :
					  group_stmt(kid[item[i].kid].name));
		if (q >= 0 && bd.part[q].fix >= 0) {
			item[i].how = read_how(bd.part[q].fix);
			onboard = 1;
		}
	}
	load_outside();
	// A round of several things each placed against a thing outside it
	// that stands on the board is laid there itself, a thing at a time.
	{
		int out = 0;
		int all = 1;

		for (int i = 0; !onboard && i < nitem; i++) {
			const struct how *h = &item[i].how;

			if (h->thing && !thing_inside(h->thing)) {
				out++;
				all &= known(h->thing);
			}
		}
		onboard |= out > 1 && all;
	}
}

// ---- Bodies: a part, a child whole, or the round whole (-1) --------

static int of_body(int i, int q)
{
	const struct part *p = &bd.part[q];

	if (i < 0) {
		return p->role == R_LOOSE || p->role == R_CHILD;
	}
	return item[i].part >= 0 ? q == item[i].part :
				   p->role == R_CHILD && p->kid == item[i].kid;
}

static void body_move(int i, double dx, double dy)
{
	for (int q = 0; q < bd.npart; q++) {
		if (of_body(i, q) && bd.part[q].fp) {
			bd.part[q].x += dx;
			bd.part[q].y += dy;
		}
	}
	for (int k = 0; k < nkid; k++) {
		if (i < 0 ? !bd.sec[kid[k].sec].onboard : item[i].kid == k) {
			kid[k].dx += dx;
			kid[k].dy += dy;
		}
	}
	for (int t = 0; t < bd.ntrack; t++) {
		int l = bd.track[t].link;

		for (int j = 0;
		     body_link(i, l) &&
		     (i >= 0 || !bd.sec[kid[link_kid[l]].sec].onboard) &&
		     j < bd.track[t].n;
		     j++) {
			bd.track[t].xy[2 * j] += dx;
			bd.track[t].xy[2 * j + 1] += dy;
		}
	}
	for (int v = 0; v < bd.nvia; v++) {
		int l = bd.via[v].link;

		if (body_link(i, l) &&
		    (i >= 0 || !bd.sec[kid[link_kid[l]].sec].onboard)) {
			bd.via[v].x += dx;
			bd.via[v].y += dy;
		}
	}
	for (int l = 0; l < bd.nlink; l++) {
		if (bd.link[l].tee && body_link(i, l) &&
		    (i >= 0 || !bd.sec[kid[link_kid[l]].sec].onboard)) {
			bd.link[l].tx += dx;
			bd.link[l].ty += dy;
		}
	}
}

static int body_box(int i, double c[4])
{
	int any = 0;

	for (int q = 0; q < bd.npart; q++) {
		double d[4];

		if (of_body(i, q) && bd.part[q].fp && bd.part[q].placed) {
			court_box(q, d);
			grow_box(c, d, &any);
		}
	}
	return any;
}

static int excepted(const char *name)
{
	for (int i = 0; i < bd.nexcept; i++) {
		if (in_group(name, bd.except[i])) {
			return 1;
		}
	}
	return 0;
}

static int pieces_meet(struct court a, struct court c)
{
	if (a.round && c.round) {
		return hypot(a.v[0] - c.v[0], a.v[1] - c.v[1]) <
		       a.v[2] + c.v[2] - EPS;
	}
	if (a.round || c.round) {
		struct court r = a.round ? a : c;
		struct court b = a.round ? c : a;

		return box_dist(r.v[0], r.v[1], b.v) < r.v[2] - EPS;
	}
	return boxes_meet(a.v, c.v, -EPS);
}

// Whether the disk (x, y, r) comes into the courtyard of part o.
static int disk_court(double x, double y, double r, int o)
{
	struct court d = { 1, { x, y, r, 0 } };

	for (int i = 0; i < bd.part[o].fp->ncourt; i++) {
		if (pieces_meet(d, court_piece(o, i))) {
			return 1;
		}
	}
	return 0;
}

// Whether parts q and o clash: their courtyards on one side, or a hole
// of either or its keep-out in the other's courtyard.
static int clash(int q, int o)
{
	const struct part *p[2] = { &bd.part[q], &bd.part[o] };
	int id[2] = { q, o };

	if (p[0]->bottom == p[1]->bottom) {
		for (int i = 0; i < p[0]->fp->ncourt; i++) {
			for (int j = 0; j < p[1]->fp->ncourt; j++) {
				if (pieces_meet(court_piece(q, i),
						court_piece(o, j))) {
					return 1;
				}
			}
		}
	}
	for (int s = 0; s < 2; s++) {
		for (int k = 0; k < p[s]->fp->npad; k++) {
			const struct pad *d = &p[s]->fp->pad[k];
			struct piece h = pad_piece(id[s], k);

			if (d->hole &&
			    disk_court(h.s[0], h.s[1], dmax(d->keep / 2, h.r),
				       id[1 - s])) {
				return 1;
			}
		}
	}
	return 0;
}

static const char *part_word(int q, char *buf, size_t n)
{
	(void)snprintf(buf, n, "%s (%s)", bd.part[q].name, bd.part[q].ref);
	return buf;
}

// The pieces of copper of connection l, into p (room for m); how many.
static int link_pieces(int l, struct piece *p, int m)
{
	int n = 0;

	for (int t = 0; t < bd.ntrack; t++) {
		for (int j = 1;
		     bd.track[t].link == l && j < bd.track[t].n && n < m; j++) {
			p[n++] = seg_piece(t, j);
		}
	}
	for (int v = 0; v < bd.nvia && n < m; v++) {
		if (bd.via[v].link == l) {
			p[n++] = via_piece(v);
		}
	}
	return n;
}

static int piece_box_near(const struct piece *p, const double c[4])
{
	double b[4] = { dmin(p->s[0], p->s[2]) - p->r,
			dmin(p->s[1], p->s[3]) - p->r,
			dmax(p->s[0], p->s[2]) + p->r,
			dmax(p->s[1], p->s[3]) + p->r };

	return boxes_meet(b, c, 1.0);
}

// Whether the copper of the body (its children's) and its pads keep the
// clearance from the copper and pads in view of other nets.
static const char *item_name(int i);

static int clear_copper(int i, char *why, size_t n)
{
	int nw = 0;
	int nb = 0;
	int any = 0;
	double c[4] = { 0, 0, 0, 0 };

	for (int q = 0; q < bd.npart; q++) {
		for (int k = 0;
		     of_body(i, q) && bd.part[q].fp && bd.part[q].placed &&
		     k < bd.part[q].fp->npad && nb < NP;
		     k++) {
			bp[nb++] = pad_piece(q, k);
		}
	}
	for (int l = 0; l < bd.nlink; l++) {
		if (bd.link[l].sec != -2 && body_link(i, l)) {
			nb += link_pieces(l, bp + nb, NP - nb);
		}
	}
	for (int a = 0; a < nb; a++) {
		double d[4] = { dmin(bp[a].s[0], bp[a].s[2]) - bp[a].r,
				dmin(bp[a].s[1], bp[a].s[3]) - bp[a].r,
				dmax(bp[a].s[0], bp[a].s[2]) + bp[a].r,
				dmax(bp[a].s[1], bp[a].s[3]) + bp[a].r };

		grow_box(c, d, &any);
	}
	for (int q = 0; q < bd.npart; q++) {
		for (int k = 0;
		     !of_body(i, q) && seen(q) && k < bd.part[q].fp->npad;
		     k++) {
			struct piece p = pad_piece(q, k);

			if (piece_box_near(&p, c) && nw < NP) {
				wp[nw++] = p;
			}
		}
	}
	for (int l = 0; l < bd.nlink; l++) {
		struct piece *p = lp;
		int m = link_seen(l) && !body_link(i, l) ?
				link_pieces(l, p, NP) :
				0;

		for (int j = 0; j < m; j++) {
			if (piece_box_near(&p[j], c) && nw < NP) {
				wp[nw++] = p[j];
			}
		}
	}
	for (int a = 0; a < nb; a++) {
		for (int w = 0; w < nw; w++) {
			const struct piece *x = &bp[a];
			const struct piece *y = &wp[w];

			const struct piece *pad = x->link < 0 ? x :
						  y->link < 0 ? y :
								NULL;
			int pv = (x->via || y->via) && pad &&
				 !bd.part[pad->part].fp->pad[pad->pad].nopaste;
			double gap = x->net == y->net ? pv ? bd.viagap : -1 :
							bd.clearance;

			if (x->via && y->via &&
			    hypot(x->s[0] - y->s[0], x->s[1] - y->s[1]) -
					    bd.drill <
				    bd.drillgap) {
				(void)snprintf(why, n, "a via of %s",
					       bd.net[y->net].name);
				return 0;
			}

			// Other nets keep the clearance, a via the via gap from a
			// pad of its own.
			if ((x->link < 0 && y->link < 0) ||
			    !layers_meet(x->layer, y->layer) ||
			    piece_gap(x, y) >= gap) {
				continue;
			}
			if (y->link >= 0) {
				const struct link *l = &bd.link[y->link];

				(void)snprintf(
					why, n, "copper of %s %s %s",
					bd.net[y->net].name,
					l->sec >= 0 && !l->written ?
						"locked in" :
						"of",
					l->sec >= 0 ? bd.sec[l->sec].name : G);
			} else {
				(void)part_word(y->part, why, n);
			}
			return 0;
		}
	}
	return 1;
}

// Whether the body stands clear, of the parts in view not of it, of the
// copper locked of other nets, and on the board in the outline; what is
// in the way goes to why.
static int clear(int i, char *why, size_t n)
{
	for (int q = 0; q < bd.npart; q++) {
		const struct part *p = &bd.part[q];
		double c[4];

		if (!of_body(i, q) || !p->fp || !p->placed) {
			continue;
		}
		court_box(q, c);
		if (onboard && !excepted(p->name)) {
			int off = c[0] < bd.box[0] - EPS ||
				  c[1] < bd.box[1] - EPS ||
				  c[2] > bd.box[2] + EPS ||
				  c[3] > bd.box[3] + EPS;

			for (int k = 0; k < bd.ncut; k++) {
				off |= boxes_meet(c, bd.cut[k], -EPS);
			}
			if (off) {
				(void)snprintf(why, n, "the edge");
				return 0;
			}
		}
		for (int o = 0; o < bd.npart; o++) {
			double d[4];

			if (o == q || of_body(i, o) || !seen(o)) {
				continue;
			}
			court_box(o, d);
			if (boxes_meet(c, d, 6.0) && clash(q, o)) {
				(void)part_word(o, why, n);
				return 0;
			}
		}
	}
	return clear_copper(i, why, n);
}

static void set_placed(int i, int v)
{
	for (int q = 0; q < bd.npart; q++) {
		if (of_body(i, q) && bd.part[q].fp) {
			bd.part[q].placed = v;
		}
	}
}

// ---- Placing -----------------------------------------------------

// The part whose pads a body is placed by: the item's part, or its
// child's root part; of the round whole, the root's.
static long anchor_part(int i)
{
	if (i < 0) {
		i = root;
	}
	return item[i].part >= 0 ? item[i].part :
				   root_part(kid[item[i].kid].name);
}

// The point of the body a statement puts in place: its anchor part's
// origin, or the pad of by, or of from its pad of the pin's net.
static void anchor(int i, const struct how *h, double *x, double *y)
{
	long q = anchor_part(i);
	int pq = 0;
	int pk = 0;
	struct spot s;

	*x = q >= 0 ? bd.part[q].x : 0;
	*y = q >= 0 ? bd.part[q].y : 0;
	// A group placed by its name from a pin: the middle of its box.
	if (h->form == F_FROM && h->st >= 0 &&
	    find_part(bd.st[h->st].w[1]) < 0) {
		double c[4];

		if (body_box(i, c)) {
			*x = (c[0] + c[2]) / 2;
			*y = (c[1] + c[3]) / 2;
		}
		return;
	}
	if (q < 0) {
		return;
	}
	if (h->by && find_pin(h->by, &pq, &pk) && pq == q) {
		spot(pq, pk, &s);
		*x = s.x;
		*y = s.y;
	} else if (h->form == F_FROM && find_pin(h->thing, &pq, &pk)) {
		const struct part *p = &bd.part[q];

		for (int k = 0; k < p->fp->npad; k++) {
			if (p->net[k] >= 0 &&
			    p->net[k] == bd.part[pq].net[pk]) {
				spot((int)q, k, &s);
				*x = s.x;
				*y = s.y;
				return;
			}
		}
	}
}

// The across coordinate a statement aligns to: THING's middle, or of
// from the pin's pad.
static double across_at(const struct how *h, const double t[4])
{
	int q = 0;
	int k = 0;
	struct spot s;
	int x = h->way == W_UP || h->way == W_DOWN;

	if (h->form == F_FROM && find_pin(h->thing, &q, &k)) {
		spot(q, k, &s);
		return x ? s.x : s.y;
	}
	return x ? (t[0] + t[2]) / 2 : (t[1] + t[3]) / 2;
}

// Moves the body next to THING the way of the statement, gap off.
static int nominal(int i, const struct how *h)
{
	double t[4];
	double c[4];
	double ax = 0;
	double ay = 0;
	double dx = 0;
	double dy = 0;
	long tq = h->form == F_FROM ? thing_part(h->thing) : -1;

	if (h->form == F_FROM ?
		    tq < 0 || !thing_box(bd.part[tq].name, NULL, t) :
		    !thing_box(h->thing, h->nth, t)) {
		return 0;
	}
	if (!body_box(i, c)) {
		return 0;
	}
	anchor(i, h, &ax, &ay);
	if (h->way == W_RIGHT || h->way == W_LEFT) {
		dx = h->way == W_RIGHT ? t[2] + h->gap - c[0] :
					 t[0] - h->gap - c[2];
		dy = across_at(h, t) - ay;
	} else {
		dy = h->way == W_UP ? t[3] + h->gap - c[1] :
				      t[1] - h->gap - c[3];
		dx = across_at(h, t) - ax;
	}
	body_move(i, dx, dy);
	return 1;
}

// Turns a loose part: by the rot said; of from without it, so its pad
// of the pin's net lies farthest toward the pin; else unturned.
static void choose_rot(int i, const struct how *h)
{
	struct how f = *h; // Its pad, not the box of a group by name.
	int q = item[i].part;
	double best = -INFINITY;
	int rot = 0;

	f.st = -1;

	for (int r = 0; q >= 0 && h->form == F_FROM && h->rot < 0 && r < 360;
	     r += 90) {
		double ax = 0;
		double ay = 0;

		bd.part[q].rot = r;
		bd.part[q].x = bd.part[q].y = 0;
		anchor(i, &f, &ax, &ay);
		if (-(ax * wdx[h->way] + ay * wdy[h->way]) > best + EPS) {
			best = -(ax * wdx[h->way] + ay * wdy[h->way]);
			rot = r;
		}
	}
	if (q >= 0) {
		bd.part[q].rot = h->rot >= 0 ? h->rot : rot;
		bd.part[q].x = bd.part[q].y = 0;
	}
}

// Slides the body across its way, then pushes it out along it, to the
// first spot clear; returns 0, the body where it asked, if none.
static int slide_push(int i, const struct how *h, char *why, size_t n)
{
	double c[4];
	int x = h->way == W_UP || h->way == W_DOWN;
	double half = 0;
	double tried = 0;

	if (clear(i, why, n)) {
		return 1;
	}
	(void)body_box(i, c);
	half = x ? (c[2] - c[0]) / 2 : (c[3] - c[1]) / 2;
	for (double s = SLIDE; s <= half + EPS; s += SLIDE) {
		for (int sign = 1; sign >= -1; sign -= 2) {
			char tmp[256];

			body_move(i, x ? sign * s : 0, x ? 0 : sign * s);
			if (clear(i, tmp, sizeof tmp)) {
				return 1;
			}
			body_move(i, x ? -sign * s : 0, x ? 0 : -sign * s);
		}
	}
	for (double d = PUSH; d <= FAR_OUT; d += PUSH) {
		char tmp[256];

		body_move(i, wdx[h->way] * PUSH, wdy[h->way] * PUSH);
		tried = d;
		if (clear(i, tmp, sizeof tmp)) {
			return 1;
		}
		(void)body_box(i, c);
		if (onboard && (c[0] > bd.box[2] || c[2] < bd.box[0] ||
				c[1] > bd.box[3] || c[3] < bd.box[1])) {
			break;
		}
	}
	body_move(i, -wdx[h->way] * tried, -wdy[h->way] * tried);
	return 0;
}

// Moves the body to the nearest clear spot out from THING, gap off at
// least, the way said or any.
static int place_near(int i, const struct how *h, char *why, size_t n)
{
	double t[4];
	double c[4];

	if (!thing_box(h->thing, h->nth, t) || !body_box(i, c)) {
		return 0;
	}
	for (double d = h->gap; d <= 30.0; d += PUSH) {
		for (int w = 0; w < 4; w++) {
			int x = w == W_UP || w == W_DOWN;
			double len = x ? (t[2] - t[0] + c[2] - c[0]) / 2 + d :
					 (t[3] - t[1] + c[3] - c[1]) / 2 + d;

			if (h->way != W_NONE && w != h->way) {
				continue;
			}
			for (double a = 0; a <= len; a += PUSH) {
				for (int sign = 1; sign >= (a > 0 ? -1 : 1);
				     sign -= 2) {
					double ox = 0;
					double oy = 0;

					(void)body_box(i, c);
					if (x) {
						ox = (t[0] + t[2]) / 2 +
						     sign * a -
						     (c[0] + c[2]) / 2;
						oy = w == W_UP ?
							     t[3] + d - c[1] :
							     t[1] - d - c[3];
					} else {
						oy = (t[1] + t[3]) / 2 +
						     sign * a -
						     (c[1] + c[3]) / 2;
						ox = w == W_RIGHT ?
							     t[2] + d - c[0] :
							     t[0] - d - c[2];
					}
					body_move(i, ox, oy);
					if (clear(i, why, n)) {
						return 1;
					}
				}
			}
		}
	}
	return 0;
}

// Places the body by its statement; returns 0 if it finds no room.
static int place(int i, const struct how *h)
{
	char why[512] = "";
	long q = i >= 0 ? item[i].part : -1;
	int ok = 0;
	char buf[256];

	if (q >= 0 && h->form == F_FIX) {
		bd.part[q].x = h->dx;
		bd.part[q].y = h->dy;
		bd.part[q].rot = h->rot;
		bd.part[q].bottom = h->bottom;
		bd.part[q].placed = 1;
		if (!clear(i, why, sizeof why)) {
			fault("line %d: %s is fixed on %s", bd.st[h->st].line,
			      part_word((int)q, buf, sizeof buf), why);
		}
		return 1;
	}
	if (i >= 0) {
		set_placed(i, 1);
	}
	if (q >= 0) {
		bd.part[q].x = bd.part[q].y = 0;
		bd.part[q].bottom = 0;
		choose_rot(i, h);
	}
	if (h->form == F_AT) {
		long o = find_part(h->thing);
		double x = 0;
		double y = 0;
		double ax = 0;
		double ay = 0;

		if (o >= 0 && seen((int)o)) {
			part_pt((int)o, h->dx, h->dy, &x, &y);
			if (q >= 0) {
				bd.part[q].rot = (bd.part[o].rot +
						  (h->rot > 0 ? h->rot : 0)) %
						 360;
				bd.part[q].bottom = bd.part[o].bottom;
			}
			anchor(i, h, &ax, &ay);
			body_move(i, x - ax, y - ay);
			ok = clear(i, why, sizeof why);
		}
	} else if (h->form == F_NEAR) {
		ok = place_near(i, h, why, sizeof why);
	} else if (h->form == F_OF || h->form == F_FROM) {
		ok = nominal(i, h) && slide_push(i, h, why, sizeof why);
		if (!ok && !*why) {
			(void)clear(i, why, sizeof why);
		}
	}
	if (!ok) {
		if (i >= 0) {
			set_placed(i, 0);
		}
		fault("line %d: no room for %s; in the way where it asks: %s; it "
		      "is not placed",
		      bd.st[h->st].line,
		      q >= 0 ? part_word((int)q, buf, sizeof buf) :
		      i >= 0 ? kid[item[i].kid].name :
			       G,
		      *why ? why : "nothing it can name");
	}
	return ok;
}

// Whether item i may be placed now: its thing has a place.
static int ready(int i)
{
	const struct how *h = &item[i].how;
	double t[4];
	long tq = h->thing ? thing_part(h->thing) : -1;

	if (h->form == F_FIX) {
		return 1;
	}
	if (h->form == F_NONE || h->form == F_BAD) {
		return 0;
	}
	if (tq >= 0 && of_body(i, (int)tq)) {
		return 0;
	}
	return h->form == F_FROM ? tq >= 0 && seen((int)tq) :
				   thing_box(h->thing, h->nth, t);
}

static const char *item_name(int i)
{
	return item[i].part >= 0 ? bd.part[item[i].part].name :
				   kid[item[i].kid].name;
}

// Finds the root of a round in a frame: its one item no statement
// places, or placed against a thing outside the group.
static void find_root(void)
{
	int gs = placing(G);

	for (int i = 0; i < nitem; i++) {
		const struct how *h = &item[i].how;
		int out = h->form == F_NONE ||
			  (gs < 0 && h->thing && !thing_inside(h->thing));

		if (!out) {
			continue;
		}
		if (root >= 0) {
			fault("%s: %s and %s are both placed against nothing of the "
			      "group: place the second against a part of it, or fix "
			      "a part of it",
			      G, item_name(root), item_name(i));
			continue;
		}
		root = i;
	}
	if (root < 0) {
		fault("%s: no part of it is its root: one must be placed against "
		      "a thing outside it, or by no statement",
		      G);
		stop();
	}
}

// Places the round: its fixed parts, then its items as their things are
// placed, in the order of the source; of a round in a frame, the root at
// the origin first, and at last the round whole by the root's statement
// where its thing stands in the round.
static void place_all(void)
{
	char buf[256];
	int more = 1;

	for (int i = 0; i < nitem; i++) {
		if (item[i].part < 0) {
			set_placed(i, 0);
		}
	}
	struct how gh = read_how(placing(G));

	if (!onboard) {
		find_root();
		set_placed(root, 1);
		if (item[root].part >= 0) {
			struct part *p = &bd.part[item[root].part];
			double ax = 0;
			double ay = 0;

			p->x = p->y = 0;
			p->bottom = 0;
			// A root of no statement turns by the group's.
			choose_rot(root, item[root].how.form == F_NONE &&
							 placing(G) >= 0 ?
						 &gh :
						 &item[root].how);
			if (item[root].how.form == F_AT) {
				long o = find_part(item[root].how.thing);
				int r = item[root].how.rot > 0 ?
						item[root].how.rot :
						0;

				// Turned R from its part, where that part stands.
				if (o >= 0 && bd.part[o].role >= R_FIXED) {
					r += bd.part[o].rot;
					p->bottom = bd.part[o].bottom;
				}
				p->rot = r % 360;
			}
			anchor(root, &item[root].how, &ax, &ay);
			p->x -= ax;
			p->y -= ay;
		}
		item[root].placed = 1;
	}
	while (more) {
		int best = -1;

		more = 0;
		for (int i = 0; i < nitem; i++) {
			if (!item[i].placed && ready(i) &&
			    (best < 0 || item[i].how.st < item[best].how.st)) {
				best = i;
			}
		}
		if (best >= 0) {
			item[best].placed = place(best, &item[best].how) ? 1 :
									   -1;
			more = 1;
		}
	}
	for (int i = 0; i < nitem; i++) {
		const struct how *h = &item[i].how;

		if (item[i].placed) {
			continue;
		}
		set_placed(i, 0);
		if (h->form == F_NONE) {
			fault("%s has no place statement",
			      item[i].part >= 0 ?
				      part_word(item[i].part, buf, sizeof buf) :
				      item_name(i));
		} else if (h->form == F_BAD) {
			fault("line %d: a place statement of no form of pcb(5)",
			      bd.st[h->st].line);
		} else {
			fault("line %d: %s has no place: %s stands nowhere in the "
			      "round (a group not laid out before it, or not placed)",
			      bd.st[h->st].line, item_name(i), h->thing);
		}
	}
	for (int i = 0; i < nitem; i++) {
		int q = item[i].part;

		if (q >= 0 && item[i].placed > 0) {
			bd.part[q].by = part_by(q, part_stmt(q));
		}
	}
	if (!onboard && item[root].how.thing) {
		long rq = anchor_part(-1);
		double x0 = rq >= 0 ? bd.part[rq].x : 0;
		double y0 = rq >= 0 ? bd.part[rq].y : 0;

		onboard = 1;
		if (ready(root) && place(-1, &item[root].how)) {
			return;
		}
		if (rq >= 0) {
			body_move(-1, x0 - bd.part[rq].x, y0 - bd.part[rq].y);
		}
		onboard = 0;
	}
}

// ---- The grid ----------------------------------------------------

// Each cell of a signal layer: the distance from its center to the
// nearest copper (d1, in 0.01 mm to 2.55), the net of it (n1), and to
// the nearest copper of any other net (d2): free to net n for a track
// of half width h where the distance of the copper not n keeps the
// clearance and h and STEP.
static uint32_t field[GL][GW * GH];
static int sig[GL], nsig, grid_of[N_LAYER];
static double gx, gy; // The corner of the grid.
static int nx, ny;
static double reach; // How far a piece is marked round.

#define D1(c) ((c) & 0xffu)
#define D2(c) (((c) >> 8) & 0xffu)
#define N1(c) ((c) >> 16)

static void mark(int g, size_t at, unsigned net, unsigned code)
{
	uint32_t c = field[g][at];
	unsigned d1 = D1(c);
	unsigned d2 = D2(c);
	unsigned n1 = N1(c);

	if (net == n1) {
		d1 = code < d1 ? code : d1;
	} else if (code < d1) {
		d2 = d1 < d2 ? d1 : d2;
		d1 = code;
		n1 = net;
	} else if (code < d2) {
		d2 = code;
	}
	field[g][at] = (uint32_t)(d1 | (d2 << 8) | (n1 << 16));
}

static unsigned code_of(double d)
{
	return d <= 0 ? 0 : d >= 2.55 ? 255 : (unsigned)(d * 100);
}

// Marks a piece, its distance less less, on the grids of its layers.
static void mark_piece(const struct piece *p, double less)
{
	double b[4] = { dmin(p->s[0], p->s[2]) - p->r - reach,
			dmin(p->s[1], p->s[3]) - p->r - reach,
			dmax(p->s[0], p->s[2]) + p->r + reach,
			dmax(p->s[1], p->s[3]) + p->r + reach };
	int i0 = (int)floor((b[0] - gx) / CELL);
	int j0 = (int)floor((b[1] - gy) / CELL);
	int i1 = (int)ceil((b[2] - gx) / CELL);
	int j1 = (int)ceil((b[3] - gy) / CELL);
	unsigned net = p->net >= 0 ? (unsigned)p->net : NONET;

	for (int g = 0; g < nsig; g++) {
		if (!layers_meet(p->layer, sig[g])) {
			continue;
		}
		for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < ny; j++) {
			for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < nx; i++) {
				double d = piece_dist(p, gx + (i + 0.5) * CELL,
						      gy + (j + 0.5) * CELL);

				mark(g, (size_t)j * (size_t)nx + (size_t)i, net,
				     code_of(d - less));
			}
		}
	}
}

static void mark_link(int l)
{
	for (int t = 0; t < bd.ntrack; t++) {
		for (int j = 1; bd.track[t].link == l && j < bd.track[t].n;
		     j++) {
			struct piece p = seg_piece(t, j);

			mark_piece(&p, 0);
		}
	}
	for (int v = 0; v < bd.nvia; v++) {
		if (bd.via[v].link == l) {
			struct piece p = via_piece(v);

			mark_piece(&p, 0);
		}
	}
}

// Whether connection l is copper of the round's view.
static int link_seen(int l)
{
	if (bd.link[l].sec == -2) {
		return 0;
	}
	if (link_kid[l] >= 0) {
		const struct kid *k = &kid[link_kid[l]];

		return k->placed || item_placed(link_kid[l]);
	}
	return bd.link[l].written || onboard;
}

// Lays the grid over the round: the board, or the parts in view and
// MARGIN round them; marks the edge, the pads, the holes' keep-outs and
// the copper.
static void build_grid(void)
{
	double c[4] = { 0, 0, 0, 0 };
	double wmax = bd.viadia;
	int any = 0;

	for (int l = 0; l < bd.nlayer; l++) {
		grid_of[l] = -1;
		if (!bd.plane[l] && nsig < GL) {
			grid_of[l] = nsig;
			sig[nsig++] = l;
		} else if (!bd.plane[l]) {
			fault("%s: more signal layers than %d", G, GL);
			stop();
		}
	}
	for (int k = 0; k < bd.nnet; k++) {
		wmax = dmax(wmax, bd.net[k].width);
	}
	for (int i = 0; i < bd.nst; i++) {
		if (!strcmp(bd.st[i].w[0], "width") && bd.st[i].n == 4) {
			wmax = dmax(wmax, strtod(bd.st[i].w[3], NULL));
		}
	}
	reach = bd.clearance + wmax / 2 + STEP + CELL;
	if (onboard) {
		memcpy(c, bd.box, sizeof c);
	} else {
		for (int q = 0; q < bd.npart; q++) {
			double d[4];

			if (seen(q)) {
				court_box(q, d);
				grow_box(c, d, &any);
			}
		}
		c[0] -= MARGIN;
		c[1] -= MARGIN;
		c[2] += MARGIN;
		c[3] += MARGIN;
	}
	gx = c[0];
	gy = c[1];
	nx = (int)ceil((c[2] - c[0]) / CELL);
	ny = (int)ceil((c[3] - c[1]) / CELL);
	if (nx > GW || ny > GH) {
		fault("%s: the round needs a grid of %d by %d cells (%.1f by %.1f "
		      "mm), more than the %d by %d it has",
		      G, nx, ny, c[2] - c[0], c[3] - c[1], GW, GH);
		stop();
	}
	for (int g = 0; g < nsig; g++) {
		for (size_t i = 0; i < (size_t)nx * (size_t)ny; i++) {
			field[g][i] = 0xffffu | ((uint32_t)FREE << 16);
		}
		for (int j = 0; onboard && j < ny; j++) {
			for (int i = 0; i < nx; i++) {
				double x = gx + (i + 0.5) * CELL;
				double y = gy + (j + 0.5) * CELL;
				double d = dmin(
					dmin(x - bd.box[0], bd.box[2] - x),
					dmin(y - bd.box[1], bd.box[3] - y));

				for (int k = 0; k < bd.ncut; k++) {
					if (x > bd.cut[k][0] - 3 &&
					    x < bd.cut[k][2] + 3 &&
					    y > bd.cut[k][1] - 3 &&
					    y < bd.cut[k][3] + 3) {
						d = dmin(d,
							 box_dist(x, y,
								  bd.cut[k]));
					}
				}
				if (d < 3) {
					mark(g,
					     (size_t)j * (size_t)nx + (size_t)i,
					     EDGE,
					     code_of(d -
						     (bd.edge - bd.clearance)));
				}
			}
		}
	}
	for (int q = 0; q < bd.npart; q++) {
		for (int k = 0; seen(q) && k < bd.part[q].fp->npad; k++) {
			struct piece p = pad_piece(q, k);
			const struct pad *d = &bd.part[q].fp->pad[k];

			mark_piece(&p, 0);
			if (d->hole && d->keep > 0) {
				int outer[2] = { 0, bd.nlayer - 1 };

				p.r = d->keep / 2;
				for (int o = 0; o < 2; o++) {
					p.layer = outer[o];
					mark_piece(&p, -bd.clearance);
				}
			}
		}
	}
	for (int l = 0; l < bd.nlink; l++) {
		if (link_seen(l)) {
			mark_link(l);
		}
	}
}

static size_t cell_at(double x, double y, int *ok)
{
	int i = (int)floor((x - gx) / CELL);
	int j = (int)floor((y - gy) / CELL);

	*ok = i >= 0 && j >= 0 && i < nx && j < ny;
	return *ok ? (size_t)j * (size_t)nx + (size_t)i : 0;
}

// The distance code from the cell to the nearest copper not of net n.
static unsigned other(uint32_t c, unsigned n)
{
	return N1(c) == n ? D2(c) : D1(c);
}

static unsigned need_of(double r)
{
	return (unsigned)ceil((bd.clearance + r) * 100 - EPS);
}

// Whether the segment of net n, half width r, on grid g keeps clear of
// the copper of other nets, but inside the pieces of skip (2 of them).
static int seg_clear(int g, unsigned n, const double s[4], double r,
		     const struct piece *skip)
{
	double len = hypot(s[2] - s[0], s[3] - s[1]);
	int steps = (int)(len / (CELL / 2)) + 1;

	for (int i = 0; i <= steps; i++) {
		double x = s[0] + (s[2] - s[0]) * i / steps;
		double y = s[1] + (s[3] - s[1]) * i / steps;
		int ok = 0;
		size_t at = cell_at(x, y, &ok);

		if (skip && (piece_dist(&skip[0], x, y) <= 0 ||
			     piece_dist(&skip[1], x, y) <= 0)) {
			continue;
		}
		if (!ok || other(field[g][at], n) < need_of(r)) {
			return 0;
		}
	}
	return 1;
}

// ---- What stands in the way, for a fault --------------------------

static void in_the_way(unsigned n, double x, double y, char *buf, size_t len)
{
	double best = INFINITY;
	char t[512];

	(void)snprintf(buf, len, "nothing it can name");
	if (onboard) {
		double d = dmin(dmin(x - bd.box[0], bd.box[2] - x),
				dmin(y - bd.box[1], bd.box[3] - y));

		for (int k = 0; k < bd.ncut; k++) {
			d = dmin(d, box_dist(x, y, bd.cut[k]));
		}
		if (d < bd.edge + 0.5) {
			best = d - bd.edge;
			(void)snprintf(buf, len, "the edge");
		}
	}
	for (int q = 0; q < bd.npart; q++) {
		for (int k = 0; seen(q) && k < bd.part[q].fp->npad; k++) {
			struct piece p = pad_piece(q, k);
			double d = piece_dist(&p, x, y);

			if ((unsigned)(p.net >= 0 ? p.net : (int)NONET) != n &&
			    d < best) {
				best = d;
				(void)snprintf(buf, len, "pad %s%s",
					       pad_key(q, k, t, sizeof t),
					       bd.part[q].role >= R_FIXED ?
						       ", fixed or locked" :
						       "");
			}
		}
	}
	for (int i = 0; i < bd.ntrack + bd.nvia; i++) {
		struct piece p = i < bd.ntrack ? seg_piece(i, 1) :
						 via_piece(i - bd.ntrack);
		int l = p.link;

		for (int j = 1; i < bd.ntrack && j < bd.track[i].n; j++) {
			struct piece o = seg_piece(i, j);

			if (piece_dist(&o, x, y) < piece_dist(&p, x, y)) {
				p = o;
			}
		}
		if ((unsigned)p.net != n && link_seen(l) &&
		    piece_dist(&p, x, y) < best) {
			best = piece_dist(&p, x, y);
			(void)snprintf(buf, len, "a %s of %s%s%s",
				       i < bd.ntrack ? "track" : "via",
				       bd.net[p.net].name,
				       bd.link[l].sec >= 0 ? " locked in " : "",
				       bd.link[l].sec >= 0 ?
					       bd.sec[bd.link[l].sec].name :
					       "");
		}
	}
}

// ---- The boxes closed to a net: pass and clear --------------------

static double closed[BOXES][4];
static int closed_line[BOXES], nclosed;

static void close_box(const double c[4], int line)
{
	if (nclosed < BOXES) {
		memcpy(closed[nclosed], c, sizeof closed[0]);
		closed_line[nclosed++] = line;
	}
}

// The boxes closed to net n on layer l, grown by r: of pass NET WAY of
// THING [to THING2], the strip from THING's box away from WAY to the
// edge or THING2; of clear PART|GROUP, the courtyards of parts on l
// with no pad of n.
static void closed_for(unsigned n, int l, double r)
{
	nclosed = 0;
	for (int i = 0; i < bd.nst; i++) {
		const struct stmt *st = &bd.st[i];
		double c[4];
		double t[4];

		if (!strcmp(st->w[0], "pass") && st->n >= 5 &&
		    find_net(st->w[1]) == (long)n &&
		    way_of(st->w[2]) != W_NONE &&
		    thing_box(st->w[4],
			      st->n > 5 && isdigit((unsigned char)*st->w[5]) ?
				      st->w[5] :
				      NULL,
			      c)) {
			int w = (way_of(st->w[2]) + 2) % 4;
			int to = st->n >= 7 && !strcmp(st->w[st->n - 2], "to");
			double far = 1e4;

			if (to && thing_box(st->w[st->n - 1], NULL, t)) {
				far = w == W_RIGHT ? t[0] - c[2] :
				      w == W_LEFT  ? c[0] - t[2] :
				      w == W_UP	   ? t[1] - c[3] :
						     c[1] - t[3];
			}
			if (w == W_RIGHT) {
				c[0] = c[2];
				c[2] += far;
			} else if (w == W_LEFT) {
				c[2] = c[0];
				c[0] -= far;
			} else if (w == W_UP) {
				c[1] = c[3];
				c[3] += far;
			} else {
				c[3] = c[1];
				c[1] -= far;
			}
			c[0] -= r;
			c[1] -= r;
			c[2] += r;
			c[3] += r;
			close_box(c, st->line);
		} else if (!strcmp(st->w[0], "clear") && st->n == 2) {
			for (int q = 0; q < bd.npart; q++) {
				int mine = 0;

				if (!seen(q) ||
				    !in_group(bd.part[q].name, st->w[1]) ||
				    (bd.part[q].bottom ? bd.nlayer - 1 : 0) !=
					    l) {
					continue;
				}
				for (int k = 0; k < bd.part[q].fp->npad; k++) {
					mine |= bd.part[q].net[k] == (int)n;
				}
				if (!mine) {
					court_box(q, c);
					c[0] -= r;
					c[1] -= r;
					c[2] += r;
					c[3] += r;
					close_box(c, st->line);
				}
			}
		}
	}
}

static int closed_at(double x, double y)
{
	for (int i = 0; i < nclosed; i++) {
		if (x > closed[i][0] && x < closed[i][2] && y > closed[i][1] &&
		    y < closed[i][3]) {
			return closed_line[i];
		}
	}
	return 0;
}

// ---- The nodes of a net: its pads in the round --------------------

static int node_part[NODES], node_pad[NODES], uf[NODES], nnode;
static int node_via[NODES]; // The connection of a node's via, or -1.
static int node_failed[NODES];
static char node_key[NODES][160];
static int cur_net = -1;

static int find(int i)
{
	while (uf[i] != i) {
		i = uf[i] = uf[uf[i]];
	}
	return i;
}

static void unite(int a, int c)
{
	a = find(a);
	c = find(c);
	if (a != c) {
		uf[a < c ? c : a] = a < c ? a : c;
	}
}

static int node_of_key(const char *key)
{
	for (int i = 0; i < nnode; i++) {
		if (!strcmp(node_key[i], key)) {
			return i;
		}
	}
	return -1;
}

// Takes the nodes of net n: the pads in view of parts not locked, joined
// as the copper in view joins them.
static void take_net(int n)
{
	const struct net *t = &bd.net[n];

	cur_net = n;
	nnode = 0;
	for (int j = 0; j < t->nend && nnode < NODES; j++) {
		int q = t->part[j];

		if (!seen(q) || bd.part[q].role == R_LOCKED) {
			continue;
		}
		node_part[nnode] = q;
		node_pad[nnode] = t->pad[j];
		node_via[nnode] = -1;
		node_failed[nnode] = 0;
		(void)pad_key(q, t->pad[j], node_key[nnode],
			      sizeof node_key[0]);
		uf[nnode] = nnode;
		for (int i = 0; i < nnode; i++) {
			if (node_part[i] == q &&
			    !strcmp(bd.part[q].fp->pad[node_pad[i]].name,
				    bd.part[q].fp->pad[t->pad[j]].name)) {
				unite(i, nnode);
			}
		}
		nnode++;
	}
	for (int l = 0; l < bd.nlink; l++) {
		const struct link *c = &bd.link[l];
		int a = c->net == n && link_seen(l) ? node_of_key(c->a) : -1;
		int b = a >= 0 ? node_of_key(c->b) : -1;

		if (b >= 0) {
			unite(a, b);
		}
		if (a >= 0 && !strcmp(c->b, "via")) {
			node_via[a] = l;
		}
	}
}

// The deepest group of a part, into buf.
static const char *deepest(int q, char *buf, size_t n)
{
	const char *name = bd.part[q].name;
	const char *last = strrchr(name, '.');

	if (!last || last == strchr(name, '.') || (size_t)(last - name) >= n) {
		return "board";
	}
	memcpy(buf, name, (size_t)(last - name));
	buf[last - name] = 0;
	return buf;
}

// The group round a group, into the same buf.
static const char *parent(char *g)
{
	char *last = strrchr(g, '.');

	if (!strcmp(g, "board") || !last || last == strchr(g, '.')) {
		return "board";
	}
	*last = 0;
	return g;
}

// The smallest group holding groups a and c.
static const char *common(const char *a, const char *c, char *buf, size_t n)
{
	size_t i = 0;
	size_t cut = 0;

	if (!strcmp(a, "board") || !strcmp(c, "board")) {
		return "board";
	}
	for (; a[i] && a[i] == c[i]; i++) {
		cut = a[i] == '.' ? i : cut;
	}
	if ((!a[i] && (c[i] == '.' || !c[i])) || (!c[i] && a[i] == '.')) {
		cut = i;
	}
	if (!cut || cut >= n || !strchr(a, '.') ||
	    strchr(a, '.') - a >= (long)cut) {
		return "board";
	}
	memcpy(buf, a, cut);
	buf[cut] = 0;
	return buf;
}

// Whether the connection of nodes i and j is the round's: the smallest
// group holding both pads is its group; a part fixed outside counts as
// in every round on the board, so one to it is of the first round on
// the board round the other pad's group.
static int ours(int i, int j)
{
	char a[1024];
	char c[1024];
	char m[1024];
	int fi = bd.part[node_part[i]].role == R_FIXED;
	int fj = bd.part[node_part[j]].role == R_FIXED;
	const char *ga = deepest(node_part[i], a, sizeof a);
	const char *gc = deepest(node_part[j], c, sizeof c);

	if (fi != fj) {
		const char *g = fi ? gc : ga;

		while (strcmp(g, G) != 0 && strcmp(g, "board") != 0) {
			long s = find_sec(g);

			if (s >= 0 && s < nprev && bd.sec[s].onboard) {
				return 0;
			}
			g = parent(fi ? c : a);
		}
		return !strcmp(g, G);
	}
	return !strcmp(common(ga, gc, m, sizeof m), G);
}

// ---- The search ----------------------------------------------------

static uint32_t cost[GW * GH];
static uint8_t from[GW * GH]; // 0 unseen, else 1 + the way in; 0x80 done.
// The open list: a bucket a key, each a list of cells, in a pool of
// HEAP entries a search; the least key not empty is taken first.
enum { BUCKETS = 1 << 18 };
static uint32_t bucket[BUCKETS], heap_key[HEAP], heap_cell[HEAP],
	heap_next[HEAP];
static uint32_t low; // No bucket below it holds a cell.
static int nheap, nopen;
static uint32_t touched[TOUCH];
static int ntouch;
static const int sdx[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
static const int sdy[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };

static void push(uint32_t key, uint32_t cell)
{
	uint32_t b = key % BUCKETS;

	heap_key[nheap] = key;
	heap_cell[nheap] = cell;
	heap_next[nheap] = bucket[b];
	bucket[b] = (uint32_t)nheap + 1;
	nheap++;
	nopen++;
	low = key < low ? key : low;
}

static uint32_t pop(void)
{
	uint32_t e = 0;

	while (!bucket[low % BUCKETS]) {
		low++;
	}
	e = bucket[low % BUCKETS] - 1;
	bucket[low % BUCKETS] = heap_next[e];
	nopen--;
	return heap_cell[e];
}

static uint32_t octile(int i, int j, int ti, int tj)
{
	int dx = abs(i - ti);
	int dy = abs(j - tj);

	return (uint32_t)(10 * (dx > dy ? dx : dy) + 4 * (dx < dy ? dx : dy));
}

// A search: of net n, half width r, on grid g, from (sx, sy) toward
// (tx, ty); to the copper of another group of the net's pads it may
// join (to < 0), or to the pad or via of node to alone.
struct search {
	unsigned n;
	int g, start, to, hit_node, hit_link, lone;
	double r, sx, sy, tx, ty, ex, ey, stuck[2];
};

// The point a track ends at on piece t of the copper (a track, or past
// the tracks a via): the via's center, or the point of the track's line
// nearest (x, y).
static void end_on(int t, double x, double y, double *ex, double *ey)
{
	double best = INFINITY;

	if (t >= bd.ntrack) {
		*ex = bd.via[t - bd.ntrack].x;
		*ey = bd.via[t - bd.ntrack].y;
		return;
	}
	for (int j = 1; j < bd.track[t].n; j++) {
		const double *s = bd.track[t].xy + 2 * (j - 1);
		double dx = s[2] - s[0];
		double dy = s[3] - s[1];
		double l = dx * dx + dy * dy;
		double u = l > 0 ? dmax(0, dmin(1, ((x - s[0]) * dx +
						    (y - s[1]) * dy) /
							   l)) :
				   0;

		if (hypot(s[0] + u * dx - x, s[1] + u * dy - y) < best) {
			best = hypot(s[0] + u * dx - x, s[1] + u * dy - y);
			*ex = s[0] + u * dx;
			*ey = s[1] + u * dy;
		}
	}
}

// What of the net's copper of node groups other than the start's the
// point (x, y) on grid layer l is in: its node, and the connection of a
// track or via (or -1 for a pad).
static int copper_at(struct search *s, double x, double y, int *link)
{
	int l = sig[s->g];

	*link = -1;
	for (int i = 0; i < nnode; i++) {
		struct piece p = pad_piece(node_part[i], node_pad[i]);

		if (layers_meet(p.layer, l) && piece_dist(&p, x, y) <= 0 &&
		    (s->to < 0 ?
			     find(i) != find(s->start) && ours(s->start, i) :
			     find(i) == find(s->to))) {
			return i;
		}
	}
	for (int t = 0; t < bd.ntrack + bd.nvia; t++) {
		int c = t < bd.ntrack ? bd.track[t].link :
					bd.via[t - bd.ntrack].link;
		int a = bd.link[c].net == cur_net && link_seen(c) ?
				node_of_key(bd.link[c].a) :
				-1;
		int in = 0;

		if (a < 0 || (t < bd.ntrack && bd.track[t].layer != l) ||
		    (s->to < 0 ?
			     find(a) == find(s->start) || !ours(s->start, a) :
			     find(a) != find(s->to) || t < bd.ntrack)) {
			continue;
		}
		if (t >= bd.ntrack) {
			struct piece p = via_piece(t - bd.ntrack);

			in = piece_dist(&p, x, y) <= 0;
		}
		for (int j = 1; t < bd.ntrack && !in && j < bd.track[t].n;
		     j++) {
			struct piece p = seg_piece(t, j);

			in = piece_dist(&p, x, y) <= 0;
		}
		if (in) {
			*link = c;
			end_on(t, x, y, &s->ex, &s->ey);
			return a;
		}
	}
	return -1;
}

static void reset_search(void)
{
	for (int i = 0; i < ntouch; i++) {
		from[touched[i]] = 0;
	}
	ntouch = 0;
	for (int e = 0; e < nheap; e++) {
		bucket[heap_key[e] % BUCKETS] = 0;
	}
	nopen = 0;
	nheap = 0;
	low = UINT32_MAX;
}

static double cx(uint32_t c)
{
	return gx + ((int)(c % (uint32_t)nx) + 0.5) * CELL;
}

static double cy(uint32_t c)
{
	return gy + ((int)(c / (uint32_t)nx) + 0.5) * CELL;
}

// Whether the target of the search is walled in from its start: the
// cells it reaches, WALL at most, flooded first, hold no way out.
static int walled(const struct search *s, uint32_t sc, unsigned need)
{
	int ok = 0;
	uint32_t tc = (uint32_t)cell_at(s->tx, s->ty, &ok);

	for (int head = 0; ok && head <= ntouch; head++) {
		uint32_t c = head ? touched[head - 1] : tc;

		if (ntouch > WALL || c == sc) {
			return 0;
		}
		for (int d = 0; d < 8; d++) {
			int ni = (int)(c % (uint32_t)nx) + sdx[d];
			int nj = (int)(c / (uint32_t)nx) + sdy[d];
			uint32_t nc =
				(uint32_t)nj * (uint32_t)nx + (uint32_t)ni;

			if (ni < 0 || nj < 0 || ni >= nx || nj >= ny ||
			    from[nc] || other(field[s->g][nc], s->n) < need ||
			    (nclosed && closed_at(cx(nc), cy(nc)))) {
				continue;
			}
			from[nc] = 0x40;
			touched[ntouch++] = nc;
		}
	}
	return ok;
}

// The way of the search, as points from its start to its end, into xy
// (room for m points); returns how many, 0 for no way.
static int search(struct search *s, double *xy, int m)
{
	int ok = 0;
	size_t sc = cell_at(s->sx, s->sy, &ok);
	int ti = (int)floor((s->tx - gx) / CELL);
	int tj = (int)floor((s->ty - gy) / CELL);
	unsigned need = need_of(s->r + STEP);
	uint32_t best = UINT32_MAX;
	long goal = -1;
	int steps = 0;

	reset_search();
	s->stuck[0] = s->tx;
	s->stuck[1] = s->ty;
	if (!ok || (s->lone && walled(s, (uint32_t)sc, need))) {
		reset_search();
		return 0;
	}
	reset_search();
	s->stuck[0] = s->sx;
	s->stuck[1] = s->sy;
	cost[sc] = 0;
	from[sc] = 9;
	touched[ntouch++] = (uint32_t)sc;
	push(octile((int)(sc % (size_t)nx), (int)(sc / (size_t)nx), ti, tj),
	     (uint32_t)sc);
	while (nopen && goal < 0) {
		uint32_t c = pop();
		int i = (int)(c % (uint32_t)nx);
		int j = (int)(c / (uint32_t)nx);
		uint32_t h = octile(i, j, ti, tj);
		int in = (from[c] & 0x7f) - 1;

		if (from[c] & 0x80) {
			continue;
		}
		from[c] |= 0x80;
		if (h < best) {
			best = h;
			s->stuck[0] = cx(c);
			s->stuck[1] = cy(c);
		}
		if (++steps % 4096 == 0 && late()) {
			break;
		}
		for (int d = 0; d < 8; d++) {
			int ni = i + sdx[d];
			int nj = j + sdy[d];
			uint32_t nc =
				(uint32_t)nj * (uint32_t)nx + (uint32_t)ni;
			uint32_t f = 0;
			uint32_t g = 0;
			int link = -1;
			int node = -1;
			uint32_t cell = 0;

			if (ni < 0 || nj < 0 || ni >= nx || nj >= ny ||
			    (from[nc] & 0x80)) {
				continue;
			}
			cell = field[s->g][nc];
			if (other(cell, s->n) < need) {
				continue;
			}
			if (N1(cell) == s->n && D1(cell) == 0) {
				node = copper_at(s, cx(nc), cy(nc), &link);
			} else if ((nclosed && closed_at(cx(nc), cy(nc)))) {
				continue;
			}
			g = cost[c] + (d % 2 ? 14u : 10u) +
			    (in >= 0 && in < 8 && in != d ? 3u : 0u);
			if (from[nc] && cost[nc] <= g) {
				continue;
			}
			if (!from[nc]) {
				if (ntouch >= TOUCH || nheap >= HEAP) {
					fault("net %s: a search past %d cells",
					      bd.net[s->n].name, TOUCH);
					return 0;
				}
				touched[ntouch++] = nc;
			}
			cost[nc] = g;
			from[nc] = (uint8_t)(d + 1);
			f = g + 3 * octile(ni, nj, ti, tj) / 2;
			if (node >= 0) {
				goal = nc;
				s->hit_node = node;
				s->hit_link = link;
				break;
			}
			push(f, nc);
		}
	}
	if (goal < 0) {
		return 0;
	}
	// Back from the goal, a point at each turn.
	{
		int n = 0;
		uint32_t c = (uint32_t)goal;
		int last = -1;
		double tmp[2 * 4096];

		while (c != sc && n < 4094) {
			int d = (from[c] & 0x7f) - 1;

			if (d != last) {
				tmp[2 * n] = cx(c);
				tmp[2 * n + 1] = cy(c);
				n++;
			}
			last = d;
			c = (uint32_t)((int)c - sdy[d] * nx - sdx[d]);
		}
		tmp[2 * n] = cx(c);
		tmp[2 * n + 1] = cy(c);
		n++;
		if (n + 3 > m) {
			return 0;
		}
		xy[0] = s->sx;
		xy[1] = s->sy;
		for (int k = 0; k < n; k++) {
			xy[2 + 2 * k] = tmp[2 * (n - 1 - k)];
			xy[3 + 2 * k] = tmp[2 * (n - 1 - k) + 1];
		}
		if (s->hit_link >= 0) {
			xy[2 * (n + 1)] = s->ex;
			xy[2 * (n + 1) + 1] = s->ey;
			n++;
		}
		return n + 1;
	}
}

// ---- Regions of planes ---------------------------------------------

// The boxes of the regions whose things all stand in the round.
static void take_regions(void)
{
	for (int i = 0; i < bd.nregion; i++) {
		struct region *r = &bd.region[i];
		const struct stmt *st = &bd.st[r->st];
		int any = 0;
		int all = st->n > 5 && !strcmp(st->w[4], "over");

		if (st->n == 4) {
			r->known = 1;
			continue;
		}
		for (int k = 5; all && k < st->n; k++) {
			double c[4];

			all = thing_box(st->w[k], NULL, c);
			if (all) {
				grow_box(r->box, c, &any);
			}
		}
		r->known = all ? 2 : 0;
		for (int j = 0; all && j < 4; j++) {
			r->box[j] += j < 2 ? -bd.margin : bd.margin;
		}
	}
}

// Whether the region holds the disk (x, y, rad): in its box, out of
// the boxes of the regions of other nets before it on its layer, grown
// by ZONEGAP; a region unknown holds anything.
static int region_holds(int i, double x, double y, double rad)
{
	const struct region *r = &bd.region[i];

	if (r->known != 2) {
		return 1;
	}
	if (x - rad < r->box[0] || x + rad > r->box[2] || y - rad < r->box[1] ||
	    y + rad > r->box[3]) {
		return 0;
	}
	for (int j = 0; j < i; j++) {
		const struct region *o = &bd.region[j];

		if (o->known == 2 && o->layer == r->layer && o->net != r->net &&
		    box_dist(x, y, o->box) < ZONEGAP + rad) {
			return 0;
		}
	}
	return 1;
}

// Whether a via of net n at (x, y) joins its plane, or the pad on layer
// l (>= 0) is in its pour.
static int in_plane(int n, int l, double x, double y, double rad)
{
	for (int i = 0; i < bd.nregion; i++) {
		if (bd.region[i].net == n &&
		    (l < 0 || bd.region[i].layer == l) &&
		    (l < 0 || bd.region[i].known) &&
		    region_holds(i, x, y, rad)) {
			return 1;
		}
	}
	return 0;
}

// ---- Vias ----------------------------------------------------------

// The via statement of pad k of part q, or -1.
static int via_stmt(int q, int k)
{
	for (int i = 0; i < bd.nst; i++) {
		const struct stmt *st = &bd.st[i];
		int pq = 0;
		int pk = 0;

		if (!strcmp(st->w[0], "via") && st->n >= 3 &&
		    find_pin(st->w[1], &pq, &pk) && pq == q &&
		    (strchr(st->w[1], '/') ?
			     pk == k :
			     !strcmp(bd.part[q].fp->pad[pk].name,
				     bd.part[q].fp->pad[k].name))) {
			return i;
		}
	}
	return -1;
}

// Whether a via of net n at (x, y), its neck from pad piece p of width
// nw, keeps the rules: the clearance from other nets on every signal
// layer and the edge, rule drillgap from every drill, the via gap from
// the pads of its net soldered, the keep-outs of the holes.
// Whether piece p of copper keeps the clearance from the pads and copper
// in view of other nets, by their shapes, and the edge on the board;
// what it comes too near goes to why.
static int exact_clear(const struct piece *p, char *why, size_t n)
{
	char t[160];

	if (onboard) {
		struct piece e = *p;

		for (int j = 0; j < 4; j += 2) {
			if (p->s[j] - p->r < bd.box[0] + bd.edge - EPS ||
			    p->s[j] + p->r > bd.box[2] - bd.edge + EPS ||
			    p->s[j + 1] - p->r < bd.box[1] + bd.edge - EPS ||
			    p->s[j + 1] + p->r > bd.box[3] - bd.edge + EPS) {
				(void)snprintf(why ? why : t,
					       why ? n : sizeof t, "the edge");
				return 0;
			}
		}
		for (int k = 0; k < bd.ncut; k++) {
			struct piece cp = e;

			cp.box = 1;
			memcpy(cp.s, bd.cut[k], sizeof cp.s);
			if (piece_gap(p, &cp) < bd.edge - EPS) {
				(void)snprintf(why ? why : t,
					       why ? n : sizeof t, "a cutout");
				return 0;
			}
		}
	}
	for (int q = 0; q < bd.npart; q++) {
		for (int k = 0; seen(q) && k < bd.part[q].fp->npad; k++) {
			struct piece o = pad_piece(q, k);

			if (o.net != p->net && layers_meet(o.layer, p->layer) &&
			    piece_gap(p, &o) < bd.clearance - EPS) {
				if (why) {
					(void)snprintf(why, n, "pad %s",
						       pad_key(q, k, t,
							       sizeof t));
				}
				return 0;
			}
		}
	}
	for (int l = 0; l < bd.nlink; l++) {
		struct piece *c = lp;
		int m = link_seen(l) && bd.link[l].net != p->net ?
				link_pieces(l, c, NP) :
				0;

		for (int j = 0; j < m; j++) {
			if (layers_meet(c[j].layer, p->layer) &&
			    piece_gap(p, &c[j]) < bd.clearance - EPS) {
				if (why) {
					(void)snprintf(
						why, n, "a %s of %s%s%s",
						c[j].via ? "via" : "track",
						bd.net[c[j].net].name,
						bd.link[l].sec >= 0 ?
							" locked in " :
							"",
						bd.link[l].sec >= 0 ?
							bd.sec[bd.link[l].sec]
								.name :
							"");
				}
				return 0;
			}
		}
	}
	return 1;
}

static int via_ok(unsigned n, double x, double y, const struct piece *p,
		  double nw)
{
	double r = bd.viadia / 2;
	int ok = 0;
	size_t at = cell_at(x, y, &ok);
	struct piece skip[2];
	double s[4] = { (p->s[0] + p->s[2]) / 2, (p->s[1] + p->s[3]) / 2, x,
			y };

	// The grid rejects what is surely too near; the shapes judge the rest.
	for (int g = 0; ok && g < nsig; g++) {
		ok = other(field[g][at], n) + 2 >= need_of(r);
	}
	for (int v = 0; ok && v < bd.nvia; v++) {
		const struct via *o = &bd.via[v];

		ok = !link_seen(o->link) ||
		     hypot(o->x - x, o->y - y) - o->drill / 2 - bd.drill / 2 >=
			     bd.drillgap;
	}
	for (int q = 0; ok && q < bd.npart; q++) {
		for (int k = 0; seen(q) && ok && k < bd.part[q].fp->npad; k++) {
			const struct pad *d = &bd.part[q].fp->pad[k];
			struct piece o = pad_piece(q, k);
			double dist = piece_dist(&o, x, y);

			if (d->hole) {
				ok = dist + o.r - d->drill / 2 - bd.drill / 2 >=
					     bd.drillgap &&
				     dist + o.r >= d->keep / 2 + r;
			}
			if (ok && o.net == (int)n && !d->nopaste) {
				ok = dist - r >= bd.viagap - EPS;
			}
		}
	}
	(void)skip;
	if (ok) {
		struct piece v = *p;
		struct piece neck = *p;

		memset(&v, 0, sizeof v);
		v.layer = -1;
		v.net = (int)n;
		v.link = 0;
		v.via = 1;
		v.s[0] = v.s[2] = x;
		v.s[1] = v.s[3] = y;
		v.r = r;
		neck.box = 0;
		neck.link = 0;
		memcpy(neck.s, s, sizeof s);
		neck.r = nw / 2;
		ok = exact_clear(&v, NULL, 0) &&
		     (p->layer < 0 || exact_clear(&neck, NULL, 0));
	}
	return ok;
}

// The width of the copper between pads keys a and c of net n: of width
// PIN PIN W naming them, else the net's.
static double width_of(int n, const char *a, const char *c)
{
	double w = bd.net[n].width;
	char k1[160];
	char k2[160];

	for (int i = 0; i < bd.nst; i++) {
		const struct stmt *st = &bd.st[i];
		int q = 0;
		int k = 0;

		if (strcmp(st->w[0], "width") != 0 || st->n != 4) {
			continue;
		}
		k1[0] = k2[0] = 0;
		if (find_pin(st->w[1], &q, &k)) {
			(void)pad_key(q, k, k1, sizeof k1);
		}
		if (find_pin(st->w[2], &q, &k)) {
			(void)pad_key(q, k, k2, sizeof k2);
		}
		if ((!strcmp(k1, a) && !strcmp(k2, c)) ||
		    (!strcmp(k1, c) && !strcmp(k2, a))) {
			w = strtod(st->w[3], NULL);
		}
	}
	return w;
}

static double neck_of(int q, int k, int n)
{
	const struct pad *d = &bd.part[q].fp->pad[k];

	return dmin(bd.net[n].width, dmin(d->w, d->h));
}

// Gives node i its via by the rule: straight out of the pad, away from
// its part's middle, from the via gap off its edge to VIA_FAR in steps
// of a cell, then the other ways, then the diagonals; or as its via
// statement says.  Returns its connection, or -1.
static int make_via(int i)
{
	int q = node_part[i];
	int k = node_pad[i];
	int n = cur_net;
	int vs = via_stmt(q, k);
	struct piece p = pad_piece(q, k);
	struct spot s;
	double c[4];
	double nw = neck_of(q, k, n);
	double ox = 0;
	double oy = 0;
	int ways[8][2];
	int nw8 = 0;
	int only = -1;
	double dist = -1;
	char buf[512];

	if (node_via[i] >= 0) {
		return node_via[i];
	}
	spot(q, k, &s);
	court_box(q, c);
	ox = s.x - (c[0] + c[2]) / 2;
	oy = s.y - (c[1] + c[3]) / 2;
	if (vs >= 0) {
		const struct stmt *st = &bd.st[vs];

		if (!strcmp(st->w[2], "by")) {
			return -1;
		}
		if (!strcmp(st->w[2], "at") && st->n == 7) {
			long o = find_part(st->w[6]);
			double x = 0;
			double y = 0;

			if (o < 0 || !seen((int)o)) {
				fault("line %d: via at: %s has no place",
				      st->line, st->w[6]);
				return -1;
			}
			part_pt((int)o, strtod(st->w[3], NULL),
				strtod(st->w[4], NULL), &x, &y);
			if (!via_ok((unsigned)n, x, y, &p, nw)) {
				in_the_way((unsigned)n, x, y, buf, sizeof buf);
				fault("line %d: no room for the via of %s at %.3f %.3f; in "
				      "the way: %s",
				      st->line, node_key[i], x, y, buf);
				return -1;
			}
			ox = x - s.x;
			oy = y - s.y;
			dist = hypot(ox, oy);
		} else {
			only = way_of(st->w[2]);
			dist = st->n >= 4 ? strtod(st->w[3], NULL) : -1;
		}
	}
	{
		int dx = 0;
		int dy = 0;
		int along = s.w >= 2 * s.h || s.h >= 2 * s.w ?
				    s.w > s.h :
				    fabs(ox) >= fabs(oy);

		dx = along ? (ox >= 0 ? 1 : -1) : 0;
		dy = along ? 0 : (oy >= 0 ? 1 : -1);
		if (only >= 0) {
			dx = wdx[only];
			dy = wdy[only];
		}
		ways[nw8][0] = dx;
		ways[nw8++][1] = dy;
		if (only < 0 && dist < 0) {
			int rest[7][2] = { { -dy, dx },	 { dy, -dx },
					   { -dx, -dy }, { 1, 1 },
					   { -1, 1 },	 { -1, -1 },
					   { 1, -1 } };

			for (int w = 0; w < 7; w++) {
				ways[nw8][0] = rest[w][0];
				ways[nw8++][1] = rest[w][1];
			}
		}
	}
	for (int w = 0;
	     w < nw8 || (dist >= 0 && vs >= 0 && !strcmp(bd.st[vs].w[2], "at"));
	     w++) {
		double ux = ways[w][0] / hypot(ways[w][0], ways[w][1]);
		double uy = ways[w][1] / hypot(ways[w][0], ways[w][1]);
		double d0 = fabs(ux) * s.w / 2 + fabs(uy) * s.h / 2 +
			    bd.viagap + bd.viadia / 2;
		int exact = vs >= 0 && !strcmp(bd.st[vs].w[2], "at");

		for (double d = dist >= 0 ? dist : d0;
		     d <= (dist >= 0 ? dist : dmax(VIA_FAR, d0 + 1)) + EPS;
		     d += CELL) {
			double x = exact ? s.x + ox : s.x + ux * d;
			double y = exact ? s.y + oy : s.y + uy * d;

			if (exact || via_ok((unsigned)n, x, y, &p, nw)) {
				double xy[4] = { s.x, s.y, x, y };
				int l = add_link(n, node_key[i], "via", nw);

				if (p.layer >= 0 && (x != s.x || y != s.y)) {
					add_track(l, p.layer, nw, xy, 2);
				}
				add_via(l, x, y);
				mark_link(l);
				node_via[i] = l;
				if (bd.net[n].plane >= 0 &&
				    !in_plane(n, -1, x, y, bd.viadia / 2)) {
					fault("net %s: the via of %s at %.3f %.3f stands in no "
					      "region of its plane; name a thing there in its "
					      "layer statement, or turn the via: via PIN WAY",
					      bd.net[n].name, node_key[i], x,
					      y);
				}
				return l;
			}
		}
		if (exact) {
			break;
		}
	}
	{
		double x = s.x +
			   ways[0][0] * (s.w / 2 + bd.viagap + bd.viadia / 2);
		double y = s.y +
			   ways[0][1] * (s.h / 2 + bd.viagap + bd.viadia / 2);

		in_the_way((unsigned)n, x, y, buf, sizeof buf);
		fault("net %s: no room for the via of %s; in the way %s of the pad: "
		      "%s; try: via %s WAY, or move the part",
		      bd.net[n].name, node_key[i],
		      ways[0][0] > 0 ? "right" :
		      ways[0][0] < 0 ? "left" :
		      ways[0][1] > 0 ? "up" :
				       "down",
		      buf, node_key[i]);
	}
	return -1;
}

// Whether pad k of part q needs no via to its plane: a hole, a pad in
// its pour, a pin a via by statement or the first pin of an on
// statement joins by a track.
static int no_via(int q, int k)
{
	struct spot s;
	int vs = via_stmt(q, k);
	char key[160];

	spot(q, k, &s);
	if (s.layer < 0 || in_plane(bd.part[q].net[k], s.layer, s.x, s.y, 0) ||
	    (vs >= 0 && !strcmp(bd.st[vs].w[2], "by"))) {
		return 1;
	}
	(void)pad_key(q, k, key, sizeof key);
	for (int i = 0; i < bd.nst; i++) {
		const struct stmt *st = &bd.st[i];
		int pq = 0;
		int pk = 0;

		if (!strcmp(st->w[0], "on") && st->n == 4 &&
		    find_pin(st->w[2], &pq, &pk) && pq == q &&
		    !strcmp(bd.part[q].fp->pad[pk].name,
			    bd.part[q].fp->pad[k].name)) {
			return 1;
		}
	}
	return 0;
}

// ---- Connections ---------------------------------------------------

// The layer of the connection from node i to j: of on LAYER PIN PIN
// naming them, else of on LAYER NET, else of i's pad (a hole: j's;
// both: the top); a plane runs it on the top.
static int conn_layer(int i, int j)
{
	struct spot a;
	struct spot c;
	int l = -1;

	for (int s = 0; s < bd.nst; s++) {
		const struct stmt *st = &bd.st[s];
		int q1 = 0;
		int k1 = 0;
		int q2 = 0;
		int k2 = 0;

		if (strcmp(st->w[0], "on") != 0) {
			continue;
		}
		if (st->n == 3 && find_net(st->w[2]) == cur_net && l < 0) {
			l = find_layer(st->w[1]);
		}
		if (st->n == 4 && find_pin(st->w[2], &q1, &k1) &&
		    find_pin(st->w[3], &q2, &k2)) {
			int hit = (q1 == node_part[i] && q2 == node_part[j]) ||
				  (q2 == node_part[i] && q1 == node_part[j]);

			if (hit) {
				return find_layer(st->w[1]) >= 0 &&
						       !bd.plane[find_layer(
							       st->w[1])] ?
					       find_layer(st->w[1]) :
					       0;
			}
		}
	}
	if (l < 0) {
		spot(node_part[i], node_pad[i], &a);
		spot(node_part[j], node_pad[j], &c);
		l = a.layer >= 0 ? a.layer : c.layer >= 0 ? c.layer : 0;
	}
	return l >= 0 && !bd.plane[l] ? l : 0;
}

// Takes out of the way of n points the short jogs of the grid: a point
// of a piece under three cells goes where the line past it keeps clear.
static int smooth(int g, double *xy, int n, double r, int a, int b)
{
	struct piece skip[2] = { pad_piece(node_part[a], node_pad[a]),
				 pad_piece(node_part[b], node_pad[b]) };

	for (int i = 1; i + 1 < n;) {
		double s[4] = { xy[2 * i - 2], xy[2 * i - 1], xy[2 * i + 2],
				xy[2 * i + 3] };
		double l0 = hypot(xy[2 * i] - s[0], xy[2 * i + 1] - s[1]);
		double l1 = hypot(xy[2 * i] - s[2], xy[2 * i + 1] - s[3]);

		if ((l0 < 3 * CELL || l1 < 3 * CELL) &&
		    seg_clear(g, (unsigned)cur_net, s, r + STEP, skip)) {
			memmove(xy + 2 * i, xy + 2 * i + 2,
				2 * (size_t)(n - i - 1) * sizeof *xy);
			n--;
		} else {
			i++;
		}
	}
	return n;
}

// The place of the via of connection l (-1: none); 0 for none.
static int via_at(int l, double *x, double *y)
{
	for (int k = 0; l >= 0 && k < bd.nvia; k++) {
		if (bd.via[k].link == l) {
			*x = bd.via[k].x;
			*y = bd.via[k].y;
			return 1;
		}
	}
	return 0;
}

// Joins node i to the copper of another of its net's groups the round
// joins (to < 0), toward node j, or to node j alone (to >= 0); returns
// 1 if it did.
static int connect(int i, int j, int to, const char *what)
{
	int l = conn_layer(i, j);
	struct search s;
	struct spot a;
	struct spot c;
	double *xy = way_pts;
	int n = 0;
	int link = 0;
	double w = 0;
	char buf[512];
	int first = bd.nlink;

	for (int k = 0; k < nnode; k++) {
		w = dmax(w, dmax(width_of(cur_net, node_key[i], node_key[k]),
				 width_of(cur_net, node_key[j], node_key[k])));
	}

	spot(node_part[i], node_pad[i], &a);
	spot(node_part[j], node_pad[j], &c);
	memset(&s, 0, sizeof s);
	s.n = (unsigned)cur_net;
	s.g = grid_of[l];
	s.start = i;
	s.to = to;
	s.lone = 1;
	for (int k = 0; k < nnode; k++) {
		s.lone &= to >= 0 || k == j || find(k) != find(j);
	}
	s.r = w / 2;
	s.sx = a.x;
	s.sy = a.y;
	s.tx = c.x;
	s.ty = c.y;
	if (a.layer >= 0 && a.layer != l &&
	    !via_at(make_via(i), &s.sx, &s.sy)) {
		return 0;
	}
	if (c.layer >= 0 && c.layer != l) {
		(void)via_at(make_via(j), &s.tx, &s.ty);
	}
	closed_for((unsigned)cur_net, l, s.r);
	{
		double t = cpu();

		n = search(&s, xy, NPATH);
		if (verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s: %s, %d cells, %.3f s\n",
				      bd.net[cur_net].name, node_key[i],
				      node_key[j], n ? "laid" : "no way",
				      ntouch, cpu() - t);
		}
	}
	if (!n) {
		if (!timeout) {
			in_the_way((unsigned)cur_net, s.stuck[0], s.stuck[1],
				   buf, sizeof buf);
			fault("net %s: no way from %s to %s on %s%s, stuck at %.3f %.3f; "
			      "in the way: %s; move it or its part, or pass %s WAY of "
			      "THING takes the other side of it",
			      bd.net[cur_net].name, node_key[i], node_key[j],
			      bd.layer[l], what, s.stuck[0], s.stuck[1], buf,
			      bd.net[cur_net].name);
		}
		drop_links(first);
		node_failed[i] = node_failed[j] = 1; // No other try of either.
		return 0;
	}
	if (s.hit_link < 0) {
		struct spot e;

		spot(node_part[s.hit_node], node_pad[s.hit_node], &e);
		xy[2 * n] = e.x;
		xy[2 * n + 1] = e.y;
		n++;
		link = add_link(cur_net, node_key[i], node_key[s.hit_node], w);
	} else {
		link = add_link(cur_net, node_key[i], bd.link[s.hit_link].a, w);
		bd.link[link].tee = 1;
		bd.link[link].tx = s.ex;
		bd.link[link].ty = s.ey;
	}
	n = smooth(s.g, xy, n, w / 2, i, s.hit_node);
	add_track(link, l, w, xy, n);
	mark_link(link);
	unite(i, s.hit_node);
	return 1;
}

// The node of a pin word, or -1.
static int pin_node(const char *w)
{
	int q = 0;
	int k = 0;
	char key[160];

	return find_pin(w, &q, &k) ?
		       node_of_key(pad_key(q, k, key, sizeof key)) :
		       -1;
}

// Lays a track statement: track PIN PIN [on LAYER] [width W] poly X Y
// [via X Y]... of PART, exactly, if it keeps the rules.
static void track_stmt(const struct stmt *st)
{
	int a = pin_node(st->w[1]);
	int b = pin_node(st->w[2]);
	int i = 3;
	int l = -1;
	double w = 0;
	long part = find_part(st->w[st->n - 1]);
	double *xy = way_pts;
	int np = 0;
	int lay[4096];
	struct spot pa;
	struct spot pb;
	struct piece skip[2];
	int link = 0;

	if (a < 0 || b < 0 || !ours(a, b) || find(a) == find(b)) {
		return;
	}
	if (part < 0 || !seen((int)part) ||
	    strcmp(st->w[st->n - 2], "of") != 0) {
		fault("line %d: track: no part %s placed", st->line,
		      st->w[st->n - 1]);
		return;
	}
	spot(node_part[a], node_pad[a], &pa);
	spot(node_part[b], node_pad[b], &pb);
	w = width_of(cur_net, node_key[a], node_key[b]);
	l = pa.layer >= 0 ? pa.layer : 0;
	for (; i + 1 < st->n && strcmp(st->w[i], "poly") != 0; i++) {
		if (!strcmp(st->w[i], "on")) {
			l = find_layer(st->w[++i]);
		} else if (!strcmp(st->w[i], "width")) {
			w = strtod(st->w[++i], NULL);
		}
	}
	xy[0] = pa.x;
	xy[1] = pa.y;
	lay[0] = l;
	np = 1;
	for (i++; i + 1 < st->n - 2 && np < 4095; i += 2) {
		int v = !strcmp(st->w[i], "via");

		i += v;
		part_pt((int)part, strtod(st->w[i], NULL),
			strtod(st->w[i + 1], NULL), &xy[2 * np],
			&xy[2 * np + 1]);
		lay[np++] = l;
		if (v) {
			l = l == 0 ? bd.nlayer - 1 : 0;
			lay[np - 1] = -1 - lay[np - 1];
		}
	}
	xy[2 * np] = pb.x;
	xy[2 * np + 1] = pb.y;
	lay[np++] = l;
	skip[0] = pad_piece(node_part[a], node_pad[a]);
	skip[1] = pad_piece(node_part[b], node_pad[b]);
	for (int k = 1; k < np; k++) {
		int ly = lay[k - 1] < 0 ?
				 (lay[k - 1] == -1 ? bd.nlayer - 1 : 0) :
				 lay[k - 1];
		int g = ly >= 0 && ly < bd.nlayer ? grid_of[ly] : -1;
		char buf[512];

		struct piece tp = skip[0];

		tp.box = 0;
		tp.layer = ly;
		tp.net = cur_net;
		tp.link = 0;
		memcpy(tp.s, xy + 2 * (k - 1), sizeof tp.s);
		tp.r = w / 2;
		if (g < 0 || !exact_clear(&tp, buf, sizeof buf)) {
			fault("line %d: track %s %s is not laid: it comes too near %s on "
			      "its piece to point %d",
			      st->line, st->w[1], st->w[2], buf, k);
			return;
		}
	}
	link = add_link(cur_net, node_key[a], node_key[b], w);
	for (int k = 0, from_pt = 0; k < np; k++) {
		if (lay[k] < 0 || k == np - 1) {
			int ly = lay[from_pt] < 0 ?
					 (lay[from_pt] == -1 ? bd.nlayer - 1 :
							       0) :
					 lay[from_pt];

			add_track(link, ly, w, xy + 2 * from_pt,
				  k - from_pt + 1);
			if (lay[k] < 0) {
				add_via(link, xy[2 * k], xy[2 * k + 1]);
			}
			from_pt = k;
		}
	}
	mark_link(link);
	unite(a, b);
}

// Lays the connections of the statements of net n naming two of its
// pins: path, on LAYER PIN PIN, width PIN PIN; and its track statements.
static void stmt_conns(int tracks)
{
	for (int s = 0; s < bd.nst && !late(); s++) {
		const struct stmt *st = &bd.st[s];
		int path = !strcmp(st->w[0], "path") && st->n >= 4 &&
			   find_net(st->w[1]) == cur_net;
		int on = !strcmp(st->w[0], "on") && st->n == 4;
		int wd = !strcmp(st->w[0], "width") && st->n == 4;
		int first = path ? 2 : on ? 2 : 1;
		int last = path ? st->n - 1 : first + 1;

		if (tracks) {
			if (!strcmp(st->w[0], "track") && st->n >= 8 &&
			    pin_node(st->w[1]) >= 0) {
				track_stmt(st);
			}
			continue;
		}
		for (int k = first; (path || on || wd) && k < last; k++) {
			int a = pin_node(st->w[k]);
			int b = pin_node(st->w[k + 1]);

			if (a >= 0 && b >= 0 && find(a) != find(b) &&
			    ours(a, b)) {
				(void)connect(a, b, b, ", of its statement");
			}
		}
	}
}

// Joins the net's groups of pads the round joins, the nearest pair
// first, each by one search.
static void free_conns(void)
{
	for (;;) {
		double best = INFINITY;
		int bi = -1;
		int bj = -1;

		if (late()) {
			return;
		}
		for (int i = 0; i < nnode; i++) {
			struct spot a;

			spot(node_part[i], node_pad[i], &a);
			for (int j = 0; j < nnode; j++) {
				struct spot c;
				double d = 0;

				if (find(i) == find(j) || node_failed[i] ||
				    node_failed[j] || !ours(i, j)) {
					continue;
				}
				spot(node_part[j], node_pad[j], &c);
				d = hypot(a.x - c.x, a.y - c.y);
				if (d < best - EPS) {
					best = d;
					bi = i;
					bj = j;
				}
			}
		}
		if (bi < 0) {
			return;
		}
		(void)connect(bi, bj, -1, "");
	}
}

// The nets in the order they are routed: the fewest pads first, then
// by name.
static int net_order[N_NET];

static int by_pads(const void *x, const void *y)
{
	const struct net *a = &bd.net[*(const int *)x];
	const struct net *c = &bd.net[*(const int *)y];

	return a->nend != c->nend ? (a->nend > c->nend) - (a->nend < c->nend) :
				    strcmp(a->name, c->name);
}

// Routes the round: the exact statements, the vias of the planes, the
// statements' connections, then the rest, net by net.
static void route(void)
{
	for (int k = 0; k < bd.nnet; k++) {
		net_order[k] = k;
	}
	qsort(net_order, (size_t)bd.nnet, sizeof *net_order, by_pads);
	for (int stage = 0; stage < 4; stage++) {
		for (int o = 0; o < bd.nnet && !late(); o++) {
			int n = net_order[o];

			take_net(n);
			if (nnode < 1) {
				continue;
			}
			if (stage == 0) {
				stmt_conns(1);
				for (int i = 0; i < nnode; i++) {
					int vs = via_stmt(node_part[i],
							  node_pad[i]);

					if (vs >= 0 &&
					    !strcmp(bd.st[vs].w[2], "at") &&
					    bd.part[node_part[i]].role ==
						    R_LOOSE) {
						(void)make_via(i);
					}
				}
			} else if (stage == 1 && bd.net[n].plane >= 0) {
				for (int i = 0; i < nnode && !late(); i++) {
					int q = node_part[i];

					if (bd.part[q].role == R_LOOSE &&
					    !no_via(q, node_pad[i])) {
						(void)make_via(i);
					}
				}
			} else if (stage == 2) {
				stmt_conns(0);
			} else if (stage == 3 && bd.net[n].plane < 0 &&
				   nnode > 1) {
				free_conns();
			}
		}
	}
}

// ---- The round -------------------------------------------------------

int main(int argc, char **argv)
{
	char *lib[16];
	int nlib = 0;
	int i = 1;
	FILE *lock = NULL;
	long me = 0;
	unsigned long long hash = 0;
	int any = 0;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-v")) {
			verbose = 1;
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc &&
			   nlib < 16) {
			lib[nlib++] = argv[++i];
		} else {
			die("%s", USAGE);
		}
	}
	if (argc - i < 2 || argc - i > 3) {
		die("%s", USAGE);
	}
	G = argv[i];
	lock = argc - i == 3 ? fopen(argv[i + 2], "r") : stdin;
	memset(field, 0, sizeof field);
	memset(cost, 0, sizeof cost);
	memset(from, 0, sizeof from);
	memset(bucket, 0, sizeof bucket);
	memset(heap_key, 0, sizeof heap_key);
	memset(heap_next, 0, sizeof heap_next);
	memset(heap_cell, 0, sizeof heap_cell);
	memset(touched, 0, sizeof touched);
	memset(wp, 0, sizeof wp);
	memset(bp, 0, sizeof bp);
	memset(lp, 0, sizeof lp);
	memset(way_pts, 0, sizeof way_pts);
	memset(node_key, 0, sizeof node_key);
	memset(item, 0, sizeof item);
	memset(kid, 0, sizeof kid);
	read_board(argv[i + 1], lib, nlib, lock);
	for (int l = 0; l < N_LINK; l++) {
		link_kid[l] = -1;
	}
	for (int q = 0; q < bd.npart; q++) {
		any |= in_group(bd.part[q].name, G) && bd.part[q].fp != NULL;
	}
	me = find_sec(G);
	nprev = me >= 0 ? (int)me :
			  bd.nsec - (find_sec("board") >= 0 &&
				     strcmp(G, "board") != 0);
	for (int s = 0; s < nprev; s++) {
		if (hash_group(bd.sec[s].name, s) != bd.sec[s].hash) {
			fault("%s: group %s is stale: re-run it, and every group after it",
			      G, bd.sec[s].name);
			stop();
		}
	}
	hash = hash_group(G, nprev);
	if (!any) { // A group of no part on the board: an empty section.
		write_lock(stdout, G, hash, 0, "-");
		return faults > 0;
	}
	world();
	place_all();
	for (int k = 0; k < nkid; k++) {
		int ok = kid[k].placed;

		for (int j = 0; j < nitem; j++) {
			ok |= item[j].kid == k && item[j].placed > 0;
		}
		for (int l = 0; !ok && l < bd.nlink; l++) {
			if (link_kid[l] ==
			    k) { // A child with no place: no copper.
				bd.link[l].written = 0;
				bd.link[l].sec = -2;
			}
		}
	}
	build_grid();
	take_regions();
	route();
	write_lock(stdout, G, hash, onboard,
		   onboard || root < 0 ? "-" : item_name(root));
	{
		struct rusage ru;

		(void)getrusage(RUSAGE_SELF, &ru);
		(void)fprintf(stderr, "%s: %s: %.2f s, %ld kB\n", bd.file, G,
			      cpu(), ru.ru_maxrss);
	}
	return faults > 0;
}
