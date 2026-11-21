// SPDX-License-Identifier: GPL-3.0-only
// pcbplace.c -- Place the parts of a board as its source says
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbplace [-v] [-L LIB]... GROUP board.pcb [LOCK] > new.lock
//
// Reads the source (pcb(5)), its netlist and footprints, and the lock,
// and writes the lock with every part placed.  A part keeps its place
// in the lock if the statement that placed it is unchanged and the
// parts it is placed against kept theirs; any other part is placed
// anew, among the others as they stand, which nothing moves.  So an
// edit of one statement moves that part and those placed against it,
// and nothing else.  Placement is best effort: the same source and
// lock need not give the same places.  The copper of the lock is
// passed on as it is; pcbroute tells what has gone stale.
//
// The statements, in mm and degrees:
//   fix PART at X Y [rot R] [bottom]     where the mechanics put it
//   place PART WAY of THING [GAP] [rot R] [by PIN]
//                                        next to THING (a part, or a
//                                        group: its box), its courtyard
//                                        GAP off (0), centered on it, or
//                                        by PIN its pad of its pin
//   place PART WAY from PIN [rot R]     its pad of the pin's net next
//                                        to the pin, lying out WAY
//   place GROUP WAY from PIN            a block whole, as one part of two
//                                        sides: its box centered on the
//                                        pin, its pads of the pin's net
//                                        toward it
//   place PART|GROUP near THING [WAY] [GAP] [rot R]
//                                        the nearest room by THING (a part,
//                                        group, pin, cutout [N] or edge)
//   place PART between A B [rot R]      centered in the gap of A and B
//   row A B... [GAP], column A B...     B after A along A's x (y) axis
// align SIDE after WAY of THING puts its SIDE edge in line with THING's;
// these four are exact: no slide, no push.
// A place statement of no such form, or a statement whose rot is not
// 0, 90, 180 or 270, places nothing and is a fault, told once, naming
// the word that is wrong.
// No part moves for a designator (pcb_silk).  The fixed parts are
// placed first, the rest in the order their anchors allow.  A part
// without rot is turned the way, of four, that brings its pads nearest
// to the pads of their nets already placed; then, blocked, it slides
// across the way the least that clears it (0.025 mm steps, up to half
// its width, the positive side first), or else is moved out the way
// it lies until its courtyard is clear of all placed, of the keep-outs
// of the holes (pcbfp(5)) and inside the board; a push stops when it
// goes past the outline on its side (with no outline, a group laid out
// alone, 200 mm out), and what found no room has no place: it is not
// placed, never written off the board, and a fault.  A part the lock
// has off the board is placed anew.  What is not moved, a
// part fixed or kept, or a block fixed by its root, and comes on
// another part or a keep-out is a fault.  A part or block pushed past
// its size and past 2 mm is told in a note on stderr, with what was in
// its way.  With -v each placement is told on stderr, with the line and
// the rule it came from, and the difficulty of the group laid out: the
// number of its parts, the parts alike on the same nets counted once,
// and each block one.
//
// A layout is made by groups (blocks), one round a run: GROUP names the
// group of a block statement laid out, or board the board's round, in
// the order the caller runs them (schgroups); the run reads and writes
// that section of the lock (the lock from LOCK, or stdin; a file not
// there is nothing locked yet).  The board's round is not laid out
// while a part of a group is placed in it, in no block (pcbsrc tells
// it).  Of a group, the parts of the group alone are placed: of a
// group with a fixed part, where they stand on the board, among the
// parts fixed outside it, against which they may be placed too; of any
// other, its root (its one part placed by no part of the group, but
// against a part outside it) at the origin, so the lock is the
// group's, relative to its origin; the root placed from a pin outside
// lies with its pad of the pin's net toward it, the way back, so the
// port faces its neighbor.  A statement
//   block GROUP        the group is laid out alone, its section in the lock
//   block GROUP as SRC a copy of block SRC: its sections are SRC's,
//                      renamed, and the statements of SRC's parts hold
// makes the group one rigid body in any layout round it: its parts stand
// as its section has them, the whole moved, unturned, to where its root's
// statement puts its root, then pushed out its way until clear; a block
// with a fixed part stays where it stands, a copy of one is moved to its
// own first part fixed.

#include "pcbgeom.h"
#include "pcbsrc.h"
#include "util.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { DECIMAL = 10 }; // The base of decimal numbers.

#define STEP 0.05 // How far a part moves at a time to find room.
#define SLIDE 0.025 // How far a blocked part slides across at a time.
#define TOUCH 1e-9 // Lengths closer than this are one, in mm.
#define SLACK 1e-6 // What the edge lets go of rounding, in mm.
#define FAR 1e300 // Beyond any length.
#define RATS_SHARE 1e-3 // What the ratsnest weighs against a pad's reach.
// A push is far, and told, past the size of what is pushed and past
// this, in mm: a part pushed less than its size stands by where it
// asks, and a small part a few steps off is no news.
#define PUSH_FAR 2.0
enum {
	GAP = 0, // Between courtyards, by default: they may touch.
	STEPS_MOST = 4000, // The most steps out a group laid out alone takes.
	TURN = 360, // A whole turn, and a quarter, in degrees.
	QUARTER = 90,
	FIX_WORDS = 5, // The words of fix PART at X Y,
	PLACE_OF_WORDS = 5, // of place PART WAY of|from THING,
	PLACE_GAP_WORDS = 6, // and of place PART WAY of THING GAP,
	AT_OF_WORDS = 7, // and of place PART at DX DY of PART.
	OWN_SPARE = 8, // Room in a fault beyond its part and why.
	WHY_LEN = 1024, // Room for why a part is not clear,
	NAME_LEN = 1200, // and why a block is not.
	LINE_LEN = 1100, // Room for a fault of a statement's form.
	ROOTED = 2 // A block laid where it stands by its roots alone.
};
#define LOCK_UNITS 1e4 // The steps of the lock in a mm: 0.1 um.
#define HALF_UNIT 0.6e-4 // Places closer than this are one, in mm.

// What lasts over all passes: whether to tell what is done, and the
// lines of the faults told once.
struct across {
	int verbose;
	int *told;
	size_t ntold;
};

// A block composed here: its group, its lock (laid out alone), its root.
struct block {
	char *group;
	struct pcb lock;
	long root;
	int whole; // Placed whole by place GROUP WAY from PIN.
	// Of each via of its lock, whether the router makes its copper anew
	// (pcb_link_anew).
	int *anew;
	// It holds a part fixed: laid out where it stands, its root its
	// first part fixed; or, ROOTED, no part fixed but several placed
	// against parts fixed outside it, its root the first of them.
	int fixed;
};

// A pass under way: what lasts over the passes; the board and the
// library of its footprints; the group laid out alone, or NULL; the
// blocks and the block of each part (-1 for none); the statement that
// places each part, and the part it is placed against (-1 for none);
struct placer {
	struct across *all;
	struct pcb b;
	struct pcb_lib *lib;
	const char *scope;
	struct block *blocks;
	size_t nblocks;
	long *block_of;
	long *stmt_of;
	long *anchor;
};

// Whether a name is of a group: GROUP.REST.
static int of_group(const char *name, const char *group)
{
	size_t n = strlen(group);

	return !strncmp(name, group, n) && name[n] == '.';
}

static int in_scope(struct placer *pl, size_t k)
{
	return !pl->scope || of_group(pl->b.part[k].name, pl->scope);
}
// A way: the step it moves in x and in y; right, up, left, down.
struct dir {
	int dx, dy;
};
static const struct dir dirs[4] = { { 1, 0 }, { 0, 1 }, { -1, 0 }, { 0, -1 } };

static int way_word(const char *s)
{
	static const char *const w[] = { "right", "up", "left", "down" };

	for (int i = 0; i < 4; i++) {
		if (!strcmp(s, w[i])) {
			return i;
		}
	}
	return -1;
}

static long part_named(struct placer *pl, const char *name)
{
	for (size_t i = 0; i < pl->b.npart; i++) {
		if (!strcmp(pl->b.part[i].name, name)) {
			return (long)i;
		}
	}
	return -1;
}


// Whether the courtyard of part q comes on the copper of a plated hole
// of part o, which is copper on both sides.
static int on_hole(const struct placer *pl, const struct pcb_part *q,
		   const struct pcb_part *o)
{
	for (size_t p = 0; o->placed && o->fp && p < o->fp->npad; p++) {
		struct pcb_spot s;
		double h[4];

		if (!o->fp->pad[p].hole) {
			continue;
		}
		pcb_spot(&pl->b, o, p, &s);
		h[0] = s.x - (s.w / 2) - pl->b.clearance;
		h[1] = s.y - (s.h / 2) - pl->b.clearance;
		h[2] = s.x + (s.w / 2) + pl->b.clearance;
		h[3] = s.y + (s.h / 2) + pl->b.clearance;
		if (pcb_court_meets_box(q, h, TOUCH)) {
			return 1;
		}
	}
	return 0;
}

// Where a part stands of the board: on it, off its edge, in a cutout.
enum { ON_BOARD, OFF_EDGE, IN_CUTOUT };

// Whether part k stands off the board, or in a cutout (of a group laid
// out alone, never): which (ON_BOARD for neither); the fault, if so,
// goes to why.
static int off_board(const struct placer *pl, size_t k, char *why, size_t n)
{
	double c[4];

	if (pl->scope && !pl->b.onboard) {
		return ON_BOARD;
	}
	pcb_court(&pl->b.part[k], c);
	if (c[0] < pl->b.board[0] || c[1] < pl->b.board[1] ||
	    c[2] > pl->b.board[2] || c[3] > pl->b.board[3]) {
		(void)snprintf(why, n, "off the board");
		return OFF_EDGE;
	}
	if (pcb_court_edge(&pl->b, &pl->b.part[k], SLACK) <= 0) {
		(void)snprintf(why, n, "in a cutout");
		return IN_CUTOUT;
	}
	return ON_BOARD;
}

// Whether a pad of part k comes within the clearance of the copper of
// another net of a block laid out before whose place the round knows
// (PCB_FOREIGN, pcb(5), Blocks); the fault, if so, goes to why.
static int on_foreign(const struct placer *pl, size_t k, char *why, size_t n)
{
	const struct pcb *b = &pl->b;

	for (size_t p = 0; b->part[k].fp && p < b->part[k].fp->npad; p++) {
		struct pcb_piece a = pcb_pad_piece(b, k, p);

		for (size_t i = 0; i < b->ntrack; i++) {
			const struct pcb_track *t = &b->track_[i];

			for (size_t j = 1; t->link == PCB_FOREIGN &&
					   t->net != a.net && j < t->n;
			     j++) {
				struct pcb_piece o = pcb_seg_piece(b, t, j);

				if (pcb_same_layer(&a, &o) &&
				    pcb_gap(&a, &o) < b->clearance - PCB_SLACK) {
					(void)snprintf(why, n, "on a track of %s",
						       b->net[t->net].name);
					return 1;
				}
			}
		}
		for (size_t i = 0; i < b->nvia; i++) {
			struct pcb_piece o = pcb_via_piece(b, &b->via[i]);

			if (b->via[i].link == PCB_FOREIGN && o.net != a.net &&
			    pcb_gap(&a, &o) < b->clearance - PCB_SLACK) {
				(void)snprintf(why, n, "on a via of %s",
					       b->net[o.net].name);
				return 1;
			}
		}
	}
	return 0;
}

// Whether part k stands clear of the other parts: its courtyard off
// every other placed part's on its side, off the keep-out of every hole
// and off every plated hole; the fault, if not, goes to why.
static int clear_on(const struct placer *pl, size_t k, char *why, size_t n)
{
	if (on_foreign(pl, k, why, n)) {
		return 0;
	}
	for (size_t i = 0; i < pl->b.npart; i++) {
		const struct pcb_part *o = &pl->b.part[i];

		if (i == k || !o->placed || !o->fp ||
		    (pl->block_of[k] >= 0 &&
		     pl->block_of[i] == pl->block_of[k])) {
			continue;
		}
		if (pcb_clash(&pl->b, &pl->b.part[k], o, why, n)) {
			return 0;
		}
		if (on_hole(pl, &pl->b.part[k], o)) {
			(void)snprintf(why, n, "on a plated hole of %s (%s)",
				       o->name, pcb_ref(o));
			return 0;
		}
	}
	return 1;
}

static int clear(struct placer *pl, size_t k)
{
	char why[WHY_LEN];

	return !off_board(pl, k, why, sizeof why) &&
	       clear_on(pl, k, why, sizeof why);
}

// Whether part k, which is not moved, comes on no other part or
// keep-out: the board's edge is pcbcheck's, by its rule.
static int clear_why(struct placer *pl, size_t k, char *why, size_t n)
{
	return clear_on(pl, k, why, n);
}

// The length of the ratsnest of part k as it stands: from each of its
// pads to the nearest placed pad of the same net on another part.
static double ratsnest(struct placer *pl, size_t k)
{
	double sum = 0;

	for (size_t p = 0; p < pl->b.part[k].fp->npad; p++) {
		int n = pcb_net_of(&pl->b, k, p);
		double best = -1;
		struct pcb_spot s;

		if (n < 0 || pl->b.net[n].plane >= 0) {
			continue;
		}
		pcb_spot(&pl->b, &pl->b.part[k], p, &s);
		for (size_t j = 0; j < pl->b.net[n].nend; j++) {
			const struct pcb_end *e = &pl->b.net[n].end[j];
			struct pcb_spot o;
			double d = NAN;

			if (e->part == k || !pl->b.part[e->part].placed) {
				continue;
			}
			pcb_spot(&pl->b, &pl->b.part[e->part], e->pad, &o);
			d = hypot(o.x - s.x, o.y - s.y);
			best = best < 0 || d < best ? d : best;
		}
		sum += best > 0 ? best : 0;
	}
	return sum;
}


// Whether the keep-out of a hole of part o overlaps the courtyard of
// part q.
static int keeps_off(const struct placer *pl, const struct pcb_part *o,
		     const struct pcb_part *q)
{
	for (size_t p = 0; p < o->fp->npad; p++) {
		struct pcb_disk d = { NAN, NAN, NAN };

		if (pcb_keepout(&pl->b, o, p, &d) &&
		    pcb_court_dist(q, d.x, d.y) < d.r - TOUCH) {
			return 1;
		}
	}
	return 0;
}

// Whether part o is in the way of part q where q stands: what of it,
// if so, goes to what: its courtyard, the keep-out of a hole of it, or
// a plated hole of it.
static int part_in_way(const struct placer *pl, const struct pcb_part *q,
		       const struct pcb_part *o, char *what, size_t n)
{
	char why[WHY_LEN];

	if (pcb_clash(&pl->b, q, o, why, sizeof why)) {
		if (keeps_off(pl, o, q)) {
			(void)snprintf(what, n,
				       "the keep-out of a hole of %s (%s)",
				       o->name, pcb_ref(o));
		} else {
			(void)snprintf(what, n, "the courtyard of %s (%s)",
				       o->name, pcb_ref(o));
		}
		return 1;
	}
	if (on_hole(pl, q, o)) {
		(void)snprintf(what, n, "a plated hole of %s (%s)", o->name,
			       pcb_ref(o));
		return 1;
	}
	return 0;
}

// What first stands in the way of part k where it stands, into what:
// a part placed (not of its block), a part fixed outside, the board's
// edge or a cutout; returns 0 if nothing does.
static int in_way(const struct placer *pl, size_t k, char *what, size_t n)
{
	const struct pcb_part *q = &pl->b.part[k];
	char why[WHY_LEN];
	int off = ON_BOARD;

	for (size_t i = 0; i < pl->b.npart; i++) {
		const struct pcb_part *o = &pl->b.part[i];

		if (i == k || !o->placed || !o->fp ||
		    (pl->block_of[k] >= 0 &&
		     pl->block_of[i] == pl->block_of[k])) {
			continue;
		}
		if (part_in_way(pl, q, o, what, n)) {
			return 1;
		}
	}
	off = off_board(pl, k, why, sizeof why);
	if (off != ON_BOARD) {
		(void)snprintf(what, n, "%s",
			       off == OFF_EDGE ? "the board's edge" :
						 "a cutout");
		return 1;
	}
	return 0;
}

// Where what a statement places asks to stand (of a block, its root),
// its size (the larger side of its courtyard, or of a block's box of
// them), and what stands in its way there ("" for nothing).
struct asked {
	double x, y;
	double size;
	char what[WHY_LEN];
};

// Tells, on stderr, that what is told of, placed by statement st, was
// pushed far from where it asked, a: past its size or PUSH_FAR.  A
// note, not a fault: the place is good, but what pushed it may be
// better moved.
static void tell_far(const struct placer *pl, const struct pcb_stmt *st,
		     const char *who, const struct asked *a, double x, double y)
{
	double dist = hypot(x - a->x, y - a->y);

	// With -v any push is told.
	if ((dist <= fmax(a->size, PUSH_FAR) &&
	     !(pl->all->verbose && dist > HALF_UNIT)) ||
	    !a->what[0]) {
		return;
	}
	(void)fflush(stdout);
	(void)fprintf(stderr,
		      "%s:%d: note: %s stands %.1f mm from where it asks, "
		      "pushed past %s\n",
		      pl->b.file, st->line, who, dist, a->what);
}

// Where part k asks to stand, as it stands now, before it is pushed.
static void ask_part(const struct placer *pl, size_t k, struct asked *a)
{
	const struct pcb_part *q = &pl->b.part[k];
	double c[4];

	pcb_court(q, c);
	a->x = q->x;
	a->y = q->y;
	a->size = fmax(c[2] - c[0], c[3] - c[1]);
	if (!in_way(pl, k, a->what, sizeof a->what)) {
		a->what[0] = '\0';
	}
}

// Slides part k across the way d the least that clears it, the
// positive side first, up to half its courtyard across; returns 0, and
// leaves it, if none does.
static int slide(struct placer *pl, size_t k, const struct dir *d)
{
	struct pcb_part *q = &pl->b.part[k];
	double x = q->x;
	double y = q->y;
	double c[4];
	int most = 0;

	pcb_court(q, c);
	most = (int)((d->dx ? c[3] - c[1] : c[2] - c[0]) / 2 / SLIDE + TOUCH);
	for (int i = 1; i <= most; i++) {
		for (int s = i; s >= -i; s -= 2 * i) {
			q->x = x + (abs(d->dy) * s * SLIDE);
			q->y = y + (abs(d->dx) * s * SLIDE);
			if (clear(pl, k)) {
				return 1;
			}
		}
	}
	q->x = x;
	q->y = y;
	return 0;
}

// Whether the round knows the outline: the board's, or a group's laid
// out on the board (with a fixed part); a group laid out alone has none.
static int knows_outline(const struct placer *pl)
{
	return !pl->scope || pl->b.onboard;
}

// Whether box c, pushed the way d, has gone past the outline on that
// side: pushed on, it only goes farther off.  Never, with no outline.
static int past_outline(const struct placer *pl, const double c[4],
			const struct dir *d)
{
	const double *o = pl->b.board;

	return knows_outline(pl) &&
	       ((d->dx > 0 && c[2] > o[2] + SLACK) ||
		(d->dx < 0 && c[0] < o[0] - SLACK) ||
		(d->dy > 0 && c[3] > o[3] + SLACK) ||
		(d->dy < 0 && c[1] < o[1] - SLACK));
}

// Moves part k, blocked where it asks, across the way the least that
// clears it, or else out the way until it stands clear; returns 0 if
// it goes past the outline first, or, with no outline, STEPS_MOST steps
// out (200 mm).
static int push(struct placer *pl, size_t k, const struct dir *d)
{
	struct pcb_part *q = &pl->b.part[k];
	double c[4];

	if (!clear(pl, k) && slide(pl, k, d)) {
		return 1;
	}
	for (int steps = 0; !clear(pl, k); steps++) {
		pcb_court(q, c);
		if (past_outline(pl, c, d) || steps > STEPS_MOST) {
			return 0;
		}
		q->x += d->dx * STEP;
		q->y += d->dy * STEP;
	}
	return 1;
}

// Whether a pad of block b comes within the clearance of a via of
// another block placed, as that block's lock has the via, moved with it,
// but of copper the router makes anew (pcb_link_anew): that block, -1
// for none; the fault, if so, goes to why.  The pads of b are taken
// once, with the box round them that a via must reach to touch one.
static long on_via(const struct placer *pl, size_t b, char *why, size_t n)
{
	struct pad_at {
		struct pcb_spot s;
		int net;
		size_t part;
	} *pad = NULL;
	size_t np = 0;
	double box[4] = { FAR, FAR, -FAR, -FAR };
	long hit = -1;

	for (size_t i = 0; i < pl->b.npart; i++) {
		for (size_t p = 0; pl->block_of[i] == (long)b &&
				   p < pl->b.part[i].fp->npad;
		     p++) {
			struct pad_at *at = NULL;
			double r = 0;

			pad = pcb_grow(pad, np, sizeof *pad);
			at = &pad[np++];
			pcb_spot(&pl->b, &pl->b.part[i], p, &at->s);
			at->net = pcb_net_of(&pl->b, i, p);
			at->part = i;
			r = hypot(at->s.w, at->s.h) / 2;
			box[0] = fmin(box[0], at->s.x - r);
			box[1] = fmin(box[1], at->s.y - r);
			box[2] = fmax(box[2], at->s.x + r);
			box[3] = fmax(box[3], at->s.y + r);
		}
	}
	for (size_t o = 0; hit < 0 && o < pl->nblocks; o++) {
		const struct block *ob = &pl->blocks[o];
		long r = ob->root;
		double dx = NAN;
		double dy = NAN;

		if (o == b || r < 0 || !pl->b.part[r].placed ||
		    !ob->lock.part[r].placed) {
			continue;
		}
		dx = pl->b.part[r].x - ob->lock.part[r].x;
		dy = pl->b.part[r].y - ob->lock.part[r].y;
		for (size_t v = 0; hit < 0 && v < ob->lock.nvia; v++) {
			const struct pcb_via *w = &ob->lock.via[v];
			double x = w->x + dx;
			double y = w->y + dy;
			double reach = (w->dia / 2) + pl->b.clearance;

			// A via of copper made anew is no obstacle.
			if (ob->anew[v] || x < box[0] - reach ||
			    x > box[2] + reach || y < box[1] - reach ||
			    y > box[3] + reach) {
				continue;
			}
			for (size_t k = 0; hit < 0 && k < np; k++) {
				if (pad[k].net != w->net &&
				    pcb_spot_dist(&pad[k].s, x, y) < reach) {
					const struct pcb_part *q =
						&pl->b.part[pad[k].part];

					(void)snprintf(
						why, n,
						"%s (%s): on a via of block %s",
						q->name, pcb_ref(q), ob->group);
					hit = (long)o;
				}
			}
		}
	}
	free(pad);
	return hit;
}

// Whether part i of block b stands clear, of the board too if board is
// set; the fault, if not, goes to why, after the part.
static int block_part_clear(const struct placer *pl, size_t i, int board,
			    char *why, size_t n)
{
	size_t room = 0;
	char *own = NULL;

	if ((!board || !off_board(pl, i, why, n)) && clear_on(pl, i, why, n)) {
		return 1;
	}
	room = strlen(pl->b.part[i].name) + strlen(pcb_ref(&pl->b.part[i])) +
	       strlen(why) + OWN_SPARE;
	own = pcb_alloc(room);
	(void)snprintf(own, room, "%s (%s): %s", pl->b.part[i].name,
		       pcb_ref(&pl->b.part[i]), why);
	(void)snprintf(why, n, "%s", own);
	free(own);
	return 0;
}

// Whether every part of block b stands clear of all outside it (the
// board's edge too, if board is set); the fault, if not, goes to why.
static int block_clear_on(const struct placer *pl, size_t b, int board,
			  char *why,
			  size_t n)
{
	if (on_via(pl, b, why, n) >= 0) {
		return 0;
	}
	for (size_t i = 0; i < pl->b.npart; i++) {
		if (pl->block_of[i] == (long)b &&
		    !block_part_clear(pl, i, board, why, n)) {
			return 0;
		}
	}
	return 1;
}

static int block_clear(struct placer *pl, size_t b)
{
	char why[NAME_LEN];

	return block_clear_on(pl, b, 1, why, sizeof why);
}

static int block_clear_why(struct placer *pl, size_t b, char *why, size_t n)
{
	return block_clear_on(pl, b, 0, why, n);
}

// The box of the courtyards of block b, into c.
static void block_box(const struct placer *pl, size_t b, double c[4])
{
	c[0] = c[1] = FAR;
	c[2] = c[3] = -FAR;
	for (size_t i = 0; i < pl->b.npart; i++) {
		double e[4];

		if (pl->block_of[i] != (long)b || !pl->b.part[i].fp) {
			continue;
		}
		pcb_court(&pl->b.part[i], e);
		c[0] = fmin(c[0], e[0]);
		c[1] = fmin(c[1], e[1]);
		c[2] = fmax(c[2], e[2]);
		c[3] = fmax(c[3], e[3]);
	}
}

// Moves block b out the way, rigidly, until it stands clear; returns 0
// if it goes past the outline first, or, with no outline (a group laid
// out alone), STEPS_MOST steps out (200 mm).
static int push_block(struct placer *pl, size_t b, const struct dir *d)
{
	for (int steps = 0; !block_clear(pl, b); steps++) {
		double c[4];

		block_box(pl, b, c);
		if (!d || steps > STEPS_MOST || past_outline(pl, c, d)) {
			return 0;
		}
		for (size_t i = 0; i < pl->b.npart; i++) {
			if (pl->block_of[i] == (long)b) {
				pl->b.part[i].x += d->dx * STEP;
				pl->b.part[i].y += d->dy * STEP;
			}
		}
	}
	return 1;
}

// What first stands in the way of block b where it stands, into what:
// what is in the way of a part of it, or a via of another block;
// returns 0 if nothing does.
static int block_in_way(const struct placer *pl, size_t b, char *what, size_t n)
{
	char why[NAME_LEN];
	long o = -1;

	for (size_t i = 0; i < pl->b.npart; i++) {
		if (pl->block_of[i] == (long)b && in_way(pl, i, what, n)) {
			return 1;
		}
	}
	o = on_via(pl, b, why, sizeof why);
	if (o >= 0) {
		(void)snprintf(what, n, "a via of block %s",
			       pl->blocks[o].group);
		return 1;
	}
	return 0;
}

// Where block b asks to stand, by its root r, as it stands now, before
// it is pushed.
static void ask_block(const struct placer *pl, size_t b, size_t r,
		      struct asked *a)
{
	double c[4] = { FAR, FAR, -FAR, -FAR };

	for (size_t i = 0; i < pl->b.npart; i++) {
		double e[4];

		if (pl->block_of[i] != (long)b) {
			continue;
		}
		pcb_court(&pl->b.part[i], e);
		c[0] = fmin(c[0], e[0]);
		c[1] = fmin(c[1], e[1]);
		c[2] = fmax(c[2], e[2]);
		c[3] = fmax(c[3], e[3]);
	}
	a->x = pl->b.part[r].x;
	a->y = pl->b.part[r].y;
	a->size = fmax(c[2] - c[0], c[3] - c[1]);
	if (!block_in_way(pl, b, a->what, sizeof a->what) &&
	    block_clear_on(pl, b, 1, a->what,
			   sizeof a->what)) {
		a->what[0] = '\0';
	}
}

// The box of a thing placed against: the courtyard of the part, else
// the box of the courtyards of the group's parts placed.
static void thing_box(struct placer *pl, const char *th, double d[4])
{
	long a = part_named(pl, th);

	if (a >= 0) {
		pcb_court(&pl->b.part[a], d);
		return;
	}
	d[0] = d[1] = FAR;
	d[2] = d[3] = -FAR;
	for (size_t i = 0; i < pl->b.npart; i++) {
		double e[4];

		if (!of_group(pl->b.part[i].name, th) || !pl->b.part[i].fp ||
		    !pl->b.part[i].placed) {
			continue;
		}
		pcb_court(&pl->b.part[i], e);
		d[0] = fmin(d[0], e[0]);
		d[1] = fmin(d[1], e[1]);
		d[2] = fmax(d[2], e[2]);
		d[3] = fmax(d[3], e[3]);
	}
}

// What a part is placed against: the thing th, anchored on part a; the
// way of it, the gap off it, the turn, and the pad of the part centered
// across the way (-1 for its origin); or, align (-1 none), the side of
// its courtyard in line with th's.
struct against {
	const char *th;
	size_t a;
	int way;
	double gap;
	int rot;
	long by;
	int align;
};

// Places part k against ag, centered across the way.
static void place_of(struct placer *pl, size_t k, const struct against *ag)
{
	struct pcb_part *q = &pl->b.part[k];
	struct pcb_spot own = { 0 };
	double c[4];
	double d[4];

	q->rot = ag->rot;
	q->bottom = pl->b.part[ag->a].bottom;
	q->x = q->y = 0;
	pcb_court(q, c);
	thing_box(pl, ag->th, d);
	if (ag->by >= 0) {
		pcb_spot(&pl->b, q, (size_t)ag->by, &own);
	}
	q->x = ((d[0] + d[2]) / 2) - own.x;
	q->y = ((d[1] + d[3]) / 2) - own.y;
	if (ag->align >= 0) {
		int i = ag->align % 2 + (ag->align < 2 ? 2 : 0);
		double *at = ag->align % 2 ? &q->y : &q->x;

		*at = d[i] - c[i];
	}
	if (ag->way == 0) {
		q->x = d[2] + ag->gap - c[0];
	} else if (ag->way == 2) {
		q->x = d[0] - ag->gap - c[2];
	} else if (ag->way == 1) {
		q->y = d[3] + ag->gap - c[1];
	} else if (ag->way == 3) {
		q->y = d[1] - ag->gap - c[3];
	}
}

// A way out and a turn.
struct lay {
	int way;
	int rot;
};

// Places part k with its pad of the net of the pin next to the pin,
// lying out the way of ly, turned as it says.
static void place_at(struct placer *pl, size_t k, struct pcb_end pin_at,
		     struct lay ly)
{
	struct pcb_part *q = &pl->b.part[k];
	const struct pcb_part *anchor = &pl->b.part[pin_at.part];
	struct pcb_spot pin;
	struct pcb_spot own;
	int n = pcb_net_of(&pl->b, pin_at.part, pin_at.pad);
	int way = ly.way;
	size_t mine = 0;
	double c[4];
	double d[4];

	for (size_t p = 0; p < q->fp->npad; p++) {
		if (n >= 0 && pcb_net_of(&pl->b, k, p) == n) {
			mine = p;
			break;
		}
	}
	q->rot = ly.rot;
	q->bottom = anchor->bottom;
	q->x = q->y = 0;
	pcb_spot(&pl->b, q, mine, &own);
	pcb_spot(&pl->b, anchor, pin_at.pad, &pin);
	pcb_court(q, c);
	pcb_court(anchor, d);
	// The pad lines up with the pin, and the courtyard starts at the
	// anchor's.
	if (way == 1 || way == 3) {
		q->x = pin.x - own.x;
		q->y = way == 1 ? d[3] + GAP - c[1] : d[1] - GAP - c[3];
	} else {
		q->y = pin.y - own.y;
		q->x = way == 0 ? d[2] + GAP - c[0] : d[0] - GAP - c[2];
	}
}

struct placing;

// The turn of the root k of the group laid out alone, placed from a pin
// outside the way way: its pad of the pin's net the way back, toward the
// pin (the port facing its neighbor); -1 if it has no pad of that net.
static int root_turn(struct placer *pl, size_t k, struct pcb_end pin, int way)
{
	struct pcb_part *q = &pl->b.part[k];
	int net = pcb_net_of(&pl->b, pin.part, pin.pad);
	double best = -FAR;
	int rot = -1;

	for (int r = 0; r < TURN; r += QUARTER) {
		q->rot = r;
		for (size_t p = 0; p < q->fp->npad; p++) {
			struct pcb_spot own;
			double back = NAN;

			if (pcb_net_of(&pl->b, k, p) != net) {
				continue;
			}
			pcb_spot(&pl->b, q, p, &own);
			back = -((own.x * dirs[way].dx) +
				 (own.y * dirs[way].dy));
			if (back > best + TOUCH) {
				best = back;
				rot = r;
			}
			break;
		}
	}
	return rot;
}

// The root of the group laid out alone, at its origin: fixed, as said;
// placed from a pin outside, turned so its pad of the pin's net lies the
// way back, toward the pin (the port facing its neighbor); else as said,
// or unturned.
static void place_root(struct placer *pl, const struct placing *pg);

#define NEAR_STEP 0.1 // The step of the search of near.
enum {
	NEAR_FAR = 1000 // Its steps out from what it is near, at most.
};

// What a near statement is near: its box, the way (-1 any) and the
// gap; inside for the edge; and the word after what it names.
struct near_of {
	double t[4];
	int way;
	double gap;
	int inside;
	int i;
};

static int is_near(const struct pcb_stmt *st)
{
	return !strcmp(st->w[0], "place") && st->n >= 4 &&
	       !strcmp(st->w[2], "near");
}

// Whether st is place PART at DX DY [rot R] of PART, exact.
static int is_at(const struct pcb_stmt *st)
{
	return !strcmp(st->w[0], "place") && st->n >= 3 &&
	       !strcmp(st->w[2], "at");
}

// Whether st is place PART between A B [rot R].
static int is_between(const struct pcb_stmt *st)
{
	return !strcmp(st->w[0], "place") && st->n >= 3 &&
	       !strcmp(st->w[2], "between");
}

// The second part that part k is placed against (B of place PART
// between A B), or -1.
static long second_anchor(struct placer *pl, size_t k)
{
	const struct pcb_stmt *st =
		pl->stmt_of[k] >= 0 ? &pl->b.stmt[pl->stmt_of[k]] : NULL;

	return st && is_between(st) ? part_named(pl, st->w[4]) : -1;
}

// Whether a word is row or column (place B row of A, of row A B...).
static int is_row(const char *w)
{
	return !strcmp(w, "row") || !strcmp(w, "column");
}

// The way after part a along its x axis (row) or y axis (column), as
// a stands.
static int row_way(const char *w, const struct pcb_part *a)
{
	int col = !strcmp(w, "column");
	struct pcb_pt o = pcb_part_pt(a, 0, 0);
	struct pcb_pt p = pcb_part_pt(a, col ? 0 : 1, col ? 1 : 0);
	double dx = p.x - o.x;
	double dy = p.y - o.y;

	if (fabs(dx) > fabs(dy)) {
		return dx > 0 ? 0 : 2;
	}
	return dy > 0 ? 1 : 3;
}

// Tells a fault of a statement once over all passes, the first only.
static void fault_once(struct placer *pl, const struct pcb_stmt *st,
		       const char *what)
{
	pl->b.failed = 1;
	for (size_t i = 0; i < pl->all->ntold; i++) {
		if (pl->all->told[i] == st->line) {
			return;
		}
	}
	pl->all->told =
		pcb_grow(pl->all->told, pl->all->ntold, sizeof *pl->all->told);
	pl->all->told[pl->all->ntold++] = st->line;
	pcb_error(&pl->b, st->line, "%s", what);
}

// A fault of the statement's form, after its first word.
static void form_fault(struct placer *pl, const struct pcb_stmt *st,
		       const char *what)
{
	char line[NAME_LEN];

	(void)snprintf(line, sizeof line, "%s: %s", st->w[0], what);
	fault_once(pl, st, line);
}

// The fault of a pin that is not there.
static void no_pin(struct placer *pl, const struct pcb_stmt *st,
		   const char *pin)
{
	char line[LINE_LEN];

	(void)snprintf(line, sizeof line, "no pin %s", pin);
	fault_once(pl, st, line);
}

static int number(const char *s)
{
	char *e = NULL;

	(void)strtod(s, &e);
	return e != s && !*e;
}

// Whether a turn is one of the four: 0, 90, 180 or 270.
static int turn_ok(const char *s)
{
	return !strcmp(s, "0") || !strcmp(s, "90") || !strcmp(s, "180") ||
	       !strcmp(s, "270");
}

// The pad of part k that the by PIN of its place statement names, or
// -1 if it names none of k's pins.
static long by_pad(struct placer *pl, const struct pcb_stmt *st, size_t k)
{
	struct pcb_end pa = { 0, 0 };

	for (int i = 0; i + 1 < st->n; i++) {
		if (!strcmp(st->w[i], "by") &&
		    pcb_pin(&pl->b, st->w[i + 1], &pa) && pa.part == k) {
			return (long)pa.pad;
		}
	}
	return -1;
}

// Whether each turn of statement st is one of the four; if not, the
// word that is wrong is told.
static int turns_ok(struct placer *pl, const struct pcb_stmt *st)
{
	for (int i = 0; i + 1 < st->n; i++) {
		if (!strcmp(st->w[i], "rot") && !turn_ok(st->w[i + 1])) {
			char what[LINE_LEN];

			(void)snprintf(what, sizeof what,
				       "'%s' is not a turn (0, 90, 180, 270)",
				       st->w[i + 1]);
			form_fault(pl, st, what);
			return 0;
		}
	}
	return 1;
}

// Whether the pin after by, word by of place statement st, is none of
// its part's.
static int by_wrong(struct placer *pl, const struct pcb_stmt *st)
{
	long k = part_named(pl, st->w[1]);

	return k >= 0 && pl->b.part[k].fp && by_pad(pl, st, (size_t)k) < 0;
}

// The word by of statement st, or -1.
static int by_word(const struct pcb_stmt *st)
{
	int by = -1;

	for (int i = 0; i < st->n; i++) {
		by = !strcmp(st->w[i], "by") ? i : by;
	}
	return by;
}

// Whether a place statement of n words before rot and by has a form of
// pcb(5); if not, the word that is wrong is told.
static int place_form_ok(struct placer *pl, const struct pcb_stmt *st, int n)
{
	int by = by_word(st);
	const char *of = st->n > 3 ? st->w[3] : "";
	int is_of = *of == 'o';
	int most = is_of ? PLACE_GAP_WORDS : PLACE_OF_WORDS;
	char what[LINE_LEN];

	if (n < 2) {
		form_fault(pl, st, "missing the part");
	} else if (n < 3) {
		form_fault(pl, st, "missing a way, or 'near'");
	} else if (!strcmp(st->w[2], "near")) {
		form_fault(pl, st, "missing the thing after 'near'");
	} else if (way_word(st->w[2]) < 0 && !(is_row(st->w[2]) && is_of)) {
		(void)snprintf(what, sizeof what,
			       "'%s' is not a way (right, left, up, down)",
			       st->w[2]);
		form_fault(pl, st, what);
	} else if (strcmp(of, "of") != 0 && strcmp(of, "from") != 0) {
		form_fault(pl, st, "missing 'of', 'from' or 'near'");
	} else if (n < PLACE_OF_WORDS) {
		form_fault(pl, st,
			   is_of ? "missing the part after 'of'" :
				   "missing the pin after 'from'");
	} else if (is_of && n > PLACE_OF_WORDS &&
		   !number(st->w[PLACE_OF_WORDS])) {
		(void)snprintf(what, sizeof what, "'%s' is not a gap",
			       st->w[PLACE_OF_WORDS]);
		form_fault(pl, st, what);
	} else if (n > most) {
		(void)snprintf(what, sizeof what, "'%s' is one word too many",
			       st->w[most]);
		form_fault(pl, st, what);
	} else if (by >= 0 && by_wrong(pl, st)) {
		(void)snprintf(what, sizeof what, "'%s' is not a pin of %s",
			       st->w[by + 1], st->w[1]);
		form_fault(pl, st, what);
	} else {
		return 1;
	}
	return 0;
}

// Whether part PART, at an offset of the part named of, is the root of
// a movable block (one with no fixed part) that does not hold of.
static int root_at_outside(const struct pcb *b, const char *part,
			   const char *of)
{
	long s = pcb_block_stmt(b, part);
	const char *g = s >= 0 ? b->stmt[s].w[1] : NULL;

	return g && !of_group(of, g) && !pcb_fixed_in(b, g);
}

// Whether place PART at DX DY [rot R] of PART has its form, of two
// parts of one block, or of the root of a movable block and a part
// outside it; if not, the word that is wrong is told.
static int at_form_ok(struct placer *pl, const struct pcb_stmt *st)
{
	int n = st->n;
	long a = n >= AT_OF_WORDS ? part_named(pl, st->w[n - 1]) : -1;
	long k = part_named(pl, st->w[1]);
	char what[LINE_LEN];

	if ((n != AT_OF_WORDS && n != AT_OF_WORDS + 2) ||
	    strcmp(st->w[n - 2], "of") != 0 ||
	    (n > AT_OF_WORDS && strcmp(st->w[AT_OF_WORDS - 2], "rot") != 0)) {
		form_fault(pl, st, "place PART at DX DY [rot R] of PART");
	} else if (!number(st->w[3]) || !number(st->w[4])) {
		(void)snprintf(what, sizeof what, "'%s %s' is no offset DX DY",
			       st->w[3], st->w[4]);
		form_fault(pl, st, what);
	} else if (a < 0) {
		(void)snprintf(what, sizeof what, "'%s' is no part",
			       st->w[n - 1]);
		form_fault(pl, st, what);
	} else if (k >= 0 &&
		   pcb_block_stmt(&pl->b, st->w[1]) !=
			   pcb_block_stmt(&pl->b, st->w[n - 1]) &&
		   !root_at_outside(&pl->b, st->w[1], st->w[n - 1])) {
		(void)snprintf(what, sizeof what,
			       "'%s' is of another block: an offset is of two "
			       "parts of one block, or of the root of a movable "
			       "block and a part outside it",
			       st->w[n - 1]);
		form_fault(pl, st, what);
	} else {
		return 1;
	}
	return 0;
}

// The last word w of statement st, or -1.
static int word_at(const struct pcb_stmt *st, const char *w)
{
	int at = -1;

	for (int i = 0; i < st->n; i++) {
		at = !strcmp(st->w[i], w) ? i : at;
	}
	return at;
}

// Whether the parts named x and y are of one block (or both of none).
static int one_block(struct placer *pl, const char *x, const char *y)
{
	return part_named(pl, y) >= 0 &&
	       pcb_block_stmt(&pl->b, x) == pcb_block_stmt(&pl->b, y);
}

// Whether place PART between A B [rot R] has its form, of three parts
// of one block; if not, what is wrong is told.
static int between_ok(struct placer *pl, const struct pcb_stmt *st, int n)
{
	if (n != PLACE_OF_WORDS || word_at(st, "align") >= 0 ||
	    word_at(st, "by") >= 0) {
		form_fault(pl, st, "place PART between A B [rot R]");
	} else if (!one_block(pl, st->w[1], st->w[3]) ||
		   !one_block(pl, st->w[1], st->w[4])) {
		form_fault(pl, st,
			   "between: A and B are parts of PART's block");
	} else {
		return 1;
	}
	return 0;
}

// Whether a row (place B row of A) is of two parts of one block, with
// no rot or by, and an align SIDE goes with WAY of THING, across the
// way and with no by; if not, what is wrong is told.
static int relation_ok(struct placer *pl, const struct pcb_stmt *st, int n)
{
	int al = word_at(st, "align");
	int side = al >= 0 && al + 1 < st->n ? way_word(st->w[al + 1]) : -1;
	int way = way_word(st->w[2]);

	if (is_row(st->w[2]) &&
	    (n != st->n || !one_block(pl, st->w[1], st->w[4]))) {
		form_fault(pl, st,
			   "row A B... [GAP]: parts of one block, no rot");
	} else if (al >= 0 && (way < 0 || strcmp(st->w[3], "of") != 0 ||
			       word_at(st, "by") >= 0 || side < 0 ||
			       side % 2 == way % 2)) {
		form_fault(pl, st,
			   "align SIDE goes with WAY of THING, SIDE across "
			   "WAY, without by");
	} else {
		return 1;
	}
	return 0;
}

// Whether a fix or place statement turns its part one of the four ways
// and, a place statement, has a form of pcb(5); if not, the word that
// is wrong is told.  Of near, near_thing tells the rest; of fix, place.
static int form_ok(struct placer *pl, const struct pcb_stmt *st)
{
	int n = st->n;
	int by = by_word(st);
	const char *of = n > 3 ? st->w[3] : "";

	if (!turns_ok(pl, st)) {
		return 0;
	}
	if (by >= 0 &&
	    (strcmp(st->w[0], "place") != 0 || strcmp(of, "of") != 0)) {
		form_fault(pl, st, "'by' goes with 'of' only");
		return 0;
	}
	if (strcmp(st->w[0], "place") != 0 || is_near(st)) {
		return 1;
	}
	if (is_at(st)) {
		return at_form_ok(pl, st);
	}
	for (int i = 0; i < 3; i++) {
		if (n >= 2 && (!strcmp(st->w[n - 2], "rot") ||
			       !strcmp(st->w[n - 2], "by") ||
			       !strcmp(st->w[n - 2], "align"))) {
			n -= 2;
		}
	}
	if (is_between(st)) {
		return between_ok(pl, st, n);
	}
	return place_form_ok(pl, st, n) && relation_ok(pl, st, n);
}

// The parts of a group, a dot after its name.
static int group_has(struct placer *pl, const char *g)
{
	for (size_t i = 0; i < pl->b.npart; i++) {
		if (of_group(pl->b.part[i].name, g) && pl->b.part[i].fp) {
			return 1;
		}
	}
	return 0;
}

// The box t of the group th: of its parts' courtyards placed; 0, the
// fault told, if none is.
static int group_box(struct placer *pl, const struct pcb_stmt *st,
		     const char *th, double t[4])
{
	t[0] = t[1] = FAR;
	t[2] = t[3] = -FAR;
	for (size_t q = 0; q < pl->b.npart; q++) {
		double c[4];

		if (!of_group(pl->b.part[q].name, th) ||
		    !pl->b.part[q].placed || !pl->b.part[q].fp) {
			continue;
		}
		pcb_court(&pl->b.part[q], c);
		t[0] = fmin(t[0], c[0]);
		t[1] = fmin(t[1], c[1]);
		t[2] = fmax(t[2], c[2]);
		t[3] = fmax(t[3], c[3]);
	}
	if (t[2] < t[0]) {
		pcb_error(&pl->b, st->line, "no part of %s is placed", th);
		return 0;
	}
	return 1;
}

// The box t of what a near statement of n words is near: the edge (its
// room inside), cutout [N], a part, a pin or a group; the words after
// it start at the word i of no.  Returns 0, the fault told, if it is none.
static int near_box(struct placer *pl, const struct pcb_stmt *st, int n,
		    struct near_of *no)
{
	const char *th = st->w[3];
	double *t = no->t;
	long k = part_named(pl, th);
	struct pcb_end pa = { 0, 0 };

	t[0] = t[1] = FAR;
	t[2] = t[3] = -FAR;
	if (!strcmp(th, "edge")) {
		memcpy(t, pl->b.board, sizeof pl->b.board);
		no->inside = 1;
	} else if (!strcmp(th, "cutout")) {
		int c = 1;

		if (no->i < n && strspn(st->w[no->i], "0123456789") ==
					 strlen(st->w[no->i])) {
			c = (int)strtol(st->w[no->i++], NULL, DECIMAL);
		}
		if (c < 1 || (size_t)c > pl->b.ncut) {
			pcb_error(&pl->b, st->line, "no cutout %d", c);
			return 0;
		}
		memcpy(t, pl->b.cut[c - 1], sizeof pl->b.cut[0]);
	} else if (k >= 0 && pl->b.part[k].fp) {
		if (!pl->b.part[k].placed) {
			pcb_error(&pl->b, st->line, "%s is not placed", th);
			return 0;
		}
		pcb_court(&pl->b.part[k], t);
	} else if (pcb_pin(&pl->b, th, &pa)) {
		struct pcb_spot sp;

		if (!pl->b.part[pa.part].placed) {
			pcb_error(&pl->b, st->line, "%s is not placed", th);
			return 0;
		}
		pcb_spot(&pl->b, &pl->b.part[pa.part], pa.pad, &sp);
		t[0] = sp.x - (sp.w / 2);
		t[1] = sp.y - (sp.h / 2);
		t[2] = sp.x + (sp.w / 2);
		t[3] = sp.y + (sp.h / 2);
	} else if (group_has(pl, th)) {
		return group_box(pl, st, th, t);
	} else {
		pcb_error(&pl->b, st->line,
			  "place PART|GROUP near PART|GROUP|PIN|cutout "
			  "[N]|edge [WAY] [GAP]");
		return 0;
	}
	return 1;
}

// What a near statement is near, as a box, and the words after it: the
// way (-1 any) and the gap; inside is set for the edge, whose room is
// inside it.  Returns 0, the fault told, if it is not so.
static int near_thing(struct placer *pl, const struct pcb_stmt *st, int n,
		      struct near_of *no)
{
	no->way = -1;
	no->gap = 0;
	no->inside = 0;
	no->i = 4;
	if (!near_box(pl, st, n, no)) {
		return 0;
	}
	if (no->i < n && way_word(st->w[no->i]) >= 0) {
		no->way = way_word(st->w[no->i++]);
	}
	if (no->i < n) {
		char *e = NULL;

		no->gap = strtod(st->w[no->i], &e);
		no->i += *e || !(no->gap >= 0) ? 0 : 1;
	}
	if (no->i != n) {
		pcb_error(&pl->b, st->line,
			  "place PART|GROUP near PART|GROUP|PIN|cutout "
			  "[N]|edge [WAY] [GAP]");
		return 0;
	}
	return 1;
}

// What moves: part k, or block b if b is 0 or more (its root k).
struct mover {
	size_t k;
	long b;
};

static int set_clear(struct placer *pl, struct mover m)
{
	return m.b >= 0 ? block_clear(pl, (size_t)m.b) : clear(pl, m.k);
}

// Whether rule edge excepts part k, by its name or its group's.
static int edge_excepted(const struct placer *pl, size_t k)
{
	for (size_t i = 0; i < pl->b.nexcept; i++) {
		if (!strcmp(pl->b.edge_except[i], pl->b.part[k].name) ||
		    of_group(pl->b.part[k].name, pl->b.edge_except[i])) {
			return 1;
		}
	}
	return 0;
}

// Whether part k keeps the edge rule, its courtyard that far inside the
// outline and off the cutouts, where the outline is known (on the
// board), unless the rule excepts it.
static int keeps_edge(const struct placer *pl, size_t k)
{
	if ((pl->scope && !pl->b.onboard) || edge_excepted(pl, k)) {
		return 1;
	}
	return pcb_court_edge(&pl->b, &pl->b.part[k], 0) >= pl->b.edge - TOUCH;
}

// Whether what m moves stands clear, a spot of a near statement: its
// courtyards inside the board by the edge rule too.
static int near_clear(struct placer *pl, struct mover m)
{
	for (size_t i = 0; i < pl->b.npart; i++) {
		if ((m.b >= 0 ? pl->block_of[i] == m.b : i == m.k) &&
		    !keeps_edge(pl, i)) {
			return 0;
		}
	}
	return set_clear(pl, m);
}

// Moves part k, or block b, of m by (dx, dy).
static void set_move(struct placer *pl, struct mover m, double dx, double dy)
{
	for (size_t i = 0; i < pl->b.npart; i++) {
		if (m.b >= 0 ? pl->block_of[i] == m.b : i == m.k) {
			pl->b.part[i].x += dx;
			pl->b.part[i].y += dy;
		}
	}
}

// The box of the courtyards of what m moves, into c.
static void mover_box(const struct placer *pl, struct mover m, double c[4])
{
	c[0] = c[1] = FAR;
	c[2] = c[3] = -FAR;
	for (size_t i = 0; i < pl->b.npart; i++) {
		double e[4];

		if (m.b >= 0 ? pl->block_of[i] != m.b : i != m.k) {
			continue;
		}
		pcb_court(&pl->b.part[i], e);
		c[0] = fmin(c[0], e[0]);
		c[1] = fmin(c[1], e[1]);
		c[2] = fmax(c[2], e[2]);
		c[3] = fmax(c[3], e[3]);
	}
}

// A spot a near statement tries for a box w by h: on side sd of the
// thing, d out from it (in, of the edge), along it by along.
struct near_try {
	int sd;
	double d;
	double along;
	int inside;
	double w, h;
};

// The lower left of the box of nt where it would stand at its spot by
// the box t of the thing: past the side, or inside the edge.
static void near_spot(const double t[4], const struct near_try *nt,
		      double xy[2])
{
	double w = nt->w;
	double h = nt->h;
	double d = nt->d;

	xy[0] = ((t[0] + t[2] - w) / 2) + nt->along;
	xy[1] = ((t[1] + t[3] - h) / 2) + nt->along;
	if (nt->sd == 0) {
		xy[0] = nt->inside ? t[2] - d - w : t[2] + d;
	} else if (nt->sd == 2) {
		xy[0] = nt->inside ? t[0] + d : t[0] - d - w;
	} else if (nt->sd == 1) {
		xy[1] = nt->inside ? t[3] - d - h : t[3] + d;
	} else {
		xy[1] = nt->inside ? t[1] + d : t[1] - d - h;
	}
}

// A spot a near statement tries: its side, how far out and along, and
// how far its box stands from the thing's (key), for the order.
struct near_cand {
	int sd;
	double d, along, key;
};

// The nearer spot first; of two as near, the one nearer the middle of
// the side, then the positive way along, then the side.
static int by_near(const void *lhs, const void *rhs)
{
	const struct near_cand *a = lhs;
	const struct near_cand *c = rhs;

	if (fabs(a->key - c->key) > NEAR_STEP / 1000) {
		return a->key < c->key ? -1 : 1;
	}
	if (fabs(fabs(a->along) - fabs(c->along)) > NEAR_STEP / 1000) {
		return fabs(a->along) < fabs(c->along) ? -1 : 1;
	}
	if ((a->along > 0) != (c->along > 0)) {
		return a->along > 0 ? -1 : 1;
	}
	return a->sd - c->sd;
}

// Takes into cand, at *nc, the spots on side sd of the thing of box t
// for a box w by h whose distance from it, the gap of their boxes, is
// in [r0, r1): out d from the side (gap at least) and along it, on the
// steps of the search; their lateral gap counts, so a spot off the end
// of the side stands as far as it is.  Of the edge (inside) the spots
// lie along the side only.
static void near_ring(const double t[4], const struct near_try *nt, int sd,
		      double gap, const double r[2], struct near_cand **cand,
		      size_t nc[2])
{
	double half = sd % 2 ? (t[2] - t[0] + nt->w) / 2 :
			       (t[3] - t[1] + nt->h) / 2;
	long most = (long)ceil((half + r[1]) / NEAR_STEP);

	for (long j = -most; j <= most; j++) {
		double along = (double)j * NEAR_STEP;
		double lat = fmax(0, fabs(along) - half);
		double lo = 0;
		long a0 = 0;

		if (lat >= r[1] || (nt->inside && lat > 0)) {
			continue;
		}
		lo = fmax(gap, sqrt(fmax(0, (r[0] * r[0]) - (lat * lat))));
		a0 = (long)ceil(((lo - gap) / NEAR_STEP) - 1e-6);
		for (long ai = a0 < 0 ? 0 : a0;; ai++) {
			double d = gap + ((double)ai * NEAR_STEP);
			double key = hypot(d, lat);

			if (key >= r[1] - 1e-9) {
				break;
			}
			if (key < r[0] - 1e-9) {
				continue;
			}
			if (nc[0] == nc[1]) {
				nc[1] = 2 * nc[1] + 1;
				*cand = realloc(*cand, nc[1] * sizeof **cand);
				if (!*cand) {
					pcb_die("out of memory");
				}
			}
			(*cand)[nc[0]].sd = sd;
			(*cand)[nc[0]].d = d;
			(*cand)[nc[0]].along = along;
			(*cand)[nc[0]++].key = key;
		}
	}
}

// Carries out a near statement for what m moves: the nearest spot where
// the courtyard (of a block, the box of its parts' courtyards) is
// clear, searching outward from what it is near by the distance of the
// two boxes, at the gap from it at least, on the side the way says or
// any; of spots as near, the one nearest the middle of the side.  Of
// the edge, the spot is inside it.  Returns 0 if none is.
static int near_search(struct placer *pl, struct mover m,
		       const struct pcb_stmt *st, int n)
{
	struct near_of no;
	double c[4];
	struct near_try nt = { 0, 0, 0, 0, 0, 0 };
	struct near_cand *cand = NULL;
	size_t nc[2] = { 0, 0 }; // The spots of the ring, and room.
	int found = 0;

	if (!near_thing(pl, st, n, &no)) {
		return 0;
	}
	nt.inside = no.inside;
	mover_box(pl, m, c);
	nt.w = c[2] - c[0];
	nt.h = c[3] - c[1];
	for (int di = 0; !found && di <= NEAR_FAR; di++) {
		const double r[2] = { no.gap + (di * NEAR_STEP),
				      no.gap + ((di + 1) * NEAR_STEP) };

		nc[0] = 0;
		for (int sd = 0; sd < 4; sd++) {
			if (no.way < 0 || sd == no.way) {
				near_ring(no.t, &nt, sd, no.gap, r, &cand, nc);
			}
		}
		if (nc[0]) {
			qsort(cand, nc[0], sizeof *cand, by_near);
		}
		for (size_t i = 0; !found && i < nc[0]; i++) {
			double xy[2];

			nt.sd = cand[i].sd;
			nt.d = cand[i].d;
			nt.along = cand[i].along;
			near_spot(no.t, &nt, xy);
			set_move(pl, m, xy[0] - c[0], xy[1] - c[1]);
			found = near_clear(pl, m);
			if (!found) {
				set_move(pl, m, c[0] - xy[0], c[1] - xy[1]);
			}
		}
	}
	free(cand);
	return found;
}

// A part being placed by its statement st: the turn it says (-1 for
// none), the words before rot or by, its way (-1 for none), and how it
// was placed, for -v.
struct placing {
	size_t k;
	const struct pcb_stmt *st;
	int rot;
	int n;
	int way;
	const char *how;
};

// The turn part a stands at in every round, where this round places it
// not: fixed, its fix statement's; of a block, its section's (a block
// moves unturned); -1 if neither knows it.
static int known_turn(struct placer *pl, size_t a)
{
	const char *name = pl->b.part[a].name;
	long s = pcb_block_stmt(&pl->b, name);
	char *text = NULL;
	FILE *f = NULL;
	struct pcb lk;
	int rot = -1;

	for (size_t i = 0; i < pl->b.nstmt; i++) {
		const struct pcb_stmt *st = &pl->b.stmt[i];

		if (!strcmp(st->w[0], "fix") && st->n >= 2 &&
		    !strcmp(st->w[1], name)) {
			rot = 0;
			for (int j = 2; j + 1 < st->n; j++) {
				rot = !strcmp(st->w[j], "rot") ?
					      (int)strtol(st->w[j + 1], NULL,
							  DECIMAL) :
					      rot;
			}
			return rot;
		}
	}
	text = s >= 0 ? pcb_section(&pl->b, pl->b.stmt[s].w[1]) : NULL;
	f = text ? text_stream(text, strlen(text)) : NULL;
	if (!f) {
		return -1;
	}
	pcb_read(&lk, pl->b.file, pl->lib, f, NULL);
	(void)fclose(f);
	rot = a < lk.npart && lk.part[a].placed ? lk.part[a].rot : -1;
	pcb_free(&lk);
	return rot;
}

static void place_root(struct placer *pl, const struct placing *pg)
{
	const struct pcb_stmt *st = pg->st;
	struct pcb_part *q = &pl->b.part[pg->k];
	struct pcb_end pin = { 0, 0 };
	int rot = pg->rot;

	q->x = q->y = 0;
	q->rot = rot < 0 ? 0 : rot;
	// A root at an offset of a part outside: turned R from it, as it
	// stands where this round does not place it.
	if (is_at(st) && pl->anchor[pg->k] >= 0) {
		int t = known_turn(pl, (size_t)pl->anchor[pg->k]);

		q->rot = t >= 0 ? (q->rot + t) % TURN : q->rot;
	}
	q->bottom = !strcmp(st->w[0], "fix") &&
		    !strcmp(st->w[st->n - 1], "bottom");
	if (rot < 0 && pg->n >= PLACE_OF_WORDS && !strcmp(st->w[3], "from") &&
	    pcb_pin(&pl->b, st->w[4], &pin) && way_word(st->w[2]) >= 0) {
		rot = root_turn(pl, pg->k, pin, way_word(st->w[2]));
		q->rot = rot < 0 ? 0 : rot;
	}
}

// fix PART at X Y [rot R] [bottom].
static int place_fix(struct placer *pl, struct placing *pg)
{
	const struct pcb_stmt *st = pg->st;
	struct pcb_part *q = &pl->b.part[pg->k];

	if (pg->n < FIX_WORDS || strcmp(st->w[2], "at") != 0) {
		pcb_error(&pl->b, st->line, "fix PART at X Y [rot R] [bottom]");
		return 0;
	}
	q->x = strtod(st->w[3], NULL);
	q->y = strtod(st->w[4], NULL);
	q->rot = pg->rot < 0 ? 0 : pg->rot;
	q->bottom = !strcmp(st->w[st->n - 1], "bottom");
	pg->how = "fixed";
	return 1;
}

// place PART near THING: the nearest room; a block's root (block set)
// is left for the block to search whole.
static int place_near(struct placer *pl, struct placing *pg, int block)
{
	struct pcb_part *q = &pl->b.part[pg->k];
	struct mover m = { pg->k, -1 };

	q->rot = pg->rot < 0 ? 0 : pg->rot;
	q->bottom = 0;
	q->x = q->y = 0;
	q->placed = 1;
	if (block) {
		return 1;
	}
	if (!near_search(pl, m, pg->st, pg->n)) {
		q->placed = 0;
		pcb_error(&pl->b, pg->st->line, "no room for %s (%s) near %s",
			  q->name, pcb_ref(q), pg->st->w[3]);
		return 0;
	}
	pg->how = "nearest room";
	return 1;
}

// Part k of placing pg, placed exactly (a row, an align, between),
// where it stands: not clear, it is a fault naming what is in the way,
// and it is not placed; no slide, no push.
static int exact_clear(struct placer *pl, struct placing *pg)
{
	struct pcb_part *q = &pl->b.part[pg->k];
	char what[WHY_LEN];

	pg->way = -1;
	q->placed = 1;
	if (!in_way(pl, pg->k, what, sizeof what)) {
		return 1;
	}
	q->placed = 0;
	pcb_error(&pl->b, pg->st->line,
		  "%s (%s) is not clear where it is placed: in the way, %s",
		  q->name, pcb_ref(q), what);
	return 0;
}

// place PART between A B [rot R]: centered in the gap between their
// courtyards (across it, on the middle of their overlap), turned as A
// unless said, on A's side; exact.
static int place_between(struct placer *pl, struct placing *pg)
{
	struct pcb_part *q = &pl->b.part[pg->k];
	const struct pcb_part *a = &pl->b.part[pl->anchor[pg->k]];
	double c[4];
	double d[4];
	double e[4];

	q->rot = pg->rot >= 0 ? pg->rot : a->rot;
	q->bottom = a->bottom;
	q->x = q->y = 0;
	pcb_court(q, c);
	pcb_court(a, d);
	pcb_court(&pl->b.part[second_anchor(pl, pg->k)], e);
	q->x = ((fmax(d[0], e[0]) + fmin(d[2], e[2]) - c[0] - c[2]) / 2);
	q->y = ((fmax(d[1], e[1]) + fmin(d[3], e[3]) - c[1] - c[3]) / 2);
	pg->how = "between";
	return exact_clear(pl, pg);
}

// place PART WAY of THING [GAP]: as said, or turned the way of the
// shortest ratsnest.
static int place_of_stmt(struct placer *pl, struct placing *pg)
{
	const struct pcb_stmt *st = pg->st;
	size_t k = pg->k;
	int al = word_at(st, "align");
	struct against ag = { st->w[4],
			      (size_t)pl->anchor[k],
			      0,
			      GAP,
			      0,
			      by_pad(pl, st, k),
			      al >= 0 ? way_word(st->w[al + 1]) : -1 };
	const struct pcb_part *a = &pl->b.part[ag.a];
	int exact = is_row(st->w[2]) || ag.align >= 0;
	double best = FAR;
	int br = 0;

	pg->way = is_row(st->w[2]) ? row_way(st->w[2], a) : way_word(st->w[2]);
	ag.way = pg->way;
	if (pg->way < 0) {
		pcb_error(&pl->b, st->line, "place PART WAY of THING [GAP]");
		return 0;
	}
	if (pg->n == PLACE_GAP_WORDS) {
		ag.gap = strtod(st->w[PLACE_GAP_WORDS - 1], NULL);
	}
	if (pg->rot >= 0 || is_row(st->w[2])) {
		ag.rot = pg->rot >= 0 ? pg->rot : a->rot;
		place_of(pl, k, &ag);
		pg->how = exact ? "exact" : "said";
		return !exact || exact_clear(pl, pg);
	}
	for (int r = 0; r < TURN; r += QUARTER) {
		double len = NAN;

		ag.rot = r;
		place_of(pl, k, &ag);
		len = exact || push(pl, k, &dirs[pg->way]) ? ratsnest(pl, k) :
							     FAR;
		if (len < best - TOUCH) {
			best = len;
			br = r;
		}
	}
	ag.rot = br;
	place_of(pl, k, &ag);
	pg->how = "shortest ratsnest";
	return !exact || exact_clear(pl, pg);
}

// The turn of part k placed from pin the way way that lays its pad of
// the pin's net nearest the pin, the shorter ratsnest after.
static int nearest_turn(struct placer *pl, size_t k, struct pcb_end pin,
			int way)
{
	struct pcb_part *q = &pl->b.part[k];
	int net = pcb_net_of(&pl->b, pin.part, pin.pad);
	double best = FAR;
	int br = 0;

	for (int r = 0; r < TURN; r += QUARTER) {
		struct pcb_spot ps;
		struct pcb_spot own;
		double len = 0;

		place_at(pl, k, pin, (struct lay){ way, r });
		pcb_spot(&pl->b, &pl->b.part[pin.part], pin.pad, &ps);
		for (size_t p = 0; p < q->fp->npad; p++) {
			if (pcb_net_of(&pl->b, k, p) == net) {
				pcb_spot(&pl->b, q, p, &own);
				len = hypot(own.x - ps.x, own.y - ps.y);
				break;
			}
		}
		len += ratsnest(pl, k) * RATS_SHARE;
		if (len < best - TOUCH) {
			best = len;
			br = r;
		}
	}
	return br;
}

// place PART WAY from PIN: lying along the way, the pad of the net
// toward the pin, unless turned as said.
static int place_from_stmt(struct placer *pl, struct placing *pg)
{
	const struct pcb_stmt *st = pg->st;
	struct pcb_end pin = { 0, 0 };

	if (!pcb_pin(&pl->b, st->w[4], &pin)) {
		pcb_error(&pl->b, st->line, "no pin %s", st->w[4]);
		return 0;
	}
	pg->way = way_word(st->w[2]);
	if (pg->way < 0) {
		pcb_error(&pl->b, st->line, "place PART WAY from PIN");
		return 0;
	}
	if (pg->rot < 0) {
		pg->rot = nearest_turn(pl, pg->k, pin, pg->way);
		pg->how = "its pad nearest the pin";
	} else {
		pg->how = "said";
	}
	place_at(pl, pg->k, pin, (struct lay){ pg->way, pg->rot });
	return 1;
}

// The statement of part k: its turn, and the words before rot or by.
static struct placing placing_of(const struct placer *pl, size_t k)
{
	const struct pcb_stmt *st = &pl->b.stmt[pl->stmt_of[k]];
	struct placing pg = { k, st, -1, st->n, -1, "" };

	for (int i = 0; i + 1 < st->n; i++) {
		if (!strcmp(st->w[i], "rot")) {
			pg.rot = (int)strtol(st->w[i + 1], NULL, DECIMAL);
		}
		if (!strcmp(st->w[i], "rot") || !strcmp(st->w[i], "by") ||
		    !strcmp(st->w[i], "align")) {
			pg.n = i < pg.n ? i : pg.n;
		}
	}
	return pg;
}

// place PART at DX DY [rot R] of PART: its origin at the offset from the
// anchor's, in the anchor's frame as it stands, turned R from it, on its
// side; exact, so a spot not clear is a fault naming what is in the way.
static int place_offset(struct placer *pl, struct placing *pg)
{
	const struct pcb_stmt *st = pg->st;
	struct pcb_part *q = &pl->b.part[pg->k];
	const struct pcb_part *a = &pl->b.part[pl->anchor[pg->k]];
	double d[2] = { strtod(st->w[3], NULL), strtod(st->w[4], NULL) };
	char what[WHY_LEN];

	// The offset turned as the anchor stands, a quarter at a time.
	for (int r = a->rot; r > 0; r -= QUARTER) {
		double x = d[0];

		d[0] = -d[1];
		d[1] = x;
	}
	q->x = a->x + d[0];
	q->y = a->y + d[1];
	q->rot = (a->rot + (pg->rot < 0 ? 0 : pg->rot)) % TURN;
	q->bottom = a->bottom;
	pg->how = "at its offset";
	q->placed = 1;
	// A block's root: the block stands unturned, its root as its lock
	// has it, which must be R from the anchor; the block is tested
	// whole (place_block).
	if (pl->block_of[pg->k] >= 0 &&
	    pl->blocks[pl->block_of[pg->k]].root == (long)pg->k) {
		const struct block *bl = &pl->blocks[pl->block_of[pg->k]];
		int r = placing_of(pl, pg->k).rot;
		int want = (a->rot + (r < 0 ? 0 : r)) % TURN;

		q->rot = bl->lock.part[pg->k].rot;
		if (q->rot != want) {
			q->placed = 0;
			pcb_error(&pl->b, st->line,
				  "block %s: its root %s (%s) is turned %d in "
				  "its section, but at its offset of %s (%s) it "
				  "is turned %d: lay the block out again",
				  bl->group, q->name, pcb_ref(q), q->rot,
				  a->name, pcb_ref(a), want);
			return 0;
		}
		return 1;
	}
	if (in_way(pl, pg->k, what, sizeof what)) {
		q->placed = 0;
		pcb_error(&pl->b, st->line,
			  "%s (%s) at its offset of %s (%s) is not clear: in "
			  "the way, %s",
			  q->name, pcb_ref(q), a->name, pcb_ref(a), what);
		return 0;
	}
	return 1;
}

// Carries out the placing pg by its kind of statement; returns 0 if it
// cannot be.
static int place_by(struct placer *pl, struct placing *pg, int block)
{
	const struct pcb_stmt *st = pg->st;
	size_t k = pg->k;

	if (pl->scope && !pl->b.onboard &&
	    (pl->anchor[k] < 0 || !in_scope(pl, (size_t)pl->anchor[k]))) {
		place_root(pl, pg);
		pg->how = "the root of the group, at its origin";
		return 1;
	}
	if (pl->scope && pl->anchor[k] >= 0 &&
	    !in_scope(pl, (size_t)pl->anchor[k]) &&
	    !pl->b.part[pl->anchor[k]].outside) {
		const struct pcb_part *a = &pl->b.part[pl->anchor[k]];

		pcb_error(&pl->b, st->line,
			  "%s (%s) is placed against %s (%s), outside the "
			  "block %s, which holds a fixed part and so is laid "
			  "out where it stands, among its own parts and the "
			  "parts fixed: place it against a part of %s",
			  pl->b.part[k].name, pcb_ref(&pl->b.part[k]), a->name,
			  pcb_ref(a), pl->scope, pl->scope);
		return 0;
	}
	if (!strcmp(st->w[0], "fix")) {
		return place_fix(pl, pg);
	}
	if (is_near(st)) {
		return place_near(pl, pg, block);
	}
	if (is_at(st)) {
		return place_offset(pl, pg);
	}
	if (is_between(st)) {
		return place_between(pl, pg);
	}
	if (pg->n >= PLACE_OF_WORDS && !strcmp(st->w[3], "of")) {
		return place_of_stmt(pl, pg);
	}
	if (pg->n >= PLACE_OF_WORDS && !strcmp(st->w[3], "from")) {
		return place_from_stmt(pl, pg);
	}
	pcb_error(&pl->b, st->line, "place PART WAY of THING, or WAY from PIN");
	return 0;
}

// Pushes part k of placing pg out its way until it stands clear, and
// tells if it is pushed far; returns 0 if it leaves the board first.
static int push_told(struct placer *pl, size_t k, const struct placing *pg)
{
	const struct pcb_part *q = &pl->b.part[k];
	struct asked a;
	char who[NAME_LEN];

	ask_part(pl, k, &a);
	if (!push(pl, k, &dirs[pg->way])) {
		return 0;
	}
	(void)snprintf(who, sizeof who, "%s (%s)", q->name, pcb_ref(q));
	tell_far(pl, pg->st, who, &a, q->x, q->y);
	return 1;
}

// Carries out the statement of part k, turned as *block_rot says if it
// is given (the root of a block, whose turn its lock has); a block's
// root is not pushed here (the block is, whole), and its way goes to
// *way_out.  Returns 0 if it cannot be.
static int place(struct placer *pl, size_t k, const int *block_rot,
		 int *way_out)
{
	static const char *const ways[] = { "right", "up", "left", "down" };
	struct placing pg = placing_of(pl, k);
	struct pcb_part *q = &pl->b.part[k];
	const struct pcb_stmt *st = pg.st;

	if (block_rot) {
		pg.rot = *block_rot;
	}
	if (!place_by(pl, &pg, way_out != NULL)) {
		return 0;
	}
	q->placed = 1;
	if (way_out) {
		*way_out = pg.way;
		return 1;
	}
	if (pg.way >= 0 && !push_told(pl, k, &pg)) {
		q->placed = 0;
		pcb_error(&pl->b, st->line,
			  "no room for %s (%s) %s of its anchor", q->name,
			  pcb_ref(q), ways[pg.way]);
		return 0;
	}
	free(q->by);
	q->by = pcb_by(&pl->b, k, st);
	if (pl->all->verbose) {
		(void)fprintf(stderr,
			      "%s:%d: %s (%s) at %.3f %.3f rot %d: %s\n",
			      pl->b.file, st->line, q->name, pcb_ref(q), q->x,
			      q->y, q->rot, pg.how);
	}
	return 1;
}

// Moves block b, placed whole from a pin by statement st the way way,
// to stand as one part of two sides would: the box of its courtyards
// centered on the pin across the way, starting at the anchor's
// courtyard along it.
static void center_block(struct placer *pl, size_t b, const struct pcb_stmt *st,
			 int way)
{
	struct pcb_end pa = { 0, 0 };
	struct pcb_spot pin;
	double c[4] = { FAR, FAR, -FAR, -FAR };
	double d[4];
	double dx = NAN;
	double dy = NAN;

	if (!pcb_pin(&pl->b, st->w[4], &pa) || way < 0) {
		return;
	}
	pcb_spot(&pl->b, &pl->b.part[pa.part], pa.pad, &pin);
	pcb_court(&pl->b.part[pa.part], d);
	for (size_t i = 0; i < pl->b.npart; i++) {
		double e[4];

		if (pl->block_of[i] != (long)b) {
			continue;
		}
		pcb_court(&pl->b.part[i], e);
		c[0] = fmin(c[0], e[0]);
		c[1] = fmin(c[1], e[1]);
		c[2] = fmax(c[2], e[2]);
		c[3] = fmax(c[3], e[3]);
	}
	if (c[0] > c[2]) {
		return;
	}
	if (way == 1 || way == 3) {
		dx = pin.x - (c[0] + c[2]) / 2;
		dy = way == 1 ? d[3] + GAP - c[1] : d[1] - GAP - c[3];
	} else {
		dy = pin.y - (c[1] + c[3]) / 2;
		dx = way == 0 ? d[2] + GAP - c[0] : d[0] - GAP - c[2];
	}
	// By whole steps of the lock's 0.1 um, as the block moves.
	dx = round(dx * LOCK_UNITS) / LOCK_UNITS;
	dy = round(dy * LOCK_UNITS) / LOCK_UNITS;
	for (size_t i = 0; i < pl->b.npart; i++) {
		if (pl->block_of[i] == (long)b) {
			pl->b.part[i].x += dx;
			pl->b.part[i].y += dy;
		}
	}
}

// Moves block b, its root placed by place ROOT WAY of THING [GAP], along
// the way, so that the box of its courtyards, not the root's alone,
// starts at the gap off the box of the thing.
static void gap_block(struct placer *pl, size_t b, size_t r, int way)
{
	const struct placing pg = placing_of(pl, r);
	const struct pcb_stmt *st = pg.st;
	double gap = GAP;
	double c[4];
	double d[4];
	double dx = 0;
	double dy = 0;

	if (way < 0 || pg.n < PLACE_OF_WORDS || strcmp(st->w[3], "of") != 0 ||
	    !strcmp(st->w[4], pl->blocks[b].group) ||
	    of_group(st->w[4], pl->blocks[b].group) ||
	    of_group(pl->blocks[b].group, st->w[4])) {
		return;
	}
	if (pg.n == PLACE_GAP_WORDS) {
		gap = strtod(st->w[PLACE_GAP_WORDS - 1], NULL);
	}
	block_box(pl, b, c);
	thing_box(pl, st->w[4], d);
	if (c[0] > c[2] || d[0] > d[2]) {
		return;
	}
	if (way == 0) {
		dx = d[2] + gap - c[0];
	} else if (way == 2) {
		dx = d[0] - gap - c[2];
	} else if (way == 1) {
		dy = d[3] + gap - c[1];
	} else {
		dy = d[1] - gap - c[3];
	}
	// By whole steps of the lock's 0.1 um, as the block moves.
	dx = round(dx * LOCK_UNITS) / LOCK_UNITS;
	dy = round(dy * LOCK_UNITS) / LOCK_UNITS;
	for (size_t i = 0; i < pl->b.npart; i++) {
		if (pl->block_of[i] == (long)b) {
			pl->b.part[i].x += dx;
			pl->b.part[i].y += dy;
		}
	}
}

// Pushes block b out the way d until it stands clear, and tells if it
// is pushed far; returns 0 if it leaves the board.
static int push_block_told(struct placer *pl, size_t b, const struct dir *d)
{
	const struct block *bl = &pl->blocks[b];
	size_t r = (size_t)bl->root;
	struct asked a;
	char who[NAME_LEN];

	ask_block(pl, b, r, &a);
	if (!push_block(pl, b, d)) {
		pcb_error(&pl->b, pl->b.stmt[pl->stmt_of[r]].line,
			  "no room for block %s; in the way where it asks: "
			  "%s; %s; it is not placed",
			  bl->group, a.what[0] ? a.what : "nothing",
			  knows_outline(pl) ?
				  "pushed out its way to the board's edge" :
				  "pushed out its way 200 mm, as far as a "
				  "group laid out alone goes");
		return 0;
	}
	(void)snprintf(who, sizeof who, "block %s", bl->group);
	tell_far(pl, &pl->b.stmt[pl->stmt_of[r]], who, &a, pl->b.part[r].x,
		 pl->b.part[r].y);
	return 1;
}

// Whether part k is fixed by its statement.
static int is_fixed(const struct placer *pl, size_t k)
{
	return pl->stmt_of[k] >= 0 &&
	       !strcmp(pl->b.stmt[pl->stmt_of[k]].w[0], "fix");
}

// Tells each part of block b, placed with its root, that does not
// stand where its fix statement puts it: of a copy, its fixed parts are
// not where its source's stand, relative to each other.
static void fixed_where(struct placer *pl, size_t b)
{
	const struct block *bl = &pl->blocks[b];
	const struct pcb_part *r = &pl->b.part[bl->root];

	for (size_t i = 0; i < pl->b.npart; i++) {
		const struct pcb_stmt *st = NULL;
		const struct pcb_part *q = &pl->b.part[i];
		double x = NAN;
		double y = NAN;

		if (pl->block_of[i] != (long)b || !is_fixed(pl, i)) {
			continue;
		}
		st = &pl->b.stmt[pl->stmt_of[i]];
		if (st->n < FIX_WORDS) {
			continue;
		}
		x = strtod(st->w[3], NULL);
		y = strtod(st->w[4], NULL);
		if (fabs(q->x - x) > HALF_UNIT || fabs(q->y - y) > HALF_UNIT) {
			pcb_error(&pl->b, st->line,
				  "block %s: %s (%s) is fixed at %.4f %.4f, "
				  "but the block, fixed by %s (%s), puts it at "
				  "%.4f %.4f: a block's fixed parts stand "
				  "relative to each other as its lock (of a "
				  "copy, its source's) has them; fix them so, "
				  "or lay the block out again",
				  bl->group, q->name, pcb_ref(q), x, y, r->name,
				  pcb_ref(r), q->x, q->y);
		}
	}
}

// Takes the place of every part of block b back: a block with no room
// is not placed, never written where the search left it.
static int unplace_block(struct placer *pl, size_t b)
{
	for (size_t i = 0; i < pl->b.npart; i++) {
		if (pl->block_of[i] == (long)b) {
			pl->b.part[i].placed = 0;
		}
	}
	return 0;
}

// Places block b: its root by its statement, turned as its lock has it;
// its parts as its lock has them, moved with the root, unturned; then
// pushed out the root's way until it stands clear.  With no room it is
// not placed.
static int place_block(struct placer *pl, size_t b)
{
	const struct block *bl = &pl->blocks[b];
	size_t r = (size_t)bl->root;
	const struct pcb_part *lr = &bl->lock.part[r];
	double tx = NAN;
	double ty = NAN;
	int way = -1;

	if (!lr->placed) {
		pcb_error(&pl->b, pl->b.stmt[pl->stmt_of[r]].line,
			  "block %s: its lock does not place %s (%s)",
			  bl->group, pl->b.part[r].name,
			  pcb_ref(&pl->b.part[r]));
		return 0;
	}
	if (bl->fixed == ROOTED) {
		// Its roots stand where its own round put them.
		pl->b.part[r].x = lr->x;
		pl->b.part[r].y = lr->y;
	} else if (!place(pl, r, &lr->rot, &way)) {
		return 0;
	}
	// A move by whole steps of the lock's 0.1 um, so the parts stand
	// to the digit as the block's lock has them, relative to each other.
	tx = round((pl->b.part[r].x - lr->x) * LOCK_UNITS) / LOCK_UNITS;
	ty = round((pl->b.part[r].y - lr->y) * LOCK_UNITS) / LOCK_UNITS;
	for (size_t i = 0; i < pl->b.npart; i++) {
		const struct pcb_part *l = &bl->lock.part[i];

		if (pl->block_of[i] != (long)b) {
			continue;
		}
		if (!l->placed) {
			pcb_error(&pl->b, 0,
				  "block %s: its lock does not place %s",
				  bl->group, pl->b.part[i].name);
			continue;
		}
		pl->b.part[i].x = l->x + tx;
		pl->b.part[i].y = l->y + ty;
		pl->b.part[i].rot = l->rot;
		pl->b.part[i].bottom = l->bottom;
		pl->b.part[i].placed = 1;
		free(pl->b.part[i].by);
		pl->b.part[i].by = pcb_strdup(l->by ? l->by : "by");
	}
	if (bl->fixed) {
		fixed_where(pl, b);
	}
	if (bl->whole) {
		center_block(pl, b, &pl->b.stmt[pl->stmt_of[r]], way);
	} else {
		gap_block(pl, b, r, way);
	}
	if (bl->fixed != ROOTED && is_near(&pl->b.stmt[pl->stmt_of[r]])) {
		const struct pcb_stmt *st = &pl->b.stmt[pl->stmt_of[r]];
		int n = st->n;

		for (int i = 0; i + 1 < st->n; i++) {
			n = !strcmp(st->w[i], "rot") ? i : n;
		}
		if (!near_search(pl, (struct mover){ r, (long)b }, st, n)) {
			pcb_error(&pl->b, st->line,
				  "no room for block %s near %s; it is not "
				  "placed",
				  bl->group, st->w[3]);
			return unplace_block(pl, b);
		}
		return 1;
	}
	// A fixed root is the mechanics': the block stays where it puts it,
	// and what it comes on is a fault.
	if (way >= 0) {
		if (!push_block_told(pl, b, &dirs[way])) {
			return unplace_block(pl, b);
		}
	} else if (is_at(&pl->b.stmt[pl->stmt_of[r]])) {
		char why[NAME_LEN];

		// Exact: no slide, no push.
		if (!block_clear_on(pl, b, 1, why, sizeof why)) {
			pcb_error(&pl->b, pl->b.stmt[pl->stmt_of[r]].line,
				  "no room for block %s at its root's offset; "
				  "in the way: %s; it is not placed",
				  bl->group, why);
			return unplace_block(pl, b);
		}
	} else {
		char why[NAME_LEN];

		if (!block_clear_why(pl, b, why, sizeof why)) {
			pcb_error(
				&pl->b, pl->b.stmt[pl->stmt_of[r]].line,
				"block %s, fixed by its root, is not clear: %s",
				bl->group, why);
		}
	}
	if (pl->all->verbose) {
		(void)fprintf(
			stderr,
			"%s:%d: block %s at %.4f %.4f by its root %s (%s)\n",
			pl->b.file, pl->b.stmt[pl->stmt_of[r]].line, bl->group,
			pl->b.part[r].x - lr->x, pl->b.part[r].y - lr->y,
			pl->b.part[r].name, pcb_ref(&pl->b.part[r]));
	}
	return 1;
}

// Reads the blocks the layout is composed of: each group of a block
// statement within the scope that no other such group holds, and its
// lock; and its root.
// Whether block statement s is held by no larger block (of the group
// laid out, if any).
static int top_block(const struct placer *pl, size_t s)
{
	const struct pcb_stmt *st = &pl->b.stmt[s];

	for (size_t o = 0; o < pl->b.nstmt; o++) {
		const struct pcb_stmt *ot = &pl->b.stmt[o];

		if (o != s && !strcmp(ot->w[0], "block") && ot->n == 2 &&
		    of_group(st->w[1], ot->w[1]) &&
		    (!pl->scope || of_group(ot->w[1], pl->scope))) {
			return 0;
		}
	}
	return 1;
}

// Reads the block of statement st from its section of the lock, laid
// out alone.
static void read_block(struct placer *pl, const struct pcb_stmt *st)
{
	char *text = pcb_section(&pl->b, st->w[1]);
	FILE *f = text ? text_stream(text, strlen(text)) : NULL;
	struct block bl;

	if (!f) {
		pcb_error(&pl->b, st->line,
			  "block %s: no section of it in the lock; lay it "
			  "out first",
			  st->w[1]);
		return;
	}
	memset(&bl, 0, sizeof bl);
	bl.group = pcb_strdup(st->w[1]);
	bl.root = -1;
	pcb_read(&bl.lock, pl->b.file, pl->lib, f, NULL);
	(void)fclose(f);
	bl.anew = pcb_alloc((bl.lock.nvia + 1) * sizeof *bl.anew);
	for (size_t v = 0; v < bl.lock.nvia; v++) {
		bl.anew[v] = pcb_link_anew(&bl.lock, bl.lock.via[v].link);
	}
	pl->blocks = pcb_grow(pl->blocks, pl->nblocks, sizeof *pl->blocks);
	pl->blocks[pl->nblocks++] = bl;
}

static void read_blocks(struct placer *pl)
{
	for (size_t s = 0; s < pl->b.nstmt; s++) {
		const struct pcb_stmt *st = &pl->b.stmt[s];

		if (strcmp(st->w[0], "block") != 0) {
			continue;
		}
		if (st->n != 2) {
			pcb_error(&pl->b, st->line, "block GROUP [as GROUP]");
			continue;
		}
		if ((pl->scope && !of_group(st->w[1], pl->scope)) ||
		    !top_block(pl, s)) {
			continue; // Held by a larger block.
		}
		read_block(pl, st);
	}
	// A part an unplaced statement leaves off stands nowhere, so in no
	// block: the block is laid out without it.
	for (size_t k = 0; k < pl->b.npart; k++) {
		pl->block_of[k] = -1;
		for (size_t b = 0; !pl->b.part[k].unplaced && b < pl->nblocks;
		     b++) {
			if (of_group(pl->b.part[k].name, pl->blocks[b].group)) {
				pl->block_of[k] = (long)b;
			}
		}
	}
}

static int by_text(const void *lhs, const void *rhs)
{
	return strcmp(*(char *const *)lhs, *(char *const *)rhs);
}

// The nets on the pads of part k, sorted and joined: alike parts on the
// same nets have the same.
static char *nets_of(struct placer *pl, size_t k)
{
	const struct fp *f = pl->b.part[k].fp;
	char **w = (char **)pcb_alloc((f->npad + 1) * sizeof *w);
	char *s = NULL;

	for (size_t p = 0; p < f->npad; p++) {
		int n = pcb_net_of(&pl->b, k, p);

		w[p] = pcb_strdup(n >= 0 ? pl->b.net[n].name : "-");
	}
	qsort((void *)w, f->npad, sizeof *w, by_text);
	s = pcb_words(w, (int)f->npad);
	for (size_t p = 0; p < f->npad; p++) {
		free(w[p]);
	}
	free((void *)w);
	return s;
}

// The difficulty of placing the group laid out (the board, in its own round):
// its parts, each block one and the parts alike on the same nets (the
// same nets on their pads) once.
static size_t difficulty(struct placer *pl)
{
	char **seen = (char **)pcb_alloc((pl->b.npart + 1) * sizeof *seen);
	size_t n = 0;
	size_t nblock = 0;

	for (size_t k = 0; k < pl->b.npart; k++) {
		char *sig = NULL;
		int dup = 0;

		if (!in_scope(pl, k) || !pl->b.part[k].fp ||
		    pl->block_of[k] >= 0) {
			continue;
		}
		sig = nets_of(pl, k);
		for (size_t i = 0; i < n && !dup; i++) {
			dup = !strcmp(seen[i], sig);
		}
		if (dup) {
			free(sig);
		} else {
			seen[n++] = sig;
		}
	}
	for (size_t i = 0; i < n; i++) {
		free(seen[i]);
	}
	free((void *)seen);
	for (size_t b = 0; b < pl->nblocks; b++) {
		nblock += pl->blocks[b].root >= 0;
	}
	return n + nblock;
}

// One pass: the parts of the group (the board, for NULL) placed, from
// its section of the lock read from in; the whole lock written to out.
// Whether a block statement names the group.
static int is_block(struct placer *pl, const char *group)
{
	for (size_t s = 0; s < pl->b.nstmt; s++) {
		if (!strcmp(pl->b.stmt[s].w[0], "block") &&
		    pl->b.stmt[s].n == 2 &&
		    !strcmp(pl->b.stmt[s].w[1], group)) {
			return 1;
		}
	}
	return 0;
}

// The part named, else the first part of the group; or -1.
static long part_or_group(struct placer *pl, const char *th)
{
	long k = part_named(pl, th);

	for (size_t i = 0; k < 0 && i < pl->b.npart; i++) {
		if (of_group(pl->b.part[i].name, th) && pl->b.part[i].fp) {
			k = (long)i;
		}
	}
	return k;
}

// The part a near statement is placed against, for the order and the
// lock: the part, the pin's part, the first part of the group; or -1
// (a cutout, the edge).
static long near_anchor(struct placer *pl, const struct pcb_stmt *st)
{
	char name[WHY_LEN];
	char *dot = NULL;
	long k = part_named(pl, st->w[3]);

	if (k >= 0) {
		return k;
	}
	if (strlen(st->w[3]) >= sizeof name) {
		return part_or_group(pl, st->w[3]);
	}
	(void)snprintf(name, sizeof name, "%s", st->w[3]);
	dot = strrchr(name, '.');
	if (dot) {
		*dot = 0;
		k = part_named(pl, name);
		if (k >= 0) {
			return k;
		}
	}
	return part_or_group(pl, st->w[3]);
}

// Whether the group a near or of statement of part k names is placed
// whole, so k may be placed against it.
static int group_ready(struct placer *pl, size_t k, const int *done)
{
	const struct pcb_stmt *st = &pl->b.stmt[pl->stmt_of[k]];
	const char *th = NULL;

	if (is_near(st)) {
		th = st->w[3];
	} else if (st->n >= PLACE_OF_WORDS && !strcmp(st->w[3], "of")) {
		th = st->w[4];
	}

	for (size_t i = 0; th && i < pl->b.npart; i++) {
		if (i != k && of_group(pl->b.part[i].name, th) &&
		    pl->b.part[i].fp && in_scope(pl, i) && !done[i]) {
			return 0;
		}
	}
	return 1;
}

// The block of the group, or -1.
static long block_named(const struct placer *pl, const char *group)
{
	long b = -1;

	for (size_t i = 0; i < pl->nblocks; i++) {
		if (!strcmp(pl->blocks[i].group, group)) {
			b = (long)i;
		}
	}
	return b;
}

// The parts of the group placed by no statement: their number, and the
// last of them in *root.
static size_t group_root(const struct placer *pl, const char *group, long *root)
{
	size_t n = 0;

	for (size_t k = 0; k < pl->b.npart; k++) {
		if (of_group(pl->b.part[k].name, group) && pl->stmt_of[k] < 0 &&
		    pl->b.part[k].fp) {
			*root = (long)k;
			n++;
		}
	}
	return n;
}

// Carries out each statement place GROUP WAY from PIN that this pass
// lays out: of the group laid out alone, or of a block in it.  The
// group's part that no statement places is its root, placed by the
// statement: alone, at the origin with its pad of the pin's net toward
// the pin; as a block, the block is centered on the pin (place_block).
static void place_groups(struct placer *pl)
{
	for (size_t s = 0; s < pl->b.nstmt; s++) {
		const struct pcb_stmt *st = &pl->b.stmt[s];
		long b = -1;
		long root = -1;
		struct pcb_end pa = { 0, 0 };
		size_t n = 0;

		if (strcmp(st->w[0], "place") != 0 || !form_ok(pl, st) ||
		    !(is_near(st) || !strcmp(st->w[3], "from")) ||
		    part_named(pl, st->w[1]) >= 0 || !is_block(pl, st->w[1])) {
			continue;
		}
		b = block_named(pl, st->w[1]);
		if (b < 0 && (!pl->scope || strcmp(pl->scope, st->w[1]) != 0)) {
			continue; // Not laid out in this pass.
		}
		n = group_root(pl, st->w[1], &root);
		if (is_near(st) && n == 1) {
			pl->stmt_of[root] = (long)s;
			pl->anchor[root] = near_anchor(pl, st);
			continue;
		}
		// A near statement names no pin, and may be of fewer words.
		if (!is_near(st) && !pcb_pin(&pl->b, st->w[4], &pa)) {
			no_pin(pl, st, st->w[4]);
			continue;
		}
		if (n != 1) {
			pcb_error(
				&pl->b, st->line,
				"place GROUP WAY from PIN, or near THING: the "
				"group needs one part placed by no statement");
			continue;
		}
		pl->stmt_of[root] = (long)s;
		pl->anchor[root] = (long)pa.part;
		if (b >= 0) {
			pl->blocks[b].whole = 1;
		}
	}
}

// Takes place statement s, st, of part k: what places it, and the part
// it is placed against.
static void take_place(struct placer *pl, size_t s, long k)
{
	const struct pcb_stmt *st = &pl->b.stmt[s];

	if (pl->stmt_of[k] >= 0) {
		pcb_error(&pl->b, st->line, "%s (%s) is placed twice", st->w[1],
			  pcb_ref(&pl->b.part[k]));
		return;
	}
	pl->stmt_of[k] = (long)s;
	if (is_near(st)) {
		pl->anchor[k] = near_anchor(pl, st);
	} else if (is_between(st)) {
		pl->anchor[k] = part_named(pl, st->w[3]);
	} else if (is_at(st)) {
		pl->anchor[k] = part_named(pl, st->w[st->n - 1]);
		if (pl->anchor[k] < 0) {
			pl->stmt_of[k] = -1;
		}
	} else if (st->n >= PLACE_OF_WORDS && !strcmp(st->w[3], "of")) {
		pl->anchor[k] = part_or_group(pl, st->w[4]);
		if (pl->anchor[k] < 0) {
			pcb_error(&pl->b, st->line, "no part or group %s",
				  st->w[4]);
			pl->stmt_of[k] = -1;
		}
	} else if (!strcmp(st->w[0], "place")) {
		struct pcb_end at = { 0, 0 };

		if (pcb_pin(&pl->b, st->w[4], &at)) {
			pl->anchor[k] = (long)at.part;
		} else {
			no_pin(pl, st, st->w[4]);
			pl->stmt_of[k] = -1;
		}
	}
}

// The place and fix statements: what places each part, and what it is
// placed against.
static void read_places(struct placer *pl)
{
	for (size_t k = 0; k < pl->b.npart; k++) {
		pl->stmt_of[k] = pl->anchor[k] = -1;
	}
	for (size_t s = 0; s < pl->b.nstmt; s++) {
		const struct pcb_stmt *st = &pl->b.stmt[s];
		long k = 0;

		if ((strcmp(st->w[0], "fix") != 0 &&
		     strcmp(st->w[0], "place") != 0) ||
		    !form_ok(pl, st)) {
			continue;
		}
		k = st->n >= 2 ? part_named(pl, st->w[1]) : -1;
		if (k < 0 && is_block(pl, st->w[1]) &&
		    !strcmp(st->w[0], "place") &&
		    (is_near(st) ||
		     (st->n >= PLACE_OF_WORDS && !strcmp(st->w[3], "from")))) {
			continue; // A block placed whole: place_groups.
		}
		if (k < 0 || !pl->b.part[k].fp) {
			pcb_error(&pl->b, st->line, "no part %s",
				  st->n >= 2 ? st->w[1] : "");
			continue;
		}
		if (in_scope(pl, (size_t)k)) {
			take_place(pl, s, k);
		}
	}
}

// Tells that parts r and k of the block of group g are both placed
// against what is outside it, once over all rounds: the block's own and
// the rounds round it tell it alike.
static void two_roots(struct placer *pl, const char *g, long r, long k)
{
	char why[2 * NAME_LEN];

	(void)snprintf(why, sizeof why,
		       "block %.200s: %.200s (%.40s) and %.200s (%.40s) are "
		       "both placed against what is outside it, but a block is "
		       "moved whole by its one root: place %.200s against a "
		       "part of %.200s, or fix a part of %.200s where the "
		       "mechanics put it",
		       g, pl->b.part[r].name, pcb_ref(&pl->b.part[r]),
		       pl->b.part[k].name, pcb_ref(&pl->b.part[k]),
		       pl->b.part[k].name, g, g);
	fault_once(pl, &pl->b.stmt[pl->stmt_of[k]], why);
}

// Of the round of a group with no fixed part, its one part, or
// root of a block in it, placed by no part of the group, which stands
// at the group's origin: a second such part would stand there too, and
// is a fault, as of a block in a larger round (block_roots).
static void scope_root(struct placer *pl)
{
	long r = -1;

	if (!pl->scope || pcb_fixed_in(&pl->b, pl->scope)) {
		return;
	}
	for (size_t k = 0; k < pl->b.npart; k++) {
		long b = pl->block_of[k];
		long a = pl->anchor[k];

		if (!in_scope(pl, k) || pl->stmt_of[k] < 0 ||
		    (b >= 0 && pl->blocks[b].root != (long)k) ||
		    (a >= 0 && in_scope(pl, (size_t)a))) {
			continue;
		}
		if (r < 0) {
			r = (long)k;
			continue;
		}
		two_roots(pl, pl->scope, r, (long)k);
	}
}

// The root of each block: of a block with a fixed part, its first part
// fixed; of one ROOTED, its first part placed against a part fixed
// outside it; of any other, its one part placed by no part of it, and
// a second such part is a fault.
static void block_roots(struct placer *pl)
{
	for (size_t b = 0; b < pl->nblocks; b++) {
		pl->blocks[b].fixed =
			pcb_fixed_in(&pl->b, pl->blocks[b].group) ? ROOTED : 0;
	}
	for (size_t k = 0; k < pl->b.npart; k++) {
		if (pl->block_of[k] >= 0 && is_fixed(pl, k)) {
			pl->blocks[pl->block_of[k]].fixed = 1;
		}
	}
	for (size_t k = 0; k < pl->b.npart; k++) {
		long b = pl->block_of[k];
		struct block *bl = b >= 0 ? &pl->blocks[b] : NULL;
		long r = bl ? bl->root : -1;

		if (!bl || pl->stmt_of[k] < 0 ||
		    (bl->fixed && bl->fixed != ROOTED ?
			     !is_fixed(pl, k) :
			     pl->anchor[k] >= 0 &&
				     pl->block_of[pl->anchor[k]] == b)) {
			continue;
		}
		if (r < 0) {
			bl->root = (long)k;
		} else if (!bl->fixed) {
			two_roots(pl, bl->group, r, (long)k);
		}
	}
	for (size_t b = 0; b < pl->nblocks; b++) {
		if (pl->blocks[b].root < 0) {
			pcb_error(&pl->b, 0,
				  "block %s has no part placed from outside it",
				  pl->blocks[b].group);
		}
	}
	scope_root(pl);
}

// Whether fixed part k stands where its statement fixes it (a lock of
// a block laid out before it had fixed parts has it at its origin).
static int at_fix(const struct placer *pl, size_t k)
{
	const struct pcb_stmt *st = &pl->b.stmt[pl->stmt_of[k]];

	return st->n >= FIX_WORDS &&
	       fabs(pl->b.part[k].x - strtod(st->w[3], NULL)) < HALF_UNIT &&
	       fabs(pl->b.part[k].y - strtod(st->w[4], NULL)) < HALF_UNIT;
}

// Which parts keep their place, into kept: the lock's, by the same
// statement and the same nets on its pads, against parts that kept
// theirs.  A block is placed anew each time, from its own lock; the rest
// are placed anew.  Returns how many.
static size_t keep_parts(struct placer *pl, int *kept, int *done)
{
	size_t nfixed = 0;

	for (size_t k = 0; k < pl->b.npart; k++) {
		char *by =
			pl->stmt_of[k] >= 0 ?
				pcb_by(&pl->b, k, &pl->b.stmt[pl->stmt_of[k]]) :
				NULL;

		char why[WHY_LEN];

		// A part the lock has past the outline or in a cutout is
		// placed anew: no place off the board is written.
		kept[k] = pl->b.part[k].placed && by && pl->b.part[k].by &&
			  !strcmp(by, pl->b.part[k].by) &&
			  pl->block_of[k] < 0 && in_scope(pl, k) &&
			  (is_fixed(pl, k) ?
				   at_fix(pl, k) :
				   pl->b.part[k].fp &&
					   (edge_excepted(pl, k) ||
					    off_board(pl, k, why, sizeof why) ==
						    ON_BOARD));
		free(by);
	}
	for (int changed = 1; changed;) {
		changed = 0;
		for (size_t k = 0; k < pl->b.npart; k++) {
			long o = second_anchor(pl, k);

			if (kept[k] &&
			    ((pl->anchor[k] >= 0 && !kept[pl->anchor[k]] &&
			      in_scope(pl, (size_t)pl->anchor[k])) ||
			     (o >= 0 && !kept[o] && in_scope(pl, (size_t)o)))) {
				kept[k] = 0;
				changed = 1;
			}
		}
		for (size_t k = 0; k < pl->b.npart; k++) {
			if (!kept[k] && !pl->b.part[k].outside) {
				pl->b.part[k].placed = 0;
			}
		}
		// A part the lock has where it is not clear now, of a part
		// placed since or of a block seen anew, is placed anew: the
		// lock never keeps a place that faults.
		for (size_t k = 0; !changed && k < pl->b.npart; k++) {
			char why[WHY_LEN];

			if (kept[k] && !is_fixed(pl, k) &&
			    !clear_on(pl, k, why, sizeof why)) {
				kept[k] = 0;
				changed = 1;
			}
		}
	}
	for (size_t k = 0; k < pl->b.npart; k++) {
		if (!kept[k] && !pl->b.part[k].outside) {
			pl->b.part[k].placed = 0;
		}
		// What is out of the group laid out is never placed here.
		done[k] = kept[k] || !in_scope(pl, k);
		nfixed += kept[k] ? 1 : 0;
	}
	return nfixed;
}

// The part to place next of those not done: what the mechanics fix
// first, then the rest as their anchors allow; a part of a block comes
// with its root.  -1 for none.
static long next_part(struct placer *pl, const int *done)
{
	for (int round = 0; round < 2; round++) {
		for (size_t k = 0; k < pl->b.npart; k++) {
			long b = pl->block_of[k];
			int ready = 0;

			if (done[k] || pl->stmt_of[k] < 0 ||
			    (b >= 0 && pl->blocks[b].root != (long)k)) {
				continue;
			}
			if (round) {
				ready = (pl->anchor[k] < 0 ||
					 done[pl->anchor[k]]) &&
					(second_anchor(pl, k) < 0 ||
					 done[second_anchor(pl, k)]) &&
					group_ready(pl, k, done);
			} else {
				ready = !strcmp(pl->b.stmt[pl->stmt_of[k]].w[0],
						"fix");
			}
			if (ready) {
				return (long)k;
			}
		}
	}
	return -1;
}

// Places the parts not done, each in its turn.
static void place_all(struct placer *pl, int *done)
{
	for (;;) {
		long next = next_part(pl, done);

		if (next < 0) {
			break;
		}
		done[next] = 1;
		if (pl->block_of[next] >= 0) {
			place_block(pl, (size_t)pl->block_of[next]);
			for (size_t k = 0; k < pl->b.npart; k++) {
				done[k] = done[k] ||
					  pl->block_of[k] == pl->block_of[next];
			}
		} else {
			place(pl, (size_t)next, NULL, NULL);
		}
	}
}

// Tells each part not placed, and each fixed that is not clear: it is
// not moved.
static void tell_unplaced(struct placer *pl)
{
	for (size_t k = 0; k < pl->b.npart; k++) {
		const struct pcb_part *p = &pl->b.part[k];
		char why[WHY_LEN];

		// A block not placed is told as a block, by its root.
		if (p->fp && !p->placed && in_scope(pl, k) &&
		    pl->block_of[k] < 0) {
			pcb_error(&pl->b, 0, "%s (%s) is not placed", p->name,
				  pcb_ref(p));
		}
		if (p->placed && in_scope(pl, k) && pl->block_of[k] < 0 &&
		    pl->stmt_of[k] >= 0 &&
		    !strcmp(pl->b.stmt[pl->stmt_of[k]].w[0], "fix") &&
		    !clear_why(pl, k, why, sizeof why)) {
			pcb_error(&pl->b, pl->b.stmt[pl->stmt_of[k]].line,
				  "%s (%s), fixed, is not clear: %s", p->name,
				  pcb_ref(p), why);
		}
	}
}

// Frees what a pass made.
static void free_pass(struct placer *pl)
{
	for (size_t b = 0; b < pl->nblocks; b++) {
		free(pl->blocks[b].group);
		free(pl->blocks[b].anew);
		pcb_free(&pl->blocks[b].lock);
	}
	free(pl->blocks);
	free(pl->stmt_of);
	free(pl->anchor);
	free(pl->block_of);
	pcb_free(&pl->b);
}

static int pass(const struct pcb_run *r)
{
	struct placer pls;
	struct placer *pl = &pls;
	size_t nfixed = 0;
	int *kept = NULL;
	int *done = NULL;
	int failed = 0;

	memset(pl, 0, sizeof *pl);
	pl->all = r->ctx;
	pl->lib = r->lib;
	pl->scope = r->group;
	pcb_read(&pl->b, r->file, r->lib, r->in, pl->scope);
	if (!pl->scope) {
		pcb_tell_copies(&pl->b);
	}
	if (!pl->scope && pl->b.loose) {
		// Laid out in one go: the board's round is not laid out.
		pcb_write_lock(&pl->b, r->out);
		pcb_free(&pl->b);
		return 1;
	}
	pl->stmt_of = pcb_alloc((pl->b.npart + 1) * sizeof *pl->stmt_of);
	pl->anchor = pcb_alloc((pl->b.npart + 1) * sizeof *pl->anchor);
	kept = pcb_alloc((pl->b.npart + 1) * sizeof *kept);
	done = pcb_alloc((pl->b.npart + 1) * sizeof *done);
	pl->block_of = pcb_alloc((pl->b.npart + 1) * sizeof *pl->block_of);
	read_blocks(pl);
	read_places(pl);
	place_groups(pl);
	block_roots(pl);
	nfixed = keep_parts(pl, kept, done);
	place_all(pl, done);
	tell_unplaced(pl);
	if (pl->all->verbose) {
		(void)fprintf(
			stderr,
			"%s: %zu parts kept from the lock; %s: difficulty %zu\n",
			pl->b.file, nfixed, pl->scope ? pl->scope : "the board",
			difficulty(pl));
	}
	pcb_write_lock(&pl->b, r->out);
	failed = pl->b.failed;
	free(kept);
	free(done);
	free_pass(pl);
	return failed;
}

int main(int argc, char **argv)
{
	struct pcb_lib lib = { NULL, 0, NULL, 0, 0, 1 };
	struct across all = { 0, NULL, 0 };
	struct pcb_run r = { NULL, &lib, NULL, NULL, stdout, &all };
	int i = 1;
	const char *usage = "usage: pcbplace [-v] [-L LIB]... GROUP "
			    "board.pcb [LOCK] > new.lock";
	int failed = 0;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-v")) {
			all.verbose = 1;
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&lib, argv[++i]);
		} else {
			pcb_die("%s", usage);
		}
	}
	pcb_round_args(&r, argc, argv, i, usage);
	failed = pcb_round(&r, pass);
	if (r.in && r.in != stdin) {
		(void)fclose(r.in);
	}
	pcb_free_lib(&lib);
	free(all.told);
	return failed;
}
