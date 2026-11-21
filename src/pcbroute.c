// SPDX-License-Identifier: GPL-3.0-only
// pcbroute.c -- Route the copper of a board as its source says
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbroute [-v] [-g GROUP] [-L LIB]... board.pcb [LOCK] > new.lock
//
// Reads the source (pcb(5)), its netlist and footprints, and a lock with
// the parts placed (from pcbplace), and writes the lock with the copper.
// The copper is kept by connection, from a pad to a pad, to its via, or
// to the copper of its net (a tee): a connection keeps its copper if the
// statements about its net, its pads and its width are as the lock says
// they were made from, and its copper is clear of the pads as they now
// stand and keeps the edge rule, its via the via gap from the pads of
// its net and the mask web, a tee only with the copper it ends on;
// any other is made anew, among the copper kept, which nothing moves.  A
// net whose tracks in the lock run side by side, doubled, is made anew.
// So an edit makes anew only the connections it touches.  Routing is
// best effort: the same source and lock need not give the same copper.
// When a net finds no way, its pads and where it got stuck are named.
//
// The statements:
//   width NET W            its tracks W mm wide (its class's width, else
//                          rule track, by default)
//   width PIN PIN W        the copper between two pins of one net
//   class CLASS width W    the tracks of the nets of the class W mm wide
//   path NET PIN PIN...    its pins wired in this order, one to the next
//   fork NET PIN to PIN PIN  the two last joined, the first to the
//                          middle of their copper
//   pair NET NET [GAP]     the second net's two pads farthest apart
//                          joined by one track beside the first net's
//                          longest, GAP (rule clearance) apart
//   pass NET WAY of THING [to THING]  no track of the net passes the
//                          cutout, part, group or pin on the side
//                          opposite WAY (up to the second thing)
//   clear PART|GROUP       no track of a net with no pad on the part
//                          in its courtyard, a group's parts'
//   via PIN WAY            the via of a pin goes that way
//   on LAYER NET           its tracks run on that signal layer
//   on LAYER PIN PIN       the two pins joined by a track on that layer
//   hop NET under NET2... [on LAYER], hop PIN PIN under NET2... [on
//   LAYER]                 the connection crosses the tracks of the nets
//                          named by one run on the other layer, from a
//                          via before the first to a via after the last
//   track PIN PIN [on LAYER] [width W] poly X Y [via X Y]... of PART
//                          the two pins joined by a track through the
//                          points of the part's frame, laid exactly
// A net of a plane layer gets a via by each of its pads, on a neck
// track, the nearest place clear of all else straight out of the pad,
// another way only if none is clear there; the via joins the pad to
// the plane.  A pad on the top with no room for one (its capacitor
// right at it) joins, by a track as wide as its neck, routed as any
// connection to the copper of its net, the nearest copper of its net
// that has a via: a pad with one, its neck, or the via; one with
// neither room nor way is a fault naming what is in the way.  Holes join
// every layer.  A decoupling capacitor that stands at its supply pin,
// of a plane's net, is joined to the pin first of all, pad to pad, by
// a track of their own as wide as its neck (decap_tracks); each has
// its way to the plane besides.  A net with pins on parts not placed yet (unplaced
// GROUP) waits whole: none of it is routed, and its copper leaves the
// lock; a plane net still gets its vias.  So does a net with a pad on a
// part with no place (no_place), a fault told once.  Every
// other net is routed, each connection on its layer (pcb_on_layer: of
// an on statement, else of its pads; a pad not on it by a via,
// end_spot), as a tree of connections from a
// pad's center to another's, or to the copper of the net laid already:
// the pins of its forks first (the two last pins joined, then the first
// pin to the middle of that copper, a point met any way), then those of
// its paths, each next pin to the pad of the one before, then the
// pins of its widths, pad to pad, then the connection of a pair it is
// the second net of (pair_net), then the nearest pad not yet joined
// to the copper of the nearest joined, ending on whichever of its pads,
// points of its tracks or vias makes the cheapest path (a track a cell
// dearer than a pad); each by the cheapest path over a grid of 0.05 mm
// in eight ways laid through the center of its first pad, by A*
// (Dijkstra's method led by the octile distance), which leaves and
// enters each pad any of the eight ways and turns only outside it,
// keeping its clearance from all copper of other nets, a run between
// two cells as well as the cells, and from the edge; a bend costs a
// little more than its length.  So pads in line are joined by one
// straight track through their centers.  A long pad (twice as long as
// wide or more) is joined at any point of the line between its ends
// (pcb_pad_ends), from its side or its ends, the shortest way: straight
// in from its side where the other pad is beside it; never at a point
// where the track would break the edge rule.  The search keeps to one
// fixed window of 256 by 256 cells (12.8 mm) laid about the middle of
// what it joins; a connection whose ends do not fit is routed in
// sections, each in the window.  Their joints are points of the way
// found first in one window over both ends, in cells as coarse as
// makes it fit, so a jog, a cutout or a field of parts between the
// ends is gone round as a whole; if that finds no way, points of the
// straight line between the ends, each slid sideways off copper if
// need be.  The nets are routed once, the fewest and nearest pads
// first; a connection with no way is a fault, and all the rest is
// routed and written.
// A round lays, in order: the copper kept; the tracks of decoupling
// capacitors at their pins; the vias of the plane nets' pads, then those
// the on statements need (on_vias); the tracks the statements ask for,
// of all nets in the order of the source, those of the track statements
// first (stmt_tracks), a statement
// naming a block's pin and parts fixed outside it in that block's round
// (stmt_home), a track statement again in a round round it whose kept
// copper the block's track came too near; the other connections; the joins of pads with no room
// for a via.  With -v each connection and via is told on stderr, and
// the CPU time of each stage.
//
// A run routes every group of a block statement alone, the deepest
// first, then the board, each section of the lock in turn (the lock from
// LOCK, or stdin; a file not there is nothing locked yet).  With -g
// GROUP the group alone is routed, as pcbplace -g laid it out:
// its nets whose pads are all of it (a net to a port waits for the
// layout round it), and the vias of its pads, with no outline; of a
// group with a fixed part, laid out on the board, with the outline and
// the cutouts, and, of one in no other block, its nets to parts fixed
// outside it of no block too.
// The
// copper of a block (block GROUP) is its section's, moved with its
// parts, and kept as it is, but for a connection that breaks the edge
// rule on the board (a group alone has no outline) or whose via has no
// room among the parts round the block: that is made anew, and kept in
// place of the block's while the block's cannot stay (twins).
// A copy (block GROUP as SRC) is not routed: its sections are SRC's,
// renamed part for part and net for net (pcb_passes).

#include "pcbgeom.h"
#include "pcbsrc.h"
#include "util.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define CELL 0.05 // The grid of the router.
// The CPU time a round may take, in seconds: a round is to take
// milliseconds, and one past this stops (pcbroute(1)).  Nothing raises
// it.
#define ROUND_BUDGET 2.0
#define BEND 0.5 // The cost of a turn of 45 degrees, in cells.
// What ending on a track costs more than ending on a pad, in cells: a
// pad as near is taken.
#define TEE_COST 1.0
// What a hop's way pays for each cell it takes on a track it crosses,
// in cells: so it crosses them square, and runs beside them no more
// than it must.
#define CROSS_COST 4.0
enum {
	WIN = 256, // The side of the window of the router, in cells: 12.8 mm.
	MARGIN = 24, // Cells between a section's ends and the window's sides.
	SLIDE = 30, // How far a section's end slides sideways, in cells.
	// How far apart the ends of a section are at most, in cells.
	SPAN = WIN - (2 * MARGIN) - (2 * SLIDE)
};
#define ROOM 1.5 // The window of the way round, in distances of the ends.
enum {
	WAYS = 8, // The ways a cell is entered.
	FORK_WORDS = 6, // The words of fork NET PIN to PIN PIN.
	VIA_WAYS = 16, // The ways a via is looked for from its pad,
	VIA_HALF = VIA_WAYS / 2, // of a half turn.
	WHY_LEN = 1024, // Room for why a via is in a keep-out.
	PATH_START = 16, // The first room for the corners of a section.
	LAYS = 5, // The ways the window of the way round is laid,
	WINDOWS = LAYS + 2, // and all its windows, the two wider too.
	PAIR_LEAST = 20, // The least run of a pair, in cells.
	PAIR_DEEP = 8, // The most pairs one beside the next.
	PAIR_BACK = 5, // The most mm an end of a pair's run moves in.
	PAIR_TRIES = 4 // The most times a pair's first net makes room.
};
#define NS (WIN * WIN * WAYS) // The states: a cell and the way it is entered.
#define SAME 1e-6 // Points this near are one, in mm.
#define FAR 1e300 // Beyond any length.
#define STEP_SLACK 1e-9 // What a count of steps lets go of rounding.
#define BIG 1e9 // Beyond the board, in mm.
#define LOCK_UNITS 1e4 // The steps of the lock in a mm: 0.1 um.
#define NEAR_FAR 1e299 // A score below this is of a place found.
#define VIA_FROM 0.3 // How far from its pad a via is looked for first,
#define VIA_TO 3.0 // and last, in mm (of a large pad, VIA_TO - VIA_FROM on).
#define VIA_PAD_MAX 20.0 // The largest pad a via is looked for past, mm.
#define OUT_SHARE 0.3 // What going out from the part weighs, in mm.
// What a cell keeps from copper beyond the clearance: a run between two
// cells passes a corner nearer than either by up to half a diagonal
// step, and the lock rounds each point to 0.1 um.
#define SNAP 2e-4
#define NEAR_SQ 1e-9 // Squares this near, relatively, may differ by hypot.
#define PI 3.14159265358979323846
#define HALF_DIAG 0.70710678 // Half the diagonal of a cell, in cells.
#define DIAG 1.41421356 // The diagonal of a cell, in cells.
#define TOUCH 1e-9 // Lengths closer than this are one, in mm.
#define TEE_ON 1e-3 // A tee's point this near copper is on it, in mm.
enum {
	LABEL_LEN = 1100, // Room for a part's label,
	PAD_LABEL_LEN = 1200, // for a pad's,
	VIA_WHERE_LEN = 160, // for where a via was looked for,
	STUCK_LEN = 6000, // and for where a connection got stuck.
	WHO_STEPS = 40 // The cells out a stuck track looks for what is in its way.
};

// What lasts over all passes: whether to tell what is done.
struct across {
	int verbose;
	char **told; // The parts with no place told of.
	size_t ntold;
	int *trk; // The lines of the track statements told not laid.
	size_t ntrk;
};

// What a connection may end on, of the copper of its net joined so far:
// a pad (e, its spot s), a segment g of a track, or a via (its center
// g.a), of the connection link; p the point a run straight to it ends
// at.
enum { AIM_PAD, AIM_SEG, AIM_VIA };
struct aim {
	int kind;
	struct pcb_end e;
	struct pcb_spot s;
	struct pcb_seg g;
	long link;
	double p[2];
};

// The aims of a connection to the copper of the group of pad to: n of
// them at a, and near, the one nearest the pad the connection leaves.
struct aims {
	struct aim *a;
	size_t n;
	size_t near;
	const struct pcb_end *to;
};

// A pass under way: what lasts over the passes; the board and the
// library of its footprints; the group routed alone, or NULL; the net of
// each pad of each part, worked out once; and the search.
struct router {
	struct across *all;
	struct pcb b;
	struct pcb_lib *lib;
	const char *scope;
	int **padnet;
	// Of each pad of a part placed, where it stands (pcb_spot), as the
	// parts stand the whole round.
	struct pcb_spot **spot;
	// Of each pad, the on or path statement whose track joins it
	// (pcb_on_from), or NULL.
	const struct pcb_stmt ***onfrom;
	// The via PIN by PIN2 statements, nby of them; the pins joined by a
	// statement's track from pad to pad, in pairs, nline pairs
	// (stmt_lines).
	const struct pcb_stmt **by;
	size_t nby;
	struct pcb_end *line;
	size_t nline;
	// The window: cell (i, j) is at ((x0 + i) cell + ox, (y0 + j) cell +
	// oy), the grid laid through the center of the pad a connection
	// leaves, the window about the middle of the section routed; every
	// search stays inside it.  A cell is CELL wide, but for the way
	// round (way_round), which looks for it in cells coarser.
	int x0, y0;
	double ox, oy;
	double cell;
	// Cells the net now routed may not take: 1 by copper, which its own
	// pads at the ends may override, 2 by the edge, which nothing
	// overrides.
	unsigned char bad[WIN * WIN];
	// Cells on a track the search passes through, at a cost (hop_net).
	unsigned char cross[WIN * WIN];
	unsigned char inp[WIN * WIN]; // In the pads at the ends.
	unsigned char inq[WIN * WIN];
	// The cells a connection may leave its first end at and end at its
	// second: a point, or along a long pad.
	unsigned char ga[WIN * WIN];
	unsigned char gb[WIN * WIN];
	// Of a connection to its net's copper: its aims (NULL for a pad),
	// the aim each cell of gb ends on, the aim the search ended on, and
	// room to mark a pad's cells.
	const struct aims *aims;
	int aim_of[WIN * WIN];
	int hit;
	unsigned char gt[WIN * WIN];
	// Of each state: its cost, the way the state before it was entered,
	// its place in the heap (-1 once taken off), valid while its stamp
	// is the search's; and of each place in the heap its state's key,
	// set as the state's cost is.
	float cost[NS];
	unsigned char back[NS];
	int place[NS];
	int heap[NS];
	double heapk[NS];
	// The cells a search may reach at all, and their queue (can_reach).
	unsigned char seen[WIN * WIN];
	int flood[WIN * WIN];
	int nheap;
	unsigned char stamp[NS];
	unsigned char search; // Set anew when search wraps.
	int tb[4]; // The box of the target's cells, for the estimate.
	char stuck[STUCK_LEN]; // Where the last connection found no way,
	double stuck_cell; // and the cells its way round was looked for
	// in, in mm (0: it fit one window).
	int *kept; // Of each connection: read from the lock and kept.
	size_t nkept;
	// Of each connection read: its net, as read; and, its copper
	// dropped for a rule it breaks (keep_legal), the words of what it
	// came too near, else NULL.
	int *was;
	char **why;
	// Of each connection of a block's (from ours on), its block
	// statement.
	long *owner;
	size_t ours; // The first connection of the blocks'.
	// Of each connection the lock had of a block, the block's own
	// (twin, -1 none); and whether it would be kept on its own, as it
	// is while its twin is not (revived, 2 once it is).
	long *twin;
	int *own;
	// The copper of the connections set aside while their twins are
	// kept.
	struct pcb_track *aside_track;
	size_t naside_track;
	struct pcb_via *aside_via;
	size_t naside_via;
	// The way the search must leave its start by, plus 1, turning no
	// more than a quarter from it; 0 for any way.
	int lead;
	int *told; // Of each statement: its fault told already.
	// Of each statement of tracks, the block whose round lays it
	// (stmt_home): homed[s] 0 not told yet, 1 told, into home[s].
	const char **home;
	int *homed;
	int pairs; // The pairs being routed, one for the next.
	// Of each net: routed, 1, and with a connection lost, 2; and the
	// connections of its statements that found no way (stmt_tracks).
	unsigned char *done;
	int *slost;
	// Of each net, whether the search passes through its tracks
	// (hop_net); NULL for none.
	unsigned char *thru;
	// A net is routed on trial (pair_room): its first fault ends it,
	// and is not told, nor the net done.
	int trial;
	// The CPU time the round began at; whether it is past its budget,
	// and then stops; its stage, and the stage it was in then; the
	// searches' steps, to look at the time; the connections made; and
	// the two that took longest, their time and what they are.
	double t0;
	int over;
	const char *stage, *over_in;
	unsigned pops;
	size_t made;
	// The connections and hops tried, and the time they took in all.
	size_t tried;
	double tried_t;
	double slow_t[2];
	char slow[2][STUCK_LEN / 4];
};

// The CPU time of the process, in seconds.
static double cpu(void)
{
	struct timespec ts;

	(void)clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
	return (double)ts.tv_sec + ((double)ts.tv_nsec * 1e-9);
}

// Whether the round is past its budget: then it stops.
static int spent(struct router *rt)
{
	if (!rt->over && cpu() - rt->t0 > ROUND_BUDGET) {
		rt->over = 1;
		rt->over_in = rt->stage;
	}
	return rt->over;
}

// Notes that the connection of net n from pad a, told by its label, to
// what (the words after "to") took t seconds, if it is of the two
// slowest so far; with what NULL, a is the statement whose copper took
// that long.
static void note_slow(struct router *rt, int n, const char *a,
		      const char *what, double t)
{
	int k = t > rt->slow_t[0] ? 0 : 1;

	if (t <= rt->slow_t[1]) {
		return;
	}
	if (!k) {
		rt->slow_t[1] = rt->slow_t[0];
		memcpy(rt->slow[1], rt->slow[0], sizeof rt->slow[1]);
	}
	rt->slow_t[k] = t;
	if (!what) {
		(void)snprintf(rt->slow[k], sizeof rt->slow[k],
			       "%s, its statement %.400s,", rt->b.net[n].name,
			       a);
		return;
	}
	(void)snprintf(rt->slow[k], sizeof rt->slow[k], "%s %.200s to %.300s",
		       rt->b.net[n].name, a, what);
}

static int of_group(const char *name, const char *group)
{
	size_t n = strlen(group);

	return !strncmp(name, group, n) && name[n] == '.';
}

// Whether net n is routed here: all its pads of the group routed; of a
// group laid out on the board, in no other block, some, the rest on
// parts fixed outside it of no block.
static int net_in_scope(struct router *rt, size_t n)
{
	int own = !rt->scope;
	int top = rt->scope && rt->b.onboard &&
		  pcb_block_stmt(&rt->b, rt->scope) < 0;

	for (size_t j = 0; rt->scope && j < rt->b.net[n].nend; j++) {
		const struct pcb_part *q =
			&rt->b.part[rt->b.net[n].end[j].part];

		if (of_group(q->name, rt->scope)) {
			own = 1;
		} else if (!top || !q->outside ||
			   pcb_block_stmt(&rt->b, q->name) >= 0) {
			return 0;
		}
	}
	return own;
}

// Whether the group routed is laid out alone, with no outline: a group
// with no part fixed.
static int alone(const struct router *rt)
{
	return rt->scope && !rt->b.onboard;
}

// Whether net n waits whole for parts not placed: of no plane, whose
// vias each join it on their own.
static int net_waits(struct router *rt, size_t n)
{
	return rt->b.net[n].waits && rt->b.net[n].plane < 0;
}

// Whether net n has a pad here.
static int net_here(struct router *rt, size_t n)
{
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		if (!rt->scope ||
		    of_group(rt->b.part[rt->b.net[n].end[j].part].name,
			     rt->scope)) {
			return 1;
		}
	}
	return 0;
}

static const int way_di[8] = { 1, 1, 0, -1, -1, -1, 0, 1 };
static const int way_dj[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };

// The number of steps from 0 by step to len, len itself if it is one
// (to within STEP_SLACK of a step).
static int steps_upto(double len, double step)
{
	return (int)floor((len / step) + STEP_SLACK) + 1;
}

// The number of steps from 0 by step short of len.
static int steps_below(double len, double step)
{
	return (int)ceil((len / step) - STEP_SLACK);
}

// The whole number at or under, and at or over, v.
static int down_int(double v)
{
	double f = floor(v);

	return (int)f;
}

static int up_int(double v)
{
	double c = ceil(v);

	return (int)c;
}

static double cx(const struct router *rt, int i)
{
	return ((rt->x0 + i) * rt->cell) + rt->ox;
}

static double cy(const struct router *rt, int j)
{
	return ((rt->y0 + j) * rt->cell) + rt->oy;
}

// A part for a message: NAME (REF).
static int inside_spot(const struct pcb_spot *s, double x, double y,
		       double grow)
{
	if (s->shape == PAD_CIRCLE) {
		return hypot(x - s->x, y - s->y) <= s->w / 2 + grow;
	}
	return fabs(x - s->x) <= s->w / 2 + grow &&
	       fabs(y - s->y) <= s->h / 2 + grow;
}

// A disk of copper: its center and radius, its layer (-1 all) and its
// net.
struct disk_on {
	double x, y, r;
	int layer;
	int net;
};

// Whether disk d keeps every rule of copper (pcb_piece_legal): of a
// track (a layer), its clearance from all copper not of its net, the
// edge rule and the boxes closed to its net; of a via (layer -1), the
// rules of a via besides.  Sets *who to what is hit, in a buffer the
// next call overwrites.
static int free_at(const struct router *rt, const struct disk_on *d,
		   const char **who)
{
	static struct pcb_breach br;
	struct pcb_seg s = { { d->x, d->y }, { d->x, d->y } };
	struct pcb_piece p = pcb_new_piece(d->net, d->layer, s, 2 * d->r);

	if (pcb_piece_legal(&rt->b, &p, !alone(rt), &br)) {
		return 1;
	}
	*who = br.who;
	return 0;
}

// What to mark bad: the cells within d of a box (a rectangle or, with
// round, a disk in it).
struct mark {
	double box[4];
	int round;
	double d;
};

// Whether hypot(dx, dy) < d, by the squares where they are not too
// near to tell, else by hypot itself: the same answer, sooner.
static int within(double dx, double dy, double d)
{
	double q = (dx * dx) + (dy * dy);
	double dd = d * d;

	if (q < dd * (1 - NEAR_SQ)) {
		return 1;
	}
	if (q > dd * (1 + NEAR_SQ)) {
		return 0;
	}
	return hypot(dx, dy) < d;
}

// Marks bad the cells of mk.
static void mark_box(struct router *rt, const struct mark *mk)
{
	const double *b = mk->box;
	double d = mk->d;
	int i0 = down_int((b[0] - d - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((b[2] + d - rt->ox) / rt->cell) - rt->x0;
	int j0 = down_int((b[1] - d - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((b[3] + d - rt->oy) / rt->cell) - rt->y0;
	double mx = (b[0] + b[2]) / 2;
	double my = (b[1] + b[3]) / 2;
	double r = (b[2] - b[0]) / 2;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			double x = cx(rt, i);
			double y = cy(rt, j);
			double dx = NAN;
			double dy = NAN;

			if (mk->round) {
				if (within(x - mx, y - my, r + d)) {
					rt->bad[(j * WIN) + i] = 1;
				}
				continue;
			}
			dx = fmax(fmax(b[0] - x, x - b[2]), 0);
			dy = fmax(fmax(b[1] - y, y - b[3]), 0);
			if (within(dx, dy, d)) {
				rt->bad[(j * WIN) + i] = 1;
			}
		}
	}
}

// Marks in g (bad, or cross) the cells within d of the segment s
// (pcb_seg_dist).
static void mark_seg(struct router *rt, unsigned char *g, struct pcb_seg s,
		     double d)
{
	double dx = s.b.x - s.a.x;
	double dy = s.b.y - s.a.y;
	double l = (dx * dx) + (dy * dy);

	int i0 = down_int((fmin(s.a.x, s.b.x) - d - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((fmax(s.a.x, s.b.x) + d - rt->ox) / rt->cell) - rt->x0;
	int j0 = down_int((fmin(s.a.y, s.b.y) - d - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((fmax(s.a.y, s.b.y) + d - rt->oy) / rt->cell) - rt->y0;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			double x = cx(rt, i);
			double y = cy(rt, j);
			double t = l > 0 ? ((x - s.a.x) * dx + (y - s.a.y) * dy) / l :
					   0;

			t = t < 0 ? 0 : t > 1 ? 1 : t;
			if (within(x - (s.a.x + t * dx), y - (s.a.y + t * dy),
				   d)) {
				g[(j * WIN) + i] = 1;
			}
		}
	}
}

// A connection under way: its net, the width of its track, and the
// layer it runs on (the top, unless said).
struct conn {
	int net;
	double w;
	int layer;
};

// The window of a connection about the point mid: the reach of what is
// marked in it, the clearance round the track, and half a diagonal step.
struct win_of {
	struct pcb_pt mid;
	double r, d, h;
};

// Marks the pads not of the net of cn, on its layer or of holes, in
// the window wo.
static void window_pads(struct router *rt, const struct conn *cn,
			const struct win_of *wo)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			const struct pcb_spot sp = rt->spot[q][k];
			struct mark mk;

			if ((rt->padnet[q][k] == cn->net && cn->net >= 0) ||
			    (sp.layer >= 0 && sp.layer != cn->layer) ||
			    fabs(sp.x - wo->mid.x) > wo->r + (sp.w / 2) ||
			    fabs(sp.y - wo->mid.y) > wo->r + (sp.h / 2)) {
				continue;
			}
			mk.box[0] = sp.x - (sp.w / 2);
			mk.box[1] = sp.y - (sp.h / 2);
			mk.box[2] = sp.x + (sp.w / 2);
			mk.box[3] = sp.y + (sp.h / 2);
			mk.round = sp.shape == PAD_CIRCLE;
			mk.d = hypot(wo->d, wo->h) + SNAP;
			mark_box(rt, &mk);
		}
	}
}

// Marks, on an outer layer (the top or the bottom), the keep-out of each
// hole not of the net of cn in the window wo: no track of another net
// runs under a screw's head or washer (pcbfp(5)).
static void window_keepouts(struct router *rt, const struct conn *cn,
			    const struct win_of *wo)
{
	if (cn->layer != 0 && cn->layer + 1 != (int)rt->b.nlayer) {
		return;
	}
	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_disk d;
			struct mark mk;

			if (!pcb_keepout(&rt->b, p, k, &d) ||
			    rt->padnet[q][k] == cn->net ||
			    fabs(d.x - wo->mid.x) > wo->r + d.r ||
			    fabs(d.y - wo->mid.y) > wo->r + d.r) {
				continue;
			}
			mk.box[0] = d.x - d.r;
			mk.box[1] = d.y - d.r;
			mk.box[2] = d.x + d.r;
			mk.box[3] = d.y + d.r;
			mk.round = 1;
			mk.d = hypot(cn->w / 2, wo->h) + SNAP;
			mark_box(rt, &mk);
		}
	}
}

// Marks the tracks of the layer of cn and the vias, of every layer, not
// of its net in the window wo.
static void window_copper(struct router *rt, const struct conn *cn,
			  const struct win_of *wo)
{
	double mx = wo->mid.x;
	double my = wo->mid.y;
	double r = wo->r;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];
		unsigned char *g = rt->thru && rt->thru[t->net] ? rt->cross :
								  rt->bad;

		if (t->net == cn->net || t->layer != cn->layer) {
			continue;
		}
		for (size_t j = 1; j < t->n; j++) {
			const double *e = &t->xy[(2 * j) - 2];
			struct pcb_seg s = { { e[0], e[1] }, { e[2], e[3] } };

			if (fmin(e[0], e[2]) > mx + r ||
			    fmax(e[0], e[2]) < mx - r ||
			    fmin(e[1], e[3]) > my + r ||
			    fmax(e[1], e[3]) < my - r) {
				continue;
			}
			mark_seg(rt, g, s,
				 hypot(wo->d + (t->w / 2), wo->h) + SNAP);
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];

		if (v->net != cn->net && fabs(v->x - mx) < r + v->dia &&
		    fabs(v->y - my) < r + v->dia) {
			struct mark mk = {
				{ v->x - (v->dia / 2), v->y - (v->dia / 2),
				  v->x + (v->dia / 2), v->y + (v->dia / 2) },
				1,
				hypot(wo->d, wo->h) + SNAP
			};

			mark_box(rt, &mk);
		}
	}
}

// Marks the boxes closed to the net of cn (pcb_closed), for its track.
static void window_closed(struct router *rt, const struct conn *cn,
			  const struct win_of *wo)
{
	for (size_t i = 0; i < rt->b.nclosed; i++) {
		const struct pcb_closed *c = &rt->b.closed[i];
		struct mark mk = { { 0 }, 0, hypot(cn->w / 2, wo->h) + SNAP };

		// One in the window, before whose nets it is closed to.
		if (c->box[0] - mk.d < cx(rt, WIN) &&
		    c->box[2] + mk.d > cx(rt, 0) &&
		    c->box[1] - mk.d < cy(rt, WIN) &&
		    c->box[3] + mk.d > cy(rt, 0) &&
		    (c->layer < 0 || c->layer == cn->layer) &&
		    pcb_closed_to(&rt->b, c, cn->net)) {
			memcpy(mk.box, c->box, sizeof mk.box);
			mark_box(rt, &mk);
		}
	}
}

// Marks the edge, cell by cell, where the window comes near it, for a
// track of width w.
static void window_edge(struct router *rt, double w)
{
	const double win[4] = { cx(rt, 0), cy(rt, 0), cx(rt, WIN - 1),
				cy(rt, WIN - 1) };

	if (alone(rt) ||
	    pcb_edge_dist(&rt->b, 1, win, 0, NULL) > rt->b.edge + w) {
		return;
	}
	for (int j = 0; j < WIN; j++) {
		for (int i = 0; i < WIN; i++) {
			double x = cx(rt, i);
			double y = cy(rt, j);
			const double at[4] = { x, y, x, y };
			const double *o = rt->b.board;
			double d = fmin(fmin(x - o[0], o[2] - x),
					fmin(y - o[1], o[3] - y)) -
				   (w / 2);

			// Too near the outline is too near the edge, whatever
			// the cutouts (pcb_edge_dist, the least of them).
			if (d < rt->b.edge) {
				rt->bad[(j * WIN) + i] |= 2U;
				continue;
			}
			d = pcb_edge_dist(&rt->b, 0, at, w / 2, NULL);
			if (d < rt->b.edge) {
				rt->bad[(j * WIN) + i] |= 2U;
			} else {
				// A cell this far off the edge: so are those
				// nearer it than the rest.
				i += (int)((d - rt->b.edge) / rt->cell);
			}
		}
	}
}

// Sets up the window for the connection cn about mid, its grid through
// grid: the cells its track may not take, each obstacle in the window
// marked in the cells round it.
static void window(struct router *rt, const struct conn *cn, struct pcb_pt mid,
		   struct pcb_pt grid)
{
	struct win_of wo;

	wo.mid = mid;
	wo.d = (cn->w / 2) + rt->b.clearance;
	wo.r = (WIN * rt->cell / 2) + wo.d + 1;
	wo.h = CELL * HALF_DIAG; // Half a diagonal step.
	rt->ox = fmod(grid.x, rt->cell);
	rt->oy = fmod(grid.y, rt->cell);
	rt->x0 = (int)lround((mid.x - rt->ox) / rt->cell) - (WIN / 2);
	rt->y0 = (int)lround((mid.y - rt->oy) / rt->cell) - (WIN / 2);
	memset(rt->bad, 0, sizeof rt->bad);
	memset(rt->cross, 0, sizeof rt->cross);
	window_pads(rt, cn, &wo);
	window_keepouts(rt, cn, &wo);
	window_copper(rt, cn, &wo);
	window_closed(rt, cn, &wo);
	window_edge(rt, cn->w);
}

// A span of cells, from lo to hi.
struct span {
	int lo, hi;
};

// How far v is outside the span s, 0 inside.
static int off_span(int v, struct span s)
{
	if (s.lo > v) {
		return s.lo - v;
	}
	return v > s.hi ? v - s.hi : 0;
}

// The least the path from cell c to the target can cost: the octile
// distance to the box of its cells (A*).
static double estimate(struct router *rt, int c)
{
	int i = c % WIN;
	int j = c / WIN;
	int dx = off_span(i, (struct span){ rt->tb[0], rt->tb[2] });
	int dy = off_span(j, (struct span){ rt->tb[1], rt->tb[3] });
	int lo = dx < dy ? dx : dy;
	int hi = dx < dy ? dy : dx;

	return hi - lo + (lo * DIAG);
}

// The order of the heap: the cost and the estimate.
static double key(struct router *rt, int s)
{
	return rt->cost[s] + estimate(rt, s / WAYS);
}

static void swap_at(struct router *rt, int i, int j)
{
	int t = rt->heap[i];
	double k = rt->heapk[i];

	rt->heap[i] = rt->heap[j];
	rt->heap[j] = t;
	rt->heapk[i] = rt->heapk[j];
	rt->heapk[j] = k;
	rt->place[rt->heap[i]] = i;
	rt->place[rt->heap[j]] = j;
}

static void sift_up(struct router *rt, int i)
{
	while (i > 0 && rt->heapk[(i - 1) / 2] > rt->heapk[i]) {
		swap_at(rt, i, (i - 1) / 2);
		i = (i - 1) / 2;
	}
}

// Takes the state of least key off the heap.
static int pop(struct router *rt)
{
	int top = rt->heap[0];
	int i = 0;

	rt->place[top] = -1;
	if (--rt->nheap > 0) {
		rt->heap[0] = rt->heap[rt->nheap];
		rt->heapk[0] = rt->heapk[rt->nheap];
		rt->place[rt->heap[0]] = 0;
	}
	for (;;) {
		int l = (2 * i) + 1;
		int r = l + 1;
		int m = i;

		if (l < rt->nheap && rt->heapk[l] < rt->heapk[m]) {
			m = l;
		}
		if (r < rt->nheap && rt->heapk[r] < rt->heapk[m]) {
			m = r;
		}
		if (m == i) {
			return top;
		}
		swap_at(rt, i, m);
		i = m;
	}
}

// A step of the search: to state s, at its cost, from a state entered
// the way d.
struct step {
	int s;
	double c;
	int d;
};

// Reaches the state of st: new, or cheaper than it was and not yet taken
// off the heap.
static void reach(struct router *rt, struct step st)
{
	int s = st.s;
	double c = st.c;
	int d = st.d;

	if (rt->stamp[s] != rt->search) {
		rt->stamp[s] = rt->search;
		rt->cost[s] = (float)c;
		rt->back[s] = (unsigned char)d;
		rt->place[s] = rt->nheap;
		rt->heapk[rt->nheap] = key(rt, s);
		rt->heap[rt->nheap++] = s;
		sift_up(rt, rt->place[s]);
	} else if (rt->place[s] >= 0 && c < rt->cost[s]) {
		rt->cost[s] = (float)c;
		rt->back[s] = (unsigned char)d;
		rt->heapk[rt->place[s]] = key(rt, s);
		sift_up(rt, rt->place[s]);
	}
}

// The cell nearest p, or -1 off the window.
static int cell_at(const struct router *rt, const double p[2])
{
	long i = lround((p[0] - rt->ox) / rt->cell) - rt->x0;
	long j = lround((p[1] - rt->oy) / rt->cell) - rt->y0;

	if (i < 0 || j < 0 || i >= WIN || j >= WIN) {
		return -1;
	}
	return (int)((j * WIN) + i);
}

// The connections of the -v trace, and of the messages: PART.PAD (REF).
static const char *pad_label(struct router *rt, const struct pcb_end *e)
{
	static char buf[2][PAD_LABEL_LEN];
	static int k;
	const struct pcb_part *q = &rt->b.part[e->part];
	char *s = buf[k++ % 2];

	(void)snprintf(s, sizeof buf[0], "%s.%s (%s)", q->name,
		       q->fp->pad[e->pad].name, pcb_ref(q));
	return s;
}

// Whether a track of width w ending at p keeps the edge rule.
static int off_edge(const struct router *rt, const double p[2], double w)
{
	const double at[4] = { p[0], p[1], p[0], p[1] };

	return alone(rt) ||
	       pcb_edge_dist(&rt->b, 0, at, w / 2, NULL) >= rt->b.edge;
}

// The point of the line between the ends of long pad s (pcb_pad_ends)
// nearest to, to p.
static void on_line(const struct pcb_spot *s, const double to[2], double p[2])
{
	double x = to[0];
	double y = to[1];
	double e[2][2];
	double dx = NAN;
	double dy = NAN;
	double l = NAN;
	double t = NAN;

	pcb_pad_ends(s, e);
	dx = e[1][0] - e[0][0];
	dy = e[1][1] - e[0][1];
	l = (dx * dx) + (dy * dy);
	t = (((x - e[0][0]) * dx) + ((y - e[0][1]) * dy)) / l;
	if (t < 0) {
		t = 0;
	} else if (t > 1) {
		t = 1;
	}
	p[0] = e[0][0] + (t * dx);
	p[1] = e[0][1] + (t * dy);
}

// The point of pad s a track of width w joins it at, toward (x, y): its
// center, or of a long pad the point of the line between its ends
// nearest (x, y), so a pad met from its side is joined there; but of
// the points of that line where the track keeps the edge rule, the
// nearest to that one, if any does.
static void pad_point(const struct router *rt, const struct pcb_spot *s,
		      const double to[2], double w, double p[2])
{
	double e[2][2];
	double q[2];
	double l = NAN;

	if (pcb_pad_ends(s, e) < 2) {
		memcpy(p, e[0], 2 * sizeof *p);
		return;
	}
	on_line(s, to, p);
	l = hypot(e[1][0] - e[0][0], e[1][1] - e[0][1]);
	for (int k = 0; k <= 2 * (int)ceil(l / CELL); k++) {
		int half = (k + 1) / 2;
		double t = (k % 2 ? 1 : -1) * (double)half * CELL / l;
		const double at[2] = { p[0] + ((e[1][0] - e[0][0]) * t),
				       p[1] + ((e[1][1] - e[0][1]) * t) };

		on_line(s, at, q);
		if (off_edge(rt, q, w)) {
			memcpy(p, q, sizeof q);
			return;
		}
	}
}

// Marks the cells of the window in pad s (NULL: none), besides those
// marked.
static void mark_pad(struct router *rt, unsigned char *in,
		     const struct pcb_spot *s)
{
	int i0 = 0;
	int i1 = 0;
	int j0 = 0;
	int j1 = 0;

	if (!s) {
		return;
	}
	i0 = down_int((s->x - s->w / 2 - rt->ox) / rt->cell) - rt->x0;
	i1 = up_int((s->x + s->w / 2 - rt->ox) / rt->cell) - rt->x0;
	j0 = down_int((s->y - s->h / 2 - rt->oy) / rt->cell) - rt->y0;
	j1 = up_int((s->y + s->h / 2 - rt->oy) / rt->cell) - rt->y0;
	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			in[(j * WIN) + i] |= (unsigned char)inside_spot(
				s, cx(rt, i), cy(rt, j), 0);
		}
	}
}

// Marks 2 in g the cells along long pad s whose nearest point of the
// line between its ends keeps the edge rule for a track of width w.
static void mark_line(const struct router *rt, unsigned char *g,
		      const struct pcb_spot *s, double w)
{
	double e[2][2];
	double l = NAN;

	if (!s || pcb_pad_ends(s, e) != 2) {
		return;
	}
	l = hypot(e[1][0] - e[0][0], e[1][1] - e[0][1]);
	int n = steps_upto(l, rt->cell / 2);

	for (int k = 0; k < n; k++) {
		double t = k * (rt->cell / 2);
		const double at[2] = { e[0][0] + ((e[1][0] - e[0][0]) * t / l),
				       e[0][1] +
					       ((e[1][1] - e[0][1]) * t / l) };
		int c = cell_at(rt, at);
		double q[2];
		double u = NAN;

		if (c < 0 || g[c]) {
			continue;
		}
		// The cell's own point of the line, not past its ends.
		{
			const double cp[2] = { cx(rt, c % WIN),
					       cy(rt, c / WIN) };

			u = (((cp[0] - e[0][0]) * (e[1][0] - e[0][0])) +
			     ((cp[1] - e[0][1]) * (e[1][1] - e[0][1]))) /
			    l;
			on_line(s, cp, q);
		}
		if (u >= -TOUCH && u <= l + TOUCH && off_edge(rt, q, w)) {
			g[c] = 2;
		}
	}
}

// Marks in g the cells of the window a track of width w may end at on
// pad s (NULL: none) for point p: 2 the cells along a long pad whose
// nearest point of the line between its ends keeps the edge rule, then
// 1 the cell of p, if p keeps it.  The box of the cells grows box
// (NULL: none).  Returns the number of cells.
static int mark_ends(struct router *rt, unsigned char *g,
		     const struct pcb_spot *s, const double p[2], double w,
		     int *box)
{
	int c = 0;
	int count = 0;

	mark_line(rt, g, s, w);
	c = cell_at(rt, p);
	if (c >= 0 && off_edge(rt, p, w)) {
		g[c] = 1;
	}
	for (c = 0; c < WIN * WIN; c++) {
		if (!g[c]) {
			continue;
		}
		count++;
		if (box) {
			box[0] = c % WIN < box[0] ? c % WIN : box[0];
			box[1] = c / WIN < box[1] ? c / WIN : box[1];
			box[2] = c % WIN > box[2] ? c % WIN : box[2];
			box[3] = c / WIN > box[3] ? c / WIN : box[3];
		}
	}
	return count;
}

// The point a track ending in cell c of g (mark_ends) joins at: p, or
// the point of the line of long pad s nearest the cell.
static void end_at(const struct router *rt, const unsigned char *g,
		   const struct pcb_spot *s, const double p[2], int c,
		   double q[2])
{
	if (g[c] == 2) {
		const double cp[2] = { cx(rt, c % WIN), cy(rt, c / WIN) };

		on_line(s, cp, q);
	} else {
		memcpy(q, p, 2 * sizeof *q);
	}
}

// The point of segment g nearest to, into p.
static void seg_point(struct pcb_seg g, const double to[2], double p[2])
{
	double dx = g.b.x - g.a.x;
	double dy = g.b.y - g.a.y;
	double l = (dx * dx) + (dy * dy);
	double t =
		l > 0 ? (((to[0] - g.a.x) * dx) + ((to[1] - g.a.y) * dy)) / l :
			0;

	t = fmin(fmax(t, 0), 1);
	p[0] = g.a.x + (t * dx);
	p[1] = g.a.y + (t * dy);
}

// Whether (x, y) is in a pad of the aims am: copper a track joins at
// the pad's point, as any pad, not on a track through it.
static int in_pad_of(const struct aims *am, double x, double y)
{
	for (size_t k = 0; k < am->n; k++) {
		if (am->a[k].kind == AIM_PAD &&
		    inside_spot(&am->a[k].s, x, y, 0)) {
			return 1;
		}
	}
	return 0;
}

// Whether cell c is in a pad of the aims (in_pad_of).
static int in_aim_pad(const struct router *rt, int c)
{
	return in_pad_of(rt->aims, cx(rt, c % WIN), cy(rt, c / WIN));
}

// Marks in gb the cell of p an end at aim k, 1, if p keeps the edge
// rule for a track of width w (and, on a track or via, is not bad, nor
// in a pad of the aims).
static void aim_point(struct router *rt, int k, const double p[2], double w)
{
	int c = cell_at(rt, p);

	if (c < 0 || !off_edge(rt, p, w) ||
	    (rt->aims->a[k].kind != AIM_PAD &&
	     (rt->bad[c] || in_aim_pad(rt, c)))) {
		return;
	}
	rt->gb[c] = 1;
	rt->aim_of[c] = k;
}

// Marks in gb the cells along the line of the pad of aim k (mark_line)
// not marked yet, then the cell of its point.
static void aim_pad(struct router *rt, int k, double w)
{
	const struct aim *am = &rt->aims->a[k];

	memset(rt->gt, 0, sizeof rt->gt);
	mark_line(rt, rt->gt, &am->s, w);
	for (int c = 0; c < WIN * WIN; c++) {
		if (rt->gt[c] && !rt->gb[c]) {
			rt->gb[c] = rt->gt[c];
			rt->aim_of[c] = k;
		}
	}
	aim_point(rt, k, am->p, w);
}

// Marks 3 in gb the cells on the segment of aim k, a track's, not
// marked yet nor bad nor in a pad of the aims, whose nearest point of it
// keeps the edge rule for a track of width w.
static void aim_seg(struct router *rt, int k, double w)
{
	struct pcb_seg g = rt->aims->a[k].g;
	double r = rt->cell * HALF_DIAG;
	int i0 = down_int((fmin(g.a.x, g.b.x) - r - rt->ox) / rt->cell) - rt->x0;
	int i1 = up_int((fmax(g.a.x, g.b.x) + r - rt->ox) / rt->cell) - rt->x0;
	int j0 = down_int((fmin(g.a.y, g.b.y) - r - rt->oy) / rt->cell) - rt->y0;
	int j1 = up_int((fmax(g.a.y, g.b.y) + r - rt->oy) / rt->cell) - rt->y0;

	for (int j = j0 < 0 ? 0 : j0; j <= j1 && j < WIN; j++) {
		for (int i = i0 < 0 ? 0 : i0; i <= i1 && i < WIN; i++) {
			int c = (j * WIN) + i;
			const double cp[2] = { cx(rt, i), cy(rt, j) };
			struct pcb_pt pt = { cp[0], cp[1] };
			double q[2];

			if (rt->gb[c] || rt->bad[c] ||
			    pcb_seg_dist(pt, g) > r + TOUCH) {
				continue;
			}
			seg_point(g, cp, q);
			if (off_edge(rt, q, w) && !in_aim_pad(rt, c)) {
				rt->gb[c] = 3;
				rt->aim_of[c] = k;
			}
		}
	}
}

// Marks in gb the cells a track of width w may end at on the aims of
// the connection: along their pads and tracks and at their points, the
// point of the nearest last, so a run straight to it ends there; their
// box into tb.  Returns the number of cells.
static int mark_aims(struct router *rt, double w)
{
	const struct aims *am = rt->aims;
	int count = 0;

	for (size_t k = 0; k < am->n; k++) {
		if (am->a[k].kind == AIM_PAD) {
			aim_pad(rt, (int)k, w);
		} else if (am->a[k].kind == AIM_SEG) {
			aim_seg(rt, (int)k, w);
		} else {
			aim_point(rt, (int)k, am->a[k].p, w);
		}
	}
	aim_point(rt, (int)am->near, am->a[am->near].p, w);
	for (int c = 0; c < WIN * WIN; c++) {
		if (!rt->gb[c]) {
			continue;
		}
		count++;
		rt->tb[0] = c % WIN < rt->tb[0] ? c % WIN : rt->tb[0];
		rt->tb[1] = c / WIN < rt->tb[1] ? c / WIN : rt->tb[1];
		rt->tb[2] = c % WIN > rt->tb[2] ? c % WIN : rt->tb[2];
		rt->tb[3] = c / WIN > rt->tb[3] ? c / WIN : rt->tb[3];
	}
	return count;
}

// The point a track ending in cell c of gb, marked by mark_aims, joins
// at: the point of its aim, or the point of the line of the aim's long
// pad, or of the aim's segment, nearest the cell.
static void aim_end(const struct router *rt, int c, double q[2])
{
	const struct aim *am = &rt->aims->a[rt->aim_of[c]];
	const double cp[2] = { cx(rt, c % WIN), cy(rt, c / WIN) };

	if (rt->gb[c] == 1) {
		memcpy(q, am->p, 2 * sizeof *q);
	} else if (rt->gb[c] == 2) {
		on_line(&am->s, cp, q);
	} else {
		seg_point(am->g, cp, q);
	}
}

// Marks the cells of the pads of the aims in inq.
static void aim_pads(struct router *rt)
{
	for (size_t k = 0; k < rt->aims->n; k++) {
		if (rt->aims->a[k].kind == AIM_PAD) {
			mark_pad(rt, rt->inq, &rt->aims->a[k].s);
		}
	}
}

// The ends of a section: points a and b, each in its pad (sa, sb), or
// NULL for a point between; or b on the copper of aims (NULL: none);
// and the way it leaves a by, plus 1, or 0 for any (lead of the router).
struct sect {
	int lead;
	const double *a;
	const struct pcb_spot *sa;
	const double *b;
	const struct pcb_spot *sb;
	const struct aims *aims;
};

// The corners of a track: n points at xy.
struct path {
	double *xy;
	size_t n;
};

// Clears the ends and the states of the search for a new one.
static void new_search(struct router *rt)
{
	memset(rt->inp, 0, sizeof rt->inp);
	memset(rt->inq, 0, sizeof rt->inq);
	memset(rt->ga, 0, sizeof rt->ga);
	memset(rt->gb, 0, sizeof rt->gb);
	rt->tb[0] = rt->tb[1] = WIN;
	rt->tb[2] = rt->tb[3] = -1;
	rt->aims = NULL;
	rt->lead = 0;
	if (++rt->search == 0) {
		memset(rt->stamp, 0, sizeof rt->stamp);
		rt->search = 1;
	}
	rt->nheap = 0;
}

// Lays the window for the section sc of the connection cn and marks its
// ends; returns 0 if an end is off it or breaks the edge rule.
static int section_window(struct router *rt, const struct conn *cn,
			  const struct sect *sc, int ce[2])
{
	const double *a = sc->a;
	const double *b = sc->b;
	struct pcb_pt mid = { (a[0] + b[0]) / 2, (a[1] + b[1]) / 2 };
	struct pcb_pt grid = { a[0], a[1] };

	window(rt, cn, mid, grid);
	ce[0] = cell_at(rt, a);
	ce[1] = cell_at(rt, b);
	new_search(rt);
	rt->aims = sc->aims;
	// Nothing overrides the edge, not even at the ends.
	if (ce[0] < 0 || ce[1] < 0 ||
	    !mark_ends(rt, rt->ga, sc->sa, a, cn->w, NULL) ||
	    !(sc->aims ? mark_aims(rt, cn->w) :
			 mark_ends(rt, rt->gb, sc->sb, b, cn->w, rt->tb))) {
		return 0;
	}
	mark_pad(rt, rt->inp, sc->sa);
	mark_pad(rt, rt->inq, sc->sb);
	if (sc->aims) {
		aim_pads(rt);
	}
	return 1;
}

// In line: the section sc from cell ca to cell cb as one straight track,
// into out, if it is clear; returns whether it is.  In line are ends
// along x or y, and two joints, in no pad, on a diagonal.
static int straight(struct router *rt, const struct sect *sc, const int ce[2],
		    struct path *out)
{
	int ca = ce[0];
	int cb = ce[1];
	int ni = (cb % WIN) - (ca % WIN);
	int nj = (cb / WIN) - (ca / WIN);
	int di = (ni > 0) - (ni < 0);
	int dj = (nj > 0) - (nj < 0);
	int d = 0;
	int clear = 1;

	if (rt->ga[ca] != 1 || rt->gb[cb] != 1 ||
	    (fabs(sc->a[0] - sc->b[0]) >= SAME &&
	     fabs(sc->a[1] - sc->b[1]) >= SAME &&
	     (sc->sa || sc->sb || sc->aims || abs(ni) != abs(nj)))) {
		return 0;
	}
	for (int c = ca; clear && c != cb; c += (dj * WIN) + di) {
		clear = !(rt->bad[c] & 2U) &&
			(!rt->bad[c] || rt->inp[c] || rt->inq[c]);
	}
	while (d < WAYS && (way_di[d] != di || way_dj[d] != dj)) {
		d++;
	}
	if (!clear || d == WAYS ||
	    (rt->lead && abs(d - rt->lead + 1) > 2 &&
	     abs(d - rt->lead + 1) < WAYS - 2)) {
		return 0;
	}
	out->xy = pcb_alloc(4 * sizeof *out->xy);
	memcpy(out->xy, sc->a, 2 * sizeof *out->xy);
	memcpy(out->xy + 2, sc->b, 2 * sizeof *out->xy);
	out->n = 2;
	return 1;
}

// What ending in cell c costs more than a step: TEE_COST at an end on a
// track or via, none elsewhere.
static double tee_cost(const struct router *rt, int c)
{
	if (!rt->gb[c] || !rt->aims ||
	    rt->aims->a[rt->aim_of[c]].kind == AIM_PAD) {
		return 0;
	}
	return TEE_COST;
}

// Reaches from state s the states round its cell: straight while in a
// pad, never into a cell bad unless in a pad of an end (or the target),
// and no sharp turns.
static void expand(struct router *rt, int s)
{
	int c = s / WAYS;
	int d = s % WAYS;
	int i = c % WIN;
	int j = c / WIN;

	for (int nd = 0; nd < WAYS; nd++) {
		int ni = i + way_di[nd];
		int nj = j + way_dj[nd];
		int nc = 0;
		int turn = 0;
		struct step to;

		// Straight while in a pad.
		if ((rt->inp[c] || rt->inq[c]) && nd != d) {
			continue;
		}
		if (ni < 0 || nj < 0 || ni >= WIN || nj >= WIN) {
			continue;
		}
		nc = (nj * WIN) + ni;
		if (!rt->gb[nc] &&
		    ((rt->bad[nc] & 2U) ||
		     (rt->bad[nc] && !rt->inq[nc] && !rt->inp[nc]))) {
			continue;
		}
		turn = abs(nd - d);
		turn = turn > 4 ? WAYS - turn : turn;
		if (turn > 2) {
			continue; // No sharp turns.
		}
		to.s = (nc * WAYS) + nd;
		to.c = rt->cost[s] + (nd % 2 ? DIAG : 1) + (turn * BEND) +
		       tee_cost(rt, nc);
		if (rt->cross[nc]) {
			to.c += CROSS_COST;
		}
		to.d = d;
		reach(rt, to);
	}
}

// Whether the search from the start cells may reach the target's at
// all: a flood of the cells, each step as the search takes it but for
// its turns and its way out of a pad, so of more cells than the search
// reaches.  If not, the cell of it nearest the target into *best, as
// the search would tell it.
static int can_reach(struct router *rt, int *best)
{
	double near = estimate(rt, *best);
	int n = 0;

	memset(rt->seen, 0, sizeof rt->seen);
	for (int c = 0; c < WIN * WIN; c++) {
		if (rt->ga[c]) {
			rt->seen[c] = 1;
			rt->flood[n++] = c;
		}
	}
	for (int k = 0; k < n; k++) {
		int c = rt->flood[k];
		double e = estimate(rt, c);

		if (e < near) {
			near = e;
			*best = c;
		}
		for (int nd = 0; nd < WAYS; nd++) {
			int ni = (c % WIN) + way_di[nd];
			int nj = (c / WIN) + way_dj[nd];
			int nc = (nj * WIN) + ni;

			if (ni < 0 || nj < 0 || ni >= WIN || nj >= WIN) {
				continue;
			}
			if (rt->gb[nc]) {
				return 1;
			}
			if (rt->seen[nc] || (rt->bad[nc] & 2U) ||
			    (rt->bad[nc] && !rt->inq[nc] && !rt->inp[nc])) {
				continue;
			}
			rt->seen[nc] = 1;
			rt->flood[n++] = nc;
		}
	}
	return 0;
}

// The search from the start cells to the target's: the state reached
// there, or -1, the cell nearest the target in *best.
static int search_to(struct router *rt, int *best)
{
	double near = estimate(rt, *best);
	if (!can_reach(rt, best)) {
		return -1;
	}

	for (int c = 0; c < WIN * WIN; c++) {
		for (int d = 0; rt->ga[c] && d < WAYS; d++) {
			struct step to = { (c * WAYS) + d, 0, WAYS };

			if (rt->lead && abs(d - rt->lead + 1) > 2 &&
			    abs(d - rt->lead + 1) < WAYS - 2) {
				continue;
			}

			rt->inp[c] = 1;
			reach(rt, to);
		}
	}
	while (rt->nheap) {
		int s = pop(rt);
		int c = s / WAYS;
		double e = estimate(rt, c);

		if (!(++rt->pops & 0xfffU) && spent(rt)) {
			return -1;
		}
		if (rt->gb[c] && rt->cost[s] > 0) {
			return s;
		}
		if (e < near) {
			near = e;
			*best = c;
		}
		expand(rt, s);
	}
	return -1;
}

// The corners of the way found from state goal back to its start, into
// out, from b to a; returns the start cell.
static int trace(struct router *rt, int goal, struct path *out)
{
	size_t m = 0;
	size_t cap = PATH_START;
	int start = -1;

	out->xy = pcb_alloc(2 * cap * sizeof *out->xy);
	for (int st = goal, last = -1;;) {
		int d = st % WAYS;
		int c = st / WAYS;
		int pd = rt->back[st];

		if (m + 1 >= cap) {
			double *more = NULL;

			cap *= 2;
			more = realloc(out->xy, 2 * cap * sizeof *out->xy);
			if (!more) {
				pcb_die("out of memory");
			}
			out->xy = more;
		}
		if (last < 0 || d != last || pd == WAYS) {
			out->xy[2 * m] = cx(rt, c % WIN);
			out->xy[(2 * m) + 1] = cy(rt, c / WIN);
			m++;
		}
		if (pd == WAYS) {
			start = c;
			break;
		}
		last = d;
		st = ((c - (way_dj[d] * WIN) - way_di[d]) * WAYS) + pd;
	}
	out->n = m;
	return start;
}

// Puts the ends of the corners of out, from b to a, where they join
// (qb, qa), the corner before b on b's line for the way goal enters,
// then turns them round, from a to b.
static void exact_ends(struct path *out, int goal, const double qa[2],
		       const double qb[2])
{
	double *xy = out->xy;
	size_t m = out->n;

	if (m >= 3 && goal % 2 == 0) {
		if (goal % WAYS == 0 || goal % WAYS == 4) {
			xy[3] = qb[1];
		} else {
			xy[2] = qb[0];
		}
	}
	xy[0] = qb[0];
	xy[1] = qb[1];
	xy[(2 * m) - 2] = qa[0];
	xy[(2 * m) - 1] = qa[1];
	for (size_t i = 0; i < m / 2; i++) {
		for (size_t k = 0; k < 2; k++) {
			double t = xy[(2 * i) + k];

			xy[(2 * i) + k] = xy[(2 * (m - 1 - i)) + k];
			xy[(2 * (m - 1 - i)) + k] = t;
		}
	}
}

// Routes the section sc of the connection cn, both ends in the window
// laid about their middle, straight while in the pad of either; a long
// pad is left or met at any point of the line between its ends.  Its
// corners, from a to b, go to out; returns 0 if there is no way, and
// where it got nearest goes to near.
static int section(struct router *rt, const struct conn *cn,
		   const struct sect *sc, struct path *out, double near[2])
{
	int ce[2] = { 0, 0 };
	int goal = -1;
	int best = 0;
	int start = -1;
	double qa[2];
	double qb[2];

	near[0] = sc->a[0];
	near[1] = sc->a[1];
	if (!section_window(rt, cn, sc, ce)) {
		return 0;
	}
	rt->lead = sc->lead;
	best = ce[0];
	// Straight to b only where b is the point of the aim marked there.
	if ((!sc->aims || rt->aim_of[ce[1]] == (int)sc->aims->near) &&
	    straight(rt, sc, ce, out)) {
		rt->hit = sc->aims ? rt->aim_of[ce[1]] : -1;
		return 1;
	}
	goal = search_to(rt, &best);
	if (goal < 0) {
		near[0] = cx(rt, best % WIN);
		near[1] = cy(rt, best / WIN);
		return 0;
	}
	start = trace(rt, goal, out);
	if (sc->aims) {
		aim_end(rt, goal / WAYS, qb);
		rt->hit = rt->aim_of[goal / WAYS];
	} else {
		end_at(rt, rt->gb, sc->sb, sc->b, goal / WAYS, qb);
	}
	end_at(rt, rt->ga, sc->sa, sc->a, start, qa);
	exact_ends(out, goal, qa, qb);
	return 1;
}

// A point between the sections of the connection cn: on the grid of
// the first pad, the straight line's point p, or slid sideways (u the
// way across) off copper and out of cutouts, as near as it is clear;
// returns 0 if none is.
static int midpoint(const struct router *rt, const struct conn *cn,
		    const double *p, const double *u, double q[2])
{
	const char *who = NULL;

	for (int k = 0; k <= 2 * SLIDE; k++) {
		int half = (k + 1) / 2;
		double t = (k % 2 ? 1 : -1) * (double)half * CELL;
		struct disk_on d = { 0, 0, cn->w / 2, cn->layer, cn->net };

		q[0] = rt->ox +
		       ((double)lround((p[0] + (u[0] * t) - rt->ox) / CELL) *
			CELL);
		q[1] = rt->oy +
		       ((double)lround((p[1] + (u[1] * t) - rt->oy) / CELL) *
			CELL);
		d.x = q[0];
		d.y = q[1];
		if (free_at(rt, &d, &who)) {
			return 1;
		}
	}
	return 0;
}

// A connection being routed in sections: from pa to pb, in its pads s0
// and s1 (NULL for a point), or pb on the copper of aims (NULL: none),
// in k sections, their joints the points of joint; the corners so far,
// and where it got stuck; lead, the way it leaves pa by, plus 1, or 0.
struct sections {
	int lead;
	double pa[2];
	double pb[2];
	const struct pcb_spot *s0;
	const struct pcb_spot *s1;
	const struct aims *aims;
	int k;
	double *joint;
	struct path all;
	double near[2];
};

// Whether the run from a through b to c goes straight on.
static int straight_on(const double a[2], const double b[2], const double c[2])
{
	double ux = b[0] - a[0];
	double uy = b[1] - a[1];
	double vx = c[0] - b[0];
	double vy = c[1] - b[1];

	return fabs((ux * vy) - (uy * vx)) < SAME * hypot(ux, uy) &&
	       (ux * vx) + (uy * vy) > 0;
}

// Routes section i of sn of the connection cn, and adds its corners;
// returns 0 if there is no way.
static int add_section(struct router *rt, const struct conn *cn,
		       struct sections *sn, int i)
{
	double from[2];
	double to[2];
	struct path out = { NULL, 0 };
	struct sect sc;
	size_t nall = sn->all.n;
	int ok = 0;

	if (!i) {
		memcpy(from, sn->pa, sizeof from);
	} else {
		memcpy(from, sn->all.xy + (2 * nall) - 2, sizeof from);
	}
	memcpy(to, i == sn->k - 1 ? sn->pb : sn->joint + (2 * i), sizeof to);
	sc.a = from;
	sc.sa = i ? NULL : sn->s0;
	sc.b = to;
	sc.sb = i == sn->k - 1 ? sn->s1 : NULL;
	sc.aims = i == sn->k - 1 ? sn->aims : NULL;
	sc.lead = i ? 0 : sn->lead;
	ok = section(rt, cn, &sc, &out, sn->near);
	// The sections end to end, each joint once, and none a corner of
	// a track that runs straight on through it.
	for (size_t j = nall ? 1 : 0; ok && j < out.n; j++) {
		const double *e = sn->all.xy;

		if (sn->all.n >= 2 && j == 1 &&
		    straight_on(e + (2 * sn->all.n) - 4,
				e + (2 * sn->all.n) - 2, out.xy + 2)) {
			sn->all.n--;
		}
		sn->all.xy = pcb_grow(sn->all.xy, (2 * sn->all.n) + 1,
				      sizeof *sn->all.xy);
		sn->all.xy[2 * sn->all.n] = out.xy[2 * j];
		sn->all.xy[(2 * sn->all.n) + 1] = out.xy[(2 * j) + 1];
		sn->all.n++;
	}
	free(out.xy);
	return ok;
}

// The ends of the connection cn from pad a to pad b into sn: of a long
// pad, the point of the line between its ends nearest the other pad;
// or, with at, from the point at to a.
static void connect_ends(const struct router *rt, const struct conn *cn,
			 const struct pcb_spot sp[2], const double *at,
			 struct sections *sn)
{
	pad_point(rt, &sp[0], (const double[2]){ sp[1].x, sp[1].y }, cn->w,
		  sn->pa);
	pad_point(rt, &sp[1], sn->pa, cn->w, sn->pb);
	pad_point(rt, &sp[0], sn->pb, cn->w, sn->pa);
	sn->s0 = &sp[0];
	sn->s1 = &sp[1];
	if (at) {
		// From the point to the pad, so the point is on the grid.
		pad_point(rt, &sp[0], at, cn->w, sn->pb);
		memcpy(sn->pa, at, sizeof sn->pa);
		sn->s0 = NULL;
		sn->s1 = &sp[0];
	}
}

static void rip(struct router *rt, int n, long l);

// The pin of a pad's key, its place among the pads of the pin cut off
// (j.2/1 is pin j.2), into buf of n.
static const char *key_pin(const char *key, char *buf, size_t n)
{
	const char *slash = strchr(key, '/');

	(void)snprintf(buf, n, "%.*s",
		       (int)(slash ? (size_t)(slash - key) : strlen(key)),
		       key);
	return buf;
}

// Tells in stuck that the copper of the connection cn from the pad of
// key ka to that of kb breaks a rule (br), so it is not laid; and the
// statement that usually answers it: a width narrow enough by the
// distance it lacks, or moving the part.
static void tell_illegal(struct router *rt, const struct conn *cn,
			 const char *ka, const char *kb,
			 const struct pcb_breach *br)
{
	char text[STUCK_LEN / 2];
	char pa[STUCK_LEN / 8];
	char pb[STUCK_LEN / 8];
	char fix[STUCK_LEN / 2] = "move the part or what is in the way";
	double w = floor((cn->w - (2 * (br->limit - br->d))) * 1000) / 1000;

	pcb_breach_text(br, text, sizeof text);
	if ((!strcmp(br->rule, "clearance") || !strcmp(br->rule, "edge")) &&
	    w > 0) {
		(void)snprintf(fix, sizeof fix,
			       "width %s %s %.3f, or move the part or what is "
			       "in the way",
			       key_pin(ka, pa, sizeof pa),
			       key_pin(kb, pb, sizeof pb), w);
	}
	(void)snprintf(rt->stuck, sizeof rt->stuck,
		       "the copper from %s to %s on %s, %.3f wide, is not "
		       "laid: it %.1500s; try: %.1500s",
		       ka, kb, rt->b.layer[cn->layer].name, cn->w, text, fix);
	rt->stuck_cell = 0;
}

// Adds the track of corners all of the connection cn named by the pads
// of keys ka and kb, and the connection, if its copper is legal
// (pcb_link_legal, as pcbcheck(1) holds it); returns it, or -1, and the
// fault in stuck, if it is not.
static int add_link_track(struct router *rt, const struct conn *cn,
			  const char *ka, const char *kb, struct path all)
{
	int l = pcb_add_link(&rt->b, cn->net, ka, kb, cn->w);
	struct pcb_track t;
	struct pcb_breach br;

	t.net = cn->net;
	t.layer = cn->layer;
	t.link = l;
	t.w = cn->w;
	t.n = all.n;
	t.xy = all.xy;
	rt->b.track_ =
		pcb_grow(rt->b.track_, rt->b.ntrack, sizeof *rt->b.track_);
	rt->b.track_[rt->b.ntrack++] = t;
	if (!pcb_link_legal(&rt->b, l, !alone(rt), &br)) {
		tell_illegal(rt, cn, ka, kb, &br);
		rip(rt, cn->net, l);
		return -1;
	}
	return l;
}

// How far p is from q along x or y, the farther.
static double apart(const double p[2], const double q[2])
{
	return fmax(fabs(p[0] - q[0]), fabs(p[1] - q[1]));
}

// The joints of the way round of sn, of the corners p of its search,
// from pb to pa, in cells of the coarse grid: each corner, and the cells
// along a run that keep two joints no more than SPAN cells apart, but
// none within MARGIN cells of an end, which a section reaches.
static void joints(const struct router *rt, struct sections *sn, struct path p)
{
	const double *last = sn->pa;
	size_t nj = 0;

	sn->joint = pcb_alloc(2 * sizeof *sn->joint);
	for (size_t c = p.n - 1; c > 0; c--) {
		const double *a = &p.xy[2 * c];
		const double *b = &p.xy[(2 * c) - 2];
		int n = (int)lround(apart(a, b) / rt->cell);

		for (int s = 1; s <= n; s++) {
			const double q[2] = { a[0] + ((b[0] - a[0]) * s / n),
					      a[1] + ((b[1] - a[1]) * s / n) };

			if ((s < n && apart(q, last) < SPAN * CELL) ||
			    apart(q, sn->pa) <= MARGIN * CELL ||
			    apart(q, sn->pb) <= MARGIN * CELL ||
			    (c == 1 && s == n)) {
				continue;
			}
			sn->joint = pcb_grow(sn->joint, (2 * nj) + 1,
					     sizeof *sn->joint);
			memcpy(sn->joint + (2 * nj), q, sizeof q);
			last = sn->joint + (2 * nj++);
		}
	}
	sn->k = (int)nj + 1;
}

// The cells of the way round of ends far apart along x or y, in a
// window of room times that: as coarse as makes it fit, in mm.
static double coarse_cell(double far, double room)
{
	return ceil(far * room / ((WIN - 1) * CELL)) * CELL;
}

// The way of the connection cn of sn, too long for one window, round
// whatever lies between its ends: one window laid over both, with room
// round them, its cells as coarse as makes it fit, searched from pa to
// pb as any window is.  A cell need only be clear itself, as a cell of
// the grid is: the sections find the way from one to the next, and
// fail where a wall thinner than the cells let the search through.
// A gap is seen only where the center of a cell falls in it: one with
// less room to spare than a cell is found by chance, and the way goes
// round it or is none (the fault says so, told_way).
// With no way in that window (a cutout to go round the far way, as a
// pass statement asks) it is looked for in the window laid as far up,
// down, left and right of there as keeps both ends MARGIN cells in it,
// then in one of 2 and of 4 times the room.  The points of the way
// found are the joints of sn; returns 0 if there is none.
static int way_round(struct router *rt, const struct conn *cn,
		     struct sections *sn)
{
	static const signed char lay[WINDOWS][2] = { { 0, 0 },	{ 0, 1 },
						     { 0, -1 }, { -1, 0 },
						     { 1, 0 } };
	struct pcb_pt grid = { sn->pa[0], sn->pa[1] };
	struct path p = { NULL, 0 };
	int ca = 0;
	int cb = 0;
	int goal = -1;

	for (int k = 0; goal < 0 && k < WINDOWS; k++) {
		double far = apart(sn->pa, sn->pb);
		double room = k < LAYS ? ROOM : ROOM * 2 * (k - LAYS + 1);
		double slack = NAN;
		struct pcb_pt mid;

		rt->cell = coarse_cell(far, room);
		slack = (((WIN / 2) - MARGIN) * rt->cell) - (far / 2);
		mid.x = ((sn->pa[0] + sn->pb[0]) / 2) + (lay[k][0] * slack);
		mid.y = ((sn->pa[1] + sn->pb[1]) / 2) + (lay[k][1] * slack);
		window(rt, cn, mid, grid);
		new_search(rt);
		ca = cell_at(rt, sn->pa);
		cb = cell_at(rt, sn->pb);
		rt->ga[ca] = rt->gb[cb] = 1;
		rt->tb[0] = rt->tb[2] = cb % WIN;
		rt->tb[1] = rt->tb[3] = cb / WIN;
		goal = search_to(rt, &ca);
	}
	sn->joint = NULL;
	if (goal < 0) {
		sn->near[0] = cx(rt, ca % WIN);
		sn->near[1] = cy(rt, ca / WIN);
	} else {
		trace(rt, goal, &p);
		joints(rt, sn, p);
		free(p.xy);
	}
	rt->cell = CELL;
	return goal >= 0;
}

// The joints of the straight way of the connection cn of sn: as few
// sections as keep each within the window, their joints points of the
// straight line from pa to pb on the grid, each slid across the line
// off copper if need be (midpoint); returns 0 if one finds no clear
// place.
static int straight_way(struct router *rt, const struct conn *cn,
			struct sections *sn)
{
	double dx = sn->pb[0] - sn->pa[0];
	double dy = sn->pb[1] - sn->pa[1];
	double len = hypot(dx, dy);
	const double u[2] = { len > 0 ? -dy / len : 0, len > 0 ? dx / len : 1 };

	sn->k = (int)ceil(apart(sn->pa, sn->pb) / (SPAN * CELL));
	sn->k = sn->k < 1 ? 1 : sn->k;
	sn->joint = pcb_alloc((size_t)(2 * sn->k) * sizeof *sn->joint);
	rt->ox = fmod(sn->pa[0], CELL);
	rt->oy = fmod(sn->pa[1], CELL);
	for (int i = 1; i < sn->k; i++) {
		const double p[2] = { sn->pa[0] + (dx * i / sn->k),
				      sn->pa[1] + (dy * i / sn->k) };

		if (!midpoint(rt, cn, p, u, sn->joint + (2 * i) - 2)) {
			memcpy(sn->near, p, sizeof p);
			return 0;
		}
	}
	return 1;
}

static int end_spot(struct router *rt, const struct conn *cn,
		    const struct pcb_end *e, struct pcb_spot *s, char *why);

// What stands nearest the point p in the way of the connection cn, for
// a fault: what a disk about p as wide as its track, grown a cell at a
// time, first is not clear of.
static const char *in_way(const struct router *rt, const struct conn *cn,
			  const double p[2])
{
	const char *who = NULL;

	for (int k = 0; k < WHO_STEPS; k++) {
		struct disk_on d = { p[0], p[1], (cn->w / 2) + (k * CELL),
				     cn->layer, cn->net };

		if (!free_at(rt, &d, &who)) {
			return who;
		}
	}
	return "nothing near";
}

// The part that who, what is in the way, names (its label, NAME
// (REF)), or "THING" if it names none.
static const char *way_part(const struct router *rt, const char *who)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		const char *n = rt->b.part[q].name;
		size_t len = strlen(n);

		if (!strncmp(who, n, len) && !strncmp(who + len, " (", 2)) {
			return n;
		}
	}
	return "THING";
}

static int net_of_name(const struct router *rt, const char *name);

// Tells in stuck where the connection cn from pad a to pad b (to, the
// words between them) found no way: the point near, what is in the way
// there, and the answers, the plainest first: move what is in the way
// or its part; pass, to take the other side of it; last, if the board
// has another signal layer, the statement that moves the connection
// there, at the price of two vias.
static void tell_stuck(struct router *rt, const struct conn *cn,
		       const struct pcb_end *a, const struct pcb_end *b,
		       const char *to, const double near[2])
{
	const struct pcb_part *pa = &rt->b.part[a->part];
	const struct pcb_part *pb = &rt->b.part[b->part];
	const char *who = in_way(rt, cn, near);
	char what[STUCK_LEN / 4];
	char on[STUCK_LEN / 2] = "";
	char pin_a[PAD_LABEL_LEN];
	size_t len = 0;
	int layers = 0;

	// who may be the label of a part, kept in a buffer of its own.
	(void)snprintf(what, sizeof what, "%s", who);
	if (net_of_name(rt, what) >= 0 && net_of_name(rt, what) != cn->net) {
		// A track of another net: hop crosses it.
		if (rt->b.net[cn->net].nend == 2) {
			(void)snprintf(pin_a, sizeof pin_a, "%s",
				       rt->b.net[cn->net].name);
		} else {
			(void)snprintf(pin_a, sizeof pin_a, "%s.%s %s.%s",
				       pa->name, pa->fp->pad[a->pad].name,
				       pb->name, pb->fp->pad[b->pad].name);
		}
		len = (size_t)snprintf(on, sizeof on,
				       "; or hop %s under %s crosses its track "
				       "by a via each side of it",
				       pin_a, what);
	}
	for (size_t l = 0; l < rt->b.nlayer && len + 1 < sizeof on; l++) {
		if (rt->b.layer[l].kind == LAYER_SIGNAL &&
		    (int)l != cn->layer) {
			len += (size_t)snprintf(on + len, sizeof on - len,
						"%s%s",
						layers++ ? "|" : "; last, on ",
						rt->b.layer[l].name);
		}
	}
	if (layers && len + 1 < sizeof on) {
		(void)snprintf(on + len, sizeof on - len,
			       " %s.%s %s.%s moves the connection to that "
			       "layer at the price of a via at each end: use "
			       "it for a crossing that cannot be undone on "
			       "this layer",
			       pa->name, pa->fp->pad[a->pad].name, pb->name,
			       pb->fp->pad[b->pad].name);
	}
	(void)snprintf(rt->stuck, sizeof rt->stuck,
		       "no way from %s %s %s on %s, stuck at %.3f %.3f; in "
		       "the way: %s; "
		       "move it or its part to open the way, or pass %s WAY "
		       "of %s takes the other side of it%s",
		       pad_label(rt, a), to, pad_label(rt, b),
		       rt->b.layer[cn->layer].name, near[0], near[1], what,
		       rt->b.net[cn->net].name, way_part(rt, what), on);
}

// Routes the connection cn of sn from sn->pa to sn->pb in sections,
// each within the window, on a grid laid through pa: one too long for
// one window along the way round (way_round), whose joints lie on a
// way that is there; if that finds none (it wants more room than the
// sections), or of a short one, along the straight line between its
// ends (straight_way).  Returns 0 if there is no way, and notes how
// coarse the cells of its way round.
static int run_sections(struct router *rt, const struct conn *cn,
			struct sections *sn)
{
	double far = apart(sn->pa, sn->pb);

	for (int line = 0; line < 2; line++) {
		int ok = line ? straight_way(rt, cn, sn) :
				far > SPAN * CELL && way_round(rt, cn, sn);

		sn->all.n = 0;
		for (int i = 0; ok && i < sn->k; i++) {
			ok = add_section(rt, cn, sn, i);
		}
		free(sn->joint);
		sn->joint = NULL;
		if (ok) {
			return 1;
		}
	}
	rt->stuck_cell = far > SPAN * CELL ? coarse_cell(far, ROOM) : 0;
	return 0;
}

// Takes back the connections from first on, the vias that the ends of a
// connection that found no way made: they join nothing.
static int unmade(struct router *rt, size_t first)
{
	for (size_t l = first; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net >= 0) {
			rip(rt, rt->b.link[l].net, (long)l);
		}
	}
	return 0;
}

// Joins pad a to pad b by the connection cn, on its layer: from the
// center of a to the center of b (of a long pad, from any point of the
// line between its ends, the nearest the other pad first; of a pad not
// on the layer, from its via, end_spot), in sections (run_sections),
// each within the window; or, with at, from the point at on copper of
// the net, left any way, to a, on a grid laid through at, the
// connection named by a and b all the same.  Returns 0 if there is no
// way, and stuck says where.
static int connect_once(struct router *rt, const struct conn *cn,
			const struct pcb_end *a, const struct pcb_end *b,
			const double *at)
{
	struct pcb_spot sp[2];
	struct sections sn;
	char *ka = NULL;
	char *kb = NULL;
	char why[STUCK_LEN / 2] = "";
	size_t first = rt->b.nlink;
	int l = 0;

	memset(&sn, 0, sizeof sn);
	if (!end_spot(rt, cn, a, &sp[0], why) ||
	    !end_spot(rt, cn, b, &sp[1], why)) {
		(void)snprintf(rt->stuck, sizeof rt->stuck,
			       "no way from %s to %s on %s: %s",
			       pad_label(rt, a), pad_label(rt, b),
			       rt->b.layer[cn->layer].name, why);
		rt->stuck_cell = 0;
		return unmade(rt, first);
	}
	connect_ends(rt, cn, sp, at, &sn);
	if (!run_sections(rt, cn, &sn)) {
		tell_stuck(rt, cn, a, b, "to", sn.near);
		free(sn.all.xy);
		return unmade(rt, first);
	}
	ka = pcb_pad_key(&rt->b, a->part, a->pad);
	kb = pcb_pad_key(&rt->b, b->part, b->pad);
	l = add_link_track(rt, cn, ka, kb, sn.all);
	free(ka);
	free(kb);
	if (l < 0) {
		return unmade(rt, first);
	}
	if (rt->all->verbose) {
		(void)fprintf(stderr,
			      "%s: %s to %s%s, %.3f wide, %d sections\n",
			      rt->b.net[cn->net].name, pad_label(rt, a),
			      at ? "the middle of " : "", pad_label(rt, b),
			      cn->w, sn.k);
	}
	return 1;
}

// Joins pad a to pad b, as connect_once, but none once the round is
// past its budget; the time it takes is noted (note_slow).
static int connect(struct router *rt, const struct conn *cn,
		   const struct pcb_end *a, const struct pcb_end *b,
		   const double *at)
{
	double t = cpu();
	int ok = 0;
	char la[PAD_LABEL_LEN];

	if (spent(rt)) {
		return 0;
	}
	ok = connect_once(rt, cn, a, b, at);
	rt->made += (size_t)ok;
	rt->tried++;
	rt->tried_t += cpu() - t;
	(void)snprintf(la, sizeof la, "%s", pad_label(rt, a));
	note_slow(rt, cn->net, la, pad_label(rt, b), cpu() - t);
	return ok;
}

// The point of each aim of am toward to, for a track of width w (of a
// pad, pad_point; of a segment, its nearest point; of a via, its
// center), and the nearest of them, of those not in a pad of am (where
// mark_aims marks no end of a track or via).
static void aim_points(const struct router *rt, struct aims *am,
		       const double to[2], double w)
{
	double best = FAR;

	for (size_t k = 0; k < am->n; k++) {
		struct aim *a = &am->a[k];
		double d = NAN;

		if (a->kind == AIM_PAD) {
			pad_point(rt, &a->s, to, w, a->p);
		} else if (a->kind == AIM_SEG) {
			seg_point(a->g, to, a->p);
		} else {
			a->p[0] = a->g.a.x;
			a->p[1] = a->g.a.y;
		}
		d = hypot(a->p[0] - to[0], a->p[1] - to[1]);
		// A point of a track in a pad is no end: the pad's point is.
		if (d < best - TOUCH &&
		    (a->kind == AIM_PAD || !in_pad_of(am, a->p[0], a->p[1]))) {
			best = d;
			am->near = k;
		}
	}
}

// Whether q is the point a track joins pad s at: its center, or of a
// long pad a point of the line between its ends.
static int at_pad_point(const struct pcb_spot *s, const double q[2])
{
	double e[2][2];
	struct pcb_pt p = { q[0], q[1] };
	struct pcb_seg line;

	if (pcb_pad_ends(s, e) < 2) {
		return hypot(q[0] - e[0][0], q[1] - e[0][1]) < SAME;
	}
	line.a = (struct pcb_pt){ e[0][0], e[0][1] };
	line.b = (struct pcb_pt){ e[1][0], e[1][1] };
	return pcb_seg_dist(p, line) < SAME;
}

// The aim the track of corners all ends on: the aim the search ended
// on, or, a track's end there, the pad of am whose point it is.
static const struct aim *aim_hit(const struct router *rt, const struct aims *am,
				 struct path all)
{
	const double *q = &all.xy[(2 * all.n) - 2];

	for (size_t k = 0; am->a[rt->hit].kind != AIM_PAD && k < am->n; k++) {
		if (am->a[k].kind == AIM_PAD && at_pad_point(&am->a[k].s, q)) {
			return &am->a[k];
		}
	}
	return &am->a[rt->hit];
}

// Adds the track of corners all of the connection cn from pad a to the
// aim it ends on, and the connection: to the aim's pad, or, a tee, to
// the end of all on the copper of the connection of the aim, named by
// its first pad.  Returns 0 if its copper is not legal (add_link_track).
static int add_tee(struct router *rt, const struct conn *cn,
		    const struct pcb_end *a, const struct aims *am,
		    struct path all)
{
	const struct aim *h = aim_hit(rt, am, all);
	char *ka = pcb_pad_key(&rt->b, a->part, a->pad);
	char *kb = h->kind == AIM_PAD ?
			   pcb_pad_key(&rt->b, h->e.part, h->e.pad) :
			   pcb_strdup(rt->b.link[h->link].a);
	int l = add_link_track(rt, cn, ka, kb, all);

	if (l >= 0 && h->kind != AIM_PAD) {
		rt->b.link[l].tee = 1;
		rt->b.link[l].at.x = all.xy[(2 * all.n) - 2];
		rt->b.link[l].at.y = all.xy[(2 * all.n) - 1];
	}
	free(ka);
	free(kb);
	return l >= 0;
}

// Joins pad a to the copper of am by the connection cn: from the
// center of a (of a long pad, any point of its line) to whichever of
// its pads, or point of its tracks or vias, makes the cheapest path, in
// sections along the straight line to the nearest, each within the
// window, the last ending on any of them in its window.  Returns 0 if
// there is no way, and stuck says where.
static int connect_to_once(struct router *rt, const struct conn *cn,
			   const struct pcb_end *a, struct aims *am)
{
	struct pcb_spot s0;
	struct sections sn;
	double c0[2] = { 0, 0 };
	char why[STUCK_LEN / 2] = "";
	size_t first = rt->b.nlink;

	memset(&sn, 0, sizeof sn);
	if (!end_spot(rt, cn, a, &s0, why)) {
		(void)snprintf(rt->stuck, sizeof rt->stuck,
			       "no way from %s to the copper of %s on %s: %s",
			       pad_label(rt, a), pad_label(rt, am->to),
			       rt->b.layer[cn->layer].name, why);
		rt->stuck_cell = 0;
		return unmade(rt, first);
	}
	c0[0] = s0.x;
	c0[1] = s0.y;
	aim_points(rt, am, c0, cn->w);
	pad_point(rt, &s0, am->a[am->near].p, cn->w, sn.pa);
	aim_points(rt, am, sn.pa, cn->w);
	memcpy(sn.pb, am->a[am->near].p, sizeof sn.pb);
	sn.s0 = &s0;
	sn.aims = am;
	if (!run_sections(rt, cn, &sn)) {
		tell_stuck(rt, cn, a, am->to, "to the copper of", sn.near);
		free(sn.all.xy);
		return unmade(rt, first);
	}
	if (!add_tee(rt, cn, a, am, sn.all)) {
		return unmade(rt, first);
	}
	if (rt->all->verbose) {
		const struct pcb_link *l = &rt->b.link[rt->b.nlink - 1];

		(void)fprintf(stderr, "%s: %s to %s%s", rt->b.net[cn->net].name,
			      pad_label(rt, a), l->tee ? "the copper of " : "",
			      l->b);
		if (l->tee) {
			(void)fprintf(stderr, " at %.3f %.3f", l->at.x,
				      l->at.y);
		}
		(void)fprintf(stderr, ", %.3f wide, %d sections\n", cn->w,
			      sn.k);
	}
	return 1;
}

// Joins pad a to the copper of am, as connect_to_once, but not once the
// round is past its budget; the time it takes is noted (note_slow).
static int connect_to(struct router *rt, const struct conn *cn,
		      const struct pcb_end *a, struct aims *am)
{
	double t = cpu();
	int ok = 0;
	char la[PAD_LABEL_LEN];
	char to[PAD_LABEL_LEN + 20];

	if (spent(rt)) {
		return 0;
	}
	ok = connect_to_once(rt, cn, a, am);
	rt->made += (size_t)ok;
	rt->tried++;
	rt->tried_t += cpu() - t;
	(void)snprintf(la, sizeof la, "%s", pad_label(rt, a));
	(void)snprintf(to, sizeof to, "the copper of %s",
		       pad_label(rt, am->to));
	note_slow(rt, cn->net, la, to, cpu() - t);
	return ok;
}

// The ends of net n to route: its pads placed, of every layer.
static size_t top_ends(struct router *rt, int n, struct pcb_end **ends)
{
	size_t m = 0;

	*ends = pcb_alloc((rt->b.net[n].nend + 1) * sizeof **ends);
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];

		if (!rt->b.part[e->part].placed) {
			continue;
		}
		(*ends)[m++] = *e;
	}
	return m;
}

// The ends of a net routed: its net, its m pads, and the group of each.
struct net_ends {
	int net;
	struct pcb_end *e;
	size_t m;
	size_t *g;
	int lost; // Its connections that found no way.
	char **held; // Where the next fault is kept, not told, or NULL.
};

// Tells the fault of a connection of the net of ne that found no way
// (ok 0): its pads, where it got stuck (stuck) and, routed in sections,
// the cells its way was looked for in; counts it.  A fault held is kept
// for its pad, neither told nor counted yet, but on trial.  Returns ok.
static int told_way(struct router *rt, struct net_ends *ne, int ok)
{
	char cells[STUCK_LEN] = "";

	if (ok) {
		return 1;
	}
	if (rt->trial || rt->over) {
		ne->lost++;
		return 0;
	}
	if (rt->stuck_cell > 0) {
		(void)snprintf(cells, sizeof cells,
			       "; its way was looked for in cells of %.2f mm, "
			       "and a gap with less room to spare is found "
			       "only by chance",
			       rt->stuck_cell);
	}
	if (ne->held) {
		size_t len = strlen(rt->stuck) + strlen(cells) + 1;

		free(*ne->held);
		*ne->held = pcb_alloc(len);
		(void)snprintf(*ne->held, len, "%s%s", rt->stuck, cells);
		return 0;
	}
	ne->lost++;
	pcb_error(&rt->b, 0, "net %s: %s%s",
		  rt->b.net[ne->net].name, rt->stuck, cells);
	return 0;
}

// Whether pads a and c are two of one pin of one part (a tab and a lead
// of one number).
static int one_pin(const struct router *rt, struct pcb_end a,
		   struct pcb_end c)
{
	const struct fp *f = rt->b.part[a.part].fp;

	return a.part == c.part && a.pad != c.pad &&
	       !strcmp(f->pad[a.pad].name, f->pad[c.pad].name);
}

// Merges the groups of ends x and y of ne, joined by a connection.
static int merge(struct net_ends *ne, size_t x, size_t y)
{
	size_t *g = ne->g;
	size_t lo = g[x] < g[y] ? g[x] : g[y];
	size_t hi = g[x] < g[y] ? g[y] : g[x];

	if (g[x] == g[y]) {
		return 0;
	}
	for (size_t j = 0; j < ne->m; j++) {
		g[j] = g[j] == hi ? lo : g[j];
	}
	return 1;
}

// The group of each end of ne, joined by the connections there are: the
// end of the least index of its group.
static void groups(const struct router *rt, struct net_ends *ne)
{
	size_t m = ne->m;
	char **key = (char **)pcb_alloc((m + 1) * sizeof *key);

	for (size_t j = 0; j < m; j++) {
		ne->g[j] = j;
		key[j] = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
	}
	// The pads of one pin join inside the part (pcbfp(5)).
	for (size_t j = 0; j < m; j++) {
		for (size_t i = 0; i < j; i++) {
			if (one_pin(rt, ne->e[i], ne->e[j])) {
				(void)merge(ne, i, j);
			}
		}
	}
	for (int changed = 1; changed;) {
		changed = 0;
		for (size_t l = 0; l < rt->b.nlink; l++) {
			size_t x = m;
			size_t y = m;

			if (rt->b.link[l].net != ne->net) {
				continue;
			}
			for (size_t j = 0; j < m; j++) {
				x = !strcmp(key[j], rt->b.link[l].a) ? j : x;
				y = !strcmp(key[j], rt->b.link[l].b) ? j : y;
			}
			if (x < m && y < m && merge(ne, x, y)) {
				changed = 1;
			}
		}
	}
	for (size_t j = 0; j < m; j++) {
		free(key[j]);
	}
	free((void *)key);
}

// The end of a pin among the ends of ne, or m.
static size_t end_of(const struct router *rt, const char *pin,
		     const struct net_ends *ne)
{
	struct pcb_end at = { 0, 0 };

	for (size_t j = 0; pcb_pin(&rt->b, pin, &at) && j < ne->m; j++) {
		if (ne->e[j].part == at.part && ne->e[j].pad == at.pad) {
			return j;
		}
	}
	return ne->m;
}

// Joins ends i and j of ne, if not joined yet.
static int join(struct router *rt, struct net_ends *ne, size_t i, size_t j)
{
	char *ka = NULL;
	char *kb = NULL;
	struct conn cn = { ne->net, NAN, 0 };
	int ok = 0;

	if (i >= ne->m || j >= ne->m || ne->g[i] == ne->g[j]) {
		return 1;
	}
	ka = pcb_pad_key(&rt->b, ne->e[i].part, ne->e[i].pad);
	kb = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
	cn.w = pcb_pads_width(&rt->b, ne->net, ne->e[i], ka, kb);
	cn.layer = pcb_on_layer(&rt->b, ne->net, ne->e[i], ne->e[j]);
	free(ka);
	free(kb);
	ok = told_way(rt, ne, connect(rt, &cn, &ne->e[i], &ne->e[j], NULL));
	if (ok) {
		groups(rt, ne);
	}
	return ok;
}

// Whether end j of ne is alone in its group: no copper joins it yet.
static int lone(const struct net_ends *ne, size_t j)
{
	size_t count = 0;

	for (size_t k = 0; k < ne->m; k++) {
		count += ne->g[k] == ne->g[j];
	}
	return count == 1;
}

// An aim of a kind, of connection l, all else 0.
static struct aim new_aim(int kind, long l)
{
	struct aim a;

	memset(&a, 0, sizeof a);
	a.kind = kind;
	a.link = l;
	return a;
}

// Adds an aim to am.
static void add_aim(struct aims *am, struct aim a)
{
	am->a = pcb_grow(am->a, am->n, sizeof *am->a);
	am->a[am->n++] = a;
}

// Adds to am the segments of the tracks on layer ly and the vias of
// connection l.
static void link_aims(const struct router *rt, long l, struct aims *am, int ly)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		for (size_t j = 1; t->link == l && t->layer == ly && j < t->n;
		     j++) {
			struct aim a = new_aim(AIM_SEG, l);

			a.g.a.x = t->xy[(2 * j) - 2];
			a.g.a.y = t->xy[(2 * j) - 1];
			a.g.b.x = t->xy[2 * j];
			a.g.b.y = t->xy[(2 * j) + 1];
			add_aim(am, a);
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];
		struct aim a = new_aim(AIM_VIA, l);

		if (v->link == l) {
			a.g.a.x = a.g.b.x = v->x;
			a.g.a.y = a.g.b.y = v->y;
			add_aim(am, a);
		}
	}
}

// The aims of a connection on layer ly to the copper of the group of
// end j of ne, into am: its pads on the layer and its holes, and the
// copper of its connections there.
static void gather_aims(const struct router *rt, const struct net_ends *ne,
			size_t j, struct aims *am, int ly)
{
	char **key = (char **)pcb_alloc((ne->m + 1) * sizeof *key);

	for (size_t k = 0; k < ne->m; k++) {
		struct aim a = new_aim(AIM_PAD, -1);

		a.e = ne->e[k];
		key[k] = pcb_pad_key(&rt->b, ne->e[k].part, ne->e[k].pad);
		pcb_spot(&rt->b, &rt->b.part[a.e.part], a.e.pad, &a.s);
		if (ne->g[k] == ne->g[j] &&
		    (a.s.layer < 0 || a.s.layer == ly)) {
			add_aim(am, a);
		}
	}
	for (size_t l = 0; l < rt->b.nlink; l++) {
		size_t x = ne->m;

		for (size_t k = 0; rt->b.link[l].net == ne->net && k < ne->m;
		     k++) {
			x = !strcmp(key[k], rt->b.link[l].a) ? k : x;
		}
		if (x < ne->m && ne->g[x] == ne->g[j]) {
			link_aims(rt, (long)l, am, ly);
		}
	}
	for (size_t k = 0; k < ne->m; k++) {
		free(key[k]);
	}
	free((void *)key);
	am->to = &ne->e[j];
}

// Joins end i of ne to the copper of the group of end j, if not joined
// yet, on the layer of the connection (pcb_on_layer): at whichever of
// its pads or point of its tracks on that layer, or of its vias, makes
// the cheapest path; a connection named by pad i and pad j, its width
// theirs.  To pad j alone as join does, while no copper joins it, or
// none on that layer.
static int join_to(struct router *rt, struct net_ends *ne, size_t i, size_t j)
{
	struct aims am = { NULL, 0, 0, NULL };
	char *ka = NULL;
	char *kb = NULL;
	struct conn cn = { ne->net, NAN, 0 };
	int ok = 0;

	if (i >= ne->m || j >= ne->m || ne->g[i] == ne->g[j]) {
		return 1;
	}
	if (lone(ne, j)) {
		return join(rt, ne, i, j);
	}
	cn.layer = pcb_on_layer(&rt->b, ne->net, ne->e[i], ne->e[j]);
	gather_aims(rt, ne, j, &am, cn.layer);
	if (!am.n) {
		// No copper of the group on the layer: to the pad, by its via.
		free(am.a);
		return join(rt, ne, i, j);
	}
	ka = pcb_pad_key(&rt->b, ne->e[i].part, ne->e[i].pad);
	kb = pcb_pad_key(&rt->b, ne->e[j].part, ne->e[j].pad);
	cn.w = pcb_link_width(&rt->b, ne->net, ka, kb);
	free(ka);
	free(kb);
	ok = told_way(rt, ne, connect_to(rt, &cn, &ne->e[i], &am));
	free(am.a);
	if (ok) {
		groups(rt, ne);
	}
	return ok;
}

// Whether statement st is a fork of net n: fork NET PIN to PIN PIN.
static int is_fork(const struct router *rt, const struct pcb_stmt *st, int n)
{
	return !strcmp(st->w[0], "fork") && st->n == FORK_WORDS &&
	       !strcmp(st->w[3], "to") && !strcmp(st->w[1], rt->b.net[n].name);
}

// The connection of net n between the pads of keys ka and kb, named
// either way, or -1.
static long link_of(const struct router *rt, int n, const char *ka,
		    const char *kb)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		if (k->net == n && ((!strcmp(k->a, ka) && !strcmp(k->b, kb)) ||
				    (!strcmp(k->a, kb) && !strcmp(k->b, ka)))) {
			return (long)l;
		}
	}
	return -1;
}

// The key of the pad of a pin (PART.PIN), or NULL.
static char *pin_key(const struct router *rt, const char *pin)
{
	struct pcb_end at = { 0, 0 };

	return pcb_pin(&rt->b, pin, &at) ?
		       pcb_pad_key(&rt->b, at.part, at.pad) :
		       NULL;
}

// The middle of the copper of connection l, by its length.
static void middle(const struct router *rt, long l, double p[2])
{
	const struct pcb_track *t = NULL;
	double len = 0;
	double f = NAN;

	for (size_t i = 0; !t && i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].link == l && rt->b.track_[i].n) {
			t = &rt->b.track_[i];
		}
	}
	if (!t) {
		p[0] = p[1] = 0;
		return;
	}
	for (size_t j = 1; j < t->n; j++) {
		len += hypot(t->xy[2 * j] - t->xy[(2 * j) - 2],
			     t->xy[(2 * j) + 1] - t->xy[(2 * j) - 1]);
	}
	f = len / 2;
	p[0] = t->xy[(2 * t->n) - 2];
	p[1] = t->xy[(2 * t->n) - 1];
	for (size_t j = 1; j < t->n; j++) {
		const double *e = &t->xy[(2 * j) - 2];
		double d = hypot(e[2] - e[0], e[3] - e[1]);

		if (f <= d) {
			p[0] = d > 0 ? e[0] + ((e[2] - e[0]) * f / d) : e[0];
			p[1] = d > 0 ? e[1] + ((e[3] - e[1]) * f / d) : e[1];
			return;
		}
		f -= d;
	}
}

// Joins the first pin p of the fork st to the middle of the copper
// joining its pin a to the next, a connection named by p and a.
static void fork_stem(struct router *rt, struct net_ends *ne,
		      const struct pcb_stmt *st, const size_t pa[2])
{
	char *ka = pin_key(rt, st->w[FORK_WORDS - 2]);
	char *kb = pin_key(rt, st->w[FORK_WORDS - 1]);
	char *kp = pin_key(rt, st->w[2]);
	long l = link_of(rt, ne->net, ka, kb);

	if (l < 0) {
		pcb_error(&rt->b, st->line, "fork: %s and %s joined otherwise",
			  st->w[FORK_WORDS - 2], st->w[FORK_WORDS - 1]);
	} else if (ne->g[pa[0]] != ne->g[pa[1]]) {
		double mid[2];
		struct conn cn = { ne->net,
				   pcb_link_width(&rt->b, ne->net, kp, ka),
				   0 };

		for (size_t i = 0; i < rt->b.ntrack; i++) {
			if (rt->b.track_[i].link == l) {
				cn.layer = rt->b.track_[i].layer;
			}
		}
		middle(rt, l, mid);
		if (told_way(rt, ne,
			     connect(rt, &cn, &ne->e[pa[0]], &ne->e[pa[1]],
				     mid))) {
			groups(rt, ne);
		}
	}
	free(ka);
	free(kb);
	free(kp);
}

// Carries out statement st, a fork of the net of ne: joins its two last
// pins by one connection, then its first pin to the middle of that
// copper, a connection named by the first pin and the second.
static void fork_net(struct router *rt, struct net_ends *ne,
		     const struct pcb_stmt *st)
{
	size_t p = end_of(rt, st->w[2], ne);
	size_t a = end_of(rt, st->w[FORK_WORDS - 2], ne);
	size_t b = end_of(rt, st->w[FORK_WORDS - 1], ne);
	size_t m = ne->m;
	const size_t pa[2] = { p, a };

	if (p == m || a == m || b == m || p == a || p == b || a == b) {
		pcb_error(&rt->b, st->line,
			  "fork NET PIN to PIN PIN, three pins of the net");
	} else if (join(rt, ne, a, b)) {
		fork_stem(rt, ne, st, pa);
	}
}

// The words of the segment of the runs of track statement t nearest the
// point at, by its points: the pads named by their pins, the points of
// the statement by their number and in its part's frame, into buf.
static void track_near(const struct pcb_stmt *st, const struct pcb_trackst *t,
		       const struct pcb_trackrun *run, size_t nrun,
		       const double at[2], char *buf, size_t len)
{
	struct pcb_pt p = { at[0], at[1] };
	double best = FAR;
	size_t from = 0;
	size_t k = 0; // The point of the statement a run's point is.

	for (size_t r = 0; r < nrun; r++) {
		for (size_t j = 1; j < run[r].n; j++, k++) {
			const double *e = &run[r].xy[(2 * j) - 2];
			struct pcb_seg sg = { { e[0], e[1] }, { e[2], e[3] } };
			double d = pcb_seg_dist(p, sg);

			if (d < best) {
				best = d;
				from = k;
			}
		}
	}
	for (int e = 0; e < 2; e++) {
		size_t i = from + (size_t)e; // 0 the first pad, n + 1 the last.
		size_t used = strlen(buf);

		if (i == 0 || i > t->n) {
			(void)snprintf(buf + used, len - used, "%s%s",
				       e ? " to " : "from ",
				       st->w[i ? 2 : 1]);
		} else {
			(void)snprintf(buf + used, len - used,
				       "%spoint %zu (%.4g %.4g)",
				       e ? " to " : "from ", i,
				       t->xy[2 * (i - 1)], t->xy[(2 * i) - 1]);
		}
	}
}

// Whether track statement st was told not laid in a round of this run
// before this one: its pins are then joined by no connection, and it is
// not told again.
static int track_told(const struct router *rt, const struct pcb_stmt *st)
{
	for (size_t i = 0; i < rt->all->ntrk; i++) {
		if (rt->all->trk[i] == st->line) {
			return 1;
		}
	}
	return 0;
}

// Notes track statement st (number si of the source) told not laid.
static void track_mark(struct router *rt, const struct pcb_stmt *st,
		       size_t si)
{
	struct across *all = rt->all;

	rt->told[si] = 1;
	all->trk = pcb_grow(all->trk, all->ntrk, sizeof *all->trk);
	all->trk[all->ntrk++] = st->line;
}

// Tells that track statement st (number si of the source) is not laid,
// and why: once in the run.
static void track_fault(struct router *rt, const struct pcb_stmt *st,
			size_t si, const char *why)
{
	track_mark(rt, st, si);
	pcb_error(&rt->b, st->line, "track %s %s is not laid: %s", st->w[1],
		  st->w[2], why);
}

// Lays the track statement st of the net of ne (pcb(5): track PIN PIN
// [on LAYER] [width W] poly X Y [via X Y]... of PART) exactly as it
// says, if its pins are not joined yet: one connection, its runs on
// their layers and a via at each via point, tested with the checker's
// rules (pcb_link_legal) among the copper laid before it, the copper
// kept first, before it is kept; one that breaks a rule is not laid,
// and is a fault naming what it comes too near, by how much, where and
// between which points, as is one the round has no time left for.  One
// told so before, in this round or one before it, is not laid again.
// Nothing is searched.
static void track_stmt(struct router *rt, struct net_ends *ne,
		       const struct pcb_stmt *st)
{
	size_t si = (size_t)(st - rt->b.stmt);
	struct pcb *b = &rt->b;
	struct pcb_trackst t;
	struct pcb_trackrun *run = NULL;
	struct pcb_breach br;
	size_t nrun = 0;
	size_t a = ne->m;
	size_t c = ne->m;
	char why[STUCK_LEN / 2] = "";
	char *ka = NULL;
	char *kb = NULL;
	double t0 = cpu();
	double w = NAN;
	int ok = 0;
	long l = -1;

	if (!pcb_trackst(b, st, &t, NULL, 0)) {
		return; // Told by the reader.
	}
	a = end_of(rt, st->w[1], ne);
	c = end_of(rt, st->w[2], ne);
	if (t.net != ne->net || a >= ne->m || c >= ne->m ||
	    ne->g[a] == ne->g[c] || (!rt->told[si] && track_told(rt, st))) {
		pcb_free_trackst(&t);
		return;
	}
	if (rt->told[si] || !b->part[t.part].placed || spent(rt)) {
		if (rt->told[si]) {
			// Told in this round already.
		} else if (!b->part[t.part].placed) {
			(void)snprintf(why, sizeof why,
				       "its part %s has no place",
				       st->w[st->n - 1]);
			track_fault(rt, st, si, why);
		} else {
			(void)snprintf(why, sizeof why,
				       "the round took over %.0f s before it "
				       "(pcbroute(1))",
				       ROUND_BUDGET);
			track_fault(rt, st, si, why);
		}
		ne->lost++;
		pcb_free_trackst(&t);
		return;
	}
	run = pcb_alloc((t.n + 1) * sizeof *run);
	if (!pcb_trackst_runs(b, &t, run, &nrun, why, sizeof why)) {
		track_mark(rt, st, si);
		pcb_error(b, st->line, "%s", why);
		ne->lost++;
		free(run);
		pcb_free_trackst(&t);
		return;
	}
	ka = pcb_pad_key(b, ne->e[a].part, ne->e[a].pad);
	kb = pcb_pad_key(b, ne->e[c].part, ne->e[c].pad);
	w = pcb_link_width(b, ne->net, ka, kb);
	l = pcb_add_link(b, ne->net, ka, kb, w);
	for (size_t r = 0; r < nrun; r++) {
		struct pcb_track tr = { ne->net, run[r].layer, (int)l, w,
					run[r].xy, run[r].n };

		b->track_ = pcb_grow(b->track_, b->ntrack, sizeof *b->track_);
		b->track_[b->ntrack++] = tr;
		if (r + 1 < nrun) {
			struct pcb_via v = { ne->net, (int)l,
					     run[r].xy[(2 * run[r].n) - 2],
					     run[r].xy[(2 * run[r].n) - 1],
					     b->via_dia, b->via_drill };

			b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
			b->via[b->nvia++] = v;
		}
	}
	ok = pcb_link_legal(b, l, !alone(rt), &br);
	if (!ok) {
		char text[STUCK_LEN / 2];
		char seg[STUCK_LEN / 4] = "";
		char words[STUCK_LEN];

		pcb_breach_text(&br, text, sizeof text);
		track_near(st, &t, run, nrun, br.at, seg, sizeof seg);
		(void)snprintf(words, sizeof words, "it %s, on its piece %s of %s",
			       text, seg, st->w[st->n - 1]);
		track_fault(rt, st, si, words);
		rip(rt, ne->net, l); // Frees the runs' points.
	} else {
		rt->made++;
		groups(rt, ne);
		if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, as line %d "
				      "says, %zu points, %zu vias\n",
				      b->net[ne->net].name,
				      pad_label(rt, &ne->e[a]),
				      pad_label(rt, &ne->e[c]), w, st->line,
				      t.n, nrun - 1);
		}
	}
	ne->lost += !ok;
	rt->tried++;
	rt->tried_t += cpu() - t0;
	note_slow(rt, ne->net, ka, kb, cpu() - t0);
	free(ka);
	free(kb);
	free(run);
	pcb_free_trackst(&t);
}

// Carries out statement st of the net of ne, a path, a width or an on
// of two pins: joins the pins it names.
static void path_net(struct router *rt, struct net_ends *ne,
		     const struct pcb_stmt *st)
{
	size_t m = ne->m;

	if (!strcmp(st->w[0], "path") && st->n >= 4 &&
	    !strcmp(st->w[1], rt->b.net[ne->net].name)) {
		for (int k = 3; k < st->n; k++) {
			size_t a = end_of(rt, st->w[k - 1], ne);
			size_t b = end_of(rt, st->w[k], ne);

			if (a == m || b == m) {
				pcb_error(&rt->b, st->line,
					  "no pin %s of the net",
					  st->w[a == m ? k - 1 : k]);
				continue;
			}
			// The next pin joins the pad of the one before, never
			// its other copper: the pins in their order.
			(void)join(rt, ne, a, b);
		}
	} else if ((!strcmp(st->w[0], "width") || !strcmp(st->w[0], "on")) &&
		   st->n == 4) {
		int k = !strcmp(st->w[0], "on") ? 2 : 1;
		size_t a = end_of(rt, st->w[k], ne);
		size_t b = end_of(rt, st->w[k + 1], ne);

		if (a < m && b < m) {
			(void)join(rt, ne, a, b);
		}
	}
}

// The nearest pad of ne not joined to the group of the first, nor out
// (it found no way), and the nearest joined, into ij; returns 0 if
// there is none.
static int nearest_pair(const struct router *rt, const struct net_ends *ne,
			const unsigned char *out, size_t ij[2])
{
	size_t m = ne->m;
	double bd = FAR;

	ij[0] = ij[1] = m;
	for (size_t i = 0; i < m; i++) {
		struct pcb_spot a;

		if (ne->g[i] == ne->g[0] || out[i]) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[ne->e[i].part], ne->e[i].pad, &a);
		for (size_t j = 0; j < m; j++) {
			struct pcb_spot o;
			double d = NAN;

			if (ne->g[j] != ne->g[0]) {
				continue;
			}
			pcb_spot(&rt->b, &rt->b.part[ne->e[j].part],
				 ne->e[j].pad, &o);
			d = hypot(a.x - o.x, a.y - o.y);
			if (d < bd - TOUCH) {
				bd = d;
				ij[0] = i;
				ij[1] = j;
			}
		}
	}
	return ij[0] != m;
}

// The nearest pad to end i of ne of a group neither its own nor the
// first's, or m.
static size_t nearest_other(const struct router *rt, const struct net_ends *ne,
			    size_t i)
{
	struct pcb_spot a;
	size_t best = ne->m;
	double bd = FAR;

	pcb_spot(&rt->b, &rt->b.part[ne->e[i].part], ne->e[i].pad, &a);
	for (size_t j = 0; j < ne->m; j++) {
		struct pcb_spot o;

		if (ne->g[j] == ne->g[i] || ne->g[j] == ne->g[0]) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[ne->e[j].part], ne->e[j].pad, &o);
		if (hypot(a.x - o.x, a.y - o.y) < bd - TOUCH) {
			bd = hypot(a.x - o.x, a.y - o.y);
			best = j;
		}
	}
	return best;
}

// The pads of ne left out, the n of left in their order, join each
// other where they can: each is tried once toward the copper of the
// nearest group that is neither its own nor the first's, and no fault
// is told of it.  Then one fault is told for each group still apart
// from the first's (a pad left out may have joined it since, by
// another of its group), that of its first pad left out (why, by end),
// and counted.
static void join_left(struct router *rt, struct net_ends *ne,
		      const size_t *left, size_t n, char **why)
{
	char *scrap = NULL;

	ne->held = &scrap;
	for (size_t k = 0; k < n; k++) {
		(void)join_to(rt, ne, left[k], nearest_other(rt, ne, left[k]));
	}
	ne->held = NULL;
	free(scrap);
	for (size_t k = 0; k < n; k++) {
		size_t first = 0;

		while (ne->g[left[first]] != ne->g[left[k]]) {
			first++;
		}
		if (first == k && ne->g[left[k]] != ne->g[0] && !rt->over) {
			ne->lost++;
			pcb_error(&rt->b, 0, "net %s: %s",
				  rt->b.net[ne->net].name, why[left[k]]);
		}
	}
}

// Whether statement st is a pair with net n its second: pair NET NET
// [GAP].
static int is_pair(const struct router *rt, const struct pcb_stmt *st, int n)
{
	return !strcmp(st->w[0], "pair") && (st->n == 3 || st->n == 4) &&
	       !strcmp(st->w[2], rt->b.net[n].name);
}

// The net of a name, or -1.
static int net_of_name(const struct router *rt, const char *name)
{
	for (size_t k = 0; k < rt->b.nnet; k++) {
		if (!strcmp(rt->b.net[k].name, name)) {
			return (int)k;
		}
	}
	return -1;
}

// The longest track of net n on the top, or NULL.
static const struct pcb_track *long_track(const struct router *rt, int n)
{
	const struct pcb_track *best = NULL;
	double most = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];
		double len = 0;

		for (size_t j = 1; t->net == n && t->layer == 0 && j < t->n;
		     j++) {
			len += hypot(t->xy[2 * j] - t->xy[(2 * j) - 2],
				     t->xy[(2 * j) + 1] - t->xy[(2 * j) - 1]);
		}
		if (len > most) {
			most = len;
			best = t;
		}
	}
	return best;
}

// A straight line: a point of it and its way, of length 1.
struct line {
	double o[2];
	double u[2];
};

// Where lines a and b cross; of two in line, the point of b.
static void cross_at(const struct line *a, const struct line *b, double p[2])
{
	double c = (a->u[0] * b->u[1]) - (a->u[1] * b->u[0]);
	double t = 0;

	if (fabs(c) < SAME) {
		memcpy(p, b->o, 2 * sizeof *p);
		return;
	}
	t = (((b->o[0] - a->o[0]) * b->u[1]) - ((b->o[1] - a->o[1]) * b->u[0])) /
	    c;
	p[0] = a->o[0] + (t * a->u[0]);
	p[1] = a->o[1] + (t * a->u[1]);
}

// The run beside track t, d to its left (d under 0: to its right), into
// q: each of its segments moved over by d, met corner for corner; a
// segment too short to be left on the inside of two turns is left out,
// the two round it met instead.
static void beside(const struct pcb_track *t, double d, struct path *q)
{
	struct line *ln = pcb_alloc((t->n + 1) * sizeof *ln);
	double end[2] = { 0, 0 };
	size_t m = 0;

	for (size_t j = 1; j < t->n; j++) {
		const double *e = &t->xy[(2 * j) - 2];
		double len = hypot(e[2] - e[0], e[3] - e[1]);

		if (len < SAME) {
			continue;
		}
		ln[m].u[0] = (e[2] - e[0]) / len;
		ln[m].u[1] = (e[3] - e[1]) / len;
		ln[m].o[0] = e[0] - (d * ln[m].u[1]);
		ln[m].o[1] = e[1] + (d * ln[m].u[0]);
		end[0] = e[2] - (d * ln[m].u[1]);
		end[1] = e[3] + (d * ln[m].u[0]);
		m++;
	}
	q->xy = pcb_alloc((2 * (m + 2)) * sizeof *q->xy);
	q->n = 0;
	for (size_t k = 0; k < m;) {
		double *v = q->xy;

		// The corners of the lines left: the first one's point,
		// each crossing, and the end.
		memcpy(v, ln[0].o, 2 * sizeof *v);
		for (size_t i = 1; i < m; i++) {
			cross_at(&ln[i - 1], &ln[i], v + (2 * i));
		}
		memcpy(v + (2 * m), end, sizeof end);
		q->n = m + 1;
		// The first segment that runs backward is left out.
		for (k = 0; k < m; k++) {
			if (((v[(2 * k) + 2] - v[2 * k]) * ln[k].u[0]) +
				    ((v[(2 * k) + 3] - v[(2 * k) + 1]) *
				     ln[k].u[1]) <
			    -TOUCH) {
				break;
			}
		}
		if (k < m) {
			if (k == m - 1) {
				// The end, on the line now last.
				memcpy(end, v + (2 * k), sizeof end);
			}
			memmove(ln + k, ln + k + 1, (m - k - 1) * sizeof *ln);
			m--;
			k = 0;
			q->n = 0;
		}
	}
	free(ln);
}

// The point of the run q at length s along it.
static void run_at(const struct path *q, double s, double p[2])
{
	for (size_t k = 1; k < q->n; k++) {
		const double *e = &q->xy[(2 * k) - 2];
		double len = hypot(e[2] - e[0], e[3] - e[1]);

		if (s <= len || k == q->n - 1) {
			double f = len > 0 ? fmin(s / len, 1) : 0;

			p[0] = e[0] + ((e[2] - e[0]) * f);
			p[1] = e[1] + ((e[3] - e[1]) * f);
			return;
		}
		s -= len;
	}
}

// A pair under way: the second net's connection cn between its ends e
// (of ne), beside the first net's track, a copy of its corners at p,
// their centers d apart; and why the side tried last failed.
struct pair {
	struct conn cn;
	size_t e[2];
	struct path p;
	double d;
	char why[STUCK_LEN];
	double shut[4]; // The box of the place its run found no room.
	const struct pcb_end *cut; // The pad its piece found no way to.
};

// How far along the run q its point nearest pad end e is.
static double run_near(const struct router *rt, const struct path *q,
		       const struct pcb_end *e)
{
	struct pcb_spot s;
	double best = 0;
	double bd = FAR;
	double len = 0;

	pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &s);
	for (size_t k = 1; k < q->n; k++) {
		const double *c = &q->xy[(2 * k) - 2];
		struct pcb_seg g = { { c[0], c[1] }, { c[2], c[3] } };
		const double to[2] = { s.x, s.y };
		double p[2];

		seg_point(g, to, p);
		if (hypot(p[0] - s.x, p[1] - s.y) < bd) {
			bd = hypot(p[0] - s.x, p[1] - s.y);
			best = len + hypot(p[0] - c[0], p[1] - c[1]);
		}
		len += hypot(c[2] - c[0], c[3] - c[1]);
	}
	return best;
}

// The way of the eight nearest the run q's own at s mm along it, plus
// 1; turned about if back.
static int run_way(const struct path *q, double s, int back)
{
	double a[2];
	double b[2];
	double turn = NAN;

	run_at(q, s > SNAP ? s - SNAP : 0, a);
	run_at(q, s > SNAP ? s : SNAP, b);
	turn = atan2(b[1] - a[1], b[0] - a[0]) / (PI / 4);
	return 1 + ((((int)lround(turn) + (back ? WAYS / 2 : 0)) + WAYS) % WAYS);
}

// Whether the track of pr is clear s mm along the run q; if not, where
// and of what into pr.
static int run_clear(const struct router *rt, struct pair *pr,
		     const struct path *q, double s)
{
	struct disk_on d = { 0, 0, pr->cn.w / 2, 0, pr->cn.net };
	const char *who = "";
	double at[2];

	run_at(q, s, at);
	d.x = at[0];
	d.y = at[1];
	if (free_at(rt, &d, &who)) {
		return 1;
	}
	(void)snprintf(pr->why, sizeof pr->why,
		       "no room at %.3f %.3f, in the way: %s", at[0], at[1],
		       who);
	return 0;
}

// The longest clear stretch of the run q of pr between its steps i[0]
// and i[1], into i; returns 0 if it is shorter than PAIR_LEAST or than
// half the way between the two, why (the place it ends at, on its
// longer side, and what is in the way there) in pr.
static int run_stretch(const struct router *rt, struct pair *pr,
		       const struct path *q, long i[2])
{
	long best[2] = { i[0], i[0] - 1 };
	long from = i[0];
	long at = 0;

	for (long k = i[0]; k <= i[1] + 1; k++) {
		if (k <= i[1] && run_clear(rt, pr, q, (double)k * CELL)) {
			continue;
		}
		if (k - 1 - from > best[1] - best[0]) {
			best[0] = from;
			best[1] = k - 1;
		}
		from = k + 1;
	}
	if (best[1] - best[0] >= PAIR_LEAST &&
	    2 * (best[1] - best[0]) >= i[1] - i[0]) {
		i[0] = best[0];
		i[1] = best[1];
		return 1;
	}
	at = best[0] - i[0] > i[1] - best[1] ? best[0] - 1 : best[1] + 1;
	at = at < i[0] ? i[0] : at;
	at = at > i[1] ? i[1] : at;
	// The place with no room: from there on, away from the stretch.
	for (long k = at; k >= i[0] && k <= i[1] &&
			  !run_clear(rt, pr, q, (double)k * CELL);
	     k += at < best[0] ? -1 : 1) {
		double p[2];

		run_at(q, (double)k * CELL, p);
		pr->shut[0] = fmin(pr->shut[0], p[0]);
		pr->shut[1] = fmin(pr->shut[1], p[1]);
		pr->shut[2] = fmax(pr->shut[2], p[0]);
		pr->shut[3] = fmax(pr->shut[3], p[1]);
	}
	if (run_clear(rt, pr, q, (double)at * CELL)) {
		double p[2];

		run_at(q, (double)at * CELL, p);
		(void)snprintf(pr->why, sizeof pr->why,
			       "its ends too near, at %.3f %.3f", p[0], p[1]);
	}
	return 0;
}

// The piece from an end of the run q of pr, s mm along it, to pad end e
// of its connection, routed as any connection from a point of its
// net's copper to a pad, but that it leaves the run onward or sideways,
// never back along it (back: the run's first end); if there is no way,
// from the point 1 mm further in, and so on, PAIR_BACK times at most
// and never past stop.  Its corners go to out, from the run to the pad,
// and where it leaves the run to *s.  Returns 0 if there is no way, why
// in pr.
static int run_stub(struct router *rt, struct pair *pr, const struct path *q,
		    double *s, double stop, const struct pcb_end *e,
		    struct path *out)
{
	int back = stop > *s;
	struct pcb_spot sp;

	pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &sp);
	for (int k = 0; k < PAIR_BACK; k++) {
		struct sections sn;
		double at = *s + (back ? k : -k);

		if (k && (fabs(stop - at) < PAIR_LEAST * CELL ||
			  (stop > at) != back ||
			  !run_clear(rt, pr, q, at))) {
			break;
		}
		memset(&sn, 0, sizeof sn);
		run_at(q, at, sn.pa);
		pad_point(rt, &sp, sn.pa, pr->cn.w, sn.pb);
		sn.s1 = &sp;
		sn.lead = run_way(q, at, back);
		if (run_sections(rt, &pr->cn, &sn)) {
			*out = sn.all;
			*s = at;
			return 1;
		}
		if (!k) {
			pr->cut = e;
			(void)snprintf(pr->why, sizeof pr->why,
				       "no way from its run at %.3f %.3f to "
				       "%s, stuck at %.3f %.3f",
				       sn.pa[0], sn.pa[1], pad_label(rt, e),
				       sn.near[0], sn.near[1]);
		}
		free(sn.all.xy);
	}
	return 0;
}

// Adds point p to the corners of all, unless it is its last.
static void add_corner(struct path *all, const double p[2])
{
	if (all->n && hypot(p[0] - all->xy[(2 * all->n) - 2],
			    p[1] - all->xy[(2 * all->n) - 1]) < SAME) {
		return;
	}
	all->xy = pcb_grow(all->xy, (2 * all->n) + 1, sizeof *all->xy);
	all->xy[2 * all->n] = p[0];
	all->xy[(2 * all->n) + 1] = p[1];
	all->n++;
}

// Lays the connection of pr on one side of the first net's track (side
// 1 its left, -1 its right): the run beside it, the longest clear
// stretch between its steps nearest the two ends of the second net
// (run_stretch); then a piece from each end of the run to its pad.
// Returns 0 if there is no such run, or a piece finds no way: why in
// pr.
static int pair_side(struct router *rt, const struct net_ends *ne,
		     struct pair *pr, int side)
{
	struct pcb_track t = { 0 };
	struct path q = { NULL, 0 };
	struct path stub[2] = { { NULL, 0 }, { NULL, 0 } };
	struct path all = { NULL, 0 };
	size_t e[2] = { pr->e[0], pr->e[1] };
	double near[2] = { 0, 0 };
	double s[2] = { 0, 0 };
	long i[2] = { 0, 0 };
	int ok = 0;

	t.n = pr->p.n;
	t.xy = pr->p.xy;
	pr->shut[0] = pr->shut[1] = FAR;
	pr->shut[2] = pr->shut[3] = -FAR;
	pr->cut = NULL;
	beside(&t, side * pr->d, &q);
	if (q.n < 2) {
		(void)snprintf(pr->why, sizeof pr->why, "no run beside it");
		free(q.xy);
		return 0;
	}
	near[0] = run_near(rt, &q, &ne->e[e[0]]);
	near[1] = run_near(rt, &q, &ne->e[e[1]]);
	if (near[0] > near[1]) {
		double far = near[0];

		near[0] = near[1];
		near[1] = far;
		e[0] = pr->e[1];
		e[1] = pr->e[0];
	}
	i[0] = (long)ceil(near[0] / CELL);
	i[1] = (long)floor(near[1] / CELL);
	if (run_stretch(rt, pr, &q, i)) {
		// An end not moved in: at the very point nearest its pad.
		s[0] = (double)i[0] * CELL;
		s[1] = (double)i[1] * CELL;
		if (s[0] - near[0] < CELL && run_clear(rt, pr, &q, near[0])) {
			s[0] = near[0];
		}
		if (near[1] - s[1] < CELL && run_clear(rt, pr, &q, near[1])) {
			s[1] = near[1];
		}
		ok = run_stub(rt, pr, &q, &s[0], s[1], &ne->e[e[0]],
			      &stub[0]) &&
		     run_stub(rt, pr, &q, &s[1], s[0], &ne->e[e[1]], &stub[1]);
	}
	if (ok) {
		char *ka = pcb_pad_key(&rt->b, ne->e[e[0]].part,
				       ne->e[e[0]].pad);
		char *kb = pcb_pad_key(&rt->b, ne->e[e[1]].part,
				       ne->e[e[1]].pad);
		double len = 0;

		// The piece of the first end backward, the run corner for
		// corner, and the piece of the second end.
		for (size_t k = stub[0].n; k > 0; k--) {
			add_corner(&all, stub[0].xy + (2 * k) - 2);
		}
		for (size_t k = 1; k + 1 < q.n; k++) {
			len += hypot(q.xy[2 * k] - q.xy[(2 * k) - 2],
				     q.xy[(2 * k) + 1] - q.xy[(2 * k) - 1]);
			if (len > s[0] && len < s[1]) {
				add_corner(&all, q.xy + (2 * k));
			}
		}
		for (size_t k = 0; k < stub[1].n; k++) {
			add_corner(&all, stub[1].xy + (2 * k));
		}
		if (add_link_track(rt, &pr->cn, ka, kb, all) < 0) {
			(void)snprintf(pr->why, sizeof pr->why, "%s",
				       rt->stuck);
			ok = 0;
		} else if (rt->all->verbose) {
			(void)fprintf(stderr,
				      "%s: %s to %s, %.3f wide, beside its "
				      "pair for %.3f mm\n",
				      rt->b.net[pr->cn.net].name, ka, kb,
				      pr->cn.w, s[1] - s[0]);
		}
		free(ka);
		free(kb);
	}
	free(stub[0].xy);
	free(stub[1].xy);
	free(q.xy);
	return ok;
}

// The side of the track of pr that end e of ne lies on: 1 its left, -1
// its right, by the segment nearest it.
static int pair_way(const struct router *rt, const struct net_ends *ne,
		    const struct pair *pr, size_t e)
{
	struct pcb_spot s;
	double bd = FAR;
	int side = 1;

	pcb_spot(&rt->b, &rt->b.part[ne->e[e].part], ne->e[e].pad, &s);
	for (size_t k = 1; k < pr->p.n; k++) {
		const double *c = &pr->p.xy[(2 * k) - 2];
		struct pcb_seg g = { { c[0], c[1] }, { c[2], c[3] } };
		double d = pcb_seg_dist((struct pcb_pt){ s.x, s.y }, g);

		if (d < bd) {
			bd = d;
			side = ((c[2] - c[0]) * (s.y - c[1])) -
					       ((c[3] - c[1]) * (s.x - c[0])) <
				       0 ?
				       -1 :
				       1;
		}
	}
	return side;
}

static int route_net(struct router *rt, int n, int stmts);
static void rip(struct router *rt, int n, long l);

// Whether connection l is of the lock, and kept.
static int was_kept(const struct router *rt, size_t l)
{
	return l < rt->nkept && rt->kept[l];
}

// Makes room for the second net of a pair: routes its first net a
// again, clear of where one, laid beside it, failed, which is closed to
// it for the rest of the pass: the place its run found no room, grown
// by the pair's offset; else, of the pad its piece found no way to, the
// strip from the pad out on the side the first net passes it, so that
// it passes on the other.  Its connections the lock keeps stay.
// Returns 0 if a keeps its copper: there is no such place, the lock
// keeps all of it, or it finds no way clear of the place.
static int pair_room(struct router *rt, int a, const struct pair *one)
{
	struct pcb *b = &rt->b;
	const double *x = one->shut;
	struct pcb_closed c = { { x[0] - one->d, x[1] - one->d, x[2] + one->d,
				  x[3] + one->d },
				a, 0, NULL, 0, 0 };
	static char by[] = "the room of its pair";
	int trial = rt->trial;
	int ok = 0;

	for (size_t l = 0; l < b->nlink; l++) {
		ok = ok || (b->link[l].net == a && !was_kept(rt, l));
	}
	if (!ok || (x[2] < x[0] && !one->cut)) {
		return 0;
	}
	if (x[2] < x[0]) {
		struct pcb_spot sp;
		double at[2] = { 0, 0 };
		double bd = FAR;

		pcb_spot(b, &b->part[one->cut->part], one->cut->pad, &sp);
		for (size_t k = 1; k < one->p.n; k++) {
			const double *e = &one->p.xy[(2 * k) - 2];
			struct pcb_seg g = { { e[0], e[1] }, { e[2], e[3] } };
			const double to[2] = { sp.x, sp.y };
			double p[2];

			seg_point(g, to, p);
			if (hypot(p[0] - sp.x, p[1] - sp.y) < bd) {
				bd = hypot(p[0] - sp.x, p[1] - sp.y);
				at[0] = p[0] - sp.x;
				at[1] = p[1] - sp.y;
			}
		}
		c.box[0] = sp.x - (sp.w / 2);
		c.box[1] = sp.y - (sp.h / 2);
		c.box[2] = sp.x + (sp.w / 2);
		c.box[3] = sp.y + (sp.h / 2);
		if (fabs(at[0]) >= fabs(at[1])) {
			pcb_strip(c.box, at[0] > 0 ? 2 : 0);
		} else {
			pcb_strip(c.box, at[1] > 0 ? 3 : 1);
		}
	}
	b->closed = pcb_grow(b->closed, b->nclosed, sizeof *b->closed);
	c.by = pcb_strdup(by);
	b->closed[b->nclosed++] = c;
	for (int with = 1; with >= 0; with--) {
		for (size_t l = 0; l < b->nlink; l++) {
			if (b->link[l].net == a && !was_kept(rt, l)) {
				rip(rt, a, (long)l);
			}
		}
		rt->pairs++;
		rt->done[a] = 0;
		rt->trial = trial || with; // Clear of the place: on trial.
		ok = route_net(rt, a, 1);
		rt->trial = trial;
		rt->pairs--;
		if (ok) {
			return with;
		}
		b->nclosed -= (size_t)with; // No way clear of it: as it was.
	}
	return 0;
}

// Carries out statement st (number si of the source), a pair with the
// net of ne its second: the first net is routed (if not yet), then the
// second net's two pads farthest apart are joined by one connection
// that runs beside the first net's longest track, their copper GAP
// apart (rule clearance by default), on the side its ends lie on, or
// else the other (pair_side).  With no run on either side it is a
// fault, told once, and the net is routed as any other, as it is when
// the first net lost a connection.
static void pair_net(struct router *rt, struct net_ends *ne,
		     const struct pcb_stmt *st, size_t si)
{
	int a = net_of_name(rt, st->w[1]);
	struct pair pr;
	struct pair one;
	double gap = st->n == 4 ? strtod(st->w[3], NULL) : rt->b.clearance;
	double far = -1;
	char *ka = NULL;
	char *kb = NULL;
	int way = 0;
	int ok = 0;

	if (a < 0 || a == ne->net || rt->b.net[a].plane >= 0 ||
	    gap < rt->b.clearance || rt->pairs > PAIR_DEEP) {
		if (!rt->told[si]) {
			pcb_error(&rt->b, st->line,
				  "pair NET NET [GAP], two nets routed on "
				  "the top, GAP no less than the clearance");
		}
		rt->told[si] = 1;
		return;
	}
	memset(&pr, 0, sizeof pr);
	for (size_t i = 0; i < ne->m; i++) {
		for (size_t j = i + 1; j < ne->m; j++) {
			struct pcb_spot x;
			struct pcb_spot y;

			pcb_spot(&rt->b, &rt->b.part[ne->e[i].part],
				 ne->e[i].pad, &x);
			pcb_spot(&rt->b, &rt->b.part[ne->e[j].part],
				 ne->e[j].pad, &y);
			if (hypot(x.x - y.x, x.y - y.y) > far) {
				far = hypot(x.x - y.x, x.y - y.y);
				pr.e[0] = i;
				pr.e[1] = j;
			}
		}
	}
	if (far < 0 || ne->g[pr.e[0]] == ne->g[pr.e[1]]) {
		return;
	}
	if (!net_waits(rt, (size_t)a) && net_in_scope(rt, (size_t)a)) {
		rt->pairs++;
		ok = route_net(rt, a, 0);
		rt->pairs--;
		if (!ok) {
			return;
		}
	}
	ka = pcb_pad_key(&rt->b, ne->e[pr.e[0]].part, ne->e[pr.e[0]].pad);
	kb = pcb_pad_key(&rt->b, ne->e[pr.e[1]].part, ne->e[pr.e[1]].pad);
	pr.cn.net = ne->net;
	pr.cn.layer = 0;
	pr.cn.w = pcb_link_width(&rt->b, ne->net, ka, kb);
	free(ka);
	free(kb);
	// Beside the first net's track; with no room there, beside the
	// track it makes clear of that place (pair_room).
	ok = 0;
	for (int tries = 0; !ok; tries++) {
		const struct pcb_track *t = long_track(rt, a);

		if (!t) {
			return; // Nothing to run beside yet.
		}
		pr.d = (t->w / 2) + gap + (pr.cn.w / 2) + SNAP;
		pr.p.n = t->n;
		pr.p.xy = pcb_alloc((2 * t->n) * sizeof *pr.p.xy);
		memcpy(pr.p.xy, t->xy, (2 * t->n) * sizeof *pr.p.xy);
		way = pair_way(rt, ne, &pr, pr.e[0]) +
				      pair_way(rt, ne, &pr, pr.e[1]) <
				      0 ?
			      -1 :
			      1;
		ok = pair_side(rt, ne, &pr, way);
		one = pr;
		ok = ok || pair_side(rt, ne, &pr, -way);
		way = !ok && tries < PAIR_TRIES && pair_room(rt, a, &one);
		free(pr.p.xy);
		if (!way) {
			break;
		}
	}
	if (ok) {
		groups(rt, ne);
	} else if (!rt->told[si]) {
		pcb_error(&rt->b, st->line,
			  "pair: %s beside %s: %s; on its other side: %s",
			  rt->b.net[ne->net].name, rt->b.net[a].name, one.why,
			  pr.why);
		rt->told[si] = 1;
	}
}

// Leaves out the first pin of statement st, on LAYER PIN PIN of the net
// of ne, if its track found no way (its fault told): the pin is joined
// by no other connection, never tried twice; of a track statement not
// laid, both its pins.
static void on_out(const struct router *rt, const struct net_ends *ne,
		   const struct pcb_stmt *st, unsigned char *out)
{
	size_t a = ne->m;
	size_t b = ne->m;
	int k = !strcmp(st->w[0], "track") ? 1 : 2;

	if ((strcmp(st->w[0], "on") != 0 || st->n != 4) &&
	    (k != 1 || st->n < 3)) {
		return;
	}
	a = end_of(rt, st->w[k], ne);
	b = end_of(rt, st->w[k + 1], ne);
	if (a < ne->m && b < ne->m && ne->g[a] != ne->g[b]) {
		out[a] = 1;
		// A track statement's two pins alike, as a hop's.
		out[b] = out[b] || k == 1;
	}
}

// The word "under" of statement st, a hop (hop NET under NET2...
// [on LAYER], or hop PIN PIN under NET2... [on LAYER]), or 0.
static int hop_under(const struct pcb_stmt *st)
{
	int u = 0;

	if (strcmp(st->w[0], "hop") != 0 || st->n < 4) {
		return 0;
	}
	u = !strcmp(st->w[2], "under") ? 2 : !strcmp(st->w[3], "under") ? 3 : 0;
	for (int k = u + 1; u && k < st->n; k++) {
		if (!strcmp(st->w[k], "on") && (k == u + 1 || k + 2 != st->n)) {
			return 0;
		}
	}
	return u && st->n >= u + 2 ? u : 0;
}

// One past the last net a hop st crosses, its word "under" u.
static int hop_end(const struct pcb_stmt *st, int u)
{
	return st->n >= u + 4 && !strcmp(st->w[st->n - 2], "on") ? st->n - 2 :
								   st->n;
}

// The two ends, in ne, of the connection hop st joins, its word "under"
// u, into e; returns 0 if they are not two pads of its net.
static int hop_ends(const struct router *rt, const struct net_ends *ne,
		    const struct pcb_stmt *st, int u, size_t e[2])
{
	e[0] = 0;
	e[1] = 1;
	if (u == 3) {
		e[0] = end_of(rt, st->w[1], ne);
		e[1] = end_of(rt, st->w[2], ne);
	}
	return e[0] < ne->m && e[1] < ne->m && e[0] != e[1] &&
	       (u != 2 || ne->m == 2);
}

// Where the segment p0 p1 crosses the segment q0 q1, as the share t of
// the way from p0; -1 if it does not.
static double cross_share(const double p[4], const double q[4])
{
	double rx = p[2] - p[0];
	double ry = p[3] - p[1];
	double sx = q[2] - q[0];
	double sy = q[3] - q[1];
	double d = (rx * sy) - (ry * sx);
	double t = NAN;
	double u = NAN;

	if (fabs(d) < TOUCH) {
		return -1;
	}
	t = (((q[0] - p[0]) * sy) - ((q[1] - p[1]) * sx)) / d;
	u = (((q[0] - p[0]) * ry) - ((q[1] - p[1]) * rx)) / d;
	return t >= 0 && t <= 1 && u >= 0 && u <= 1 ? t : -1;
}

// The point at the length d along the path p into q.
static void path_at(const struct path *p, double d, double q[2])
{
	q[0] = p->xy[0];
	q[1] = p->xy[1];
	for (size_t j = 1; j < p->n; j++) {
		const double *e = &p->xy[(2 * j) - 2];
		double len = hypot(e[2] - e[0], e[3] - e[1]);

		if (d <= len) {
			q[0] = e[0] + (len > 0 ? (e[2] - e[0]) * d / len : 0);
			q[1] = e[1] + (len > 0 ? (e[3] - e[1]) * d / len : 0);
			return;
		}
		d -= len;
		q[0] = e[2];
		q[1] = e[3];
	}
}

// The length of the path p.
static double path_len(const struct path *p)
{
	double len = 0;

	for (size_t j = 1; j < p->n; j++) {
		len += hypot(p->xy[2 * j] - p->xy[(2 * j) - 2],
			     p->xy[(2 * j) + 1] - p->xy[(2 * j) - 1]);
	}
	return len;
}

// A hop's via of net n beside the crossing at the length s of the path
// p, the way dir (-1 back, 1 on) along it: the nearest place clear of
// all copper, into v; returns 0 if there is none (to the path's end),
// what is in the way at the first place off the crossed track's
// clearance (clear, along the path) into who, of PAD_LABEL_LEN.
static int hop_via(const struct router *rt, int n, const struct path *p,
		   double s, int dir, double clear, double v[2], char *who)
{
	double end = dir < 0 ? s : path_len(p) - s;
	int told = 0;

	(void)snprintf(who, PAD_LABEL_LEN, "nothing near");
	for (double t = 0; t <= end; t += CELL) {
		struct disk_on d = { 0, 0, rt->b.via_dia / 2, -1, n };
		const char *by = "";
		double q[2];

		path_at(p, s + (dir * t), q);
		d.x = q[0];
		d.y = q[1];
		if (free_at(rt, &d, &by)) {
			v[0] = d.x;
			v[1] = d.y;
			return 1;
		}
		if (!told && t >= clear) {
			(void)snprintf(who, PAD_LABEL_LEN, "%s", by);
			told = 1;
		}
	}
	return 0;
}

// The route of the piece of a hop on layer of cn from the spot a to the
// spot b into p; returns 0 if it finds no way.
static int hop_piece(struct router *rt, const struct conn *cn,
		     const struct pcb_spot *a, const struct pcb_spot *b,
		     struct path *p)
{
	struct pcb_spot sp[2] = { *a, *b };
	struct sections sn;

	memset(&sn, 0, sizeof sn);
	connect_ends(rt, cn, sp, NULL, &sn);
	if (!run_sections(rt, cn, &sn)) {
		(void)snprintf(rt->stuck, sizeof rt->stuck,
			       "stuck at %.3f %.3f on %s; in the way: %s",
			       sn.near[0], sn.near[1],
			       rt->b.layer[cn->layer].name,
			       in_way(rt, cn, sn.near));
		free(sn.all.xy);
		return 0;
	}
	*p = sn.all;
	return 1;
}

// The net of statement st, a hop, or -1.
static int hop_of(const struct router *rt, const struct pcb_stmt *st)
{
	struct pcb_end at = { 0, 0 };
	int u = hop_under(st);

	if (u == 2) {
		return net_of_name(rt, st->w[1]);
	}
	return u == 3 && pcb_pin(&rt->b, st->w[1], &at) ?
		       pcb_net_of(&rt->b, at.part, at.pad) :
		       -1;
}

// The first and last crossing of the path way, on layer, with the
// tracks of the nets of rt->thru: their lengths along it into s, the
// room a via keeps from each track there (along the way) into clear,
// and the points into x; returns 0 if it crosses none.
static int hop_crossings(const struct router *rt, const struct path *way,
			 int layer, double s[2], double clear[2],
			 double x[2][2])
{
	const struct pcb *b = &rt->b;
	double at = 0;

	s[0] = FAR;
	s[1] = -1;
	for (size_t j = 1; j < way->n; j++) {
		const double *w = &way->xy[(2 * j) - 2];
		double len = hypot(w[2] - w[0], w[3] - w[1]);

		for (size_t i = 0; i < b->ntrack; i++) {
			const struct pcb_track *t = &b->track_[i];

			for (size_t k = 1; rt->thru[t->net] &&
					   t->layer == layer && k < t->n;
			     k++) {
				const double *q = &t->xy[(2 * k) - 2];
				double f = cross_share(w, q);
				double gl = hypot(q[2] - q[0], q[3] - q[1]);
				double sn = len > 0 && gl > 0 ?
						    fabs(((w[2] - w[0]) *
							  (q[3] - q[1])) -
							 ((w[3] - w[1]) *
							  (q[2] - q[0]))) /
							    (len * gl) :
						    1;
				double d = at + (f * len);

				for (int h = 0; f >= 0 && h < 2; h++) {
					if (h ? d <= s[1] : d >= s[0]) {
						continue;
					}
					s[h] = d;
					clear[h] = ((t->w / 2) + b->clearance +
						    (b->via_dia / 2)) /
						   fmax(sn, TOUCH);
					x[h][0] = w[0] + (f * (w[2] - w[0]));
					x[h][1] = w[1] + (f * (w[3] - w[1]));
				}
			}
		}
		at += len;
	}
	return s[1] >= 0;
}

// Carries out statement st of the net of ne, a hop: its connection
// between its two pins (its net's two pads) stays on its layer and
// crosses the tracks of the nets it names there, one run on the other
// layer (the bottom, of a connection on the top, else the top; or
// LAYER) from a via just before the first of those tracks its way
// crosses to a via just after the last, as near them as the via rules
// allow; its way is found as if the tracks of those nets were not
// there.  A pin of a hole is that end of the run, with no via.  A fault
// says what is in the way; two hops of one connection are one.
static void hop_net(struct router *rt, struct net_ends *ne,
		    const struct pcb_stmt *st, unsigned char *out)
{
	struct pcb *b = &rt->b;
	int u = hop_under(st);
	int end = u ? hop_end(st, u) : 0;
	size_t e[2] = { 0, 1 };
	struct conn cn = { ne->net, NAN, 0 };
	struct pcb_spot sp[2];
	struct pcb_spot via[2];
	struct path p[3] = { { NULL, 0 }, { NULL, 0 }, { NULL, 0 } };
	struct path way = { NULL, 0 };
	double x[2][2] = { { 0, 0 }, { 0, 0 } };
	double cs[2] = { 0, 0 };
	double clear[2] = { 0, 0 };
	int other = -1;
	char who[PAD_LABEL_LEN];
	char nets[STUCK_LEN / 4] = "";
	char *ka = NULL;
	char *kb = NULL;
	double t0 = 0;
	int ok = u && hop_ends(rt, ne, st, u, e);

	for (int k = u + 1; ok && k < end; k++) {
		int n2 = net_of_name(rt, st->w[k]);
		size_t len = strlen(nets);

		ok = n2 >= 0 && n2 != ne->net;
		(void)snprintf(nets + len, sizeof nets - len, "%s%s",
			       k > u + 1 ? " " : "", st->w[k]);
	}
	if (!ok) {
		pcb_error(b, st->line,
			  "hop NET under NET2... [on LAYER], of a net of two "
			  "pads, or hop PIN PIN under NET2... [on LAYER], two "
			  "pins of a net, NET2... other nets");
		return;
	}
	// Two hops of one connection: the first is the hop.
	for (const struct pcb_stmt *o = b->stmt; o < st; o++) {
		size_t f[2];
		int v = hop_of(rt, o) == ne->net ? hop_under(o) : 0;

		if (v && hop_ends(rt, ne, o, v, f) &&
		    ((f[0] == e[0] && f[1] == e[1]) ||
		     (f[0] == e[1] && f[1] == e[0]))) {
			pcb_error(b, st->line,
				  "hop: %s to %s has a hop already, line %d: "
				  "write one hop under both",
				  pad_label(rt, &ne->e[e[0]]),
				  pad_label(rt, &ne->e[e[1]]), o->line);
			return;
		}
	}
	if (ne->g[e[0]] == ne->g[e[1]]) {
		return; // Joined, kept.
	}
	out[e[0]] = out[e[1]] = 1; // Joined by no other connection.
	for (int k = u + 1; k < end; k++) {
		int n2 = net_of_name(rt, st->w[k]);

		if (rt->b.net[n2].plane < 0 && !net_waits(rt, (size_t)n2) &&
		    net_in_scope(rt, (size_t)n2) && rt->pairs <= PAIR_DEEP) {
			rt->pairs++;
			(void)route_net(rt, n2, 0);
			rt->pairs--;
		}
	}
	if (spent(rt)) {
		return;
	}
	// Timed from here, the crossed nets' own connections told by
	// themselves.
	t0 = cpu();
	ka = pcb_pad_key(b, ne->e[e[0]].part, ne->e[e[0]].pad);
	kb = pcb_pad_key(b, ne->e[e[1]].part, ne->e[e[1]].pad);
	cn.w = pcb_pads_width(b, ne->net, ne->e[e[0]], ka, kb);
	cn.layer = pcb_on_layer(b, ne->net, ne->e[e[0]], ne->e[e[1]]);
	other = end < st->n ? pcb_layer(b, st->w[st->n - 1]) :
		cn.layer == 0 ? (int)b->nlayer - 1 :
				0;
	for (int k = 0; k < 2; k++) {
		pcb_spot(b, &b->part[ne->e[e[k]].part], ne->e[e[k]].pad,
			 &sp[k]);
	}
	if (other < 0 || other == cn.layer ||
	    b->layer[other].kind != LAYER_SIGNAL) {
		pcb_error(b, st->line,
			  "hop: no other signal layer to cross on; name one: "
			  "on LAYER");
		ok = 0;
	}
	// The connection's way, through the tracks of the nets crossed.
	rt->thru = pcb_alloc(b->nnet + 1);
	memset(rt->thru, 0, b->nnet + 1);
	for (int k = u + 1; k < end; k++) {
		rt->thru[net_of_name(rt, st->w[k])] = 1;
	}
	ok = ok && hop_piece(rt, &cn, &sp[0], &sp[1], &way);
	if (ok && !hop_crossings(rt, &way, cn.layer, cs, clear, x)) {
		pcb_error(b, st->line,
			  "hop: the way from %s to %s crosses no track of %s "
			  "on %s; route the connection as any other",
			  pad_label(rt, &ne->e[e[0]]), pad_label(rt, &ne->e[e[1]]),
			  nets, b->layer[cn.layer].name);
		ok = 0;
	} else if (!ok && other >= 0 && other != cn.layer &&
		   b->layer[other].kind == LAYER_SIGNAL) {
		const char *in = strstr(rt->stuck, "in the way: ");
		int n3 = in ? net_of_name(rt, in + strlen("in the way: ")) : -1;
		char more[STUCK_LEN / 2] = "";

		// The track of another net in the way: one hop crosses both.
		if (n3 >= 0 && n3 != ne->net && !rt->thru[n3]) {
			(void)snprintf(more, sizeof more,
				       "; a track of %s in the way: name it "
				       "too, hop ... under %s %s",
				       b->net[n3].name, nets, b->net[n3].name);
		}
		pcb_error(b, st->line,
			  "hop: %s to %s finds no way even across %s: %s%s",
			  pad_label(rt, &ne->e[e[0]]), pad_label(rt, &ne->e[e[1]]),
			  nets, rt->stuck, more);
	}
	free(rt->thru);
	rt->thru = NULL;
	for (int k = 0; ok && k < 2; k++) {
		double v[2];

		via[k] = sp[k];
		if (sp[k].layer < 0) {
			continue; // A hole is that end of the run.
		}
		if (!hop_via(rt, ne->net, &way, cs[k], k ? 1 : -1, clear[k], v,
			     who)) {
			pcb_error(b, st->line,
				  "hop: no room for the via on the side of %s "
				  "of the tracks of %s at %.3f %.3f; in the "
				  "way: %s",
				  pad_label(rt, &ne->e[e[k]]), nets, x[k][0],
				  x[k][1], who);
			ok = 0;
			break;
		}
		via[k].x = v[0];
		via[k].y = v[1];
		via[k].w = via[k].h = b->via_dia;
		via[k].shape = PAD_CIRCLE;
		via[k].layer = -1;
	}
	free(way.xy);
	if (ok) {
		struct conn co = cn;

		co.layer = other;
		ok = (sp[0].layer < 0 ||
		      hop_piece(rt, &cn, &sp[0], &via[0], &p[0])) &&
		     hop_piece(rt, &co, &via[0], &via[1], &p[1]) &&
		     (sp[1].layer < 0 ||
		      hop_piece(rt, &cn, &via[1], &sp[1], &p[2]));
		if (!ok) {
			pcb_error(b, st->line,
				  "hop: %s to %s by vias at %.3f %.3f and "
				  "%.3f %.3f finds no way: %s",
				  pad_label(rt, &ne->e[e[0]]),
				  pad_label(rt, &ne->e[e[1]]), via[0].x, via[0].y,
				  via[1].x, via[1].y, rt->stuck);
		}
	}
	if (ok) {
		int l = pcb_add_link(b, ne->net, ka, kb, cn.w);
		struct pcb_breach br;

		for (int k = 0; k < 3; k++) {
			struct pcb_track t = { ne->net, k == 1 ? other : cn.layer,
					       l, cn.w, p[k].xy, p[k].n };

			if (!p[k].n) {
				continue;
			}
			b->track_ = pcb_grow(b->track_, b->ntrack,
					     sizeof *b->track_);
			b->track_[b->ntrack++] = t;
			p[k].xy = NULL;
		}
		for (int k = 0; k < 2; k++) {
			struct pcb_via v = { ne->net, l, via[k].x, via[k].y,
					     b->via_dia, b->via_drill };

			if (sp[k].layer >= 0) {
				b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
				b->via[b->nvia++] = v;
			}
		}
		ok = pcb_link_legal(b, l, !alone(rt), &br);
		if (!ok) {
			tell_illegal(rt, &cn, ka, kb, &br);
			pcb_error(b, st->line, "hop: %s", rt->stuck);
			rip(rt, ne->net, l);
		} else {
			rt->made++;
			out[e[0]] = out[e[1]] = 0;
			groups(rt, ne);
			if (rt->all->verbose) {
				(void)fprintf(stderr,
					      "%s: %s to %s, hopping %s from "
					      "%.3f %.3f to %.3f %.3f\n",
					      b->net[ne->net].name,
					      pad_label(rt, &ne->e[e[0]]),
					      pad_label(rt, &ne->e[e[1]]), nets,
					      x[0][0], x[0][1], x[1][0], x[1][1]);
			}
		}
	}
	for (int k = 0; k < 3; k++) {
		free(p[k].xy);
	}
	ne->lost += !ok;
	free(ka);
	free(kb);
	{
		char words[STUCK_LEN / 4] = "";

		for (int k = 0; k < st->n; k++) {
			size_t len = strlen(words);

			(void)snprintf(words + len, sizeof words - len, "%s%s",
				       k ? " " : "", st->w[k]);
		}
		note_slow(rt, ne->net, words, NULL, cpu() - t0);
		rt->tried++;
		rt->tried_t += cpu() - t0;
	}
}

// Whether the routing of the net of ne goes on: a fault ends a trial
// only.
static int goes_on(const struct router *rt, const struct net_ends *ne)
{
	return (!rt->trial || !ne->lost) && !rt->over;
}

// Routes net n, once in a pass: joins its groups of pads by
// connections, with stmts those its forks name first, then those of its
// paths, widths and on statements of two pins (else they are made
// already, stmt_tracks), then that of a pair it is the second of, then
// the nearest pad not joined to the nearest joined; of a plane's net,
// those of its on and path statements alone.  A
// connection with no way is a fault (told_way) and the others are made
// all the same: a pad that found no way is left out, and the rest of
// the net is joined; then the pads left out join each other where they
// can, and a fault is told for each piece still apart (join_left); then
// each pass statement of the net is named.  Returns 0 if a connection
// found no way.
static int route_net(struct router *rt, int n, int stmts)
{
	struct net_ends ne = { n, NULL, 0, NULL, 0, NULL };
	unsigned char *out = NULL;
	size_t *left = NULL;
	size_t nleft = 0;
	char **why = NULL;
	size_t ij[2] = { 0, 0 };
	int plane = rt->b.net[n].plane >= 0;

	if (rt->done[n]) {
		return rt->done[n] == 1;
	}
	ne.m = top_ends(rt, n, &ne.e);
	ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
	out = pcb_alloc(ne.m + 1);
	left = pcb_alloc((ne.m + 1) * sizeof *left);
	why = (char **)pcb_alloc((ne.m + 1) * sizeof *why);
	groups(rt, &ne);
	ne.lost = stmts ? 0 : rt->slost[n];
	for (size_t i = 0;
	     stmts && goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (!strcmp(rt->b.stmt[i].w[0], "track")) {
			track_stmt(rt, &ne, &rt->b.stmt[i]);
		}
	}
	for (size_t i = 0;
	     stmts && goes_on(rt, &ne) && !plane && i < rt->b.nstmt; i++) {
		if (is_fork(rt, &rt->b.stmt[i], n)) {
			fork_net(rt, &ne, &rt->b.stmt[i]);
		}
	}
	// Of a plane's net, the tracks of its on and path statements alone.
	for (size_t i = 0; goes_on(rt, &ne) && i < rt->b.nstmt; i++) {
		if (!plane || !strcmp(rt->b.stmt[i].w[0], "on") ||
		    !strcmp(rt->b.stmt[i].w[0], "path")) {
			if (stmts) {
				path_net(rt, &ne, &rt->b.stmt[i]);
			}
			on_out(rt, &ne, &rt->b.stmt[i], out);
		}
	}
	for (size_t i = 0; goes_on(rt, &ne) && !plane && i < rt->b.nstmt;
	     i++) {
		if (is_pair(rt, &rt->b.stmt[i], n)) {
			pair_net(rt, &ne, &rt->b.stmt[i], i);
		}
	}
	for (size_t i = 0; goes_on(rt, &ne) && !plane && i < rt->b.nstmt;
	     i++) {
		if (hop_of(rt, &rt->b.stmt[i]) == n) {
			hop_net(rt, &ne, &rt->b.stmt[i], out);
		}
	}
	while (goes_on(rt, &ne) && !plane &&
	       nearest_pair(rt, &ne, out, ij)) {
		ne.held = &why[ij[0]];
		out[ij[0]] = !join_to(rt, &ne, ij[0], ij[1]);
		ne.held = NULL;
		if (out[ij[0]]) {
			left[nleft++] = ij[0];
		}
	}
	if (!rt->trial) {
		join_left(rt, &ne, left, nleft, why);
	}
	for (size_t i = 0; ne.lost && !rt->trial && !rt->over &&
			   i < rt->b.nclosed;
	     i++) {
		const struct pcb_closed *c = &rt->b.closed[i];

		if (c->net == n) {
			pcb_error(&rt->b, c->line,
				  "%s: the net finds no way with it", c->by);
		}
	}
	if (goes_on(rt, &ne)) {
		rt->done[n] = ne.lost ? 2 : 1;
	}
	for (size_t j = 0; j < ne.m; j++) {
		free(why[j]);
	}
	free((void *)why);
	free(left);
	free(ne.e);
	free(ne.g);
	free(out);
	return !ne.lost;
}

// The word of way i of the four.
static const char *way_name(int i)
{
	static const char *const w[] = { "right", "up", "left", "down" };

	return w[i];
}

static int way_word(const char *s)
{
	for (int i = 0; i < 4; i++) {
		if (!strcmp(s, way_name(i))) {
			return i;
		}
	}
	return -1;
}

// Adds a track like t (its net, connection, layer and width) along s.
static void add_track(struct router *rt, struct pcb_track t, struct pcb_seg s)
{
	t.n = 2;
	t.xy = pcb_alloc(4 * sizeof *t.xy);
	t.xy[0] = s.a.x;
	t.xy[1] = s.a.y;
	t.xy[2] = s.b.x;
	t.xy[3] = s.b.y;
	rt->b.track_ =
		pcb_grow(rt->b.track_, rt->b.ntrack, sizeof *rt->b.track_);
	rt->b.track_[rt->b.ntrack++] = t;
}

// The neck of pad s of part q on its plane's layer, a track like t: out
// of the pad along its longer side, away from the middle of the part,
// past the clearance of the pour, so the pad joins its plane by the neck
// alone.
static void neck(struct router *rt, struct pcb_track t,
		 const struct pcb_part *q, const struct pcb_spot *s)
{
	int along_x = s->w >= s->h;
	double ox = s->x - q->x;
	double oy = s->y - q->y;
	double ux = 0;
	double uy = 0;
	double len =
		((along_x ? s->w : s->h) / 2) + rt->b.clearance + (2 * t.w);
	struct pcb_seg sg;

	if (along_x) {
		ux = ox < 0 ? -1 : 1;
	} else {
		uy = oy < 0 ? -1 : 1;
	}
	sg.a = (struct pcb_pt){ s->x, s->y };
	sg.b = (struct pcb_pt){ s->x + (ux * len), s->y + (uy * len) };
	t.layer = s->layer;
	add_track(rt, t, sg);
	if (rt->all->verbose) {
		(void)fprintf(stderr, "%s: neck of %s (%s) on its plane\n",
			      rt->b.net[t.net].name, q->name, pcb_ref(q));
	}
}

// The part of a pad's key on net n, or -1; its pad in *pad, if pad.
static long part_of_key(const struct router *rt, int n, const char *key,
			size_t *pad)
{
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		char *k = pcb_pad_key(&rt->b, rt->b.net[n].end[j].part,
				      rt->b.net[n].end[j].pad);
		int same = !strcmp(k, key);

		free(k);
		if (same) {
			if (pad) {
				*pad = rt->b.net[n].end[j].pad;
			}
			return (long)rt->b.net[n].end[j].part;
		}
	}
	return -1;
}

// Whether part q is a decoupling capacitor that stands at its supply pin
// (pcb_decap: no farther from it than its own length), the two on one
// layer and of a plane's net: they are joined by a track of their own.
// The capacitor's pad and the pin go to e.
static int decap_at_pin(const struct router *rt, size_t q, struct pcb_end e[2])
{
	struct pcb_decap dc;
	struct pcb_spot s;
	int lay = -1;

	memset(&dc, 0, sizeof dc);
	if (rt->b.part[q].outside || !pcb_decap(&rt->b, q, &dc) ||
	    dc.far > dc.len || rt->b.net[dc.net].plane < 0 ||
	    rt->b.part[dc.pin.part].outside) {
		return 0;
	}
	e[0].part = q;
	e[0].pad = dc.pad;
	e[1] = dc.pin;
	for (int k = 0; k < 2; k++) {
		pcb_spot(&rt->b, &rt->b.part[e[k].part], e[k].pad, &s);
		if (s.layer >= 0 && lay >= 0 && s.layer != lay) {
			return 0;
		}
		lay = s.layer >= 0 ? s.layer : lay;
	}
	return 1;
}

// Whether connection l is the track of a decoupling capacitor to its
// pin (decap_tracks): from the capacitor's pad to the pad of the pin.
// It is no way to the plane for either.
static int decap_link(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];
	struct pcb_end e[2];
	size_t pad = 0;
	long q = k->tee ? -1 : part_of_key(rt, k->net, k->a, &pad);
	char *pin = NULL;
	int same = 0;

	if (q < 0 || !decap_at_pin(rt, (size_t)q, e) || e[0].pad != pad) {
		return 0;
	}
	pin = pcb_pad_key(&rt->b, e[1].part, e[1].pad);
	same = !strcmp(pin, k->b);
	free(pin);
	return same;
}

// Whether connection l, of a plane's net, ends on a pad that has no
// via of its own, joined by the track of an on or path statement
// (pcb_on_from): then it is that pad's way to the plane, not its first
// pad's, whose via the pad shares.
static int to_viafree(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];
	size_t pad = 0;
	long q = k->tee || rt->b.net[k->net].plane < 0 ?
			 -1 :
			 part_of_key(rt, k->net, k->b, &pad);

	return q >= 0 && rt->onfrom[q][pad] != NULL;
}

// Whether a connection of net n from pad key to its via, its plane or
// its net's copper is there; with decap, the track of a decoupling
// capacitor to its pin instead, which is no way to the plane.
static int has_link(const struct router *rt, int n, const char *key, int decap)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !strcmp(rt->b.link[l].a, key) &&
		    decap_link(rt, l) == decap && !to_viafree(rt, l)) {
			return 1;
		}
	}
	return 0;
}

// Whether pad key of net n, a pin, has the track of a decoupling
// capacitor to it, and the capacitor its own way to the plane.
static int decap_way(const struct router *rt, int n, const char *key)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !strcmp(rt->b.link[l].b, key) &&
		    decap_link(rt, l) && has_link(rt, n, rt->b.link[l].a, 0)) {
			return 1;
		}
	}
	return 0;
}

// A pad of a plane net that wants a via: its end, its spot, its part,
// the width of its neck, the way the source says (-1 for none) and the
// distance it says (NAN for none); of via PIN at DX DY of PART, its
// statement, else NULL, and the place it says.
struct via_pad {
	const struct pcb_end *e;
	struct pcb_spot s;
	const struct pcb_part *q;
	double w;
	int want;
	int net;
	double dist;
	const struct pcb_stmt *at;
	struct pcb_pt pt;
};

// Whether the pad of vp has a pin with a hole too, which needs no via.
static int holed(const struct via_pad *vp)
{
	const struct fp *f = vp->q->fp;

	for (size_t p = 0; p < f->npad; p++) {
		if (f->pad[p].hole &&
		    !strcmp(f->pad[p].name, f->pad[vp->e->pad].name)) {
			return 1;
		}
	}
	return 0;
}

// The way a via statement says the via of the pad of vp goes, or -1;
// its distance, if it says one, into vp->dist, else NAN; of via PIN at
// DX DY of PART, the statement into vp->at and its place into vp->pt.
static int via_way(const struct router *rt, struct via_pad *vp)
{
	int want = -1;

	vp->dist = NAN;
	vp->at = NULL;
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end at = { 0, 0 };

		if (pcb_is_via(st) && pcb_pin(&rt->b, st->w[1], &at) &&
		    at.part == vp->e->part &&
		    (pcb_one_pad(st->w[1]) ?
			     at.pad == vp->e->pad :
			     !strcmp(vp->q->fp->pad[at.pad].name,
				     vp->q->fp->pad[vp->e->pad].name))) {
			int exactly = pcb_via_point(&rt->b, st, &vp->pt);

			want = exactly ? -1 : way_word(st->w[2]);
			vp->dist = st->n == 4 ? pcb_via_dist(st) : NAN;
			vp->at = exactly ? st : NULL;
		}
	}
	return want;
}

// Whether the neck from the pad of vp to a via at (x, y) keeps clear,
// and doubles no track of its net (pcb_side_by_side: a neck along the
// track of a capacitor to its pin, which the next run would make anew
// as copper laid twice).
// Whether neck t of the pad of vp runs along the line from that pad to
// another pad on its layer that a statement joins it to by a track laid
// after the vias (rt->line: on LAYER PIN PIN, path, via PIN by PIN2):
// the neck would double that track.
static int along_line(const struct router *rt, const struct via_pad *vp,
		      const struct pcb_track *t)
{
	const struct fp *f = vp->q->fp;

	for (size_t i = 0; i < 2 * rt->nline; i++) {
		struct pcb_end p = rt->line[i];
		struct pcb_end o = rt->line[i ^ 1U];
		struct pcb_spot sp;
		double xy[4] = { 0, 0, vp->s.x, vp->s.y };
		struct pcb_track u = { vp->net, vp->s.layer, -1, vp->w, xy, 2 };

		if (p.part != vp->e->part ||
		    strcmp(f->pad[p.pad].name, f->pad[vp->e->pad].name) != 0 ||
		    !rt->b.part[o.part].placed) {
			continue;
		}
		pcb_spot(&rt->b, &rt->b.part[o.part], o.pad, &sp);
		xy[0] = sp.x;
		xy[1] = sp.y;
		if (sp.layer == vp->s.layer && pcb_side_by_side(t, &u, NULL)) {
			return 1;
		}
	}
	return 0;
}

// Takes into rt->line the pair of a decoupling capacitor that stands
// at its supply pin (as decap_at_pin) and that pin, one of them a part
// of this round and the other outside it: the round round both lays
// their track, after this round's vias, so no neck here doubles it.
static void decap_lines(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		struct pcb_decap dc;
		struct pcb_spot s[2];
		const struct pcb_part *p = &rt->b.part[q];

		memset(&dc, 0, sizeof dc);
		if (!p->placed || !pcb_decap(&rt->b, q, &dc) ||
		    dc.far > dc.len || rt->b.net[dc.net].plane < 0 ||
		    !p->outside == !rt->b.part[dc.pin.part].outside) {
			continue;
		}
		pcb_spot(&rt->b, p, dc.pad, &s[0]);
		pcb_spot(&rt->b, &rt->b.part[dc.pin.part], dc.pin.pad, &s[1]);
		if (s[0].layer >= 0 && s[1].layer >= 0 &&
		    s[0].layer != s[1].layer) {
			continue;
		}
		rt->line[2 * rt->nline].part = q;
		rt->line[2 * rt->nline].pad = dc.pad;
		rt->line[(2 * rt->nline) + 1] = dc.pin;
		rt->nline++;
	}
}

// Takes into rt->line the pairs of pins joined by a track a statement
// lays from pad to pad after the vias: on LAYER PIN PIN, path (each pin
// and the next), via PIN by PIN2; rt->by the via PIN by PIN2; and the
// decoupling joins a round round lays (decap_lines).
static void stmt_lines(struct router *rt)
{
	size_t room = 1 + rt->b.npart;

	for (size_t i = 0; i < rt->b.nstmt; i++) {
		room += (size_t)rt->b.stmt[i].n;
	}
	rt->line = pcb_alloc(2 * room * sizeof *rt->line);
	rt->by = (const struct pcb_stmt **)pcb_alloc((rt->b.nstmt + 1) *
						    sizeof *rt->by);
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		int by = pcb_is_via_by(st);
		int from = by ? 1 : 2;
		int step = by ? 2 : 1;

		if (by) {
			rt->by[rt->nby++] = st;
		} else if (!(!strcmp(st->w[0], "on") && st->n == 4) &&
			   !(!strcmp(st->w[0], "path") && st->n >= 4)) {
			continue;
		}
		for (int j = from; j + step < st->n; j += step) {
			struct pcb_end a = { 0, 0 };
			struct pcb_end c = { 0, 0 };

			if (pcb_pin(&rt->b, st->w[j], &a) &&
			    pcb_pin(&rt->b, st->w[j + step], &c)) {
				rt->line[2 * rt->nline] = a;
				rt->line[(2 * rt->nline) + 1] = c;
				rt->nline++;
			}
			if (by) {
				break;
			}
		}
	}
	decap_lines(rt);
}

static int neck_clear(const struct router *rt, const struct via_pad *vp,
		      const double at[2], const char **who)
{
	static struct pcb_breach br;
	struct pcb_seg sg = { { vp->s.x, vp->s.y }, { at[0], at[1] } };
	struct pcb_piece p = pcb_new_piece(vp->net, vp->s.layer, sg, vp->w);
	double xy[4] = { vp->s.x, vp->s.y, at[0], at[1] };
	struct pcb_track t = { vp->net, vp->s.layer, -1, vp->w, xy, 2 };

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *u = &rt->b.track_[i];

		if (u->net == vp->net && u->layer == vp->s.layer &&
		    pcb_side_by_side(&t, u, NULL)) {
			*who = "a track of its own net, which it would double";
			return 0;
		}
	}
	if (along_line(rt, vp, &t)) {
		*who = "the track a statement lays to another pin, which it "
		       "would double";
		return 0;
	}
	if (pcb_piece_legal(&rt->b, &p, !alone(rt), &br)) {
		return 1;
	}
	*who = br.who;
	return 0;
}

// The score of the first place clear along the way d of the 16 from the
// pad of vp (out from the part rather than over it), its place into at;
// FAR if none is, and what is in the way at the first of them the via
// gap off the pad, where a designer looks first, copied into who (of
// PAD_LABEL_LEN, if not NULL: a label is a buffer the next overwrites).
// The places run VIA_TO - VIA_FROM long from the first the via gap off
// the pad's edge along the way, however large the pad (a D2PAK's tab),
// but never nearer its center than VIA_FROM.
static double via_along(const struct router *rt, const struct via_pad *vp,
			int d, double at[2], char *who)
{
	const struct pcb_spot *s = &vp->s;
	double a = d * PI / VIA_HALF;
	double ux = cos(a);
	double uy = sin(a);
	double ox = s->x - vp->q->x;
	double oy = s->y - vp->q->y;
	double out = 1;

	if (hypot(ox, oy) > TOUCH) {
		out = ((ux * ox) + (uy * oy)) / hypot(ox, oy);
	}
	int n = steps_below(VIA_TO - VIA_FROM, CELL);
	int k0 = 0;
	int told = 0;

	while (k0 < steps_below(VIA_PAD_MAX, CELL) &&
	       pcb_spot_dist(s, s->x + (ux * (VIA_FROM + (k0 * CELL))),
			     s->y + (uy * (VIA_FROM + (k0 * CELL)))) <
		       (rt->b.via_dia / 2) + rt->b.viagap - TOUCH) {
		k0++;
	}
	for (int k = k0; k < k0 + n; k++) {
		double t = VIA_FROM + (k * CELL);
		struct disk_on v = { s->x + (ux * t), s->y + (uy * t),
				     rt->b.via_dia / 2, -1, vp->net };
		const char *by = "";

		at[0] = v.x;
		at[1] = v.y;
		if (free_at(rt, &v, &by) && neck_clear(rt, vp, at, &by)) {
			return t - (out * OUT_SHARE);
		}
		if (who && !told &&
		    pcb_spot_dist(s, v.x, v.y) > v.r + rt->b.viagap - TOUCH) {
			(void)snprintf(who, PAD_LABEL_LEN, "%s",
				       *by ? by : "the pad itself");
			told = 1;
		}
	}
	return FAR;
}

// Whether the via at (x, y) of the pad of vp, and its neck straight
// from the pad, keep every rule (as free_at and neck_clear hold them);
// else 0, the rule broken, by how much and where into who, of
// PAD_LABEL_LEN.
static int via_here(const struct router *rt, const struct via_pad *vp,
		    const double at[2], char *who)
{
	struct pcb_breach br;
	struct pcb_seg dot = { { at[0], at[1] }, { at[0], at[1] } };
	struct pcb_seg sg = { { vp->s.x, vp->s.y }, { at[0], at[1] } };
	struct pcb_piece v = pcb_new_piece(vp->net, -1, dot, rt->b.via_dia);
	struct pcb_piece p = pcb_new_piece(vp->net, vp->s.layer, sg, vp->w);
	const char *by = "";

	memset(&br, 0, sizeof br);
	if (!pcb_piece_legal(&rt->b, &v, !alone(rt), &br) ||
	    !pcb_piece_legal(&rt->b, &p, !alone(rt), &br)) {
		char text[PAD_LABEL_LEN];

		pcb_breach_text(&br, text, sizeof text);
		(void)snprintf(who, PAD_LABEL_LEN, "it %.1100s", text);
		return 0;
	}
	if (!neck_clear(rt, vp, at, &by)) {
		(void)snprintf(who, PAD_LABEL_LEN, "%s", by);
		return 0;
	}
	return 1;
}

// The place of the via of the pad of vp at the distance its via
// statement says, out along its way, or at the point it says, into at,
// if it is clear there; else 0, what is in the way there into who, of
// PAD_LABEL_LEN.
static int via_at(const struct router *rt, const struct via_pad *vp,
		  double at[2], char *who)
{
	double a = vp->want * (VIA_WAYS / 4) * PI / VIA_HALF;
	struct disk_on v = { vp->s.x + (cos(a) * vp->dist),
			     vp->s.y + (sin(a) * vp->dist), rt->b.via_dia / 2,
			     -1, vp->net };
	const char *by = "";

	if (vp->at) {
		at[0] = vp->pt.x;
		at[1] = vp->pt.y;
		return via_here(rt, vp, at, who);
	}
	at[0] = v.x;
	at[1] = v.y;
	if (free_at(rt, &v, &by) && neck_clear(rt, vp, at, &by)) {
		return 1;
	}
	(void)snprintf(who, PAD_LABEL_LEN, "%s", *by ? by : "the pad itself");
	return 0;
}

// Whether the via statement of the pad of vp says where its via stands.
static int exact(const struct via_pad *vp)
{
	return vp->at || (vp->want >= 0 && isfinite(vp->dist));
}

static int pad_way(const struct via_pad *vp);

// The words of where the via of vp was looked for, the way (and the
// distance its statement says) of the pad, or the point it says, into
// buf of VIA_WHERE_LEN.
static const char *via_where(const struct via_pad *vp, char *buf)
{
	const char *way = way_name(vp->want >= 0 ? vp->want : pad_way(vp));

	if (vp->at) {
		(void)snprintf(buf, VIA_WHERE_LEN, "at %.3f %.3f (%.20s %.20s "
			       "of the frame of %.40s)",
			       vp->pt.x, vp->pt.y, vp->at->w[3], vp->at->w[4],
			       vp->at->w[6]);
	} else if (exact(vp)) {
		(void)snprintf(buf, VIA_WHERE_LEN, "%s at %.3f mm of the pad",
			       way, vp->dist);
	} else {
		(void)snprintf(buf, VIA_WHERE_LEN, "%s of the pad", way);
	}
	return buf;
}

// The words a fault of no room for the via of vp tries.
static const char *via_try(const struct via_pad *vp)
{
	if (vp->at) {
		return "at DX DY of PART, another point, or move the part or "
		       "what is in the way";
	}
	return exact(vp) ? "WAY DIST, another way or distance" : "WAY";
}

// The way straight out of the pad of vp, of right, up, left and down,
// away from the middle of its part: along a long pad (pcb_pad_ends), a
// lead's; of any other, along x or y, as the pad stands farther out.
static int pad_way(const struct via_pad *vp)
{
	const struct pcb_spot *s = &vp->s;
	double e[2][2];
	double ox = s->x - vp->q->x;
	double oy = s->y - vp->q->y;
	int along_x = pcb_pad_ends(s, e) == 2 ? s->w > s->h :
						fabs(ox) >= fabs(oy);

	if (along_x) {
		return ox < 0 ? 2 : 0;
	}
	return oy < 0 ? 3 : 1;
}

// The place for the via of the pad of vp, into at: the nearest clear
// straight out of the pad (pad_way), or the way the source says; with
// none clear there, the best of the ways along x and y, then of all 16
// (via_along).  Returns 0 if none is, what is in the way straight out
// (or the way the source says) into who, of PAD_LABEL_LEN.
static int via_spot(const struct router *rt, const struct via_pad *vp,
		    double at[2], char *who)
{
	int quarter = VIA_WAYS / 4;

	if (exact(vp)) {
		return via_at(rt, vp, at, who);
	}
	int out = vp->want >= 0 ? vp->want : pad_way(vp);
	double best = via_along(rt, vp, out * quarter, at, who);

	for (int step = quarter; vp->want < 0 && best > NEAR_FAR && step;
	     step /= quarter) {
		for (int d = 0; d < VIA_WAYS; d += step) {
			double here[2];
			double score = via_along(rt, vp, d, here, NULL);

			if (score < best) {
				best = score;
				at[0] = here[0];
				at[1] = here[1];
			}
		}
	}
	return best <= NEAR_FAR;
}

// Adds the via at to the pad of vp, of key, on a neck track.
static void add_via(struct router *rt, const struct via_pad *vp,
		    const char *key, const double at[2])
{
	int n = vp->net;
	int l = pcb_add_link(&rt->b, n, key, "via", vp->w);
	struct pcb_via v = {
		n, l, at[0], at[1], rt->b.via_dia, rt->b.via_drill
	};
	struct pcb_track t = { 0 };
	struct pcb_seg sg = { { vp->s.x, vp->s.y }, { at[0], at[1] } };

	rt->b.via = pcb_grow(rt->b.via, rt->b.nvia, sizeof *rt->b.via);
	rt->b.via[rt->b.nvia++] = v;
	t.net = n;
	t.link = l;
	t.layer = vp->s.layer;
	t.w = vp->w;
	add_track(rt, t, sg);
	if (rt->all->verbose) {
		(void)fprintf(stderr, "%s: via of %s.%s (%s) at %.3f %.3f\n",
			      rt->b.net[n].name, vp->q->name,
			      vp->q->fp->pad[vp->e->pad].name, pcb_ref(vp->q),
			      at[0], at[1]);
	}
}

// The via of the pad of key of net n, of its own connection to it, or
// NULL.
static const struct pcb_via *own_via(const struct router *rt, int n,
				     const char *key)
{
	for (size_t i = 0; i < rt->b.nvia; i++) {
		long l = rt->b.via[i].link;

		if (l >= 0 && rt->b.link[l].net == n &&
		    !strcmp(rt->b.link[l].a, key) &&
		    !strcmp(rt->b.link[l].b, "via")) {
			return &rt->b.via[i];
		}
	}
	return NULL;
}

// Where a track of the connection cn ends for pad e, into s: the pad,
// on the layer of cn or a hole; else the via of the pad, as a round pad
// of every layer: the one it has, or one made now by the rule of a
// plane's via (via_spot), on its neck (pcb_neck_width).  Returns 0 if the
// via finds no room, and why says so as the fault of a plane's pad
// does, into why of STUCK_LEN / 2.
static int end_spot(struct router *rt, const struct conn *cn,
		    const struct pcb_end *e, struct pcb_spot *s, char *why)
{
	int n = cn->net;
	struct via_pad vp;
	const struct pcb_via *v = NULL;
	char who[PAD_LABEL_LEN] = "";
	char *key = NULL;
	double at[2] = { 0, 0 };
	int ok = 1;

	vp.e = e;
	vp.q = &rt->b.part[e->part];
	vp.net = n;
	pcb_spot(&rt->b, vp.q, e->pad, &vp.s);
	*s = vp.s;
	if (vp.s.layer < 0 || vp.s.layer == cn->layer) {
		return 1;
	}
	key = pcb_pad_key(&rt->b, e->part, e->pad);
	v = own_via(rt, n, key);
	if (v) {
		at[0] = v->x;
		at[1] = v->y;
	} else {
		vp.w = pcb_neck_width(&rt->b, e->part, e->pad, n);
		vp.want = via_way(rt, &vp);
		ok = via_spot(rt, &vp, at, who);
		if (ok) {
			add_via(rt, &vp, key, at);
		} else {
			char where[VIA_WHERE_LEN];

			(void)snprintf(why, STUCK_LEN / 2,
				       "no room for the via of %s.%s (%s), not "
				       "on that layer; in the way %s: %s; "
				       "try: via %s.%s %s",
				       vp.q->name, vp.q->fp->pad[e->pad].name,
				       pcb_ref(vp.q), via_where(&vp, where),
				       who, vp.q->name,
				       vp.q->fp->pad[e->pad].name,
				       via_try(&vp));
		}
	}
	free(key);
	s->x = at[0];
	s->y = at[1];
	s->w = s->h = rt->b.via_dia;
	s->shape = PAD_CIRCLE;
	s->layer = -1;
	return ok;
}

// Tells each via and each plated hole of a plane's net that stands in
// no region of the plane, and so joins nothing there; but for a pad
// that the track of an on statement joins (pcb_on_from).
static void region_faults(struct router *rt)
{
	for (size_t i = 0; !rt->scope && i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];
		const char *net = rt->b.net[v->net].name;
		size_t k = 0;
		long q = v->link < 0 ? -1 :
				       part_of_key(rt, v->net,
						   rt->b.link[v->link].a, &k);

		if (q < 0 || rt->b.net[v->net].plane < 0 || rt->onfrom[q][k] ||
		    pcb_region_at(&rt->b, v->net, -1, v->x, v->y,
				  (v->dia / 2) - SNAP)) {
			continue;
		}
		pcb_error(&rt->b, 0,
			  "net %s: the via of %s.%s (%s) at %.3f %.3f stands "
			  "in no region of its plane; name a thing there in a "
			  "statement layer NAME plane %s over THING..., turn "
			  "the via (via PIN WAY), or join the pin by a track "
			  "to one that has a region: on LAYER PIN PIN",
			  net, rt->b.part[q].name, rt->b.part[q].fp->pad[k].name,
			  pcb_ref(&rt->b.part[q]), v->x, v->y, net);
	}
	for (size_t q = 0; !rt->scope && q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			int n = rt->padnet[q][k];
			struct pcb_spot sp;

			pcb_spot(&rt->b, p, k, &sp);
			if (n < 0 || rt->b.net[n].plane < 0 || sp.layer >= 0 ||
			    rt->onfrom[q][k] ||
			    pcb_region_at(&rt->b, n, -1, sp.x, sp.y,
					  (sp.w / 2) - SNAP)) {
				continue;
			}
			pcb_error(&rt->b, 0,
				  "net %s: the hole of %s.%s (%s) at %.3f %.3f "
				  "stands in no region of its plane; name its "
				  "part in a statement layer NAME plane %s "
				  "over THING..., or join the pin by a track "
				  "to one that has a region: on LAYER PIN PIN",
				  rt->b.net[n].name, p->name,
				  p->fp->pad[k].name, pcb_ref(p), sp.x, sp.y,
				  rt->b.net[n].name);
		}
	}
}

// Whether a track w wide may end on pad key of net n, or on the copper
// of its connection: not on the pad of a small part of two pins on a
// plane whose other pad is on none, if wider than that pad's neck
// (pcbcheck(1): the pads heat alike).
static int heats_alike(const struct router *rt, int n, const char *key,
		       double w)
{
	size_t k = 0;
	long q = part_of_key(rt, n, key, &k);
	int o = q >= 0 ? pcb_net_of(&rt->b, (size_t)q, 1 - k) : -1;

	return q < 0 || !pcb_small_two_pin(&rt->b.part[q]) || o < 0 ||
	       rt->b.net[o].plane >= 0 ||
	       w <= pcb_neck_width(&rt->b, (size_t)q, k, n) + SNAP;
}

// Joins the pad of vp, of key, on its layer, by a track as wide as its
// neck, to the nearest copper of its net that reaches the plane: a pad
// with a via or a hole, or the copper of a via's connection, as a
// connection to the copper of a net is routed (connect_to); returns 0
// if there is none, or no way to it.
static int join_plane(struct router *rt, const struct via_pad *vp,
		      const char *key)
{
	int n = vp->net;
	struct aims am = { NULL, 0, 0, vp->e };
	struct conn cn = { n, vp->w, vp->s.layer };
	int ok = 0;

	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];
		struct aim a = new_aim(AIM_PAD, -1);
		char *k = NULL;

		// A part of another block the round sees is an obstacle,
		// never joined.
		if (!rt->b.part[e->part].placed ||
		    rt->b.part[e->part].outside == PCB_FOREIGN_PART) {
			continue;
		}
		k = pcb_pad_key(&rt->b, e->part, e->pad);
		a.e = *e;
		pcb_spot(&rt->b, &rt->b.part[e->part], e->pad, &a.s);
		if (strcmp(k, key) != 0 && heats_alike(rt, n, k, cn.w) &&
		    (a.s.layer < 0 ||
		     (a.s.layer == cn.layer && has_link(rt, n, k, 0)))) {
			add_aim(&am, a);
		}
		free(k);
	}
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (rt->b.link[l].net == n && !decap_link(rt, l) &&
		    heats_alike(rt, n, rt->b.link[l].a, cn.w)) {
			link_aims(rt, (long)l, &am, cn.layer);
		}
	}
	if (am.n) {
		ok = connect_to(rt, &cn, vp->e, &am);
	}
	free(am.a);
	return ok;
}

static long top_block_of(const struct router *rt, const char *name);

// Whether pad key of net n, of part q, is a pad of a block inside the
// round whose section did not join it to its plane: its via is the
// block's, so the round makes none for it.  A block's pad its section
// joined, whose copper the round dropped (it breaks a rule here), is
// joined anew.
static int blocks_pad(const struct router *rt, int n, const char *key,
		      const struct pcb_part *q)
{
	long s = top_block_of(rt, q->name);
	const char *t = NULL;
	size_t kn = strlen(key);
	size_t nn = strlen(rt->b.net[n].name);

	if (s < 0 || (rt->scope && !strcmp(rt->b.stmt[s].w[1], rt->scope))) {
		return 0;
	}
	t = pcb_section(&rt->b, rt->b.stmt[s].w[1]);
	while (t && *t) {
		const char *nl = strchr(t, '\n');

		if (!strncmp(t, "link ", 5) &&
		    !strncmp(t + 5, rt->b.net[n].name, nn) &&
		    t[5 + nn] == ' ' && !strncmp(t + 6 + nn, key, kn) &&
		    t[6 + nn + kn] == ' ') {
			return 0;
		}
		t = nl ? nl + 1 : NULL;
	}
	return 1;
}

static int pin_on_plane(const struct router *rt, int n, struct pcb_end p);

// Gives pad e of plane net n its via, or on the plane's own layer its
// neck if it needs one; with no room for the via, if join, joins it to
// its net's copper that has one (join_plane).  Returns 0 if it finds
// neither, which with join is a fault naming what is in the way.
static int pad_via(struct router *rt, int n, const struct pcb_end *e, int join)
{
	struct via_pad vp;
	char who[PAD_LABEL_LEN] = "";
	char *key = NULL;
	double at[2] = { 0, 0 };
	int ok = 1;

	vp.e = e;
	vp.q = &rt->b.part[e->part];
	vp.net = n;
	if (!vp.q->placed || vp.q->outside) {
		return 1;
	}
	pcb_spot(&rt->b, vp.q, e->pad, &vp.s);
	if (vp.s.layer < 0 || rt->onfrom[e->part][e->pad]) {
		// A hole is on the plane already; the first pin of an on
		// statement is joined by its track.
		return 1;
	}
	key = pcb_pad_key(&rt->b, e->part, e->pad);
	vp.w = pcb_neck_width(&rt->b, e->part, e->pad, n);
	if (has_link(rt, n, key, 0) || blocks_pad(rt, n, key, vp.q)) {
		free(key);
		return 1; // Kept, or a block's.
	}
	if (pcb_region_at(&rt->b, n, vp.s.layer, vp.s.x, vp.s.y, 0)) {
		if (pcb_relieved(&rt->b, e->part, e->pad)) {
			struct pcb_track t = { 0 };

			t.net = n;
			t.link = pcb_add_link(&rt->b, n, key, "plane", vp.w);
			t.w = vp.w;
			neck(rt, t, vp.q, &vp.s);
		}
	} else if (!holed(&vp)) {
		vp.want = via_way(rt, &vp);
		if (via_spot(rt, &vp, at, who)) {
			add_via(rt, &vp, key, at);
		} else if (exact(&vp)) {
			ok = 0; // The place its statement says, or none.
		} else if (has_link(rt, n, key, 1) ||
			   (join && decap_way(rt, n, key))) {
			// The track of a capacitor to its pin is the way of
			// the one of them with no room.
			ok = 1;
		} else if (pin_on_plane(rt, n, *e)) {
			// Another pad of its pin reaches the plane, joined to
			// it inside the part.
			ok = 1;
		} else if (!join) {
			ok = 0;
		} else if (!join_plane(rt, &vp, key)) {
			ok = 0;
		}
		// A via at the point its statement says is told in either
		// pass, once: it joins no copper in its place.
		if (!ok && vp.at) {
			size_t si = (size_t)(vp.at - rt->b.stmt);

			join = !rt->told[si];
			rt->told[si] = 1;
		}
		if (!ok && join) {
			char where[VIA_WHERE_LEN];

			pcb_error(&rt->b, 0,
				  "net %s: no room for the via of %s.%s (%s); "
				  "in the way %s: %s; try: via %s.%s %s",
				  rt->b.net[n].name, vp.q->name,
				  vp.q->fp->pad[e->pad].name, pcb_ref(vp.q),
				  via_where(&vp, where), who, vp.q->name,
				  vp.q->fp->pad[e->pad].name, via_try(&vp));
		}
	}
	free(key);
	return ok;
}

// Gives each pad of plane net n a via, on a neck track: the nearest
// place clear of all else, the via gap from the pads of its net and the
// mask web from every opening, out the way the source says or, else,
// straight out of the pad, another way only with no place clear there
// (via_spot); with join, a pad with no room for
// one joins its net's copper that has one.  A pad on its plane's own
// layer needs none: it is in the pour, or, a pad of a small part of two
// pins, joined to it by a neck.
static void vias(struct router *rt, int n, int join)
{
	for (size_t j = 0; j < rt->b.net[n].nend && !spent(rt); j++) {
		const struct pcb_end *e = &rt->b.net[n].end[j];
		char la[PAD_LABEL_LEN];
		double t = cpu();

		pad_via(rt, n, e, join);
		(void)snprintf(la, sizeof la, "%s",
			       rt->b.part[e->part].placed ? pad_label(rt, e) :
							    "");
		note_slow(rt, n, la, "its via", cpu() - t);
	}
}

// Whether a pad of the pin of p, of plane net n, reaches its plane
// itself: a hole, a pad in the pour, or a pad with a via of its own; the
// pads of one pin join inside the part (pcbfp(5)), so PIN/N reaches it
// by any pad of its pin.  A pin of a part not placed, or of another
// block, is not told.
static int pin_on_plane(const struct router *rt, int n, struct pcb_end p)
{
	const struct pcb_part *q = &rt->b.part[p.part];
	int on = 0;

	if (!q->placed || q->outside) {
		return 1;
	}
	for (size_t k = 0; !on && k < q->fp->npad; k++) {
		struct pcb_spot sp;
		char *key = NULL;

		if (strcmp(q->fp->pad[k].name, q->fp->pad[p.pad].name) != 0) {
			continue;
		}
		pcb_spot(&rt->b, q, k, &sp);
		key = pcb_pad_key(&rt->b, p.part, k);
		on = sp.layer < 0 || own_via(rt, n, key) ||
		     blocks_pad(rt, n, key, q) ||
		     pcb_region_at(&rt->b, n, sp.layer, sp.x, sp.y, 0);
		free(key);
	}
	return on;
}

// Tells each via PIN by PIN2 whose PIN2 ends with no via to the plane:
// PIN then has none either.
static void by_faults(struct router *rt)
{
	for (size_t i = 0; i < rt->nby; i++) {
		const struct pcb_stmt *st = rt->by[i];
		struct pcb_end p = { 0, 0 };
		int n = -1;

		if (!pcb_pin(&rt->b, st->w[3], &p)) {
			continue;
		}
		n = pcb_net_of(&rt->b, p.part, p.pad);
		if (n < 0 || rt->b.net[n].plane < 0 ||
		    pin_on_plane(rt, n, p)) {
			continue;
		}
		pcb_error(&rt->b, st->line,
			  "via %s by %s: %s has no via to the plane; give it "
			  "one (via %s WAY) or name a pin that has one",
			  st->w[1], st->w[3], st->w[3], st->w[3]);
	}
}

// Takes the copper of connection l off the board, or, l -1, the copper
// of net n of no connection; a connection taken off is of no net.
static void rip(struct router *rt, int n, long l)
{
	size_t k = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		if (rt->b.track_[i].net == n && rt->b.track_[i].link == l) {
			free(rt->b.track_[i].xy);
		} else {
			rt->b.track_[k++] = rt->b.track_[i];
		}
	}
	rt->b.ntrack = k;
	pcb_index_stale(&rt->b);
	k = 0;
	for (size_t i = 0; i < rt->b.nvia; i++) {
		if (rt->b.via[i].net != n || rt->b.via[i].link != l) {
			rt->b.via[k++] = rt->b.via[i];
		}
	}
	rt->b.nvia = k;
	if (l >= 0) {
		rt->b.link[l].net = -1;
	}
}

// The line of a pad by its key among lines (the lock's, or the pads'
// as they stand), or NULL.
static const char *pad_line(char **lines, size_t n, const char *key)
{
	size_t len = strlen(key);

	for (size_t i = 0; i < n; i++) {
		if (!strncmp(lines[i], key, len) && lines[i][len] == ' ') {
			return lines[i];
		}
	}
	return NULL;
}

// Whether the vias of connection l, of a plane's net, each stand in a
// region of the plane still; the via of a pad that the track of an on
// statement joins need not.
static int link_in_region(const struct router *rt, long l)
{
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];

		size_t k = 0;
		long q = v->link == l ?
				 part_of_key(rt, v->net, rt->b.link[l].a, &k) :
				 -1;

		if (q >= 0 && rt->b.net[v->net].plane >= 0 &&
		    !rt->onfrom[q][k] &&
		    !pcb_region_at(&rt->b, v->net, -1, v->x, v->y,
				   (v->dia / 2) - SNAP)) {
			return 0;
		}
	}
	return 1;
}

// Whether connection l of net n may be kept: its pads where they stood
// (now, as the lock tells them) and its width what the statements give
// now.
static int keep_link(struct router *rt, long l, char **now, size_t nnow)
{
	const struct pcb_link *k = &rt->b.link[l];
	int n = k->net;
	int to_pad = !pcb_is_neck(&rt->b, l);
	const char *a0 = pad_line(rt->b.netpad[n], rt->b.nnetpad[n], k->a);
	const char *a1 = pad_line(now, nnow, k->a);
	size_t pad = 0;
	long q = part_of_key(rt, n, k->a, &pad);
	struct pcb_end e = { 0, 0 };
	double w = NAN;

	if (!a0 || !a1 || strcmp(a0, a1) != 0 || q < 0) {
		return 0;
	}
	if (to_pad) {
		const char *b0 =
			pad_line(rt->b.netpad[n], rt->b.nnetpad[n], k->b);
		const char *b1 = pad_line(now, nnow, k->b);

		if (!b0 || !b1 || strcmp(b0, b1) != 0) {
			return 0;
		}
	}
	e.part = (size_t)q;
	e.pad = pad;
	w = to_pad ? pcb_pads_width(&rt->b, n, e, k->a, k->b) :
		     pcb_neck_width(&rt->b, e.part, e.pad, n);
	return fabs(w - k->w) < SAME;
}

// The size of a net, to order them: its pads and their spread.
static double size_of(const struct router *rt, int n)
{
	double x0 = BIG;
	double y0 = BIG;
	double x1 = -BIG;
	double y1 = -BIG;

	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		struct pcb_spot s;

		pcb_spot(&rt->b, &rt->b.part[rt->b.net[n].end[j].part],
			 rt->b.net[n].end[j].pad, &s);
		x0 = fmin(x0, s.x);
		y0 = fmin(y0, s.y);
		x1 = fmax(x1, s.x);
		y1 = fmax(y1, s.y);
	}
	return (x1 - x0) + (y1 - y0) + (double)rt->b.net[n].nend;
}

// Whether block statement s is in scope and held by no other block.
static int top_block(const struct router *rt, size_t s)
{
	const struct pcb_stmt *st = &rt->b.stmt[s];

	if (st->n != 2 || strcmp(st->w[0], "block") != 0 ||
	    (rt->scope && !of_group(st->w[1], rt->scope))) {
		return 0;
	}
	for (size_t o = 0; o < rt->b.nstmt; o++) {
		const struct pcb_stmt *ot = &rt->b.stmt[o];

		if (o != s && !strcmp(ot->w[0], "block") && ot->n == 2 &&
		    of_group(st->w[1], ot->w[1]) &&
		    (!rt->scope || of_group(ot->w[1], rt->scope))) {
			return 0;
		}
	}
	return 1;
}

// Whether signal net n is routed with the block of the group laid out
// on the board, in no other block: a pad of it on the group, the others
// on parts fixed outside it of no block.
static int routed_on_board(const struct router *rt, int n, const char *group)
{
	int own = 0;

	if (rt->b.net[n].plane >= 0 || !pcb_fixed_in(&rt->b, group) ||
	    pcb_block_stmt(&rt->b, group) >= 0) {
		return 0;
	}
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		size_t k = rt->b.net[n].end[j].part;
		const struct pcb_stmt *st = pcb_placed_by(&rt->b, k);

		if (of_group(rt->b.part[k].name, group)) {
			own = 1;
		} else if (!st || strcmp(st->w[0], "fix") != 0 ||
			   pcb_block_stmt(&rt->b, rt->b.part[k].name) >= 0) {
			return 0;
		}
	}
	return own;
}

// Whether net n has every pad on the group.
static int net_within(const struct router *rt, int n, const char *group)
{
	for (size_t j = 0; j < rt->b.net[n].nend; j++) {
		if (!of_group(rt->b.part[rt->b.net[n].end[j].part].name,
			      group)) {
			return 0;
		}
	}
	return 1;
}

// Whether connection l has a twin in the block's lock lk: of its net,
// from and to the same pads.
static int in_block_lock(const struct router *rt, const struct pcb *lk,
			 size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t j = 0; j < lk->nlink; j++) {
		const struct pcb_link *o = &lk->link[j];

		if (o->net == k->net && o->tee == k->tee &&
		    !strcmp(o->a, k->a) && !strcmp(o->b, k->b)) {
			return 1;
		}
	}
	return 0;
}

// Takes the connections before first that the lock had of the block of
// the group, lk its own lock, off the board: of a net it routes, whole
// on it or routed on the board, that its lock has no twin of.  One its
// lock has too (the via of a pad, a connection the round made in place
// of the block's) is its twin (twins), and goes only if the block's is
// kept.  A connection of a net to a port, between two of its pads, is
// routed in the round of the group round the block, and stays.
static void rip_block(struct router *rt, const struct pcb *lk,
		      const char *group, size_t first)
{
	for (size_t l = 0; l < first; l++) {
		int n = rt->b.link[l].net;

		if (n >= 0 &&
		    (routed_on_board(rt, n, group) ||
		     net_within(rt, n, group)) &&
		    !in_block_lock(rt, lk, l)) {
			rip(rt, n, (long)l);
		}
	}
}

// Takes in the copper of connection l of the block's lock lk, as
// connection nl, moved by mv.
static void copy_link(struct router *rt, const struct pcb *lk, size_t l,
		      struct pcb_pt mv)
{
	long nl = pcb_add_link(&rt->b, lk->link[l].net, lk->link[l].a,
			       lk->link[l].b, lk->link[l].w);

	rt->b.link[nl].tee = lk->link[l].tee;
	rt->b.link[nl].at.x = lk->link[l].at.x + mv.x;
	rt->b.link[nl].at.y = lk->link[l].at.y + mv.y;

	for (size_t i = 0; i < lk->ntrack; i++) {
		struct pcb_track t = lk->track_[i];

		if (t.link != (int)l) {
			continue;
		}
		t.link = (int)nl;
		t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
		for (size_t j = 0; j < t.n; j++) {
			t.xy[2 * j] = lk->track_[i].xy[2 * j] + mv.x;
			t.xy[(2 * j) + 1] =
				lk->track_[i].xy[(2 * j) + 1] + mv.y;
		}
		rt->b.track_ = pcb_grow(rt->b.track_, rt->b.ntrack,
					sizeof *rt->b.track_);
		rt->b.track_[rt->b.ntrack++] = t;
	}
	for (size_t i = 0; i < lk->nvia; i++) {
		struct pcb_via v = lk->via[i];

		if (v.link != (int)l) {
			continue;
		}
		v.link = (int)nl;
		v.x += mv.x;
		v.y += mv.y;
		rt->b.via = pcb_grow(rt->b.via, rt->b.nvia, sizeof *rt->b.via);
		rt->b.via[rt->b.nvia++] = v;
	}
}

// Takes in the copper of the block of statement st, before first in
// the lock; its own lock read from its section.
static void take_block(struct router *rt, const struct pcb_stmt *st,
		       size_t first)
{
	struct pcb lk;
	char *text = pcb_section(&rt->b, st->w[1]);
	FILE *f = text ? text_stream(text, strlen(text)) : NULL;
	long r = -1;
	struct pcb_pt mv = { NAN, NAN };

	if (!f) {
		pcb_error(&rt->b, st->line,
			  "block %s: no section of it in the lock; lay it "
			  "out first",
			  st->w[1]);
		return;
	}
	pcb_read(&lk, rt->b.file, rt->lib, f, NULL);
	(void)fclose(f);
	for (size_t q = 0; q < rt->b.npart && r < 0; q++) {
		if (of_group(rt->b.part[q].name, st->w[1]) &&
		    rt->b.part[q].placed && lk.part[q].placed) {
			r = (long)q;
		}
	}
	if (r < 0) {
		pcb_free(&lk);
		return;
	}
	mv.x = round((rt->b.part[r].x - lk.part[r].x) * LOCK_UNITS) /
	       LOCK_UNITS;
	mv.y = round((rt->b.part[r].y - lk.part[r].y) * LOCK_UNITS) /
	       LOCK_UNITS;
	// What the lock had of the block's copper goes.
	rip_block(rt, &lk, st->w[1], first);
	for (size_t l = 0; l < lk.nlink; l++) {
		if (lk.link[l].net >= 0) {
			copy_link(rt, &lk, l, mv);
		}
	}
	if (rt->all->verbose) {
		(void)fprintf(stderr,
			      "%s: the copper of block %s, moved %.4f %.4f\n",
			      rt->b.file, st->w[1], mv.x, mv.y);
	}
	pcb_free(&lk);
}

// Takes in the copper of each block the layout is made of (the groups
// of block statements in scope that no other holds): its lock's, moved
// as pcbplace moved its parts (by its first part placed), in place of
// what the lock had of it; kept as it is.  Returns the first connection
// of the blocks': they are all those from it on.
static size_t block_copper(struct router *rt)
{
	size_t first = rt->b.nlink;

	rt->owner = NULL;
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		size_t from = rt->b.nlink;

		if (!top_block(rt, s)) {
			continue;
		}
		take_block(rt, &rt->b.stmt[s], first);
		for (size_t l = from; l < rt->b.nlink; l++) {
			rt->owner = pcb_grow(rt->owner, l - first,
					     sizeof *rt->owner);
			rt->owner[l - first] = (long)s;
		}
	}
	return first;
}

// Finds the twin of each connection before ours, the lock's: the
// connection of a block from ours on of its net, from and to the same
// pads (the via of a pad of the block, which the lock had either from
// the block or made in this round where the block's could not stay).
static void twins(struct router *rt, size_t ours)
{
	rt->twin = pcb_alloc((rt->b.nlink + 1) * sizeof *rt->twin);
	rt->own = pcb_alloc((rt->b.nlink + 1) * sizeof *rt->own);
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		rt->twin[l] = -1;
		rt->own[l] = 0;
		for (size_t j = ours; l < ours && k->net >= 0 &&
				      rt->twin[l] < 0 && j < rt->b.nlink;
		     j++) {
			const struct pcb_link *o = &rt->b.link[j];

			if (o->net == k->net && o->tee == k->tee &&
			    !strcmp(o->a, k->a) && !strcmp(o->b, k->b)) {
				rt->twin[l] = (long)j;
			}
		}
	}
}

// Moves the copper of connection l off the board to the copper set
// aside (back, 0), or back from it (back, 1).
static void set_aside(struct router *rt, long l, int back)
{
	struct pcb_track **from = back ? &rt->aside_track : &rt->b.track_;
	size_t *nfrom = back ? &rt->naside_track : &rt->b.ntrack;
	struct pcb_track **to = back ? &rt->b.track_ : &rt->aside_track;
	size_t *nto = back ? &rt->b.ntrack : &rt->naside_track;
	struct pcb_via **vfrom = back ? &rt->aside_via : &rt->b.via;
	size_t *nvfrom = back ? &rt->naside_via : &rt->b.nvia;
	struct pcb_via **vto = back ? &rt->b.via : &rt->aside_via;
	size_t *nvto = back ? &rt->b.nvia : &rt->naside_via;
	size_t k = 0;

	for (size_t i = 0; i < *nfrom; i++) {
		if ((*from)[i].link == l) {
			*to = pcb_grow(*to, *nto, sizeof **to);
			(*to)[(*nto)++] = (*from)[i];
		} else {
			(*from)[k++] = (*from)[i];
		}
	}
	*nfrom = k;
	k = 0;
	for (size_t i = 0; i < *nvfrom; i++) {
		if ((*vfrom)[i].link == l) {
			*vto = pcb_grow(*vto, *nvto, sizeof **vto);
			(*vto)[(*nvto)++] = (*vfrom)[i];
		} else {
			(*vfrom)[k++] = (*vfrom)[i];
		}
	}
	*nvfrom = k;
}

// Takes the copper set aside off for good: of each connection whose
// twin is kept.
static void drop_aside(struct router *rt)
{
	for (size_t l = 0; l < rt->nkept; l++) {
		if (!rt->kept[l] && rt->b.link[l].net >= 0) {
			rip(rt, rt->b.link[l].net, (long)l);
		}
	}
	for (size_t i = 0; i < rt->naside_track; i++) {
		free(rt->aside_track[i].xy);
	}
	free(rt->aside_track);
	free(rt->aside_via);
	rt->aside_track = NULL;
	rt->aside_via = NULL;
	rt->naside_track = rt->naside_via = 0;
}

// Gives way to twins: a connection whose twin is kept is not; one
// whose twin is no longer kept is again, once, if it was on its own
// and its copper is still there (rip_fresh leaves it while its twin is
// kept).  So the copper the round laid in place of a block's that
// could not stay is kept, and the block's is when it can.
static void twin_way(struct router *rt)
{
	for (size_t l = 0; l < rt->nkept; l++) {
		long t = rt->twin[l];

		if (t < 0) {
			continue;
		}
		if (rt->kept[t] && rt->kept[l]) {
			rt->kept[l] = 0;
			set_aside(rt, (long)l, 0);
		} else if (!rt->kept[t] && rt->own[l] == 1) {
			rt->kept[l] = 1;
			rt->own[l] = 2;
			set_aside(rt, (long)l, 1);
		}
	}
}

// One pass: the copper of the group (the board, for NULL), from its
// section of the lock read from in; the whole lock written to out.
// Which connections keep their copper, into kept: of a net made by the
// same statements (not fresh), their pads where they were, their widths
// as they were and their copper clear of the pads; the connections from
// ours on, a block's, kept as its lock has them; none with a via that
// has lost its room.
static int stmt_net(const struct router *rt, const struct pcb_stmt *st);
static int stmt_here(struct router *rt, const struct pcb_stmt *st, int n);

// Whether a statement of tracks laid in this round (stmt_here) names
// both pins of connection l.
static int stmt_lays(struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		int a = 0;
		int c = 0;
		int n = stmt_net(rt, st);
		struct pcb_end at = { 0, 0 };

		// A track statement's net is that of its first pin.
		if (n < 0 && !strcmp(st->w[0], "track") && st->n >= 3 &&
		    pcb_pin(&rt->b, st->w[1], &at)) {
			n = pcb_net_of(&rt->b, at.part, at.pad);
		}
		if (n != k->net || !stmt_here(rt, st, k->net)) {
			continue;
		}
		for (int j = 1; j < st->n; j++) {
			char *key = pin_key(rt, st->w[j]);

			a |= key && !strcmp(key, k->a);
			c |= key && !strcmp(key, k->b);
			free(key);
		}
		if (a && c) {
			return 1;
		}
	}
	return 0;
}

// Whether the round's own connection l may stay as a connection of
// this round: of a net it routes, or between pads of its own parts, or
// laid by a statement of this round; else it is another round's now.
static int ours_still(struct router *rt, long l)
{
	const struct pcb_link *k = &rt->b.link[l];
	size_t n = rt->scope ? strlen(rt->scope) : 0;
	// A pad's key is PART.PAD: of a part of the group, GROUP.REST.PAD.
	int own_a = rt->scope && !strncmp(k->a, rt->scope, n) &&
		    k->a[n] == '.';
	int own_b = pcb_is_neck(&rt->b, l) ||
		    (rt->scope && !strncmp(k->b, rt->scope, n) &&
		     k->b[n] == '.');

	return !rt->scope || (own_a && own_b) ||
	       net_in_scope(rt, (size_t)k->net) || stmt_lays(rt, l);
}

static void keep_links(struct router *rt, const int *fresh, size_t ours)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		int k = rt->b.link[l].net;
		size_t np = 0;
		char **now = NULL;

		if (k < 0) {
			continue;
		}
		if (spent(rt)) {
			// Past the budget: kept as the lock has it.
			rt->kept[l] = rt->own[l] = 1;
			continue;
		}
		now = pcb_net_pads(&rt->b, (size_t)k, &np);
		// A block's copper is kept as its lock has it, but for a via
		// in no region of its plane, and copper not legal in this
		// round (keep_legal); a net that waits keeps none.  The
		// round's own via in no region, laid so by this round, is
		// kept as it laid it, and told (region_faults).
		rt->kept[l] =
			!net_waits(rt, (size_t)k) &&
			(l >= ours ? link_in_region(rt, (long)l) :
				     !fresh[k] && now &&
					     keep_link(rt, (long)l, now, np) &&
					     ours_still(rt, (long)l));
		rt->own[l] = rt->kept[l];
		for (size_t j = 0; now && j < np; j++) {
			free(now[j]);
		}
		free((void *)now);
	}
}

// Whether connection l is kept, or stands for its twin that is.
static int held(const struct router *rt, long l)
{
	return rt->kept[l] ||
	       ((size_t)l < rt->nkept && rt->twin[l] >= 0 &&
		rt->kept[rt->twin[l]]);
}

static void keep_forks(struct router *rt)
{
	// A fork's first connection, to the middle of its second, is kept
	// only with it.
	for (size_t k = 0; k < rt->b.nnet; k++) {
		for (size_t s = 0; s < rt->b.nstmt; s++) {
			const struct pcb_stmt *st = &rt->b.stmt[s];
			char *kp = NULL;
			char *ka = NULL;
			char *kb = NULL;
			long stem = 0;
			long trunk = 0;

			if (!is_fork(rt, st, (int)k)) {
				continue;
			}
			kp = pin_key(rt, st->w[2]);
			ka = pin_key(rt, st->w[FORK_WORDS - 2]);
			kb = pin_key(rt, st->w[FORK_WORDS - 1]);
			stem = kp && ka ? link_of(rt, (int)k, kp, ka) : -1;
			trunk = ka && kb ? link_of(rt, (int)k, ka, kb) : -1;
			if (stem >= 0 && (trunk < 0 || !held(rt, trunk))) {
				rt->kept[stem] = 0;
			}
			free(kp);
			free(ka);
			free(kb);
		}
	}
}

// The copper of the second net of a pair is kept only with the first
// net's: with all of it there and kept, or with none of it while the
// round routes none (the first net waits, or is another round's), as
// the second was laid alone and is laid alone again.
static void keep_pairs(struct router *rt)
{
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		int a = -1;
		int b = -1;
		int kept = 0;

		if (strcmp(st->w[0], "pair") != 0 || st->n < 3) {
			continue;
		}
		a = net_of_name(rt, st->w[1]);
		b = net_of_name(rt, st->w[2]);
		for (size_t l = 0; l < rt->nkept; l++) {
			if (rt->b.link[l].net == a && a >= 0) {
				kept = kept < 0 || !held(rt, (long)l) ? -1 : 1;
			}
		}
		if (!kept && (a < 0 || net_waits(rt, (size_t)a) ||
			      !net_in_scope(rt, (size_t)a))) {
			continue;
		}
		for (size_t l = 0; kept <= 0 && l < rt->nkept; l++) {
			if (rt->b.link[l].net == b && b >= 0) {
				rt->kept[l] = 0;
			}
		}
	}
}

// Whether the point of tee l lies on the copper of another connection
// of its net kept: a segment of its tracks, or a via.
static int on_kept(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->net != k->net || t->link < 0 || (size_t)t->link == l ||
		    (size_t)t->link >= rt->nkept || !rt->kept[t->link]) {
			continue;
		}
		for (size_t j = 1; j < t->n; j++) {
			struct pcb_seg s = {
				{ t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
				{ t->xy[2 * j], t->xy[(2 * j) + 1] }
			};

			if (pcb_seg_dist(k->at, s) < TEE_ON) {
				return 1;
			}
		}
	}
	for (size_t i = 0; i < rt->b.nvia; i++) {
		const struct pcb_via *v = &rt->b.via[i];

		if (v->net == k->net && v->link >= 0 && (size_t)v->link != l &&
		    (size_t)v->link < rt->nkept && rt->kept[v->link] &&
		    hypot(v->x - k->at.x, v->y - k->at.y) < TEE_ON) {
			return 1;
		}
	}
	return 0;
}

// Whether a via of net n of a connection kept, or of connection l,
// stands at p.
static int kept_via_at(const struct router *rt, int n, long l,
		       const double *p)
{
	for (size_t j = 0; j < rt->b.nvia; j++) {
		const struct pcb_via *v = &rt->b.via[j];

		if (v->net == n && v->link >= 0 &&
		    (v->link == l || ((size_t)v->link < rt->nkept &&
				      rt->kept[v->link])) &&
		    hypot(v->x - p[0], v->y - p[1]) < TEE_ON) {
			return 1;
		}
	}
	return 0;
}

// Drops each connection kept with a track that ends at a via of another
// connection of its net that is not kept: the via of a pad not on the
// track's layer.  A via kept stands there too, the twin of the one not
// kept (the lock's copy of a block's), and the track stays.  Returns
// whether it dropped any.
static int via_lost(struct router *rt)
{
	int changed = 0;

	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link < 0 || (size_t)t->link >= rt->nkept ||
		    !rt->kept[t->link] || !t->n) {
			continue;
		}
		for (size_t j = 0; rt->kept[t->link] && j < rt->b.nvia; j++) {
			const struct pcb_via *v = &rt->b.via[j];
			const double *p = t->xy;
			const double *q = t->xy + (2 * t->n) - 2;
			int at_p = hypot(v->x - p[0], v->y - p[1]) < TEE_ON;
			int at_q = hypot(v->x - q[0], v->y - q[1]) < TEE_ON;

			if (v->net == t->net && v->link >= 0 &&
			    v->link != t->link &&
			    (size_t)v->link < rt->nkept && !rt->kept[v->link] &&
			    ((at_p && !kept_via_at(rt, t->net, t->link, p)) ||
			     (at_q && !kept_via_at(rt, t->net, t->link, q)))) {
				rt->kept[t->link] = 0;
				changed = 1;
			}
		}
	}
	return changed;
}

// A tee is kept only with the copper it ends on, a tee of a tee too;
// and a connection that ends at the via of a pad only with that via.
static void keep_tees(struct router *rt)
{
	for (int changed = 1; changed;) {
		changed = via_lost(rt);
		for (size_t l = 0; l < rt->nkept; l++) {
			if (rt->kept[l] && rt->b.link[l].tee &&
			    rt->b.link[l].net >= 0 && !on_kept(rt, l)) {
				rt->kept[l] = 0;
				changed = 1;
			}
		}
	}
}

// Whether track t, of a connection before ours, is the lock's copy of
// a track of its twin, a block's: the same layer, width and points.
static int block_track(const struct router *rt, const struct pcb_track *t)
{
	long j = rt->twin[t->link];

	for (size_t i = 0; j >= 0 && i < rt->b.ntrack; i++) {
		const struct pcb_track *u = &rt->b.track_[i];
		int same = u->link == j && u->layer == t->layer &&
			   u->n == t->n && fabs(u->w - t->w) < SAME;

		for (size_t k = 0; same && k < 2 * t->n; k++) {
			same = fabs(u->xy[k] - t->xy[k]) < SNAP;
		}
		if (same) {
			return 1;
		}
	}
	return 0;
}

static int stmt_net(const struct router *rt, const struct pcb_stmt *st);

// Whether connection l is one the round lays from pad to pad, never to
// its net's copper: of two pins a statement names one after the other
// (on LAYER PIN PIN, width PIN PIN, path, a fork's second connection),
// or the track of a decoupling capacitor to its pin.
static int pad_to_pad(const struct router *rt, size_t l)
{
	const struct pcb_link *k = &rt->b.link[l];
	int found = !k->tee && decap_link(rt, l);

	for (size_t s = 0; !k->tee && !found && s < rt->b.nstmt; s++) {
		const struct pcb_stmt *st = &rt->b.stmt[s];
		char *kp = NULL;

		if (stmt_net(rt, st) != k->net) {
			continue;
		}
		for (int i = 1; !found && i < st->n; i++) {
			char *kq = pin_key(rt, st->w[i]);

			found = kp && kq &&
				((!strcmp(kp, k->a) && !strcmp(kq, k->b)) ||
				 (!strcmp(kp, k->b) && !strcmp(kq, k->a)));
			free(kp);
			kp = kq;
		}
		free(kp);
	}
	return found;
}

// Whether track t is of a tee that ends on the copper of the
// connection of track u: a tee routed in sections runs beside that
// copper until its last section, the only one that may end on it.
static int tee_beside(const struct router *rt, const struct pcb_track *t,
		      const struct pcb_track *u)
{
	const struct pcb_link *a = &rt->b.link[t->link];
	const struct pcb_link *b = &rt->b.link[u->link];

	return a->tee && !strcmp(a->b, b->a);
}

// Marks fresh each net two of whose tracks the lock made (of its
// connections before ours, not a block's, nor the lock's copy of a
// block's) run side by side, the one doubling the other
// (pcb_side_by_side): copper made before a connection could end on its
// net's copper, made anew whole.  The round's track beside a block's is
// no such copper: the block's was there first; nor are two tracks the
// round lays from pad to pad (pad_to_pad), as it lays them again, nor
// a tee beside the copper it ends on (tee_beside).
static void doubled_nets(const struct router *rt, int *fresh, size_t ours)
{
	for (size_t i = 0; i < rt->b.ntrack; i++) {
		const struct pcb_track *t = &rt->b.track_[i];

		if (t->link < 0 || (size_t)t->link >= ours || fresh[t->net]) {
			continue;
		}
		for (size_t j = i + 1; !fresh[t->net] && j < rt->b.ntrack;
		     j++) {
			const struct pcb_track *u = &rt->b.track_[j];

			fresh[t->net] = u->net == t->net &&
					u->layer == t->layer && u->link >= 0 &&
					(size_t)u->link < ours &&
					pcb_side_by_side(t, u, NULL) &&
					!block_track(rt, t) &&
					!block_track(rt, u) &&
					!(pad_to_pad(rt, (size_t)t->link) &&
					  pad_to_pad(rt, (size_t)u->link)) &&
					!tee_beside(rt, t, u) &&
					!tee_beside(rt, u, t);
		}
	}
}

// Rips the copper not kept, and the copper of no connection.
static void rip_fresh(struct router *rt)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		if (!rt->kept[l] && rt->b.link[l].net >= 0 &&
		    !(l < rt->nkept && rt->own[l] == 1 &&
		      rt->twin[l] >= 0 && rt->kept[rt->twin[l]])) {
			rip(rt, rt->b.link[l].net, (long)l);
		}
	}
	// Copper of no connection (of a lock not made here, or by hand) is
	// made anew, by connection, for every net routed here.
	for (size_t k = 0; k < rt->b.nnet; k++) {
		if (net_in_scope(rt, k)) {
			rip(rt, (int)k, -1);
		}
	}
}

// The block statement, in scope and held by no other block, whose
// group holds name (a part, a pad or a net of it); -1 for none.
static long top_block_of(const struct router *rt, const char *name)
{
	for (size_t s = 0; s < rt->b.nstmt; s++) {
		if (top_block(rt, s) && of_group(name, rt->b.stmt[s].w[1])) {
			return (long)s;
		}
	}
	return -1;
}

// Whether what is named, a part or the net of a track or via, is of the
// block of group g: a part of it, or a net whose pads are all its own; a
// net between blocks is the copper of the round round them.
static int blocks_copper(const struct router *rt, const char *who,
			 const char *g)
{
	for (size_t k = 0; k < rt->b.nnet; k++) {
		if (strcmp(rt->b.net[k].name, who) != 0) {
			continue;
		}
		for (size_t j = 0; j < rt->b.net[k].nend; j++) {
			if (!of_group(rt->b.part[rt->b.net[k].end[j].part].name,
				      g)) {
				return 0;
			}
		}
		return 1;
	}
	return 1;
}

// Which of the rounds of blocks g and o sees the other (pcb_sees), in
// words, into s, n long.
static void block_seen(const struct router *rt, const char *g, const char *o,
		       char *s, size_t n)
{
	int a = pcb_sees(&rt->b, g, o);
	int c = pcb_sees(&rt->b, o, g);

	if (a && c) {
		(void)snprintf(s, n,
			       "the rounds of both see each other, as the "
			       "lock had them before (pcb(5), Blocks)");
	} else if (a || c) {
		(void)snprintf(s, n,
			       "the round of %s sees %s, as the lock had it "
			       "before, and that of %s does not see %s "
			       "(pcb(5), Blocks)",
			       a ? g : o, a ? o : g, a ? o : g, a ? g : o);
	} else {
		(void)snprintf(s, n,
			       "neither round sees the other: the place of %s "
			       "or %s is known to no round before the "
			       "board's (pcb(5), Blocks)",
			       g, o);
	}
}

// Whether the copper of connection l, a block's, not legal as br says,
// comes on another block's part or copper: then it stays, as all of a
// block's copper does, and the fault, told once for the block, says to
// move it.
static int block_on_block(struct router *rt, size_t l,
			  const struct pcb_breach *br)
{
	char who[sizeof br->who];
	char words[2 * sizeof br->who];
	char *cut = NULL;
	long own = rt->owner[l - rt->ours];
	long other = -1;

	(void)snprintf(who, sizeof who, "%s", br->who);
	cut = strstr(who, " (");
	if (cut) {
		*cut = '\0';
	}
	other = top_block_of(rt, who);
	if (own < 0 || other < 0 || other == own ||
	    !blocks_copper(rt, who, rt->b.stmt[other].w[1])) {
		return 0;
	}
	if (!rt->told[own]) {
		const struct pcb_stmt *st = &rt->b.stmt[own];
		const char *o = rt->b.stmt[other].w[1];
		char seen[2 * sizeof br->who];

		rt->told[own] = 1;
		pcb_breach_text(br, words, sizeof words);
		block_seen(rt, st->w[1], o, seen, sizeof seen);
		pcb_error(&rt->b, st->line,
			  "block %s stands too near block %s: its copper of "
			  "net %s, %s to %s, %s; a block's copper is kept as "
			  "its lock has it: move the block; %s",
			  st->w[1], o, rt->b.net[rt->b.link[l].net].name,
			  rt->b.link[l].a, rt->b.link[l].b, words, seen);
	}
	return 1;
}

// Whose the thing a breach names is (its who, a part or a net), in
// words, into s, n long: a block's (a part of it, or a net whose pads
// are all its own), else this round's own; "" for another thing (the
// edge, a statement).
static void breach_whose(const struct router *rt, const struct pcb_breach *br,
			 char *s, size_t n)
{
	char who[sizeof br->who];
	char *cut = NULL;
	int net = 0;
	int part = 0;
	long b = -1;

	(void)snprintf(who, sizeof who, "%s", br->who);
	cut = strstr(who, " (");
	if (cut) {
		*cut = '\0';
	}
	net = net_of_name(rt, who) >= 0;
	for (size_t q = 0; !net && !part && q < rt->b.npart; q++) {
		part = !strcmp(rt->b.part[q].name, who);
	}
	b = net || part ? top_block_of(rt, who) : -1;
	if (!net && !part) {
		s[0] = '\0';
	} else if (b >= 0 && blocks_copper(rt, who, rt->b.stmt[b].w[1])) {
		(void)snprintf(s, n, ", %s of block %s",
			       net ? "the copper" : "a part",
			       rt->b.stmt[b].w[1]);
	} else {
		(void)snprintf(s, n, ", this round's own %s",
			       net ? "copper" : "part");
	}
}

// Keeps the words of why connection l's copper is dropped in this round:
// as breach br says, or, br NULL, a tee too wide to heat alike.
static void drop_why(struct router *rt, size_t l, const struct pcb_breach *br)
{
	char words[2 * sizeof br->who];
	char whose[sizeof br->who + 64];
	size_t len = 0;

	if (l >= rt->nkept || rt->why[l]) {
		return;
	}
	if (br) {
		pcb_breach_text(br, words, sizeof words);
		breach_whose(rt, br, whose, sizeof whose);
	} else {
		(void)snprintf(words, sizeof words,
			       "is wider than the neck of the pad whose copper "
			       "it ends on, which must heat alike");
		whose[0] = '\0';
	}
	len = strlen(words) + strlen(whose) + 1;
	rt->why[l] = pcb_alloc(len);
	(void)snprintf(rt->why[l], len, "%s%s", words, whose);
}

// Whether pad key of net n has a connection to its via, to its plane,
// or as a tee to its net's copper.
static int plane_way(const struct router *rt, int n, const char *key)
{
	for (size_t l = 0; l < rt->b.nlink; l++) {
		const struct pcb_link *k = &rt->b.link[l];

		if (k->net == n && !strcmp(k->a, key) &&
		    (k->tee || !strcmp(k->b, "via") ||
		     !strcmp(k->b, "plane"))) {
			return 1;
		}
	}
	return 0;
}

// Whether connection l of net n, its copper dropped, is made again, or
// need not be: its pads of the net no longer, or not placed; to a via
// or a plane, its pad joined by the connections there are to a pad
// that has its way to the plane (plane_way), its own or another's, as
// a decoupling capacitor's; else its two pads (a tee's, its pad and the
// first pad of the copper it ends on) so joined.
static int made_again(struct router *rt, size_t l, int n)
{
	const struct pcb_link *k = &rt->b.link[l];
	int to_plane = !k->tee && (!strcmp(k->b, "via") ||
				   !strcmp(k->b, "plane"));
	long qa = part_of_key(rt, n, k->a, NULL);
	long qb = to_plane ? qa : part_of_key(rt, n, k->b, NULL);
	struct net_ends ne = { n, NULL, 0, NULL, 0, NULL };
	char **key = NULL;
	size_t x = 0;
	size_t y = 0;
	int joined = 0;

	if (qa < 0 || qb < 0 || !rt->b.part[qa].placed ||
	    !rt->b.part[qb].placed) {
		return 1;
	}
	ne.m = top_ends(rt, n, &ne.e);
	ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
	key = (char **)pcb_alloc((ne.m + 1) * sizeof *key);
	groups(rt, &ne);
	x = y = ne.m;
	for (size_t j = 0; j < ne.m; j++) {
		key[j] = pcb_pad_key(&rt->b, ne.e[j].part, ne.e[j].pad);
		x = !strcmp(key[j], k->a) ? j : x;
		y = !to_plane && !strcmp(key[j], k->b) ? j : y;
	}
	for (size_t j = 0; x < ne.m && j < ne.m && !joined; j++) {
		joined = to_plane ? ne.g[j] == ne.g[x] &&
					    plane_way(rt, n, key[j]) :
				    j == y && ne.g[x] == ne.g[y];
	}
	for (size_t j = 0; j < ne.m; j++) {
		free(key[j]);
	}
	free((void *)key);
	free(ne.e);
	free(ne.g);
	return joined;
}

// Tells each connection the lock had, of a block or the round's own,
// whose copper went in the keep stage and that the round did not make
// again: dropped for a rule it breaks (keep_legal), or a block's that
// went with copper so dropped (a tee's, a fork's, a pair's, one ending
// at a via) or whose via stands in no region.  A signal net the round
// routes is routed anew whole, and its own faults tell what it could
// not join; a net that waits keeps none.  So no connection is lost
// untold.
static void lost_faults(struct router *rt)
{
	for (size_t l = 0; l < rt->nkept && !rt->over; l++) {
		int n = rt->was[l];
		long own = l >= rt->ours ? rt->owner[l - rt->ours] : -1;
		const char *why = rt->why[l];
		char from[STUCK_LEN / 2];
		char in[STUCK_LEN / 4];

		if (n < 0 || rt->kept[l] || held(rt, (long)l) ||
		    (!why && own < 0) || net_waits(rt, (size_t)n) ||
		    (rt->b.net[n].plane < 0 && net_in_scope(rt, (size_t)n)) ||
		    made_again(rt, l, n)) {
			continue;
		}
		if (own >= 0) {
			(void)snprintf(from, sizeof from,
				       ", laid by the round of block %s,",
				       rt->b.stmt[own].w[1]);
		} else {
			from[0] = '\0';
		}
		if (rt->scope) {
			(void)snprintf(in, sizeof in, "the round of %s",
				       rt->scope);
		} else {
			(void)snprintf(in, sizeof in, "the board's round");
		}
		if (!why) {
			why = !link_in_region(rt, (long)l) ?
				      "has a via in no region of its plane" :
				      "goes with copper it is kept with that "
				      "did not stay";
		}
		pcb_error(&rt->b, own >= 0 ? rt->b.stmt[own].line : 0,
			  "net %s: the connection from %s to %s%s is lost in "
			  "%s: its copper %s, and the round does not make it "
			  "again; move %s or what is in the way, or name the "
			  "way in a statement",
			  rt->b.net[n].name, rt->b.link[l].a, rt->b.link[l].b,
			  from, in, why,
			  own >= 0 ? "the block" : "the part");
	}
}

// Drops each connection kept whose copper is not legal among the copper
// kept (pcb_link_legal, as pcbcheck(1) holds it: a part placed since, a
// rule changed, the copper of the board round a block), each in turn,
// the round's own first, so of two that come too near each other the
// later stays, and a block's over the round's own: a deeper round laid
// it, and this round wires round the blocks.  The copper goes, and the
// connection is made anew.  A block's that comes on another block's
// stays, a fault (block_on_block).  Returns whether it dropped any.
static int keep_legal(struct router *rt)
{
	int changed = 0;

	// The round's own copper first (before ours): one that comes on a
	// block's copper goes, not the block's; a block's that comes on
	// the round's parts goes.
	for (size_t l = 0; l < rt->nkept && !spent(rt); l++) {
		int n = rt->b.link[l].net;
		struct pcb_breach br;

		memset(&br, 0, sizeof br);
		// A tee of a plane's net wider than the neck of the pad whose
		// copper it ends on, a small part's that must heat alike, goes
		// too.
		int hot = n >= 0 && rt->b.link[l].tee &&
			  rt->b.net[n].plane >= 0 &&
			  !heats_alike(rt, n, rt->b.link[l].b,
				       rt->b.link[l].w);

		if (rt->kept[l] && n >= 0 &&
		    (hot ||
		     (!pcb_link_legal(&rt->b, (long)l, !alone(rt), &br) &&
		      !(l >= rt->ours && block_on_block(rt, l, &br))))) {
			rt->kept[l] = 0;
			drop_why(rt, l, hot ? NULL : &br);
			rip(rt, n, (long)l);
			// Its net stays, for the fork, pair and tee kept with it.
			rt->b.link[l].net = n;
			changed = 1;
		}
	}
	return changed;
}

// The nets in the order routed, the fewest and nearest pads first.
static void net_order(const struct router *rt, int *order)
{
	for (size_t k = 0; k < rt->b.nnet; k++) {
		order[k] = (int)k;
	}
	for (size_t a = 1; a < rt->b.nnet; a++) {
		for (size_t b = a;
		     b > 0 && size_of(rt, order[b]) < size_of(rt, order[b - 1]);
		     b--) {
			int t = order[b];

			order[b] = order[b - 1];
			order[b - 1] = t;
		}
	}
}

// Routes the nets routed here in order, each once: a signal net whole,
// a plane's net the tracks of its on statements.  Nothing a fault
// leaves undone stops the rest: every net is routed as far as it has a
// way.
static size_t route_all(struct router *rt, const int *order)
{
	size_t left = 0;

	for (size_t o = 0; o < rt->b.nnet; o++) {
		int k = order[o];

		if (!net_waits(rt, (size_t)k) && net_in_scope(rt, (size_t)k)) {
			left += spent(rt) ? 1U : 0U;
			if (!rt->over) {
				(void)route_net(rt, k, 0);
			}
		}
	}
	return left;
}

// Joins each decoupling capacitor that stands at its supply pin, of a
// plane's net (decap_at_pin), to the pin: its pad to the pin's pad by a
// track of their own, as wide as the capacitor's neck, routed as any
// connection from pad to pad; each pad has its way to the plane
// besides.  One that finds no way goes without, which pcbcheck(1) notes.
static void decap_tracks(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart && !spent(rt); q++) {
		struct pcb_end e[2];
		struct conn cn = { -1, NAN, 0 };
		char *ka = NULL;
		char *kb = NULL;

		if (!decap_at_pin(rt, q, e)) {
			continue;
		}
		cn.net = pcb_net_of(&rt->b, q, e[0].pad);
		cn.layer = pcb_on_layer(&rt->b, cn.net, e[0], e[1]);
		ka = pcb_pad_key(&rt->b, e[0].part, e[0].pad);
		kb = pcb_pad_key(&rt->b, e[1].part, e[1].pad);
		cn.w = pcb_pads_width(&rt->b, cn.net, e[0], ka, kb);
		if (link_of(rt, cn.net, ka, kb) < 0) {
			connect(rt, &cn, &e[0], &e[1], NULL);
		}
		free(ka);
		free(kb);
	}
}

// The vias of the plane nets, in order; with join, each pad with no
// room for its own joins its net's copper that has one, and a pad that
// finds no way is a fault.
static void plane_vias(struct router *rt, const int *order, int join)
{
	for (size_t o = 0; o < rt->b.nnet; o++) {
		if (rt->b.net[order[o]].plane >= 0) {
			vias(rt, order[o], join);
		}
	}
}

// The net of statement st if it asks for tracks (fork, path, width PIN
// PIN, on LAYER PIN PIN), or -1.
static int stmt_net(const struct router *rt, const struct pcb_stmt *st)
{
	struct pcb_end at = { 0, 0 };
	int on = !strcmp(st->w[0], "on");

	if ((!strcmp(st->w[0], "fork") && st->n == FORK_WORDS) ||
	    (!strcmp(st->w[0], "path") && st->n >= 4)) {
		return net_of_name(rt, st->w[1]);
	}
	if (st->n == 4 && (on || !strcmp(st->w[0], "width")) &&
	    pcb_pin(&rt->b, st->w[on ? 2 : 1], &at)) {
		return pcb_net_of(&rt->b, at.part, at.pad);
	}
	return -1;
}

// The group of the deepest block holding name, or NULL.
static const char *block_of(const struct router *rt, const char *name)
{
	long s = pcb_block_stmt(&rt->b, name);

	return s < 0 ? NULL : rt->b.stmt[s].w[1];
}

// Whether part q is fixed (a fix statement places it) and not of group.
static int fixed_outside(const struct router *rt, size_t q, const char *group)
{
	const struct pcb_stmt *st = pcb_placed_by(&rt->b, q);

	return st && !strcmp(st->w[0], "fix") &&
	       !of_group(rt->b.part[q].name, group);
}

// Whether group is a copy (block GROUP as SRC) or in one.
static int in_copy(const struct router *rt, const char *group)
{
	for (size_t c = 0; c < rt->b.ncopy; c++) {
		if (!strcmp(group, rt->b.copy[c].group) ||
		    of_group(group, rt->b.copy[c].group)) {
			return 1;
		}
	}
	return 0;
}

// Whether the round of block home, one with a fixed part and no copy,
// holds every pin statement st names, from word from to word to: each
// of its parts; of a block in no other, each of a part fixed outside it
// too, which its round knows.  A deeper block's round does not know
// where the parts of the rounds round it stand, so the copper a
// statement lays to a part outside it is that round's.
static int stmt_held(const struct router *rt, const struct pcb_stmt *st,
		     int from, int to, const char *home)
{
	int top = -1; // Whether home is in no other block, once asked.

	for (int k = from; k < to; k++) {
		struct pcb_end at = { 0, 0 };

		if (!pcb_pin(&rt->b, st->w[k], &at) ||
		    of_group(rt->b.part[at.part].name, home)) {
			continue;
		}
		if (top < 0) {
			top = pcb_block_stmt(&rt->b, home) < 0;
		}
		if (!top || !fixed_outside(rt, at.part, home)) {
			return 0;
		}
	}
	return pcb_fixed_in(&rt->b, home) && !in_copy(rt, home);
}

// The block whose round lays statement st of tracks, or NULL for that
// of its net (net_in_scope): of the pins it names in order, the first
// whose deepest block, or a block holding that one, holds them all
// (stmt_held), the deepest such.
static const char *stmt_home(const struct router *rt,
			     const struct pcb_stmt *st)
{
	int track = !strcmp(st->w[0], "track");
	int from = strcmp(st->w[0], "width") != 0 && !track ? 2 : 1;
	int to = track ? 3 : st->n; // A track statement's pins alone.

	for (int j = from; j < to; j++) {
		struct pcb_end at = { 0, 0 };
		const char *home = NULL;

		if (!pcb_pin(&rt->b, st->w[j], &at)) {
			continue;
		}
		for (home = block_of(rt, rt->b.part[at.part].name); home;
		     home = block_of(rt, home)) {
			if (stmt_held(rt, st, from, to, home)) {
				return home;
			}
		}
	}
	return NULL;
}

// Whether statement st of tracks, of net n, is laid in this round: in
// its block's (stmt_home), else with its net.
static int stmt_here(struct router *rt, const struct pcb_stmt *st, int n)
{
	size_t s = (size_t)(st - rt->b.stmt);
	const char *home = NULL;

	if (!rt->homed[s]) {
		rt->home[s] = stmt_home(rt, st);
		rt->homed[s] = 1;
	}
	home = rt->home[s];

	if (home) {
		return rt->scope && !strcmp(home, rt->scope);
	}
	return net_in_scope(rt, (size_t)n);
}

// The vias the on statements of two pins laid in this round need, in
// the order of the source: of each pin whose pad is not on the layer
// of its connection (end_spot), the one it has (of its plane) or one
// made now.  One with no room is told by its connection.
static void on_vias(struct router *rt)
{
	for (size_t i = 0; i < rt->b.nstmt && !spent(rt); i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		int n = stmt_net(rt, st);
		struct pcb_end e[2] = { { 0, 0 }, { 0, 0 } };
		struct conn cn = { n, NAN, 0 };
		char why[STUCK_LEN / 2];

		if (n < 0 || strcmp(st->w[0], "on") != 0 ||
		    net_waits(rt, (size_t)n) ||
		    !stmt_here(rt, st, n) || !pcb_pin(&rt->b, st->w[2], &e[0]) ||
		    !pcb_pin(&rt->b, st->w[3], &e[1])) {
			continue;
		}
		cn.layer = pcb_on_layer(&rt->b, n, e[0], e[1]);
		for (int k = 0; k < 2; k++) {
			struct pcb_spot s;

			if (rt->b.part[e[k].part].placed) {
				(void)end_spot(rt, &cn, &e[k], &s, why);
			}
		}
	}
}

// Lays the tracks the statements ask for: first those of the track
// statements, exactly (track_stmt); then fork, path, width PIN PIN, on
// LAYER PIN PIN, of every net routed here, in the order of the source;
// of a plane's net, those of on and path; of a net not routed here
// whole, those laid in this round (stmt_here).  A connection that finds
// no way is a fault, and counted for its net.
static void stmt_tracks(struct router *rt)
{
	// The track statements first, exactly as they say: each of this
	// round, and of a net routed here each a block's round laid whose
	// copper did not stay (keep_legal); past the budget each is told.
	for (size_t i = 0; i < rt->b.nstmt; i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		struct pcb_end at = { 0, 0 };
		struct net_ends ne = { -1, NULL, 0, NULL, 0, NULL };

		if (strcmp(st->w[0], "track") != 0 || st->n < 3 ||
		    !pcb_pin(&rt->b, st->w[1], &at)) {
			continue;
		}
		ne.net = pcb_net_of(&rt->b, at.part, at.pad);
		if (ne.net < 0 || rt->b.net[ne.net].plane >= 0 ||
		    net_waits(rt, (size_t)ne.net) ||
		    (!stmt_here(rt, st, ne.net) &&
		     !net_in_scope(rt, (size_t)ne.net))) {
			continue;
		}
		ne.m = top_ends(rt, ne.net, &ne.e);
		ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
		groups(rt, &ne);
		track_stmt(rt, &ne, st);
		rt->slost[ne.net] += ne.lost;
		free(ne.e);
		free(ne.g);
	}
	for (size_t i = 0; i < rt->b.nstmt && !spent(rt); i++) {
		const struct pcb_stmt *st = &rt->b.stmt[i];
		int n = stmt_net(rt, st);
		struct net_ends ne = { n, NULL, 0, NULL, 0, NULL };

		if (n < 0 || net_waits(rt, (size_t)n) || !stmt_here(rt, st, n) ||
		    (rt->b.net[n].plane >= 0 && strcmp(st->w[0], "on") != 0 &&
		     strcmp(st->w[0], "path") != 0)) {
			continue;
		}
		ne.m = top_ends(rt, n, &ne.e);
		ne.g = pcb_alloc((ne.m + 1) * sizeof *ne.g);
		groups(rt, &ne);
		if (is_fork(rt, st, n)) {
			fork_net(rt, &ne, st);
		} else {
			path_net(rt, &ne, st);
		}
		rt->slost[n] += ne.lost;
		free(ne.e);
		free(ne.g);
	}
}

// Tells in the lock what the copper of each net is made from now, words,
// for the nets with a pad here.
static void tell_lock(struct router *rt, char **words)
{
	// The lock tells what the copper is made from now, for the nets
	// with a pad here.
	for (size_t k = 0; k < rt->b.nnet; k++) {
		for (size_t j = 0; j < rt->b.nnetpad[k]; j++) {
			free(rt->b.netpad[k][j]);
		}
		free((void *)rt->b.netpad[k]);
		free(rt->b.netby[k]);
		rt->b.netby[k] = net_here(rt, k) ? words[k] : NULL;
		if (!net_here(rt, k)) {
			free(words[k]);
		}
		rt->b.netpad[k] = pcb_net_pads(&rt->b, k, &rt->b.nnetpad[k]);
	}
}

// Frees the net of each pad.
static void free_padnet(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		free(rt->padnet[q]);
		free(rt->spot[q]);
	}
	free((void *)rt->padnet);
	free((void *)rt->spot);
	rt->padnet = NULL;
	rt->spot = NULL;
}

// Tells the fault of a round past its budget: the copper made so far
// is kept, the rest left, left nets not tried; and the two connections
// that took longest.
static void over_budget(struct router *rt, size_t left)
{
	char slow[STUCK_LEN] = "";

	if (!spent(rt)) {
		return;
	}
	for (int k = 0; k < 2 && rt->slow_t[k] > 0; k++) {
		size_t len = strlen(slow);

		(void)snprintf(slow + len, sizeof slow - len, "%s%s took %.2f s",
			       k ? "; " : "", rt->slow[k], rt->slow_t[k]);
	}
	pcb_error(&rt->b, 0,
		  "the round of %s took over %.0f s, in its stage %s; %zu "
		  "connections made of %zu tried in %.2f s, %zu nets not "
		  "routed: a round is to take milliseconds: lay out smaller "
		  "blocks, or say the way (path, pass, on) of the connections "
		  "that search long: %s",
		  rt->scope ? rt->scope : "the board", ROUND_BUDGET,
		  rt->over_in, rt->made, rt->tried, rt->tried_t, left,
		  *slow ? slow : "none was slow alone");
}

// Makes each net with a pad on a part of the round that has no place
// (pcbplace found it no room, or nothing placed it) wait, as for a part
// not placed yet: none of it is routed, and its copper leaves the lock.
// Each such part is a fault, told once over the rounds.
static void no_place(struct router *rt)
{
	for (size_t q = 0; q < rt->b.npart; q++) {
		const struct pcb_part *p = &rt->b.part[q];
		int told = 0;

		if (!p->fp || p->placed ||
		    (rt->scope && !of_group(p->name, rt->scope))) {
			continue;
		}
		for (size_t k = 0; k < rt->b.nnet; k++) {
			for (size_t j = 0; j < rt->b.net[k].nend; j++) {
				if (rt->b.net[k].end[j].part == q) {
					rt->b.net[k].waits = 1;
				}
			}
		}
		for (size_t i = 0; i < rt->all->ntold; i++) {
			told = told || !strcmp(rt->all->told[i], p->name);
		}
		if (told) {
			continue;
		}
		rt->all->told = (char **)pcb_grow((void *)rt->all->told,
						  rt->all->ntold,
						  sizeof *rt->all->told);
		rt->all->told[rt->all->ntold++] = pcb_strdup(p->name);
		pcb_error(&rt->b, 0,
			  "%s (%s) has no place: the nets of its pads wait "
			  "for it, not routed; place it (pcbplace(1))",
			  p->name, pcb_ref(p));
	}
}

static int pass(const struct pcb_run *r)
{
	struct router *rt = pcb_alloc(sizeof *rt);
	char **words = NULL;
	size_t nfresh = 0;
	size_t ours = 0;
	size_t left = 0;
	int *fresh = NULL;
	int *order = NULL;
	int status = 0;
	int vias_made = 0;
	double stage[4] = { 0, 0, 0, 0 };

	rt->t0 = cpu();
	rt->stage = "keep";
	rt->all = r->ctx;
	rt->lib = r->lib;
	rt->scope = r->group;
	rt->cell = CELL;
	pcb_read(&rt->b, r->file, r->lib, r->in, rt->scope);
	if (!rt->scope && rt->b.loose) {
		// Laid out in one go: the board's round is not routed.
		pcb_write_lock(&rt->b, r->out);
		pcb_free(&rt->b);
		free(rt);
		return 1;
	}
	no_place(rt);
	rt->onfrom = pcb_on_table(&rt->b);
	stmt_lines(rt);
	rt->padnet = (int **)pcb_alloc((rt->b.npart + 1) * sizeof *rt->padnet);
	rt->spot = (struct pcb_spot **)pcb_alloc((rt->b.npart + 1) *
						 sizeof *rt->spot);
	ours = block_copper(rt);
	rt->ours = ours;
	twins(rt, ours);
	for (size_t q = 0; q < rt->b.npart; q++) {
		size_t np = rt->b.part[q].fp ? rt->b.part[q].fp->npad : 0;

		rt->padnet[q] = pcb_alloc((np + 1) * sizeof **rt->padnet);
		rt->spot[q] = pcb_alloc((np + 1) * sizeof **rt->spot);
		for (size_t k = 0; k < np; k++) {
			rt->padnet[q][k] = pcb_net_of(&rt->b, q, k);
			if (rt->b.part[q].placed) {
				pcb_spot(&rt->b, &rt->b.part[q], k,
					 &rt->spot[q][k]);
			}
		}
	}
	pcb_closed(&rt->b);
	pcb_regions(&rt->b, !rt->scope);
	pcb_index_build(&rt->b);
	rt->told = pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->told);
	rt->home = (const char **)pcb_alloc((rt->b.nstmt + 1) *
					    sizeof *rt->home);
	rt->homed = pcb_alloc((rt->b.nstmt + 1) * sizeof *rt->homed);
	memset(rt->told, 0, (rt->b.nstmt + 1) * sizeof *rt->told);
	rt->done = pcb_alloc(rt->b.nnet + 1);
	rt->slost = pcb_alloc((rt->b.nnet + 1) * sizeof *rt->slost);
	fresh = pcb_alloc((rt->b.nnet + 1) * sizeof *fresh);
	order = pcb_alloc((rt->b.nnet + 1) * sizeof *order);
	words = (char **)pcb_alloc((rt->b.nnet + 1) * sizeof *words);
	for (size_t k = 0; k < rt->b.nnet; k++) {
		words[k] = pcb_net_words(&rt->b, k);
		fresh[k] = !rt->b.netby[k] ||
			   strcmp(rt->b.netby[k], words[k]) != 0;
	}
	doubled_nets(rt, fresh, ours);
	rt->nkept = rt->b.nlink;
	rt->kept = pcb_alloc((rt->nkept + 1) * sizeof *rt->kept);
	rt->was = pcb_alloc((rt->nkept + 1) * sizeof *rt->was);
	rt->why = (char **)pcb_alloc((rt->nkept + 1) * sizeof *rt->why);
	for (size_t l = 0; l < rt->nkept; l++) {
		rt->was[l] = rt->b.link[l].net;
		rt->why[l] = NULL;
	}
	keep_links(rt, fresh, ours);
	do {
		twin_way(rt);
		keep_forks(rt);
		keep_pairs(rt);
		keep_tees(rt);
		rip_fresh(rt);
	} while (keep_legal(rt));
	drop_aside(rt);
	net_order(rt, order);
	stage[0] = cpu();
	rt->stage = "vias";
	decap_tracks(rt);
	plane_vias(rt, order, 0);
	on_vias(rt);
	vias_made = !spent(rt);
	stage[1] = cpu();
	rt->stage = "statement tracks";
	stmt_tracks(rt);
	stage[2] = cpu();
	rt->stage = "free connections";
	left = route_all(rt, order);
	plane_vias(rt, order, 1);
	lost_faults(rt);
	stage[3] = cpu();
	if (vias_made) {
		by_faults(rt);
	}
	region_faults(rt);
	for (size_t l = rt->nkept; l < rt->b.nlink; l++) {
		nfresh += rt->b.link[l].net >= 0;
	}
	tell_lock(rt, words);
	over_budget(rt, left);
	if (rt->all->verbose) {
		(void)fprintf(stderr, "%s: %zu connections made anew\n",
			      rt->b.file, nfresh);
		(void)fprintf(stderr, "%s: the round of %s took %.3f s CPU\n",
			      rt->b.file, rt->scope ? rt->scope : "the board",
			      cpu() - rt->t0);
		(void)fprintf(stderr,
			      "%s: its stages: keep %.3f s, vias %.3f s, "
			      "statement tracks %.3f s, free connections "
			      "%.3f s\n",
			      rt->b.file, stage[0] - rt->t0, stage[1] - stage[0],
			      stage[2] - stage[1], stage[3] - stage[2]);
	}
	pcb_write_lock(&rt->b, r->out);
	status = rt->b.failed;
	free_padnet(rt);
	free(fresh);
	free(order);
	free((void *)words);
	free(rt->kept);
	for (size_t l = 0; l < rt->nkept; l++) {
		free(rt->why[l]);
	}
	free((void *)rt->why);
	free(rt->was);
	free(rt->owner);
	free(rt->twin);
	free(rt->own);
	free(rt->told);
	free((void *)rt->home);
	free(rt->homed);
	free(rt->done);
	free(rt->slost);
	pcb_free_on_table(&rt->b, rt->onfrom);
	free((void *)rt->by);
	free(rt->line);
	pcb_index_free(&rt->b);
	pcb_free(&rt->b);
	free(rt);
	return status;
}

int main(int argc, char **argv)
{
	struct pcb_lib lib = { NULL, 0, NULL, 0, 0, 0 };
	struct across all = { 0 };
	struct pcb_run r = { NULL, &lib, NULL, NULL, stdout, &all };
	int i = 1;
	const char *usage = "usage: pcbroute [-v] [-g GROUP] [-L LIB]... "
			    "board.pcb [LOCK] > new.lock";
	int failed = 0;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-v")) {
			all.verbose = 1;
		} else if (!strcmp(argv[i], "-g") && i + 1 < argc) {
			r.group = argv[++i];
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&lib, argv[++i]);
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1 && i != argc - 2) {
		pcb_die("%s", usage);
	}
	r.file = argv[i];
	r.in = pcb_open_lock(i + 1 < argc ? argv[i + 1] : NULL);
	failed = pcb_passes(&r, pass);
	if (r.in && r.in != stdin) {
		(void)fclose(r.in);
	}
	pcb_free_lib(&lib);
	for (size_t k = 0; k < all.ntold; k++) {
		free(all.told[k]);
	}
	free((void *)all.told);
	free(all.trk);
	return failed;
}
