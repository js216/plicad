// SPDX-License-Identifier: GPL-3.0-only
// pcbcheck.c -- Check a board: its copper against its netlist and rules
// Copyright (c) 2026 Jakob Kastelic

// Usage: pcbcheck [-l] [-r] [-L LIB]... board.pcb < board.lock
//
// Reads the source (pcb(5)), its netlist and footprints, and the lock,
// and checks the whole board from its copper alone.  Pads, tracks and
// vias join where they touch on a layer (a via and a hole on every
// layer), and a via or hole, or a pad on a plane layer, of the plane's
// net joins the plane.  Then:
//   each net must be one piece of copper, and no piece may hold pads of
//   two nets (a short);
//   the zones of two nets on one layer, the regions of planes and the
//   areas as drawn, keep rule zonegap apart;
//   copper of two nets keeps the clearance apart, and the edge rule from
//   the outline and the cutouts, measured from the copper itself to the
//   round corners (but for the parts it excepts);
//   each track ends at the center of a pad of its net (or an end of a
//   long pad), at a via, on the copper a fork of its net feeds, or at
//   the point of a tee on another track of its net;
//   the copper between two pins of a width statement, and each
//   connection of every net, is no narrower than its width
//   (pcb_pads_width between two pads; a neck, pcb_neck_width);
//   every via keeps the via gap from the pads of its net, so a neck
//   joins them; the solder mask keeps its web between two openings and
//   between an opening and a via; a small part of two pins with one pad
//   on a plane joins it by a neck no wider than the copper of its other
//   pad, with no via by it, so its pads heat alike;
//   on each side, no inked strokes of two things of the silkscreen
//   overlap (the graphics of two parts, a designator and any graphics,
//   a text statement's writing and a designator, graphics or another
//   text), no two designators overlap, and no ink lies on exposed
//   copper (a pad's or a hole's mask opening, an unplated hole), where
//   it would be cut; the rule makes no designator smaller than full
//   size (a ref statement may); no designator is off the board or within
//   the edge rule, no graphics past the outline or in a cutout (but a
//   part's rule edge excepts), no text off the board;
//   on a board with inner layers a rail (a net of class power) is a
//   plane, a region or an area: no connection of it has more track than
//   rule railtrack, and one with no plane, region or area has few pads
//   close together;
//   a test point is on the top, under no other part's courtyard and
//   rule probe from every one that is not flat;
//   no two courtyards on one side overlap, and no courtyard on either
//   side, nor any via, comes into the keep-out of a hole (pcbfp(5)),
//   whatever the nets;
//   no part, of either side, has its courtyard, a pad or a hole past the
//   outline or in a cutout, but for the parts rule edge excepts; every
//   part of the netlist that no unplaced statement leaves off has a
//   place;
//   every part is placed by a current statement, with the nets of its
//   pads as they are, and each net's copper was made by its current
//   statements for its pads where they stand; the lock tells these in
//   plain words, so the fault says what changed.
// A note, not a fault, tells two tracks of one net that run side by
// side, parallel and closer than a track's width apart along a stretch:
// copper there twice.
// A decoupling capacitor whose supply pad reaches its pin only through
// the plane, or by more copper than rule decap (or its decap
// statement), is a fault.
// Each fault is one line, in the names of the source, with the place it
// is at, and printed once; when all is well only the note of how full
// the board is is printed.  Notes,
// not faults, tell what waits for parts not placed, and each decoupling
// capacitor farther from its supply pin than its length, past a bead,
// or with a bead against its ground pad.
// One note is always printed: the share of the board the courtyards of
// both sides cover, and its largest empty rectangle.
// With -l each net's track length and vias are printed too, one net a
// line.
// Each fault and note begins with the name it is about (tell).
// Each round is judged by its own section of the lock (check_round): a
// block the round round it has not placed yet is checked alone, as its
// round laid it out (pcb_read): the parts and copper of the blocks it
// sees stand there, but a fault is told only of the block's own parts,
// copper (own_piece; the nets its round routes, own_net) and the
// statements its round lays (stmt_here), or between those and the rest;
// the outline and the cutouts only of a block laid out where it stands.
// A board whose section the lock has not yet is not judged, but for
// the parts no section places.

#include "pcbgeom.h"
#include "pcbsrc.h"
#include "util.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TOUCH PCB_TOUCH // Copper this near touches, in mm.
#define SLACK PCB_SLACK // What a rule lets go of rounding, in mm.
#define ON 1e-3 // A point this near copper is on it, in mm.
#define STROKE_STEP 0.05 // The step along a stroke against an opening.
// Inked strokes nearer than this past touching overlap, in mm: of the
// lock's rounding and more, less than any line's width.
#define INK_TOUCH 0.005
#define FAR 1e300 // Beyond any length.
#define NEAR_FAR 1e299 // A length below this is reached.
#define ROOM_MOST 5.0 // The most room told of a side, in mm.
// The fewest parts of a group loose in a block's round that make it
// a block of its own.
#define LOOSE_FEWEST 3
#define PAIR_STEP 0.1 // The step along the second net of a pair, in mm.
#define PAIR_SHARE 10 // A pair may run apart for one part in this many.
#define TESTPOINT "testpoint" // The symbol of a test point,
#define TP_REF "TP" // and the designators of test points begin so.
#define POWER "power" // The class of the rails, supplies and grounds.
// A rail of more pads than this wants a plane, a region or an area.
#define RAIL_PADS 6
#define RAIL_STEP 0.1 // The step along a rail's track over its areas, mm.
#define FILL_CELL 0.25 // The cell of the board's empty room, in mm.
#define AREA_STEP 0.05 // The step of the points that measure a round area.
// What rule zonegap lets go of the outlines' points, each rounded to a
// whole unit of pgon.h, in mm.
#define ZONE_SLACK (2 * PG_UNIT)
enum {
	FORK_WORDS = 6, // The words of fork NET PIN to PIN PIN.
	NAME_LEN = 1200, // Room for a name in a message,
	HINT_LEN = 600, // for a hint,
	MSG_LEN = 2048, // for a message,
	LONG_MSG_LEN = 2800, // and for one of two pads and a net.
	WHY_LEN = 1024 // Room for why parts clash.
};

// The check under way: the board; its pieces of copper, their sets
// (up) of what touches; the labels of the parts for the messages; the
// faults told; and the graph of the copper of the net under way.
struct check {
	struct pcb b;
	struct pcb_piece *items;
	size_t nitems;
	size_t *up;
	char **labels;
	int faults;
	char **told; // The faults printed, each once.
	size_t ntold;
	struct node *nodes;
	size_t nnodes;
	size_t (*edge)[2];
	double *elen;
	size_t nedges;
	// The block checked alone, or NULL for the whole board.
	const char *group;
	int bare; // Of the board, whose section the lock has not yet.
	struct pcb_area *areas; // The areas as laid.
};

static void add(struct check *ck, struct pcb_piece it)
{
	ck->items = pcb_grow(ck->items, ck->nitems, sizeof *ck->items);
	ck->items[ck->nitems++] = it;
}

static size_t find(struct check *ck, size_t i)
{
	while (ck->up[i] != i) {
		ck->up[i] = ck->up[ck->up[i]];
		i = ck->up[i];
	}
	return i;
}

// Whether part q is of the block checked alone, or the board checked.
static int own_part(const struct check *ck, size_t q)
{
	size_t n = ck->group ? strlen(ck->group) : 0;

	return !ck->group || (!strncmp(ck->b.part[q].name, ck->group, n) &&
			      ck->b.part[q].name[n] == '.');
}

// Whether piece it of copper is of the block checked alone: a pad of
// its part, or copper of its section, not another block's it sees.
static int own_piece(const struct check *ck, const struct pcb_piece *it)
{
	if (!ck->group) {
		return 1;
	}
	return it->part >= 0 ? own_part(ck, (size_t)it->part) :
			       it->link != PCB_FOREIGN;
}

// Whether track t is the block's own copper, not another block's.
static int own_track(const struct check *ck, const struct pcb_track *t)
{
	return !ck->group || t->link != PCB_FOREIGN;
}

// Whether net n is routed in the round checked (pcb_net_routed).
static int own_net(const struct check *ck, int n)
{
	return !ck->group ||
	       (n >= 0 && pcb_net_routed(&ck->b, ck->group, (size_t)n));
}

// Whether the round checked knows the outline and the cutouts: the
// board's, or a block's with a fixed part, laid out where it stands.
static int edges_known(const struct check *ck)
{
	return !ck->group || ck->b.onboard;
}

// Whether statement st of tracks, of net n, is laid in the round
// checked: in its block's (pcb_stmt_home), else with its net.
static int stmt_here(const struct check *ck, const struct pcb_stmt *st, int n)
{
	const char *home = ck->group ? pcb_stmt_home(&ck->b, st) : NULL;

	if (home) {
		return !strcmp(home, ck->group);
	}
	return own_net(ck, n);
}

// A part for a message: NAME (REF), kept till the end.
static const char *label(struct check *ck, const struct pcb_part *p)
{
	size_t k = (size_t)(p - ck->b.part);

	if (!ck->labels) {
		ck->labels = (char **)pcb_alloc((ck->b.npart + 1) *
						sizeof *ck->labels);
	}
	if (!ck->labels[k]) {
		size_t room = strlen(p->name) + strlen(pcb_ref(p)) + 4;

		ck->labels[k] = pcb_alloc(room);
		(void)snprintf(ck->labels[k], room, "%s (%s)", p->name,
			       pcb_ref(p));
	}
	return ck->labels[k];
}

// The name of pad k of part q for a message: PART.PAD (REF).
static const char *pad_name(struct check *ck, size_t q, size_t k)
{
	static char buf[4][NAME_LEN];
	static int n;
	char *s = buf[n++ % 4];

	(void)snprintf(s, sizeof buf[0], "%s.%s (%s)", ck->b.part[q].name,
		       ck->b.part[q].fp->pad[k].name, pcb_ref(&ck->b.part[q]));
	return s;
}

// The pieces of copper of the board, one for each pad, track segment
// and via.
static void gather(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_piece it = pcb_pad_piece(&ck->b, q, k);

			it.what = label(ck, p);
			add(ck, it);
		}
	}
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		for (size_t j = 1; j < ck->b.track_[i].n; j++) {
			add(ck, pcb_seg_piece(&ck->b, &ck->b.track_[i], j));
		}
	}
	for (size_t i = 0; i < ck->b.nvia; i++) {
		add(ck, pcb_via_piece(&ck->b, &ck->b.via[i]));
	}
}

static int is_except(struct check *ck, const char *name)
{
	for (size_t i = 0; i < ck->b.nexcept; i++) {
		if (!strcmp(ck->b.edge_except[i], name)) {
			return 1;
		}
	}
	return 0;
}

// The length of the name of a thing of the board that word w, n long,
// is or starts: a net, a part or a group of parts, or of a pin, its
// part's; 0 for none.
static size_t names_thing(const struct pcb *b, const char *w, size_t n)
{
	size_t d = n;

	while (d && w[d - 1] != '.') {
		d--;
	}
	for (size_t k = 0; k < b->nnet; k++) {
		if (strlen(b->net[k].name) == n &&
		    !strncmp(b->net[k].name, w, n)) {
			return n;
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		const char *s = b->part[q].name;

		if (!strncmp(s, w, n) && (!s[n] || s[n] == '.')) {
			return n;
		}
		if (d > 1 && strlen(s) == d - 1 && !strncmp(s, w, d - 1)) {
			return d - 1;
		}
	}
	return 0;
}

// Prints a finding, its words as fmt says, after the name it is about
// (names_thing, the first in it), so a grep of a net's or a group's
// name finds all of its own.
static void tell(const struct check *ck, const char *fmt, ...)
{
	char line[LONG_MSG_LEN];
	const char *w = NULL;
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(line, sizeof line, fmt, ap);
	va_end(ap);
	// Past the file and line it begins with.
	w = strstr(line, ": ");
	w = w ? w + 2 : line;
	for (size_t n = 0; *w; w += n) {
		size_t m = 0;

		w += strspn(w, " (");
		n = strcspn(w, " ");
		while (n && strchr(":,;)", w[n - 1])) {
			n--;
		}
		m = n ? names_thing(&ck->b, w, n) : 0;
		if (m) {
			printf("%.*s: %s", (int)m, w, line);
			return;
		}
		n += !n;
	}
	printf("%s", line);
}

// Prints a fault, made by the caller, the place it is at and a hint
// after it; but not a second time word for word.
static void fault_hint(struct check *ck, const char *what, double x, double y,
		       const char *hint)
{
	char line[LONG_MSG_LEN];

	(void)snprintf(line, sizeof line, "%s: %s at %.3f %.3f%s", ck->b.file,
		       what, x, y, hint);
	ck->faults = 1;
	for (size_t i = 0; i < ck->ntold; i++) {
		if (!strcmp(ck->told[i], line)) {
			return;
		}
	}
	ck->told = (char **)pcb_grow((void *)ck->told, ck->ntold,
				     sizeof *ck->told);
	ck->told[ck->ntold++] = pcb_strdup(line);
	tell(ck, "%s\n", line);
}

static void fault(struct check *ck, const char *what, double x, double y)
{
	fault_hint(ck, what, x, y, "");
}

// Whether a stroke runs into the box, by points along it STROKE_STEP
// apart.
static int stroke_in(const struct pcb_stroke *s, const double o[4])
{
	double len = hypot(s->x1 - s->x0, s->y1 - s->y0);
	double r = s->w / 2;
	int n = 1 + (int)(len / STROKE_STEP);

	for (int i = 0; i <= n; i++) {
		double x = s->x0 + ((s->x1 - s->x0) * i / n);
		double y = s->y0 + ((s->y1 - s->y0) * i / n);

		if (x > o[0] - r && x < o[2] + r && y > o[1] - r &&
		    y < o[3] + r) {
			return 1;
		}
	}
	return 0;
}

// The parts against each other: no two courtyards on one side overlap,
// and no courtyard on either side, nor any via, comes into the keep-out
// of a hole a screw goes through, whatever the nets.
static void check_parts(struct check *ck)
{
	char why[WHY_LEN];

	for (size_t q = 0; q < ck->b.npart; q++) {
		for (size_t o = q + 1; o < ck->b.npart; o++) {
			if ((own_part(ck, q) || own_part(ck, o)) &&
			    pcb_clash(&ck->b, &ck->b.part[q], &ck->b.part[o],
				      why, sizeof why)) {
				fault(ck, why, ck->b.part[q].x,
				      ck->b.part[q].y);
			}
		}
	}
	for (size_t v = 0; v < ck->b.nvia; v++) {
		char msg[NAME_LEN];

		if ((!ck->group || ck->b.via[v].link != PCB_FOREIGN) &&
		    pcb_in_keepout(&ck->b, ck->b.via[v].x, ck->b.via[v].y,
				   ck->b.via[v].dia / 2, why, sizeof why)) {
			(void)snprintf(msg, sizeof msg, "a via of %s in %s",
				       ck->b.net[ck->b.via[v].net].name, why);
			fault(ck, msg, ck->b.via[v].x, ck->b.via[v].y);
		}
	}
}

// Whether a name is the group's or of it: GROUP or GROUP.REST.
static int in_group(const char *name, const char *group, size_t n)
{
	return !strncmp(name, group, n) && (!name[n] || name[n] == '.');
}

// The name in the source of a part: in a copy (block GROUP as SRC),
// SRC.REST for GROUP.REST, through copies of copies.
static char *source_name(const struct pcb *b, const char *name)
{
	char *s = pcb_strdup(name);

	for (size_t pass = 0; pass < b->ncopy; pass++) {
		for (size_t c = 0; c < b->ncopy; c++) {
			const struct pcb_copy *cp = &b->copy[c];
			size_t n = strlen(cp->group);
			size_t room = strlen(cp->src) + strlen(s) + 1;
			char *t = NULL;

			if (!in_group(s, cp->group, n)) {
				continue;
			}
			t = pcb_alloc(room);
			(void)snprintf(t, room, "%s%s", cp->src, s + n);
			free(s);
			s = t;
		}
	}
	return s;
}

// The ref statement a hint tells, past the part's name: " SIDE ...", or
// NULL if it tells none.
static const char *ref_tail(const char *hint, const char *name)
{
	static const char try_ref[] = "; try: ref ";
	const char *s = hint ? strstr(hint, try_ref) : NULL;
	size_t n = strlen(name);

	if (!s || strncmp(s + strlen(try_ref), name, n) != 0) {
		return NULL;
	}
	return s + strlen(try_ref) + n;
}

// The hint h into out (HINT_LEN long), its ref statement, of tail
// (ref_tail, or NULL for none), naming the first n letters of name.
static void renamed_hint(char *out, const char *h, const char *tail,
			 const char *name, size_t n)
{
	if (tail) {
		int lead = (int)(strstr(h, "; try: ref ") - h);

		(void)snprintf(out, HINT_LEN, "%.*s; try: ref %.*s%s", lead, h,
			       (int)n, name, tail);
	} else {
		(void)snprintf(out, HINT_LEN, "%s", h);
	}
}

// The hint for the designator of part q (pcb_ref_hint) into out
// (HINT_LEN long), its ref statement naming the part in the source.
static void source_hint(const struct check *ck, const struct pcb_strokes *ss,
			size_t q, char *out)
{
	const char *name = ck->b.part[q].name;
	char h[HINT_LEN];
	char *src = source_name(&ck->b, name);

	pcb_ref_hint(&ck->b, ss, q, h, sizeof h);
	renamed_hint(out, h, ref_tail(h, name), src, strlen(src));
	free(src);
}

// Whether the designator of part q found no room.
static int no_room(const struct pcb_strokes *ss, size_t q)
{
	for (size_t i = 0; i < ss->n; i++) {
		if (ss->s[i].part == q && ss->s[i].ref == 2) {
			return 1;
		}
	}
	return 0;
}

// Tells that the designators of parts q and o, of boxes a and c,
// overlap, with the hint for the one with no room, else the later.
static void refs_overlap(struct check *ck, const struct pcb_strokes *ss,
			 const size_t qo[2], const double a[4])
{
	char msg[MSG_LEN];
	char hint[HINT_LEN];
	size_t h = no_room(ss, qo[0]) && !no_room(ss, qo[1]) ? qo[0] : qo[1];

	source_hint(ck, ss, h, hint);
	(void)snprintf(msg, sizeof msg, "the designators of %s and %s overlap",
		       label(ck, &ck->b.part[qo[0]]),
		       label(ck, &ck->b.part[qo[1]]));
	fault_hint(ck, msg, a[0], a[1], hint);
}

// No two designators of one side overlap.
static void check_refs(struct check *ck, const struct pcb_strokes *ss)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		double a[4];

		if (!pcb_ref_box(ss, q, a)) {
			continue;
		}
		for (size_t o = q + 1; o < ck->b.npart; o++) {
			double c[4];

			if ((own_part(ck, q) || own_part(ck, o)) &&
			    ck->b.part[o].bottom == ck->b.part[q].bottom &&
			    pcb_ref_box(ss, o, c) && a[0] < c[2] &&
			    c[0] < a[2] && a[1] < c[3] && c[1] < a[3]) {
				const size_t qo[2] = { q, o };

				refs_overlap(ck, ss, qo, a);
			}
		}
	}
}

// The silkscreen of stroke s, for a message: its part, or a text
// statement's text.
static const char *silk_of(struct check *ck, const struct pcb_stroke *s)
{
	static char buf[NAME_LEN];
	const struct pcb_stmt *st = NULL;
	char *t = NULL;

	if (s->part < ck->b.npart) {
		return label(ck, &ck->b.part[s->part]);
	}
	st = &ck->b.stmt[s->part - ck->b.npart];
	t = pcb_words(st->w + 1, st->n - 1);
	(void)snprintf(buf, sizeof buf, "the text %s", t);
	free(t);
	return buf;
}

// Whether stroke s runs into the opening o of the mask round the pad
// at: of a round pad or a hole, a disk, as wide as the pad or the
// drill, whichever is wider (an unplated hole's is its drill); of any
// other pad, its box (stroke_in).
static int stroke_on_opening(const struct check *ck,
			     const struct pcb_stroke *s, struct pcb_end at,
			     const double o[4])
{
	struct pcb_spot sp;
	struct pcb_seg g = { { s->x0, s->y0 }, { s->x1, s->y1 } };
	double grow = NAN;

	pcb_spot(&ck->b, &ck->b.part[at.part], at.pad, &sp);
	if (sp.shape != PAD_CIRCLE && sp.layer >= 0 && sp.drill <= sp.w) {
		return stroke_in(s, o);
	}
	grow = ((o[2] - o[0]) - sp.w) / 2;
	return pcb_seg_dist((struct pcb_pt){ sp.x, sp.y }, g) <
	       (fmax(sp.w, sp.drill) / 2) + grow + (s->w / 2) - INK_TOUCH;
}

// Whether stroke i of ss runs over a pad of its side; if so, tells it,
// once for its part.
static int silk_over_pad(struct check *ck, const struct pcb_strokes *ss,
			 size_t i)
{
	const struct pcb_stroke *s = &ss->s[i];

	for (size_t q = 0; q < ck->b.npart; q++) {
		for (size_t k = 0;
		     ck->b.part[q].placed && k < ck->b.part[q].fp->npad; k++) {
			struct pcb_end at = { q, k };
			char msg[MSG_LEN];
			char hint[HINT_LEN] = "";
			double o[4];

			if ((!own_part(ck, q) &&
			     (s->part >= ck->b.npart ||
			      !own_part(ck, s->part))) ||
			    !pcb_opening(&ck->b, at, s->bottom, o) ||
			    !stroke_on_opening(ck, s, at, o)) {
				continue;
			}
			if (s->ref && s->part < ck->b.npart) {
				source_hint(ck, ss, s->part, hint);
			}
			(void)snprintf(msg, sizeof msg,
				       "the silkscreen of %s runs over pad %s",
				       silk_of(ck, s), pad_name(ck, q, k));
			fault_hint(ck, msg, s->x0, s->y0, hint);
			return 1;
		}
	}
	return 0;
}

// The designators shrunk under way: each part's hint and the name it
// has in the source, NULL for a part whose designator is not shrunk.
struct shrunk {
	char **hint;
	char **src;
};

// Whether all the designators of the group, in the source, are shrunk
// and told the same ref statement, tail; and more than one.
static int group_alike(const struct check *ck, const struct shrunk *sh,
		       const struct pcb_strokes *ss, const char *group,
		       size_t n, const char *tail)
{
	size_t alike = 0;

	for (size_t i = 0; i < ss->nt; i++) {
		size_t o = ss->t[i].part;
		const char *ot = NULL;
		char *src = sh->src[o] ?
				    NULL :
				    source_name(&ck->b, ck->b.part[o].name);
		int in = in_group(sh->src[o] ? sh->src[o] : src, group, n);

		free(src);
		if (!in) {
			continue;
		}
		ot = sh->src[o] ? ref_tail(sh->hint[o], ck->b.part[o].name) :
				  NULL;
		if (!ot || strcmp(ot, tail) != 0) {
			return 0;
		}
		alike++;
	}
	return alike > 1;
}

// Tells the designator of part q shrunk, its hint in the source's
// names: the widest group whose designators all fail alike, else the
// part in the source.
static void tell_shrunk(struct check *ck, const struct shrunk *sh,
			const struct pcb_strokes *ss, const struct pcb_text *t)
{
	size_t q = t->part;
	const char *src = sh->src[q];
	const char *tail = ref_tail(sh->hint[q], ck->b.part[q].name);
	char msg[MSG_LEN];
	char hint[HINT_LEN];
	size_t n = strlen(src);

	for (size_t k = 0; tail && src[k]; k++) {
		if (src[k] == '.' && group_alike(ck, sh, ss, src, k, tail)) {
			n = k;
			break;
		}
	}
	renamed_hint(hint, sh->hint[q], tail, src, n);
	(void)snprintf(msg, sizeof msg,
		       "the designator of %s is shrunk to %.1f mm",
		       label(ck, &ck->b.part[q]), t->size);
	fault_hint(ck, msg, t->x, t->y, hint);
}

// No designator is smaller than full size unless a ref statement asks.
static void check_shrunk(struct check *ck, const struct pcb_strokes *ss)
{
	struct shrunk sh = { NULL, NULL };
	size_t np = ck->b.npart + 1;

	sh.hint = (char **)pcb_alloc(np * sizeof *sh.hint);
	sh.src = (char **)pcb_alloc(np * sizeof *sh.src);
	for (size_t i = 0; i < ss->nt; i++) {
		size_t q = ss->t[i].part;

		if (ss->t[i].shrunk) {
			sh.hint[q] = pcb_alloc(HINT_LEN);
			pcb_ref_hint(&ck->b, ss, q, sh.hint[q], HINT_LEN);
			sh.src[q] = source_name(&ck->b, ck->b.part[q].name);
		}
	}
	for (size_t i = 0; i < ss->nt; i++) {
		if (ss->t[i].shrunk && own_part(ck, ss->t[i].part)) {
			tell_shrunk(ck, &sh, ss, &ss->t[i]);
		}
	}
	for (size_t q = 0; q < np; q++) {
		free(sh.hint[q]);
		free(sh.src[q]);
	}
	free((void *)sh.hint);
	free((void *)sh.src);
}

// No designator is off the board or within the edge rule of the outline
// or a cutout.
static void check_ref_edge(struct check *ck, const struct pcb_strokes *ss)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		char msg[MSG_LEN];
		char hint[HINT_LEN];
		double a[4];

		if (!edges_known(ck) || !own_part(ck, q) ||
		    !pcb_ref_box(ss, q, a) ||
		    pcb_edge_dist(&ck->b, 1, a, 0, NULL) >=
			    ck->b.edge - SLACK) {
			continue;
		}
		source_hint(ck, ss, q, hint);
		(void)snprintf(msg, sizeof msg,
			       "the designator of %s is off the board or "
			       "within the edge rule",
			       label(ck, &ck->b.part[q]));
		fault_hint(ck, msg, a[0], a[1], hint);
	}
}

// The things of the silkscreen, each of its strokes: the lines of a
// part's footprint (its graphics), its designator, or a text statement's
// writing.  owner gives each stroke's thing: a part's graphics q, its
// designator npart + q, the text of statement t 2 npart + t.
enum { INK_GRAPHICS, INK_REF, INK_TEXT };
struct ink {
	size_t nown;
	size_t *first, *next; // The strokes of each thing, in a list.
	double (*box)[4]; // The box of each thing's ink.
	int *side; // Its side: 0 the top, 1 the bottom; -1 none.
};

// The thing stroke s is of, as struct ink numbers them.
static size_t ink_owner(const struct check *ck, const struct pcb_stroke *s)
{
	size_t np = ck->b.npart;

	if (s->part >= np) {
		return (2 * np) + (s->part - np);
	}
	return s->ref ? np + s->part : s->part;
}

// The kind of thing o.
static int ink_kind(const struct check *ck, size_t o)
{
	size_t np = ck->b.npart;

	return o < np ? INK_GRAPHICS : o < 2 * np ? INK_REF : INK_TEXT;
}

// Gathers the strokes of ss by thing.
static struct ink ink_of(const struct check *ck, const struct pcb_strokes *ss)
{
	struct ink k;

	k.nown = (2 * ck->b.npart) + ck->b.nstmt;
	k.first = pcb_alloc((k.nown + 1) * sizeof *k.first);
	k.next = pcb_alloc((ss->n + 1) * sizeof *k.next);
	k.box = pcb_alloc((k.nown + 1) * sizeof *k.box);
	k.side = pcb_alloc((k.nown + 1) * sizeof *k.side);
	for (size_t o = 0; o < k.nown; o++) {
		k.first[o] = (size_t)-1;
		k.side[o] = -1;
	}
	for (size_t i = ss->n; i-- > 0;) {
		const struct pcb_stroke *t = &ss->s[i];
		size_t o = ink_owner(ck, t);
		double h = t->w / 2;
		double *b = k.box[o];

		if (o >= k.nown) {
			continue;
		}
		if (k.side[o] < 0) {
			b[0] = b[1] = FAR;
			b[2] = b[3] = -FAR;
		}
		k.side[o] = t->bottom ? 1 : 0;
		b[0] = fmin(b[0], fmin(t->x0, t->x1) - h);
		b[1] = fmin(b[1], fmin(t->y0, t->y1) - h);
		b[2] = fmax(b[2], fmax(t->x0, t->x1) + h);
		b[3] = fmax(b[3], fmax(t->y0, t->y1) + h);
		k.next[i] = k.first[o];
		k.first[o] = i;
	}
	return k;
}

static void free_ink(struct ink *k)
{
	free(k->first);
	free(k->next);
	free((void *)k->box);
	free(k->side);
}

// Whether the ink of strokes s and t overlaps: their lines nearer than
// half their widths together, by more than INK_TOUCH; strokes that just
// touch do not.  The point between them goes to at.
static int inks_cross(const struct pcb_stroke *s, const struct pcb_stroke *t,
		      double at[2])
{
	const struct pcb_seg st[2] = {
		{ { s->x0, s->y0 }, { s->x1, s->y1 } },
		{ { t->x0, t->y0 }, { t->x1, t->y1 } }
	};

	if (pcb_seg_seg(st) >= ((s->w + t->w) / 2) - INK_TOUCH) {
		return 0;
	}
	// Where they cross: the point of the shorter nearest the other, by
	// steps of STROKE_STEP along it.
	{
		int sh = hypot(s->x1 - s->x0, s->y1 - s->y0) >
			 hypot(t->x1 - t->x0, t->y1 - t->y0);
		struct pcb_seg a = st[sh];
		double len = hypot(a.b.x - a.a.x, a.b.y - a.a.y);
		int n = 1 + (int)(len / STROKE_STEP);
		double best = FAR;

		for (int i = 0; i <= n; i++) {
			struct pcb_pt p = { a.a.x + ((a.b.x - a.a.x) * i / n),
					    a.a.y + ((a.b.y - a.a.y) * i / n) };
			double d = pcb_seg_dist(p, st[1 - sh]);

			if (d < best) {
				best = d;
				at[0] = p.x;
				at[1] = p.y;
			}
		}
	}
	return 1;
}

// The first point where the ink of things a and c crosses, into at.
static int things_cross(const struct pcb_strokes *ss, const struct ink *k,
			size_t a, size_t c, double at[2])
{
	for (size_t i = k->first[a]; i != (size_t)-1; i = k->next[i]) {
		for (size_t j = k->first[c]; j != (size_t)-1; j = k->next[j]) {
			if (inks_cross(&ss->s[i], &ss->s[j], at)) {
				return 1;
			}
		}
	}
	return 0;
}

// Thing o for a message: the silkscreen (graphics) of a part, its
// designator, or a text statement's text.
static void ink_name(struct check *ck, size_t o, char *buf, size_t n)
{
	size_t np = ck->b.npart;

	if (o < np) {
		(void)snprintf(buf, n, "the silkscreen graphics of %s",
			       label(ck, &ck->b.part[o]));
	} else if (o < 2 * np) {
		(void)snprintf(buf, n, "the designator of %s",
			       label(ck, &ck->b.part[o - np]));
	} else {
		const struct pcb_stroke s = { 0, 0, 0, 0, 0, np + (o - 2 * np),
					      1, 0 };

		(void)snprintf(buf, n, "%s", silk_of(ck, &s));
	}
}

// Tells that the ink of things a and c crosses at at, on its side;
// with the hint of a ref statement for a designator of the two, the
// later's if both are.
static void tell_cross(struct check *ck, const struct pcb_strokes *ss,
		       const struct ink *k, const size_t ac[2],
		       const double at[2])
{
	char na[NAME_LEN];
	char nc[NAME_LEN];
	char msg[LONG_MSG_LEN];
	char hint[HINT_LEN] = "";
	size_t np = ck->b.npart;
	// A text first, then a designator, then graphics.
	int swap = ink_kind(ck, ac[0]) < ink_kind(ck, ac[1]);
	const size_t o[2] = { ac[swap], ac[1 - swap] };

	ink_name(ck, o[0], na, sizeof na);
	ink_name(ck, o[1], nc, sizeof nc);
	for (int i = 1; i >= 0 && !hint[0]; i--) {
		if (ink_kind(ck, ac[i]) == INK_REF) {
			source_hint(ck, ss, ac[i] - np, hint);
		}
	}
	(void)snprintf(msg, sizeof msg, "on the %s silkscreen, %s and %s overlap",
		       k->side[ac[0]] ? "bottom" : "top", na, nc);
	fault_hint(ck, msg, at[0], at[1], hint);
}

// Whether thing o of the silkscreen is of the block checked alone: the
// graphics or the designator of its part; a text statement's is the
// board's.
static int own_ink(const struct check *ck, size_t o)
{
	size_t np = ck->b.npart;

	return !ck->group || (o < 2 * np && own_part(ck, o % np));
}

// Whether the ink of things of kinds a and c may not cross: graphics of
// two parts, a designator and any graphics, a text and a designator,
// graphics or another text.  Two designators are check_refs'.
static int must_not_cross(int a, int c)
{
	if (a > c) {
		int t = a;

		a = c;
		c = t;
	}
	return !(a == INK_REF && c == INK_REF);
}

// No two things of the silkscreen of a side run over each other: the
// graphics of two parts, a designator over graphics (its own part's
// too), a text statement's writing over a designator, graphics or
// another text.  One fault for each two things.
static void check_ink(struct check *ck, const struct pcb_strokes *ss,
		      const struct ink *k)
{
	for (size_t a = 0; a < k->nown; a++) {
		for (size_t c = a; k->side[a] >= 0 && c < k->nown; c++) {
			const double *p = k->box[a];
			const double *q = k->box[c];
			double at[2];
			const size_t ac[2] = { a, c };
			int ka = ink_kind(ck, a);
			int kc = ink_kind(ck, c);

			// A designator against its own part's graphics; any
			// other thing against another.
			if (k->side[c] != k->side[a] || c == a ||
			    (!own_ink(ck, a) && !own_ink(ck, c)) ||
			    !must_not_cross(ka, kc) ||
			    p[0] >= q[2] || q[0] >= p[2] || p[1] >= q[3] ||
			    q[1] >= p[3] || !things_cross(ss, k, a, c, at)) {
				continue;
			}
			tell_cross(ck, ss, k, ac, at);
		}
	}
}

// No graphics of a part's footprint past the outline or in a cutout,
// but of a part rule edge excepts, which stands over the edge: one
// fault a part.  (A designator is held to the edge rule, a text
// statement's writing to the board, above.)
static void check_ink_edge(struct check *ck, const struct pcb_strokes *ss,
			   const struct ink *k)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		for (size_t i = k->first[q];
		     edges_known(ck) && own_part(ck, q) &&
		     !is_except(ck, ck->b.part[q].name) && i != (size_t)-1;
		     i = k->next[i]) {
			const struct pcb_stroke *t = &ss->s[i];
			const double seg[4] = { t->x0, t->y0, t->x1, t->y1 };
			const double *o = ck->b.board;
			char msg[MSG_LEN];
			double at[2];
			int out = 0;

			if (pcb_edge_dist(&ck->b, 0, seg, t->w / 2, at) >=
			    -SLACK) {
				continue;
			}
			out = fmin(t->x0, t->x1) - (t->w / 2) < o[0] - SLACK ||
			      fmax(t->x0, t->x1) + (t->w / 2) > o[2] + SLACK ||
			      fmin(t->y0, t->y1) - (t->w / 2) < o[1] - SLACK ||
			      fmax(t->y0, t->y1) + (t->w / 2) > o[3] + SLACK;
			(void)snprintf(msg, sizeof msg,
				       "the silkscreen graphics of %s run %s",
				       label(ck, &ck->b.part[q]),
				       out ? "past the board's outline" :
					     "into a cutout");
			fault(ck, msg, at[0], at[1]);
			break;
		}
	}
}

// The silkscreen against the openings of the mask: one fault a part.
static void check_silk(struct check *ck)
{
	struct pcb_strokes ss = pcb_silk(&ck->b);
	const struct pcb_stroke *s = ss.s;
	size_t off = (size_t)-1;

	struct ink k = ink_of(ck, &ss);

	check_refs(ck, &ss);
	check_shrunk(ck, &ss);
	check_ref_edge(ck, &ss);
	check_ink(ck, &ss, &k);
	check_ink_edge(ck, &ss, &k);
	free_ink(&k);
	for (size_t i = 0; i < ss.n; i++) {
		const double seg[4] = { s[i].x0, s[i].y0, s[i].x1, s[i].y1 };

		// A text statement's on the board, off its cutouts: once.
		if (!ck->group && s[i].part >= ck->b.npart && s[i].part != off &&
		    pcb_edge_dist(&ck->b, 0, seg, s[i].w / 2, NULL) < 0) {
			char msg[MSG_LEN];

			(void)snprintf(msg, sizeof msg,
				       "the silkscreen of %s is off the board "
				       "or over a cutout",
				       silk_of(ck, &s[i]));
			fault(ck, msg, s[i].x0, s[i].y0);
			off = s[i].part;
		}
		if (silk_over_pad(ck, &ss, i)) {
			while (i + 1 < ss.n && s[i + 1].part == s[i].part) {
				i++;
			}
		}
	}
	free(ss.s);
	free(ss.t);
}

// Whether pieces i and j of copper are two pads of one pin of one part
// (a tab and a lead of one number), which join inside the part
// (pcbfp(5)).
static int one_pin(const struct check *ck, size_t i, size_t j)
{
	const struct pcb_piece *a = &ck->items[i];
	const struct pcb_piece *b = &ck->items[j];
	const struct fp *f = NULL;

	if (a->part < 0 || a->part != b->part || a->pad < 0 || b->pad < 0 ||
	    a->pad == b->pad || a->via || b->via) {
		return 0;
	}
	f = ck->b.part[a->part].fp;
	return !strcmp(f->pad[a->pad].name, f->pad[b->pad].name);
}

// Joins pieces i and j of copper that touch; tells them if they are of
// two nets and nearer than the clearance.
static void pair_gap(struct check *ck, size_t i, size_t j)
{
	const struct pcb_piece *a = &ck->items[i];
	const struct pcb_piece *b = &ck->items[j];
	double g = NAN;

	if (!pcb_same_layer(a, b)) {
		return;
	}
	g = pcb_gap(a, b);
	if (g <= TOUCH) {
		ck->up[find(ck, i)] = find(ck, j);
	} else if (a->net != b->net && g < ck->b.clearance - SLACK &&
		   (own_piece(ck, a) || own_piece(ck, b))) {
		char msg[MSG_LEN];

		(void)snprintf(msg, sizeof msg, "%s and %s are %.3f mm apart",
			       a->what, b->what, g);
		fault(ck, msg, (a->ax + b->ax) / 2, (a->ay + b->ay) / 2);
	}
}

// Whether piece a of copper stands in region r, as it is cut round the
// regions before it (pcb_region_holds): a pad's middle, an end of a
// track, or a via or hole whole.
static int in_region(const struct check *ck, const struct pcb_piece *a,
		     const struct pcb_region *r)
{
	double g = a->rect ? 0 : a->r - SLACK;

	if (a->rect || a->layer < 0) {
		return pcb_region_holds(&ck->b, r, (a->ax + a->bx) / 2,
					(a->ay + a->by) / 2, g);
	}
	return pcb_region_holds(&ck->b, r, a->ax, a->ay, 0) ||
	       pcb_region_holds(&ck->b, r, a->bx, a->by, 0);
}

// Joins piece i of copper to the regions of the planes it joins (their
// nodes from base): of its net, a hole or a via that stands in the
// region, or a pad or track in it on its layer; but a pad the plane
// relieves joins it by its neck alone.
static void join_planes(struct check *ck, size_t i, size_t base)
{
	const struct pcb_piece *a = &ck->items[i];

	for (size_t l = 0; l < ck->b.nregion; l++) {
		const struct pcb_region *r = &ck->b.region[l];

		if (a->net >= 0 && r->net == a->net && !r->area &&
		    (a->layer < 0 || a->layer == r->layer) &&
		    in_region(ck, a, r) &&
		    !(a->part >= 0 &&
		      pcb_relieved(&ck->b, (size_t)a->part, (size_t)a->pad))) {
			ck->up[find(ck, i)] = find(ck, base + l);
		}
	}
}

// Joins the copper of the net of area r, laid as a, that stands on one
// piece of it (its nodes from base): a pad by its middle, a via or hole
// by its center, a track by either end; and notes each piece dropped,
// which holds no pad, hole or via of the net, at a corner of it.
static void join_area(struct check *ck, const struct pcb_region *r,
		      const struct pcb_area *a, size_t base)
{
	for (size_t i = 0; i < ck->nitems; i++) {
		const struct pcb_piece *it = &ck->items[i];
		long p = -1;
		long q = -1;

		if (it->net != r->net || r->net < 0 ||
		    (it->layer >= 0 && it->layer != r->layer)) {
			continue;
		}
		if (!it->rect && it->layer >= 0) {
			p = pg_piece_at(&a->cut, it->ax, it->ay);
			q = pg_piece_at(&a->cut, it->bx, it->by);
		} else {
			p = pg_piece_at(&a->cut, (it->ax + it->bx) / 2,
					(it->ay + it->by) / 2);
		}
		if (p >= 0) {
			ck->up[find(ck, i)] = find(ck, base + (size_t)p);
		}
		if (q >= 0) {
			ck->up[find(ck, i)] = find(ck, base + (size_t)q);
		}
	}
	for (size_t k = 0; k < a->cut.n; k++) {
		const struct pg_ring *g = &a->cut.r[k];

		if (!g->hole && !a->kept[g->piece] && own_net(ck, r->net)) {
			tell(ck, "%s:%d: note: %s: a piece of it at %.3f %.3f "
			       "holds no pad of its net, and is dropped\n",
			       ck->b.file, r->line, r->by,
			       (double)g->p[0].x * PG_UNIT,
			       (double)g->p[0].y * PG_UNIT);
		}
	}
}

// Joins the copper each area joins, its nodes after those of ck->up
// so far, n of them.
static void join_areas(struct check *ck, size_t n)
{
	struct pcb_area *a = pcb_areas(&ck->b, 0);

	for (size_t l = 0; l < ck->b.nregion; l++) {
		const struct pcb_region *r = &ck->b.region[l];

		if (!r->area) {
			continue;
		}
		ck->up = pcb_grow(ck->up, n + a[l].cut.npiece + 1,
				  sizeof *ck->up);
		for (size_t k = n; k <= n + a[l].cut.npiece; k++) {
			ck->up[k] = k;
		}
		join_area(ck, r, &a[l], n);
		n += a[l].cut.npiece + 1;
	}
	pcb_free_areas(&ck->b, a);
}

// A via of a plane's net that no copper joins to a region of the plane:
// it stands in none, and no track leads from it to one.
static void lost_vias(struct check *ck, size_t base)
{
	for (size_t i = 0; i < ck->nitems; i++) {
		const struct pcb_piece *a = &ck->items[i];
		char msg[MSG_LEN];
		int in = 0;

		if (!a->via || ck->b.net[a->net].plane < 0 || !own_piece(ck, a)) {
			continue;
		}
		for (size_t l = 0; !in && l < ck->b.nregion; l++) {
			in = ck->b.region[l].net == a->net &&
			     find(ck, i) == find(ck, base + l);
		}
		if (!in) {
			(void)snprintf(msg, sizeof msg,
				       "a via of %s stands in no region of "
				       "its plane, and no track joins it to "
				       "one",
				       ck->b.net[a->net].name);
			fault(ck, msg, a->ax, a->ay);
		}
	}
}

// The net of on statement st: of on LAYER NET the net named, of on
// LAYER PIN PIN the first pin's; -1 for none.
static int on_net(const struct pcb *b, const struct pcb_stmt *st)
{
	struct pcb_end p = { 0, 0 };

	if (st->n == 4 && pcb_pin(b, st->w[2], &p)) {
		return pcb_net_of(b, p.part, p.pad);
	}
	for (size_t k = 0; st->n == 3 && k < b->nnet; k++) {
		if (!strcmp(b->net[k].name, st->w[2])) {
			return (int)k;
		}
	}
	return -1;
}

// The on statements kept: no track of the net of on LAYER NET on
// another layer, but the neck of a pad's via; and a track on LAYER
// between the two pins of on LAYER PIN PIN.
static void check_on(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		int ly = st->n > 2 ? pcb_layer(b, st->w[1]) : -1;
		struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
		char *k[2] = { NULL, NULL };
		char msg[LONG_MSG_LEN];
		int made = 0;

		if (strcmp(st->w[0], "on") != 0 || ly < 0) {
			continue;
		}
		if (ck->group && !stmt_here(ck, st, on_net(b, st))) {
			continue;
		}
		if (st->n == 4 && pcb_pin(b, st->w[2], &p[0]) &&
		    pcb_pin(b, st->w[3], &p[1])) {
			k[0] = pcb_pad_key(b, p[0].part, p[0].pad);
			k[1] = pcb_pad_key(b, p[1].part, p[1].pad);
		}
		for (size_t i = 0; i < b->ntrack; i++) {
			const struct pcb_track *t = &b->track_[i];
			const struct pcb_link *l =
				t->link >= 0 ? &b->link[t->link] : NULL;

			if (!l || !strcmp(l->b, "via") || !t->n) {
				continue;
			}
			// Either way round: the pad with no via of its own
			// is joined to the other's.
			if (k[0] &&
			    ((!strcmp(l->a, k[0]) && !strcmp(l->b, k[1])) ||
			     (!strcmp(l->a, k[1]) && !strcmp(l->b, k[0])))) {
				made = made || t->layer == ly;
			}
			if (st->n == 3 && t->layer != ly &&
			    !strcmp(b->net[t->net].name, st->w[2])) {
				(void)snprintf(msg, sizeof msg,
					       "a track of %.200s runs on %s "
					       "where line %d (%.300s) says %s",
					       st->w[2], b->layer[t->layer].name,
					       st->line, "on LAYER NET",
					       st->w[1]);
				fault(ck, msg, t->xy[0], t->xy[1]);
				break;
			}
		}
		if (k[0] && !made) {
			struct pcb_spot sp;

			pcb_spot(b, &b->part[p[0].part], p[0].pad, &sp);
			(void)snprintf(msg, sizeof msg,
				       "line %d: no track on %s joins %.300s "
				       "to %.300s",
				       st->line, st->w[1], st->w[2], st->w[3]);
			fault(ck, msg, sp.x, sp.y);
		}
		free(k[0]);
		free(k[1]);
	}
}

// Whether track u of the lock is run r, layer and points, within ON.
static int run_is(const struct pcb_track *u, const struct pcb_trackrun *r,
		  double at[2])
{
	size_t n = u->n < r->n ? u->n : r->n;

	at[0] = r->xy[0];
	at[1] = r->xy[1];
	for (size_t j = 0; j < n; j++) {
		if (hypot(u->xy[2 * j] - r->xy[2 * j],
			  u->xy[(2 * j) + 1] - r->xy[(2 * j) + 1]) > ON) {
			at[0] = r->xy[2 * j];
			at[1] = r->xy[(2 * j) + 1];
			return 0;
		}
	}
	return u->layer == r->layer && u->n == r->n;
}

// Whether the copper of connection l is the runs of a track statement,
// nrun of them at run, of width w: its tracks the runs in order, its
// vias at their joints; the first point that differs goes to at.
static int link_is(const struct pcb *b, long l, const struct pcb_trackrun *run,
		   size_t nrun, double w, double at[2])
{
	size_t r = 0;
	size_t v = 0;

	at[0] = run[0].xy[0];
	at[1] = run[0].xy[1];
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *u = &b->track_[i];

		if (u->link != l) {
			continue;
		}
		if (r >= nrun || fabs(u->w - w) > ON ||
		    !run_is(u, &run[r], at)) {
			return 0;
		}
		r++;
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *u = &b->via[i];
		int joint = 0;

		if (u->link != l) {
			continue;
		}
		for (size_t k = 0; k + 1 < nrun; k++) {
			const double *e = &run[k].xy[(2 * run[k].n) - 2];

			joint = joint || hypot(u->x - e[0], u->y - e[1]) <= ON;
		}
		if (!joint) {
			at[0] = u->x;
			at[1] = u->y;
			return 0;
		}
		v++;
	}
	return r == nrun && v + 1 == nrun;
}

// The track statements (pcb(5)): each a connection of the lock between
// its two pins whose copper is exactly what it says, else a fault: none
// joins them, or it is changed.  One whose parts have no place is told
// by them.
static void check_tracks(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		struct pcb_trackst t;
		struct pcb_trackrun *run = NULL;
		size_t nrun = 0;
		char why[LONG_MSG_LEN / 2];
		char msg[LONG_MSG_LEN];
		char *k[2] = { NULL, NULL };
		long l = -1;
		double at[2] = { 0, 0 };

		if (!pcb_trackst(b, st, &t, NULL, 0)) {
			continue; // Told by the reader.
		}
		if (!b->part[t.pin[0].part].placed ||
		    !b->part[t.pin[1].part].placed ||
		    !b->part[t.part].placed || !stmt_here(ck, st, t.net)) {
			pcb_free_trackst(&t);
			continue;
		}
		run = pcb_alloc((t.n + 1) * sizeof *run);
		if (!pcb_trackst_runs(b, &t, run, &nrun, why, sizeof why)) {
			struct pcb_spot sp;

			pcb_spot(b, &b->part[t.pin[0].part], t.pin[0].pad, &sp);
			(void)snprintf(msg, sizeof msg, "line %d: %s", st->line,
				       why);
			fault(ck, msg, sp.x, sp.y);
			free(run);
			pcb_free_trackst(&t);
			continue;
		}
		k[0] = pcb_pad_key(b, t.pin[0].part, t.pin[0].pad);
		k[1] = pcb_pad_key(b, t.pin[1].part, t.pin[1].pad);
		for (size_t i = 0; l < 0 && i < b->nlink; i++) {
			const struct pcb_link *c = &b->link[i];

			if (c->net == t.net && !c->tee &&
			    ((!strcmp(c->a, k[0]) && !strcmp(c->b, k[1])) ||
			     (!strcmp(c->a, k[1]) && !strcmp(c->b, k[0])))) {
				l = (long)i;
			}
		}
		if (l < 0) {
			(void)snprintf(msg, sizeof msg,
				       "line %d: no track joins %.300s to "
				       "%.300s as its track statement says",
				       st->line, st->w[1], st->w[2]);
			fault(ck, msg, run[0].xy[0], run[0].xy[1]);
		} else if (!link_is(b, l, run, nrun,
				    pcb_link_width(b, t.net, k[0], k[1]), at)) {
			(void)snprintf(msg, sizeof msg,
				       "line %d: the track of %.300s to %.300s "
				       "is not as its track statement says",
				       st->line, st->w[1], st->w[2]);
			fault(ck, msg, at[0], at[1]);
		}
		for (size_t r = 0; r < nrun; r++) {
			free(run[r].xy);
		}
		free(run);
		free(k[0]);
		free(k[1]);
		pcb_free_trackst(&t);
	}
}

// Piece a of copper against the edge: the outline and the cutouts, but
// for the parts it excepts.
static void edge_gap(struct check *ck, const struct pcb_piece *a)
{
	const double seg[4] = { a->ax, a->ay, a->bx, a->by };
	char msg[MSG_LEN];
	double at[2];
	double d = NAN;

	if ((a->layer < 0 && !(a->r > 0)) || !edges_known(ck) ||
	    !own_piece(ck, a) ||
	    (a->part >= 0 && is_except(ck, ck->b.part[a->part].name))) {
		return;
	}
	d = pcb_edge_dist(&ck->b, a->rect, seg, a->rect ? 0 : a->r, at);
	if (d < -SLACK) {
		(void)snprintf(msg, sizeof msg, "%s runs past the edge",
			       a->what);
		fault(ck, msg, at[0], at[1]);
	} else if (d < ck->b.edge - SLACK) {
		(void)snprintf(msg, sizeof msg,
			       "%s is nearer the edge than %.3f mm", a->what,
			       ck->b.edge);
		fault(ck, msg, at[0], at[1]);
	}
}

// Whether item i counts for the pieces of net k: a pad, track or via of
// it.
static int of_net(const struct check *ck, size_t i, size_t k)
{
	const struct pcb_piece *it = &ck->items[i];

	return it->net == (int)k && it->rect + (it->r > 0) != 0;
}

// Each net one piece, else each piece apart from its largest (of the
// most items, the first on a tie) told by its first copper; a net that
// waits whole for parts not placed (of no plane) may be in pieces.
static void check_pieces(struct check *ck)
{
	size_t *size = NULL;
	size_t nroot = 0;

	for (size_t i = 0; i < ck->nitems; i++) {
		size_t r = find(ck, i);

		nroot = r >= nroot ? r + 1 : nroot;
	}
	size = pcb_alloc((nroot + 1) * sizeof *size);
	for (size_t i = 0; i < ck->nitems; i++) {
		if (ck->items[i].net >= 0 &&
		    of_net(ck, i, (size_t)ck->items[i].net)) {
			size[find(ck, i)]++;
		}
	}
	for (size_t k = 0; k < ck->b.nnet; k++) {
		size_t root = (size_t)-1;

		if ((ck->b.net[k].waits && ck->b.net[k].plane < 0) ||
		    !own_net(ck, (int)k)) {
			continue;
		}
		for (size_t i = 0; i < ck->nitems; i++) {
			if (of_net(ck, i, k) &&
			    (root == (size_t)-1 ||
			     size[find(ck, i)] > size[root])) {
				root = find(ck, i);
			}
		}
		// Each piece apart, by its first copper: a size of none marks
		// a piece told.
		for (size_t i = 0; root != (size_t)-1 && i < ck->nitems; i++) {
			const struct pcb_piece *it = &ck->items[i];
			char msg[MSG_LEN];

			if (!of_net(ck, i, k) || find(ck, i) == root ||
			    !size[find(ck, i)]) {
				continue;
			}
			size[find(ck, i)] = 0;
			(void)snprintf(msg, sizeof msg,
				       "%s is not joined to the rest of net %s",
				       it->what, ck->b.net[k].name);
			fault(ck, msg, it->ax, it->ay);
		}
	}
	free(size);
}

// No piece of two nets: the first short told.
static void check_shorts(struct check *ck)
{
	for (size_t i = 0; i < ck->nitems; i++) {
		const struct pcb_piece *a = &ck->items[i];

		for (size_t j = i + 1; j < ck->nitems; j++) {
			const struct pcb_piece *b = &ck->items[j];

			if (a->net != b->net && a->net >= 0 && b->net >= 0 &&
			    (own_piece(ck, a) || own_piece(ck, b)) &&
			    find(ck, i) == find(ck, j)) {
				char msg[MSG_LEN];

				(void)snprintf(msg, sizeof msg,
					       "nets %s and %s are shorted",
					       ck->b.net[a->net].name,
					       ck->b.net[b->net].name);
				fault(ck, msg, a->ax, a->ay);
				return;
			}
		}
	}
}

// Whether regions o and r, of one net on one layer, overlap, as they
// are cut round the regions before them (their cut).
static int regions_meet(const struct check *ck, const struct pcb_region *o,
			const struct pcb_region *r)
{
	struct pg_set both = { NULL, 0, 0 };
	int meet = 0;

	if (o->net != r->net || o->layer != r->layer || o->area || r->area ||
	    o->box[0] >= r->box[2] || r->box[0] >= o->box[2] ||
	    o->box[1] >= r->box[3] || r->box[1] >= o->box[3]) {
		return 0;
	}
	(void)ck;
	both = pg_op(&o->cut, &r->cut, PG_COMMON);
	meet = both.n > 0;
	pg_free(&both);
	return meet;
}

static void check_copper(struct check *ck)
{
	size_t nplane = ck->b.nregion;
	size_t base = ck->nitems;

	// The items, then one node for each region of a plane.
	ck->up = pcb_alloc((ck->nitems + nplane + 1) * sizeof *ck->up);
	for (size_t i = 0; i < ck->nitems + nplane; i++) {
		ck->up[i] = i;
	}
	// The regions of one net on one layer whose copper overlaps are one
	// copper.
	for (size_t i = 0; i < nplane; i++) {
		for (size_t j = 0; j < i; j++) {
			if (regions_meet(ck, &ck->b.region[j],
					 &ck->b.region[i])) {
				ck->up[find(ck, base + i)] =
					find(ck, base + j);
			}
		}
	}
	for (size_t i = 0; i < ck->nitems; i++) {
		for (size_t j = i + 1; j < ck->nitems; j++) {
			pair_gap(ck, i, j);
			if (one_pin(ck, i, j)) {
				ck->up[find(ck, i)] = find(ck, j);
			}
		}
		join_planes(ck, i, base);
		edge_gap(ck, &ck->items[i]);
	}
	join_areas(ck, ck->nitems + nplane);
	lost_vias(ck, base);
	check_pieces(ck);
	check_shorts(ck);
}

// Why a part's lock is stale, from its words now (by) and the lock's
// (was): "nets PAD NET ... by STATEMENT".
static void stale_part(struct check *ck, const struct pcb_part *p,
		       const char *by, const char *was)
{
	const char *a = strstr(by, " by ");
	const char *b = strstr(was, " by ");
	char *x = NULL;
	char *y = NULL;
	char *sx = NULL;
	char *sy = NULL;

	if (!a || !b || strcmp(a, b) != 0) {
		tell(ck, "%s: %s (%s) is placed by a statement since changed\n",
		       ck->b.file, p->name, pcb_ref(p));
		ck->faults = 1;
		return;
	}
	x = pcb_strdup(by);
	y = pcb_strdup(was);
	x[a - by] = 0;
	y[b - was] = 0;
	sx = x + 4;
	sy = y + 4;
	for (char *u = token(&sx, " "), *v = token(&sy, " "); u && v;
	     u = token(&sx, " "), v = token(&sy, " ")) {
		char *nu = token(&sx, " ");
		char *nv = token(&sy, " ");

		if (nu && nv && strcmp(nu, nv) != 0) {
			tell(ck, "%s: %s (%s) was placed with its pad %s on %s, "
			       "now on %s\n",
			       ck->b.file, p->name, pcb_ref(p), u, nv, nu);
			ck->faults = 1;
		}
	}
	free(x);
	free(y);
}

// Each net's copper made by its statements now, for its pads where they
// stand.
static void check_nets(struct check *ck)
{
	for (size_t k = 0; k < ck->b.nnet; k++) {
		char *w = NULL;
		char **pads = NULL;
		size_t n = 0;

		if (!ck->b.netby[k]) {
			continue;
		}
		w = pcb_net_words(&ck->b, k);
		if (strcmp(w, ck->b.netby[k]) != 0) {
			tell(ck, "%s: net %s: its copper was made by statements "
			       "since changed\n",
			       ck->b.file, ck->b.net[k].name);
			ck->faults = 1;
		}
		free(w);
		pads = pcb_net_pads(&ck->b, k, &n);
		for (size_t i = 0; i < ck->b.nnetpad[k]; i++) {
			const char *was = ck->b.netpad[k][i];
			size_t len = strcspn(was, " ");
			int same = 0;

			for (size_t j = 0; !same && j < n; j++) {
				same = !strcmp(pads[j], was);
			}
			for (size_t j = 0; !same && j < n; j++) {
				if (!strncmp(pads[j], was, len) &&
				    pads[j][len] == ' ') {
					tell(ck, "%s: net %s: its copper was made "
					       "for %.*s at%s, now at%s\n",
					       ck->b.file, ck->b.net[k].name,
					       (int)len, was, was + len,
					       pads[j] + len);
					same = 1;
					ck->faults = 1;
				}
			}
			if (!same) {
				tell(ck, "%s: net %s: its copper was made for %s, "
				       "no pad of it now\n",
				       ck->b.file, ck->b.net[k].name, was);
				ck->faults = 1;
			}
		}
		for (size_t j = 0; j < n; j++) {
			free(pads[j]);
		}
		free((void *)pads);
	}
}

// The via gap: each via's ring that far from the edge of every pad of
// its net that is soldered, joined by a neck track, not standing on or
// by the pad; a via may stand in a contact pad.
static void check_viagap(struct check *ck)
{
	char msg[MSG_LEN];

	for (size_t i = 0; i < ck->nitems; i++) {
		const struct pcb_piece *v = &ck->items[i];

		for (size_t j = 0; v->via && j < ck->nitems; j++) {
			const struct pcb_piece *p = &ck->items[j];
			double g = NAN;

			if (p->part < 0 || p->net != v->net ||
			    (!own_piece(ck, v) && !own_piece(ck, p)) ||
			    !pcb_soldered(&ck->b.part[p->part],
					  (size_t)p->pad)) {
				continue;
			}
			g = pcb_gap(v, p);
			if (g < ck->b.viagap - SLACK) {
				(void)snprintf(
					msg, sizeof msg,
					"a via of %s is %.3f mm from pad %s, "
					"under the via gap %.3f",
					ck->b.net[v->net].name, g,
					pad_name(ck, (size_t)p->part,
						 (size_t)p->pad),
					ck->b.viagap);
				fault(ck, msg, v->ax, v->ay);
			}
		}
	}
}

// The name of drill d, for a fault: its pad, or a via and its net.
static const char *drill_name(struct check *ck, const struct pcb_drill *d)
{
	static char buf[2][NAME_LEN];
	static int n;
	char *s = buf[n++ % 2];

	if (d->via >= 0) {
		(void)snprintf(s, sizeof buf[0], "a via of %s",
			       ck->b.net[ck->b.via[d->via].net].name);
	} else {
		(void)snprintf(s, sizeof buf[0], "pad %s",
			       pad_name(ck, d->q, d->k));
	}
	return s;
}

// Whether drill d is of the block checked alone: its via, or the hole
// of its part.
static int own_drill(const struct check *ck, const struct pcb_drill *d)
{
	if (!ck->group) {
		return 1;
	}
	return d->via >= 0 ? ck->b.via[d->via].link != PCB_FOREIGN :
			     own_part(ck, d->q);
}

// The web of board between two drills, vias and holes of any nets, the
// same net too: no less than rule drillgap.
static void check_drillgap(struct check *ck)
{
	size_t n = 0;
	struct pcb_drill *d = pcb_drills(&ck->b, &n);

	for (size_t i = 0; i < n; i++) {
		for (size_t j = i + 1; j < n; j++) {
			double g = pcb_drill_web(&d[i], &d[j]);
			char msg[MSG_LEN];

			if (g >= ck->b.drillgap - SLACK ||
			    (!own_drill(ck, &d[i]) && !own_drill(ck, &d[j]))) {
				continue;
			}
			(void)snprintf(msg, sizeof msg,
				       "the drills of %s and %s are %.3f mm "
				       "apart, under rule drillgap %.3f",
				       drill_name(ck, &d[i]),
				       drill_name(ck, &d[j]), g,
				       ck->b.drillgap);
			fault(ck, msg, (d[i].x + d[j].x) / 2,
			      (d[i].y + d[j].y) / 2);
		}
	}
	free(d);
}

// The web of solder mask: between two openings of a side, of two nets
// (where none would be a bridge) or of one net but apart (a sliver);
// and between an opening and a via, which the mask covers.
// The mask web between the opening a of pad at, on a side, and those of
// the pads after it.
static void pad_webs(struct check *ck, int side, struct pcb_end at,
		     const double a[4])
{
	int na = pcb_net_of(&ck->b, at.part, at.pad);

	for (size_t r = at.part; r < ck->b.npart; r++) {
		const struct pcb_part *pr = &ck->b.part[r];

		for (size_t m = r == at.part ? at.pad + 1 : 0;
		     pr->placed && pr->fp && m < pr->fp->npad; m++) {
			struct pcb_end to = { r, m };
			char msg[MSG_LEN];
			double c[4];
			double g = NAN;
			int nc = pcb_net_of(&ck->b, r, m);

			if ((!own_part(ck, at.part) && !own_part(ck, r)) ||
			    !pcb_opening(&ck->b, to, side, c)) {
				continue;
			}
			g = pcb_box_gap(a, c);
			if (g >= ck->b.maskweb - SLACK ||
			    (na == nc && na >= 0 && g <= TOUCH)) {
				continue;
			}
			(void)snprintf(msg, sizeof msg,
				       "the mask web between pad %s and pad %s "
				       "is %.3f mm, under %.3f",
				       pad_name(ck, at.part, at.pad),
				       pad_name(ck, r, m), g, ck->b.maskweb);
			fault(ck, msg, (a[0] + c[2]) / 2, (a[1] + c[3]) / 2);
		}
	}
}

// The mask web between the opening a of pad at, soldered, and the vias,
// which are tented: from the box of the opening to the disk of each
// via's ring (pcb_box_disk_gap), as pcbroute(1) keeps it.
static void via_webs(struct check *ck, struct pcb_end at, const double a[4])
{
	for (size_t i = 0;
	     pcb_soldered(&ck->b.part[at.part], at.pad) && i < ck->b.nvia;
	     i++) {
		const struct pcb_via *v = &ck->b.via[i];
		// The ring a disk, as the router takes it.
		double g = pcb_box_disk_gap(a, v->x, v->y, v->dia / 2);

		if (g < ck->b.maskweb - SLACK &&
		    (own_part(ck, at.part) || !ck->group ||
		     v->link != PCB_FOREIGN)) {
			char msg[MSG_LEN];

			(void)snprintf(msg, sizeof msg,
				       "the mask web between pad %s and a via "
				       "of %s is %.3f mm, under %.3f",
				       pad_name(ck, at.part, at.pad),
				       ck->b.net[v->net].name, g,
				       ck->b.maskweb);
			fault(ck, msg, v->x, v->y);
		}
	}
}

static void check_maskweb(struct check *ck)
{
	for (int side = 0; side < 2; side++) {
		for (size_t q = 0; q < ck->b.npart; q++) {
			const struct pcb_part *p = &ck->b.part[q];

			for (size_t k = 0;
			     p->placed && p->fp && k < p->fp->npad; k++) {
				struct pcb_end at = { q, k };
				double a[4];

				if (!pcb_opening(&ck->b, at, side, a)) {
					continue;
				}
				pad_webs(ck, side, at, a);
				via_webs(ck, at, a);
			}
		}
	}
}

// The heat of soldering: a small part of two pins with one pad on a
// plane's net and the other not must join the plane by a neck no wider
// than the copper of its other pad (pcb_neck_width), and no via by it,
// so both pads heat alike.
// Pad at of a small part of two pins, on the plane net n, whose other
// pad is on no plane: no via by it, and no track wider than its neck.
static void thermal_pad(struct check *ck, struct pcb_end at, int n)
{
	const struct pcb_piece *pad = NULL;
	double neck = pcb_neck_width(&ck->b, at.part, at.pad, n);

	for (size_t i = 0; i < ck->nitems && !pad; i++) {
		if (ck->items[i].part == (long)at.part &&
		    ck->items[i].pad == (long)at.pad) {
			pad = &ck->items[i];
		}
	}
	for (size_t i = 0; pad && i < ck->nitems; i++) {
		const struct pcb_piece *t = &ck->items[i];
		const char *why = NULL;
		double g = NAN;

		if (t->net != n || t->part >= 0) {
			continue;
		}
		g = pcb_gap(t, pad);
		if (t->via && g < ck->b.viagap - SLACK) {
			why = "a via by it";
		} else if (!t->via && pcb_same_layer(t, pad) && g <= TOUCH &&
			   2 * t->r > neck + SLACK) {
			why = "a track wider than a neck";
		}
		if (why) {
			char msg[MSG_LEN];

			(void)snprintf(
				msg, sizeof msg,
				"thermal imbalance: pad %s joins the "
				"plane %s with %s, but pad %s by a track",
				pad_name(ck, at.part, at.pad),
				ck->b.net[n].name, why,
				pad_name(ck, at.part, 1 - at.pad));
			fault(ck, msg, pad->ax, pad->ay);
		}
	}
}

static void check_thermal(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		int n0 = 0;
		int n1 = 0;

		if (!p->placed || !pcb_small_two_pin(p) || !own_part(ck, q)) {
			continue;
		}
		n0 = pcb_net_of(&ck->b, q, 0);
		n1 = pcb_net_of(&ck->b, q, 1);
		for (size_t k = 0; k < 2; k++) {
			int n = k ? n1 : n0;
			int o = k ? n0 : n1;
			struct pcb_end at = { q, k };

			if (n < 0 || ck->b.net[n].plane < 0 ||
			    (o >= 0 && ck->b.net[o].plane >= 0)) {
				continue;
			}
			thermal_pad(ck, at, n);
		}
	}
}

// An end of a track: its net, its layer and its point.
struct track_end {
	int net;
	int layer;
	struct pcb_pt p;
};

// Whether the end te is on the copper of net n's connection between the
// pads of keys k[0] and k[1], on its layer.
static int on_link(const struct pcb *b, const struct track_end *te,
		   char *const k[2])
{
	for (size_t j = 0; j < b->ntrack; j++) {
		const struct pcb_track *t = &b->track_[j];
		const struct pcb_link *l = t->link >= 0 ? &b->link[t->link] :
							  NULL;

		if (t->net != te->net || t->layer != te->layer || !l ||
		    !((!strcmp(l->a, k[0]) && !strcmp(l->b, k[1])) ||
		      (!strcmp(l->a, k[1]) && !strcmp(l->b, k[0])))) {
			continue;
		}
		for (size_t e = 1; e < t->n; e++) {
			struct pcb_seg s = {
				{ t->xy[(2 * e) - 2], t->xy[(2 * e) - 1] },
				{ t->xy[2 * e], t->xy[(2 * e) + 1] }
			};

			if (pcb_seg_dist(te->p, s) < ON) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the end te is on the copper between the two last pins of a
// fork statement of its net (fork NET PIN to PIN PIN), on its layer:
// where the fork's first pin is fed.
static int on_fork(const struct check *ck, const struct track_end *te)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
		char *k[2] = { NULL, NULL };
		int on = 0;

		if (strcmp(st->w[0], "fork") != 0 || st->n != FORK_WORDS ||
		    strcmp(st->w[1], b->net[te->net].name) != 0 ||
		    !pcb_pin(b, st->w[FORK_WORDS - 2], &p[0]) ||
		    !pcb_pin(b, st->w[FORK_WORDS - 1], &p[1])) {
			continue;
		}
		k[0] = pcb_pad_key(b, p[0].part, p[0].pad);
		k[1] = pcb_pad_key(b, p[1].part, p[1].pad);
		on = on_link(b, te, k);
		free(k[0]);
		free(k[1]);
		if (on) {
			return 1;
		}
	}
	return 0;
}

// Whether the end te is at the center of a pad of its net on its layer,
// or of a long pad on the line between its ends.
static int on_pad(const struct pcb *b, const struct track_end *te)
{
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_spot s;
			double p[2][2];
			int np = 0;

			pcb_spot(b, pt, k, &s);
			if (pcb_net_of(b, q, k) != te->net ||
			    (s.layer >= 0 && s.layer != te->layer)) {
				continue;
			}
			np = pcb_pad_ends(&s, p);
			if (hypot(s.x - te->p.x, s.y - te->p.y) < ON) {
				return 1;
			}
			// A long pad: any point of the line between its ends.
			if (np == 2) {
				struct pcb_seg line = { { p[0][0], p[0][1] },
							{ p[1][0], p[1][1] } };

				if (pcb_seg_dist(te->p, line) < ON) {
					return 1;
				}
			}
		}
	}
	return 0;
}

// Whether the end te is on a track of its net, on its layer, of another
// connection than l.
static int on_other(const struct pcb *b, const struct track_end *te, size_t l)
{
	for (size_t j = 0; j < b->ntrack; j++) {
		const struct pcb_track *t = &b->track_[j];

		if (t->net != te->net || t->layer != te->layer ||
		    t->link == (int)l) {
			continue;
		}
		for (size_t e = 1; e < t->n; e++) {
			struct pcb_seg s = {
				{ t->xy[(2 * e) - 2], t->xy[(2 * e) - 1] },
				{ t->xy[2 * e], t->xy[(2 * e) + 1] }
			};

			if (pcb_seg_dist(te->p, s) < ON) {
				return 1;
			}
		}
	}
	return 0;
}

// Whether the end te is at the point of a tee of its net (link NET PAD
// PAD W at X Y), on a track of its net of another connection, on its
// layer.
static int on_tee(const struct pcb *b, const struct track_end *te)
{
	for (size_t l = 0; l < b->nlink; l++) {
		const struct pcb_link *k = &b->link[l];

		if (k->net == te->net && k->tee &&
		    hypot(k->at.x - te->p.x, k->at.y - te->p.y) < ON &&
		    on_other(b, te, l)) {
			return 1;
		}
	}
	return 0;
}

// Whether the end te of a track is in a piece of a zone of its net on
// its layer, as laid: a track cut where it would double its zone
// (pcb_track_zoned) ends there.
static int in_zone(const struct check *ck, const struct track_end *te)
{
	const struct pcb *b = &ck->b;

	for (size_t l = 0; ck->areas && l < b->nregion; l++) {
		long p = b->region[l].net == te->net &&
				 b->region[l].layer == te->layer &&
				 ck->areas[l].kept && pcb_zone_here(b, l) ?
			 pg_piece_at(&ck->areas[l].cut, te->p.x, te->p.y) :
			 -1;

		if (p >= 0 && ck->areas[l].kept[p]) {
			return 1;
		}
	}
	return 0;
}

// Whether the end te of a track ends where a route may: in its own plane
// on the plane's layer (a neck) or a zone of its net there, at a via of its net, on a pad
// (on_pad), on a fork (on_fork), or at a tee (on_tee).
static int end_ok(const struct check *ck, const struct track_end *te)
{
	const struct pcb *b = &ck->b;

	if (pcb_region_at(b, te->net, te->layer, te->p.x, te->p.y, 0) ||
	    in_zone(ck, te)) {
		return 1;
	}
	for (size_t v = 0; v < b->nvia; v++) {
		if (b->via[v].net == te->net &&
		    hypot(b->via[v].x - te->p.x, b->via[v].y - te->p.y) < ON) {
			return 1;
		}
	}
	return on_pad(b, te) || on_fork(ck, te) || on_tee(b, te);
}

// Each track ends at the center of a pad of its net on its layer (of a
// long pad, on the line between its ends), or at a via of its net, or
// in its own plane on the plane's layer (a neck), or on the copper
// between the two last pins of a fork of its net, or at the point of a
// tee on another track of its net: a route never ends on the side of a
// pad, or in the middle of another track but a fork's or a tee's.
static void check_ends(struct check *ck)
{
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];

		for (size_t e = 0; e < 2 && t->n > 0 && own_track(ck, t); e++) {
			const double *xy = t->xy + (e ? (2 * t->n) - 2 : 0);
			struct track_end te = { t->net,
						t->layer,
						{ xy[0], xy[1] } };

			if (!end_ok(ck, &te)) {
				char msg[MSG_LEN];

				(void)snprintf(msg, sizeof msg,
					       "a track of %s ends off a pad's "
					       "center or line and off a via",
					       ck->b.net[t->net].name);
				fault(ck, msg, xy[0], xy[1]);
			}
		}
	}
}

// The item of pad at, or nitems.
static size_t pad_item(const struct check *ck, struct pcb_end at)
{
	for (size_t i = 0; i < ck->nitems; i++) {
		if (ck->items[i].part == (long)at.part &&
		    ck->items[i].pad == (long)at.pad) {
			return i;
		}
	}
	return ck->nitems;
}

// The pad of net n that key (PART.PAD) names, to *at; 0 if none.
static int link_pad(const struct check *ck, int n, const char *key,
		    struct pcb_end *at)
{
	for (size_t j = 0; j < ck->b.net[n].nend; j++) {
		const struct pcb_end *e = &ck->b.net[n].end[j];
		char *s = pcb_pad_key(&ck->b, e->part, e->pad);
		int same = !strcmp(s, key);

		free(s);
		if (same) {
			*at = *e;
			return 1;
		}
	}
	return 0;
}

// Of a block checked alone, whose nets to other blocks are in pieces
// till the round round it joins them: each connection of its section
// between two pads joins them.
static void check_links(struct check *ck)
{
	for (size_t l = 0; ck->group && l < ck->b.nlink; l++) {
		const struct pcb_link *k = &ck->b.link[l];
		struct pcb_end e[2];
		size_t ab[2];
		char msg[LONG_MSG_LEN];

		if (k->net < 0 || own_net(ck, k->net) ||
		    !link_pad(ck, k->net, k->a, &e[0]) ||
		    !link_pad(ck, k->net, k->b, &e[1])) {
			continue;
		}
		ab[0] = pad_item(ck, e[0]);
		ab[1] = pad_item(ck, e[1]);
		if (ab[0] == ck->nitems || ab[1] == ck->nitems ||
		    find(ck, ab[0]) == find(ck, ab[1])) {
			continue;
		}
		(void)snprintf(msg, sizeof msg,
			       "net %s: no copper joins pad %s to pad %s",
			       ck->b.net[k->net].name,
			       pad_name(ck, e[0].part, e[0].pad),
			       pad_name(ck, e[1].part, e[1].pad));
		fault(ck, msg, ck->items[ab[0]].ax, ck->items[ab[0]].ay);
	}
}

// Whether two pads are the same.
static int same_pad(struct pcb_end a, struct pcb_end b)
{
	return a.part == b.part && a.pad == b.pad;
}

// Whether a statement width PIN PIN W names the pads ab, either way.
static int stated(const struct check *ck, const struct pcb_end ab[2])
{
	for (size_t s = 0; s < ck->b.nstmt; s++) {
		const struct pcb_stmt *st = &ck->b.stmt[s];
		struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };

		if (!strcmp(st->w[0], "width") && st->n == 4 &&
		    pcb_pin(&ck->b, st->w[1], &p[0]) &&
		    pcb_pin(&ck->b, st->w[2], &p[1]) &&
		    ((same_pad(p[0], ab[0]) && same_pad(p[1], ab[1])) ||
		     (same_pad(p[0], ab[1]) && same_pad(p[1], ab[0])))) {
			return 1;
		}
	}
	return 0;
}

// Room for a search of the copper: of each item, the one it was reached
// from, and the queue.
struct search {
	size_t *from;
	size_t *queue;
};

// Searches the copper from item ab[0] to item ab[1] by the fewest
// pieces, of its net, each touching the one before, into sr; returns
// whether it reached ab[1].
static int search_path(const struct check *ck, const size_t ab[2],
		       struct search *sr)
{
	size_t a = ab[0];
	size_t head = 0;
	size_t tail = 0;

	for (size_t i = 0; i < ck->nitems; i++) {
		sr->from[i] = ck->nitems;
	}
	sr->from[a] = a;
	sr->queue[tail++] = a;
	while (head < tail && sr->from[ab[1]] == ck->nitems) {
		size_t i = sr->queue[head++];

		for (size_t j = 0; j < ck->nitems; j++) {
			if (sr->from[j] == ck->nitems &&
			    ck->items[j].net == ck->items[a].net &&
			    pcb_same_layer(&ck->items[i], &ck->items[j]) &&
			    pcb_gap(&ck->items[i], &ck->items[j]) <= TOUCH) {
				sr->from[j] = i;
				sr->queue[tail++] = j;
			}
		}
	}
	return sr->from[ab[1]] != ck->nitems;
}

// The statement st, width PIN PIN W: the copper from one pin to the
// other no narrower than W.
static void width_stmt(struct check *ck, const struct pcb_stmt *st,
		       struct search *sr)
{
	struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
	size_t ab[2] = { 0, 0 };
	double w = NAN;
	double least = FAR;
	double lx = 0;
	double ly = 0;

	if (strcmp(st->w[0], "width") != 0 || st->n != 4 ||
	    !pcb_pin(&ck->b, st->w[1], &p[0]) ||
	    !pcb_pin(&ck->b, st->w[2], &p[1])) {
		return;
	}
	if (!stmt_here(ck, st, pcb_net_of(&ck->b, p[0].part, p[0].pad))) {
		return;
	}
	w = strtod(st->w[3], NULL);
	ab[0] = pad_item(ck, p[0]);
	ab[1] = pad_item(ck, p[1]);
	if (ab[0] == ck->nitems || ab[1] == ck->nitems ||
	    !search_path(ck, ab, sr)) {
		return; // Not joined: told as such.
	}
	for (size_t at = sr->from[ab[1]]; at != ab[0]; at = sr->from[at]) {
		const struct pcb_piece *t = &ck->items[at];

		// A neck is held to its own width alone (link_width).
		if (t->part < 0 && !t->via && !pcb_is_neck(&ck->b, t->link) &&
		    2 * t->r < least) {
			least = 2 * t->r;
			lx = (t->ax + t->bx) / 2;
			ly = (t->ay + t->by) / 2;
		}
	}
	if (least < w - SLACK) {
		char msg[LONG_MSG_LEN];

		(void)snprintf(msg, sizeof msg,
			       "the copper from pad %s to pad %s is %.3f mm "
			       "wide, narrower than its width %.3f",
			       pad_name(ck, p[0].part, p[0].pad),
			       pad_name(ck, p[1].part, p[1].pad), least, w);
		fault(ck, msg, lx, ly);
	}
}

// Track t of a connection of the lock against its width now: one fault
// a connection, done.
static void link_width(struct check *ck, const struct pcb_track *t, char *done)
{
	const struct pcb_link *l = t->link >= 0 ? &ck->b.link[t->link] : NULL;
	struct pcb_end ab[2] = { { 0, 0 }, { 0, 0 } };
	char msg[LONG_MSG_LEN];
	int neck = 0;
	double w = NAN;

	if (!l || l->net < 0 || done[t->link] || !own_track(ck, t) ||
	    !link_pad(ck, l->net, l->a, &ab[0])) {
		return;
	}
	neck = pcb_is_neck(&ck->b, t->link);
	if (!neck && !link_pad(ck, l->net, l->b, &ab[1])) {
		return;
	}
	// A neck as wide as pcb_neck_width, the copper between two pads
	// as pcb_pads_width, as the router lays them.
	w = neck ? pcb_neck_width(&ck->b, ab[0].part, ab[0].pad, l->net) :
		   pcb_pads_width(&ck->b, l->net, ab[0], l->a, l->b);
	if (t->w >= w - SLACK || (!neck && stated(ck, ab))) {
		return;
	}
	done[t->link] = 1;
	(void)snprintf(msg, sizeof msg,
		       "net %.200s: the copper from pad %s to %s%s is %.3f "
		       "mm wide, narrower than its width %.3f",
		       ck->b.net[l->net].name,
		       pad_name(ck, ab[0].part, ab[0].pad),
		       neck ? "its " : "pad ",
		       neck ? l->b : pad_name(ck, ab[1].part, ab[1].pad), t->w,
		       w);
	fault(ck, msg, t->xy[0], t->xy[1]);
}

// Faults each track on an outer layer that comes into the keep-out of
// a hole of another net (pcbfp(5)), once a track, naming the hole.
static void check_keepouts(struct check *ck)
{
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];

		for (size_t j = 1; own_track(ck, t) && j < t->n; j++) {
			struct pcb_piece p = pcb_seg_piece(&ck->b, t, j);
			char hole[NAME_LEN];
			char msg[MSG_LEN];
			double at[2];

			if (pcb_track_keepout(&ck->b, &p, hole, sizeof hole,
					      at)) {
				(void)snprintf(msg, sizeof msg,
					       "a track of %s runs in the "
					       "keep-out of hole %s",
					       ck->b.net[t->net].name, hole);
				fault(ck, msg, at[0], at[1]);
				break;
			}
		}
	}
}

// Faults each track on the top that runs in a box a statement closes to
// its net (pcb_closed: the strip of a pass statement, the courtyard of
// a part of a clear statement), once, at its point nearest the box,
// naming the statement and its line.
static void check_closed(struct check *ck)
{
	pcb_closed(&ck->b);
	for (size_t i = 0; ck->b.nclosed && i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];
		const struct pcb_closed *c = NULL;
		double at[2];
		char msg[MSG_LEN];

		for (size_t j = 1; !c && own_track(ck, t) && j < t->n; j++) {
			c = pcb_in_closed(&ck->b, t->net, t->layer,
					  &t->xy[(2 * j) - 2], t->w / 2, at);
		}
		if (c) {
			(void)snprintf(msg, sizeof msg,
				       "a track of %s runs where line %d (%s) "
				       "lets none",
				       ck->b.net[t->net].name, c->line, c->by);
			fault(ck, msg, at[0], at[1]);
		}
	}
}

// The width of each connection as stated: between the two pins of each
// width PIN PIN W, the copper from one to the other (the fewest pieces
// that join them) no narrower than W; and each connection of the lock,
// of every net, no narrower than its width now (pcb_link_width), a neck
// to a via or a plane no narrower than pcb_neck_width.  One fault a
// connection: one of a width PIN PIN W is told by the first.
static void check_widths(struct check *ck)
{
	struct search sr = { NULL, NULL };
	char *done = NULL;

	sr.from = pcb_alloc((ck->nitems + 1) * sizeof *sr.from);
	sr.queue = pcb_alloc((ck->nitems + 1) * sizeof *sr.queue);
	for (size_t s = 0; s < ck->b.nstmt; s++) {
		width_stmt(ck, &ck->b.stmt[s], &sr);
	}
	free(sr.from);
	free(sr.queue);
	done = pcb_alloc(ck->b.nlink + 1);
	memset(done, 0, ck->b.nlink + 1);
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		link_width(ck, &ck->b.track_[i], done);
	}
	free(done);
}

// Where box c leaves the board, into at (the middle of its part past
// the edge): 1 past the outline, 2 in a cutout, 0 on the board.  Touching
// the edge is on the board.  With r > 0 the box is of a circle of
// radius r, which a cutout comes into by the circle.
static int box_off(const struct pcb *b, const double c[4], double r,
		   double at[2])
{
	const double *o = b->board;
	double in[4] = { fmax(c[0], o[0]), fmax(c[1], o[1]), fmin(c[2], o[2]),
			 fmin(c[3], o[3]) };

	if (c[0] < o[0] - SLACK || c[1] < o[1] - SLACK ||
	    c[2] > o[2] + SLACK || c[3] > o[3] + SLACK) {
		// The middle of the part outside, or of the box if none is in.
		at[0] = c[0] < o[0] - SLACK   ? (c[0] + fmin(c[2], o[0])) / 2 :
			c[2] > o[2] + SLACK   ? (fmax(c[0], o[2]) + c[2]) / 2 :
						(c[0] + c[2]) / 2;
		at[1] = c[1] < o[1] - SLACK   ? (c[1] + fmin(c[3], o[1])) / 2 :
			c[3] > o[3] + SLACK   ? (fmax(c[1], o[3]) + c[3]) / 2 :
						(c[1] + c[3]) / 2;
		return 1;
	}
	for (size_t k = 0; k < b->ncut; k++) {
		const double *u = b->cut[k];
		double cr = fmin(b->cutr[k], fmin(u[2] - u[0], u[3] - u[1]) / 2);
		const double core[4] = { u[0] + cr, u[1] + cr, u[2] - cr,
					 u[3] - cr };

		// The cutout is its core grown by its corners' radius; a
		// circle is its middle grown by r.
		const double mid[4] = { (c[0] + c[2]) / 2, (c[1] + c[3]) / 2,
					(c[0] + c[2]) / 2, (c[1] + c[3]) / 2 };

		if (r > 0 ? pcb_box_gap(mid, core) < cr + r - SLACK :
			    pcb_box_gap(in, core) < cr - SLACK) {
			at[0] = (fmax(c[0], u[0]) + fmin(c[2], u[2])) / 2;
			at[1] = (fmax(c[1], u[1]) + fmin(c[3], u[3])) / 2;
			return 2;
		}
	}
	return 0;
}

// Each part placed, of either side, whose courtyard, a pad or a hole
// lies past the outline or in a cutout: a fault naming the part and
// what of it, but for the parts rule edge excepts, which may stand over
// the edge (a connector at it).
static void check_outline(struct check *ck)
{
	static const char *const where[] = { "", "past the board's outline",
					     "in a cutout" };

	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		char msg[MSG_LEN];
		char what[NAME_LEN] = "its courtyard";
		double c[4];
		double at[2] = { 0, 0 };
		int off = 0;

		if (!p->placed || !p->fp || is_except(ck, p->name) ||
		    !edges_known(ck) || !own_part(ck, q)) {
			continue;
		}
		for (size_t k = 0; !off && k < pcb_ncourt(p); k++) {
			struct fp_court a = pcb_court_piece(p, k);

			if (a.round) {
				c[0] = a.v[0] - a.v[2];
				c[1] = a.v[1] - a.v[2];
				c[2] = a.v[0] + a.v[2];
				c[3] = a.v[1] + a.v[2];
			} else {
				memcpy(c, a.v, sizeof c);
			}
			off = box_off(&ck->b, c, a.round ? a.v[2] : 0, at);
		}
		for (size_t k = 0; !off && k < p->fp->npad; k++) {
			struct pcb_spot sp;

			pcb_spot(&ck->b, p, k, &sp);
			c[0] = sp.x - (fmax(sp.w, sp.drill) / 2);
			c[1] = sp.y - (fmax(sp.h, sp.drill) / 2);
			c[2] = sp.x + (fmax(sp.w, sp.drill) / 2);
			c[3] = sp.y + (fmax(sp.h, sp.drill) / 2);
			off = box_off(&ck->b, c, 0, at);
			(void)snprintf(what, sizeof what, "its %s %s",
				       sp.layer < 0 ? "hole" : "pad",
				       p->fp->pad[k].name);
		}
		if (off) {
			(void)snprintf(msg, sizeof msg,
				       "%s (%s), on the %s: %s lies %s",
				       p->name, pcb_ref(p),
				       p->bottom ? "bottom" : "top", what,
				       where[off]);
			fault(ck, msg, at[0], at[1]);
		}
	}
}

// Whether section text t places the part named.
static int sec_places(const char *t, const char *name)
{
	size_t n = strlen(name);

	for (const char *l = t; l && *l; l = strchr(l, '\n')) {
		l += *l == '\n';
		if (!strncmp(l, "part ", 5) && !strncmp(l + 5, name, n) &&
		    l[5 + n] == ' ') {
			return 1;
		}
	}
	return 0;
}

// Whether a section of the lock other than the one checked places
// part p: its round, not this one, tells of its place.
static int placed_elsewhere(const struct pcb *b, const struct pcb_part *p)
{
	for (size_t i = 0; i < b->nsec; i++) {
		if (sec_places(b->sec_text[i], p->name)) {
			return 1;
		}
	}
	return 0;
}

// No track of a connection lies on a zone of its own net on its layer:
// the zone joins its copper already, so the track doubles it
// (pcb_track_zoned).
static void check_zoned(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		size_t j = 0;
		const struct pcb_region *z =
			own_track(ck, t) ? pcb_track_zoned(b, ck->areas, t, &j) :
					   NULL;
		char msg[MSG_LEN];

		if (!z) {
			continue;
		}
		(void)snprintf(msg, sizeof msg,
			       "net %s: a track on %s lies on the zone of its "
			       "own net, line %d (%s), which joins it "
			       "already: copper doubled",
			       b->net[t->net].name, b->layer[t->layer].name,
			       z->line, z->by);
		fault(ck, msg, t->xy[(2 * j) - 2], t->xy[(2 * j) - 1]);
	}
}

// Every part placed by a current statement.
static void check_lock(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		// The part of a group placed whole that no statement places
		// is placed by the group's (pcb(5)).
		const struct pcb_stmt *st = pcb_placed_by(&ck->b, q);
		char *by = st ? pcb_by(&ck->b, q, st) : NULL;

		if (!p->fp || !own_part(ck, q)) {
			free(by);
			continue;
		}
		if (!by && !ck->bare) {
			tell(ck, "%s: %s (%s) is placed by no statement\n",
			       ck->b.file, p->name, pcb_ref(p));
			ck->faults = 1;
		} else if ((ck->bare || !p->placed) &&
			   !placed_elsewhere(&ck->b, p)) {
			tell(ck, "%s: %s (%s) has no place: it is not placed, "
			       "and no unplaced statement leaves it off\n",
			       ck->b.file, p->name, pcb_ref(p));
			ck->faults = 1;
		} else if (!ck->bare && strcmp(by, p->by ? p->by : "") != 0) {
			stale_part(ck, p, by, p->by ? p->by : "");
		}
		free(by);
	}
}

// The copper of a net as a graph: the points of its tracks, the centers
// of its pads and vias; joined along the tracks (a track split where a
// point of the net lies on it) and into each pad or via a point lies in.
struct node {
	double x, y;
	long part, pad; // A pad's center, or -1.
	int via;
};

static size_t node_at(struct check *ck, double x, double y, long part, long pad,
		      int via)
{
	for (size_t i = 0; i < ck->nnodes; i++) {
		if (hypot(ck->nodes[i].x - x, ck->nodes[i].y - y) < SLACK &&
		    ck->nodes[i].part == part && ck->nodes[i].pad == pad &&
		    ck->nodes[i].via == via) {
			return i;
		}
	}
	ck->nodes = pcb_grow(ck->nodes, ck->nnodes, sizeof *ck->nodes);
	ck->nodes[ck->nnodes].x = x;
	ck->nodes[ck->nnodes].y = y;
	ck->nodes[ck->nnodes].part = part;
	ck->nodes[ck->nnodes].pad = pad;
	ck->nodes[ck->nnodes].via = via;
	return ck->nnodes++;
}

static void join(struct check *ck, size_t a, size_t b)
{
	ck->edge = pcb_grow(ck->edge, ck->nedges, sizeof *ck->edge);
	ck->elen = pcb_grow(ck->elen, ck->nedges, sizeof *ck->elen);
	ck->edge[ck->nedges][0] = a;
	ck->edge[ck->nedges][1] = b;
	ck->elen[ck->nedges++] = hypot(ck->nodes[a].x - ck->nodes[b].x,
				       ck->nodes[a].y - ck->nodes[b].y);
}

static int by_t(const void *lhs, const void *rhs)
{
	const double *a = lhs;
	const double *b = rhs;

	return (a[0] > b[0]) - (a[0] < b[0]);
}

// The points among the first nodes on the segment a-b of a track of
// width w, in order along it, joined in turn.
static void split_segment(struct check *ck, size_t first, const double *a,
			  const double *b, double w)
{
	double(*on)[2] = pcb_alloc((first + 1) * sizeof *on);
	struct pcb_seg s = { { a[0], a[1] }, { b[0], b[1] } };
	double dx = b[0] - a[0];
	double dy = b[1] - a[1];
	double l = (dx * dx) + (dy * dy);
	size_t m = 0;

	for (size_t k = 0; k < first; k++) {
		const struct node *nd = &ck->nodes[k];
		struct pcb_pt p = { nd->x, nd->y };
		double u = 0;

		if (l > 0) {
			u = (((nd->x - a[0]) * dx) + ((nd->y - a[1]) * dy)) / l;
		}
		if (u >= -TOUCH && u <= 1 + TOUCH &&
		    pcb_seg_dist(p, s) <= w / 2) {
			on[m][0] = u;
			on[m++][1] = (double)k;
		}
	}
	qsort(on, m, sizeof *on, by_t);
	for (size_t k = 1; k < m; k++) {
		join(ck, (size_t)on[k - 1][1], (size_t)on[k][1]);
	}
	free((void *)on);
}

// Joins the pads of net n to the first nodes, the points of its tracks,
// that lie in them, and the pads of one pin to each other.
static void pad_nodes(struct check *ck, int n, size_t first)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot s;
			size_t c = 0;

			if (pcb_net_of(&ck->b, q, k) != n) {
				continue;
			}
			pcb_spot(&ck->b, p, k, &s);
			c = node_at(ck, s.x, s.y, (long)q, (long)k, 0);
			for (size_t i = 0; i < first; i++) {
				if (pcb_spot_dist(&s, ck->nodes[i].x,
						  ck->nodes[i].y) <= SLACK) {
					join(ck, c, i);
				}
			}
			// The pads of one pin join inside the part, by no
			// copper of the board (pcbfp(5)).
			for (size_t i = first; i < c; i++) {
				const struct node *o = &ck->nodes[i];

				if (o->part == (long)q && o->pad >= 0 &&
				    !strcmp(p->fp->pad[o->pad].name,
					    p->fp->pad[k].name)) {
					join(ck, c, i);
					ck->elen[ck->nedges - 1] = 0;
				}
			}
		}
	}
}

// Joins the vias of net n to the first nodes that lie in them.
static void via_nodes(struct check *ck, int n, size_t first)
{
	for (size_t v = 0; v < ck->b.nvia; v++) {
		const struct pcb_via *vi = &ck->b.via[v];
		size_t c = 0;

		if (vi->net != n) {
			continue;
		}
		c = node_at(ck, vi->x, vi->y, -1, -1, 1);
		for (size_t i = 0; i < first; i++) {
			if (hypot(ck->nodes[i].x - vi->x,
				  ck->nodes[i].y - vi->y) <=
			    (vi->dia / 2) + SLACK) {
				join(ck, c, i);
			}
		}
	}
}

static void net_graph(struct check *ck, int n)
{
	size_t first = 0;

	ck->nnodes = ck->nedges = 0;
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];

		for (size_t j = 0; t->net == n && j < t->n; j++) {
			node_at(ck, t->xy[2 * j], t->xy[(2 * j) + 1], -1, -1,
				0);
		}
	}
	// The middle of a plated hole of the net, on every layer, is such a
	// point too: a track across it reaches it, as a lead's track across
	// the hole of another lead of its pin.
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot s;

			if (pcb_net_of(&ck->b, q, k) != n) {
				continue;
			}
			pcb_spot(&ck->b, p, k, &s);
			if (s.layer < 0) {
				(void)node_at(ck, s.x, s.y, -1, -1, 0);
			}
		}
	}
	first = ck->nnodes; // The points of the tracks are the nodes before.
	for (size_t i = 0; i < ck->b.ntrack; i++) {
		const struct pcb_track *t = &ck->b.track_[i];

		for (size_t j = 1; t->net == n && j < t->n; j++) {
			split_segment(ck, first, &t->xy[(2 * j) - 2],
				      &t->xy[2 * j], t->w);
		}
	}
	pad_nodes(ck, n, first);
	via_nodes(ck, n, first);
}

// The nearest node not done of the graph by d, or -1.
static size_t nearest(const struct check *ck, const double *d, const char *done)
{
	size_t u = (size_t)-1;

	for (size_t i = 0; i < ck->nnodes; i++) {
		if (!done[i] && d[i] < NEAR_FAR &&
		    (u == (size_t)-1 || d[i] < d[u])) {
			u = i;
		}
	}
	return u;
}

// Relaxes the edges of node u of the graph, d its distances and prev the
// node before each.
static void relax(const struct check *ck, size_t u, double *d, size_t *prev)
{
	for (size_t e = 0; e < ck->nedges; e++) {
		size_t a = ck->edge[e][0];
		size_t b = ck->edge[e][1];
		size_t v = 0;

		if (a != u && b != u) {
			continue;
		}
		v = a == u ? b : a;
		if (d[u] + ck->elen[e] < d[v]) {
			d[v] = d[u] + ck->elen[e];
			prev[v] = u;
		}
	}
}

// The node of the graph nearest node src, by Dijkstra's method, that is
// a pad of another part than q, or (vias set) a via, or -1; prev the
// node before each.
static size_t nearest_end(const struct check *ck, size_t src, size_t q,
			  int vias, size_t *prev)
{
	double *d = pcb_alloc(ck->nnodes * sizeof *d);
	char *done = pcb_alloc(ck->nnodes);
	size_t goal = (size_t)-1;

	for (size_t i = 0; i < ck->nnodes; i++) {
		d[i] = FAR;
		prev[i] = (size_t)-1;
	}
	d[src] = 0;
	for (;;) {
		size_t u = nearest(ck, d, done);

		if (u == (size_t)-1) {
			break;
		}
		done[u] = 1;
		if (u != src && ((vias && ck->nodes[u].via) ||
				 (ck->nodes[u].part >= 0 &&
				  ck->nodes[u].part != (long)q))) {
			goal = u;
			break;
		}
		relax(ck, u, d, prev);
	}
	free(d);
	free(done);
	return goal;
}

// The node of the graph of pad at, or -1.
static size_t node_of(const struct check *ck, struct pcb_end at)
{
	size_t src = (size_t)-1;

	for (size_t i = 0; i < ck->nnodes; i++) {
		if (ck->nodes[i].part == (long)at.part &&
		    ck->nodes[i].pad == (long)at.pad) {
			src = i;
		}
	}
	return src;
}

// The shortest copper of net n from pad at to the nearest pad of another
// part or via of the net: its points, from the far end to the pad, into
// *path; their number, 0 if there is none.
static size_t reach(struct check *ck, int n, struct pcb_end at, double **path)
{
	size_t *prev = NULL;
	size_t src = (size_t)-1;
	size_t goal = (size_t)-1;
	size_t m = 0;

	net_graph(ck, n);
	src = node_of(ck, at);
	if (src == (size_t)-1) {
		return 0;
	}
	prev = pcb_alloc(ck->nnodes * sizeof *prev);
	goal = nearest_end(ck, src, at.part, 1, prev);
	if (goal != (size_t)-1) {
		*path = pcb_alloc(2 * (ck->nnodes + 1) * sizeof **path);
		for (size_t u = goal; u != (size_t)-1; u = prev[u]) {
			(*path)[2 * m] = ck->nodes[u].x;
			(*path)[(2 * m) + 1] = ck->nodes[u].y;
			m++;
		}
	}
	free(prev);
	return m;
}

// The loop through each part of two pins on two nets: from each pad the
// shortest copper of its net to the nearest pad of another part or via
// (a decoupling capacitor to its pin and its ground via, a feedback
// resistor to the amplifier's two pins), closed straight between those
// ends; its area, by the shoelace.
static void loops(struct check *ck)
{
	for (size_t q = 0; q < ck->b.npart; q++) {
		const struct pcb_part *p = &ck->b.part[q];
		int n0 = 0;
		int n1 = 0;
		double *a = NULL;
		double *b = NULL;
		double area = 0;
		size_t na = 0;
		size_t nb = 0;
		size_t m = 0;

		if (!p->placed || !p->fp || p->fp->npad != 2) {
			continue;
		}
		n0 = pcb_net_of(&ck->b, q, 0);
		n1 = pcb_net_of(&ck->b, q, 1);
		if (n0 < 0 || n1 < 0 || n0 == n1) {
			continue;
		}
		na = reach(ck, n0, (struct pcb_end){ q, 0 }, &a);
		nb = reach(ck, n1, (struct pcb_end){ q, 1 }, &b);
		if (na && nb) {
			// a runs from its far end to pad 0, b from its far end to
			// pad 1: a, then b backward, closes the loop.
			double *v = pcb_alloc(2 * (na + nb) * sizeof *v);

			memcpy(v, a, 2 * na * sizeof *v);
			for (size_t i = 0; i < nb; i++) {
				v[2 * (na + i)] = b[2 * (nb - 1 - i)];
				v[(2 * (na + i)) + 1] =
					b[(2 * (nb - 1 - i)) + 1];
			}
			m = na + nb;
			for (size_t i = 0; i < m; i++) {
				size_t j = (i + 1) % m;

				area += (v[2 * i] * v[(2 * j) + 1]) -
					(v[2 * j] * v[(2 * i) + 1]);
			}
			printf("loop %s %s %s %s %.3f\n", p->name, pcb_ref(p),
			       ck->b.net[n0].name, ck->b.net[n1].name,
			       fabs(area) / 2);
			free(v);
		}
		free(a);
		free(b);
	}
}

// The pin of pad at for a message: PART.NAME (REF pin N) of a part with
// pin names (in-:2,out:6), else PART.N (REF).
static const char *pin_label(struct check *ck, struct pcb_end at)
{
	static char buf[NAME_LEN];
	const struct pcb_part *p = &ck->b.part[at.part];
	const char *num = p->fp->pad[at.pad].name;
	const char *s = p->pins;
	size_t len = strlen(num);

	while (s && *s) {
		const char *c = strchr(s, ':');
		const char *e = strchr(s, ',');

		if (!e) {
			e = s + strlen(s);
		}
		if (c && c < e && (size_t)(e - c - 1) == len &&
		    !strncmp(c + 1, num, len)) {
			(void)snprintf(buf, sizeof buf, "%s.%.*s (%s pin %s)",
				       p->name, (int)(c - s), s, pcb_ref(p),
				       num);
			return buf;
		}
		s = *e ? e + 1 : e;
	}
	return pad_name(ck, at.part, at.pad);
}

// The part whose pad the copper of the supply of dc reaches first from
// its pin, past vias and the pin's own part's pads, or -1.
static long first_part(struct check *ck, const struct pcb_decap *dc)
{
	size_t *prev = NULL;
	size_t src = (size_t)-1;
	size_t goal = (size_t)-1;

	net_graph(ck, dc->net);
	src = node_of(ck, dc->pin);
	if (src == (size_t)-1) {
		return -1;
	}
	prev = pcb_alloc(ck->nnodes * sizeof *prev);
	goal = nearest_end(ck, src, dc->pin.part, 0, prev);
	free(prev);
	return goal == (size_t)-1 ? -1 : ck->nodes[goal].part;
}

// Whether end e of a net is a pad of a series part: a placed part of
// two pads whose other pad is on no ground (a bead, a resistor).
static int series_part(const struct pcb *b, struct pcb_end e)
{
	const struct pcb_part *p = &b->part[e.part];

	return p->placed && p->fp && p->fp->npad == 2 &&
	       !pcb_ground(b, pcb_net_of(b, e.part, 1 - e.pad));
}

// The pin of pad k of part q as a statement names it, PART.PIN, the
// part by its name in the source, the pin by its name if its symbol
// names its pins (pcb_pin reads either); the caller frees it.
static char *pin_word(const struct pcb *b, size_t q, size_t k)
{
	char *s = source_name(b, b->part[q].name);
	const char *num = b->part[q].fp->pad[k].name;
	const char *pin = num;
	int len = (int)strlen(num);
	const char *v = b->part[q].pins;
	size_t room = 0;
	char *t = NULL;

	while (v && *v) {
		const char *c = strchr(v, ':');
		const char *e = strchr(v, ',');

		if (!e) {
			e = v + strlen(v);
		}
		if (c && c < e && (int)(e - c - 1) == len &&
		    !strncmp(c + 1, num, (size_t)len)) {
			pin = v;
			len = (int)(c - v);
			break;
		}
		v = *e ? e + 1 : e;
	}
	room = strlen(s) + (size_t)len + 2;
	t = pcb_alloc(room);
	(void)snprintf(t, room, "%s.%.*s", s, len, pin);
	free(s);
	return t;
}

// Whether part p is a series part on the supply of dc: a placed part
// of two pads, the other on neither net of the capacitor (a bead, a
// resistor), not a capacitor across the same two.
static int in_series(const struct pcb *b, const struct pcb_decap *dc, size_t p)
{
	const struct pcb_part *q = &b->part[p];
	int g = pcb_net_of(b, dc->part, 1 - dc->pad);
	int n0 = 0;
	int n1 = 0;

	if (!q->placed || !q->fp || q->fp->npad != 2) {
		return 0;
	}
	n0 = pcb_net_of(b, p, 0);
	n1 = pcb_net_of(b, p, 1);
	if (n0 == dc->net) {
		return n1 != g && n1 != dc->net;
	}
	return n1 == dc->net && n0 != g && n0 != dc->net;
}

// Notes each series part with a pad on the supply of dc nearer the
// capacitor's ground pad than its supply pad, and within the
// capacitor's length of it, when tracks join that supply (no plane):
// the ground pad stands between, and splits the supply node.
static void against_ground(struct check *ck, const struct pcb_decap *dc)
{
	const struct pcb *b = &ck->b;
	const struct pcb_net *nt = &b->net[dc->net];
	struct pcb_spot sup;
	struct pcb_spot gnd;

	if (nt->plane >= 0) {
		return;
	}
	pcb_spot(b, &b->part[dc->part], dc->pad, &sup);
	pcb_spot(b, &b->part[dc->part], 1 - dc->pad, &gnd);
	for (size_t i = 0; i < nt->nend; i++) {
		const struct pcb_part *p = &b->part[nt->end[i].part];
		struct pcb_spot s;
		double d = 0;

		if (nt->end[i].part == dc->part ||
		    !series_part(b, nt->end[i])) {
			continue;
		}
		pcb_spot(b, p, nt->end[i].pad, &s);
		d = pcb_spot_dist(&gnd, s.x, s.y);
		if (d < pcb_spot_dist(&sup, s.x, s.y) && d <= dc->len) {
			tell(ck, "%s: note: %s stands against the ground pad of "
			       "%s; the supply node goes round it\n",
			       b->file, label(ck, p),
			       label(ck, &b->part[dc->part]));
		}
	}
}

// The length of the shortest copper of net n from the center of pad a
// to the center of pad c, through tracks, pads and vias (a plane, a
// region or an area aside), or -1 for none.
static double copper_len(struct check *ck, int n, struct pcb_end a,
			 struct pcb_end c)
{
	size_t src = 0;
	size_t dst = 0;
	double *d = NULL;
	char *done = NULL;
	size_t *prev = NULL;
	double len = -1;

	net_graph(ck, n);
	src = node_of(ck, a);
	dst = node_of(ck, c);
	if (src == (size_t)-1 || dst == (size_t)-1) {
		return -1;
	}
	d = pcb_alloc(ck->nnodes * sizeof *d);
	done = pcb_alloc(ck->nnodes);
	prev = pcb_alloc(ck->nnodes * sizeof *prev);
	for (size_t i = 0; i < ck->nnodes; i++) {
		d[i] = FAR;
	}
	d[src] = 0;
	for (;;) {
		size_t u = nearest(ck, d, done);

		if (u == (size_t)-1) {
			break;
		}
		done[u] = 1;
		if (u == dst) {
			len = d[u];
			break;
		}
		relax(ck, u, d, prev);
	}
	free(d);
	free(done);
	free((void *)prev);
	return len;
}

// Whether pad at of the board is the pad e of a statement, read in the
// source's names: the part of e is at's part, or its source's in a
// copy, and the pads are of one pin number.
static int stmt_pad(const struct pcb *b, struct pcb_end e, struct pcb_end at)
{
	char *s = source_name(b, b->part[at.part].name);
	int same = !strcmp(s, b->part[e.part].name) && b->part[e.part].fp &&
		   !strcmp(b->part[e.part].fp->pad[e.pad].name,
			   b->part[at.part].fp->pad[at.pad].name);

	free(s);
	return same;
}

// The copper allowed from the capacitor of dc to its pin: of a statement
// decap CAP.PIN PIN L naming the two, its line to *line; else rule
// decap, *line 0.
static double decap_allowed(struct check *ck, const struct pcb_decap *dc,
			    int *line)
{
	const struct pcb *b = &ck->b;

	*line = 0;
	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end e[2];
		char *end = NULL;
		double l = 0;

		if (strcmp(st->w[0], "decap") != 0) {
			continue;
		}
		if (st->n == 4) {
			l = strtod(st->w[3], &end);
		}
		if (st->n != 4 || !pcb_pin(b, st->w[1], &e[0]) ||
		    !pcb_pin(b, st->w[2], &e[1]) || !end || *end || l <= 0) {
			continue;
		}
		if (stmt_pad(b, e[0], (struct pcb_end){ dc->part, dc->pad }) &&
		    stmt_pad(b, e[1], dc->pin)) {
			*line = st->line;
			return l;
		}
	}
	return b->decap;
}

// Faults each decap statement of no form decap CAP.PIN PIN L: two pins
// and a length.
static void decap_stmts(struct check *ck)
{
	for (size_t i = 0; i < ck->b.nown; i++) {
		const struct pcb_stmt *st = &ck->b.stmt[i];
		struct pcb_end e;
		char *end = NULL;
		double l = 0;

		if (strcmp(st->w[0], "decap") != 0 ||
		    (ck->group && !in_group(st->w[1], ck->group,
					    strlen(ck->group)))) {
			continue;
		}
		if (st->n == 4) {
			l = strtod(st->w[3], &end);
		}
		if (st->n != 4 || !pcb_pin(&ck->b, st->w[1], &e) ||
		    !pcb_pin(&ck->b, st->w[2], &e) || !end || *end || l <= 0) {
			pcb_error(&ck->b, st->line,
				  "decap CAP.PIN PIN L: a pin of a capacitor, "
				  "the pin it decouples and the most copper "
				  "between, in mm");
		}
	}
}

// The net of the pin w as the source names it (in a copy, the
// source's), else n.
static int src_net(const struct pcb *b, const char *w, int n)
{
	struct pcb_end e;
	int m = -1;

	if (pcb_pin(b, w, &e)) {
		m = pcb_net_of(b, e.part, e.pad);
	}
	return m >= 0 ? m : n;
}

// Whether net n has a plane or a region of one.
static int on_plane(const struct pcb *b, int n)
{
	if (b->net[n].plane >= 0) {
		return 1;
	}
	for (size_t l = 0; l < b->nregion; l++) {
		if (!b->region[l].area && b->region[l].net == n) {
			return 1;
		}
	}
	return 0;
}

// The area of net n that holds the center of pad at on its layer (a
// hole on any), as region index times the pieces plus one plus the
// piece, so two pads on one piece give the same; -1 for none.
static long area_piece(const struct pcb *b, const struct pcb_area *a, int n,
		       struct pcb_end at)
{
	struct pcb_spot s;

	pcb_spot(b, &b->part[at.part], at.pad, &s);
	for (size_t r = 0; a && r < b->nregion; r++) {
		const struct pcb_region *g = &b->region[r];
		long p = 0;

		if (!g->area || g->net != n ||
		    (s.layer >= 0 && s.layer != g->layer)) {
			continue;
		}
		p = pg_piece_at(&a[r].cut, s.x, s.y);
		if (p >= 0 && a[r].kept[p]) {
			return ((long)r * ((long)a[r].cut.npiece + 1)) + p;
		}
	}
	return -1;
}

// Faults a decoupling capacitor whose supply pad reaches its pin only
// through the plane, or by more copper than allowed (decap_allowed),
// pad center to pad center (a pad on one piece of an area, a as laid,
// with the pin straight across it); with the statements that answer
// it, the placement first; returns whether it did.  A capacitor on an
// area of its net that the pin is not on is the pour's (a converter's
// input or output), no fault.
static int decap_far(struct check *ck, const struct pcb_decap *dc,
		     const struct pcb_area *a)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[dc->part];
	struct pcb_spot s;
	int line = 0;
	double max = decap_allowed(ck, dc, &line);
	double len = copper_len(ck, dc->net, (struct pcb_end){ dc->part,
							      dc->pad },
				dc->pin);
	int plane = on_plane(b, dc->net);
	char what[LONG_MSG_LEN];
	char over[NAME_LEN];
	char hint[LONG_MSG_LEN];
	char *cw = NULL;
	char *pw = NULL;
	char *pn = NULL;

	long ca = area_piece(b, a, dc->net, (struct pcb_end){ dc->part,
							     dc->pad });
	struct pcb_spot c0;
	struct pcb_spot c1;

	if (ca >= 0 && ca != area_piece(b, a, dc->net, dc->pin)) {
		return 0;
	}
	if (ca >= 0) {
		pcb_spot(b, p, dc->pad, &c0);
		pcb_spot(b, &b->part[dc->pin.part], dc->pin.pad, &c1);
		if (len < 0 || hypot(c0.x - c1.x, c0.y - c1.y) < len) {
			len = hypot(c0.x - c1.x, c0.y - c1.y);
		}
	}
	if (len >= 0 && len <= max + SLACK) {
		return 0;
	}
	if (line) {
		(void)snprintf(over, sizeof over, "line %d (decap) %.2f", line,
			       max);
	} else {
		(void)snprintf(over, sizeof over, "rule decap %.2f", max);
	}
	if (len >= 0) {
		(void)snprintf(what, sizeof what,
			       "%s decouples %s by %.2f mm of copper, over %s",
			       label(ck, p), pin_label(ck, dc->pin), len, over);
	} else {
		(void)snprintf(what, sizeof what, "%s decouples %s, but %s",
			       label(ck, p), pin_label(ck, dc->pin),
			       plane ? "reaches it only through the plane"
				     : "no track joins them");
	}
	cw = pin_word(b, dc->part, dc->pad);
	pw = pin_word(b, dc->pin.part, dc->pin.pad);
	pn = source_name(b, p->name);
	if (dc->far > dc->len) {
		(void)snprintf(hint, sizeof hint,
			       "; try: place %s WAY from %s, then ", pn, pw);
	} else {
		(void)snprintf(hint, sizeof hint, "; try: ");
	}
	(void)snprintf(hint + strlen(hint), sizeof hint - strlen(hint),
		       "%s %s %s %s; last, where no place is nearer, decap "
		       "%s %s %.2f allows this one join",
		       plane ? "on" : "path",
		       plane ? b->layer[p->bottom ? b->nlayer - 1 : 0].name
			     : b->net[src_net(b, cw, dc->net)].name,
		       cw, pw, cw, pw, len > max ? len : max);
	pcb_spot(b, p, dc->pad, &s);
	fault_hint(ck, what, s.x, s.y, hint);
	free(cw);
	free(pw);
	free(pn);
	return 1;
}

// Each decoupling capacitor: a fault when its supply pad reaches its pin
// Whether the join of decoupling capacitor dc to its pin is laid in the
// block checked alone: a capacitor of the block whose net the round
// routes, or that a statement of tracks of the round names.
static int own_decap(const struct check *ck, const struct pcb_decap *dc)
{
	if (!ck->group) {
		return 1;
	}
	if (!own_part(ck, dc->part)) {
		return 0;
	}
	if (own_net(ck, dc->net)) {
		return 1;
	}
	for (size_t s = 0; s < ck->b.nown; s++) {
		const struct pcb_stmt *st = &ck->b.stmt[s];
		const char *w = st->w[0];
		int tracks = (!strcmp(w, "on") && st->n == 4) ||
			     !strcmp(w, "path") || !strcmp(w, "fork") ||
			     !strcmp(w, "track") ||
			     (!strcmp(w, "width") && st->n == 4);
		const char *home = tracks ? pcb_stmt_home(&ck->b, st) : NULL;

		for (int j = 1; home && !strcmp(home, ck->group) && j < st->n;
		     j++) {
			struct pcb_end at = { 0, 0 };

			if (pcb_pin(&ck->b, st->w[j], &at) &&
			    at.part == dc->part) {
				return 1;
			}
		}
	}
	return 0;
}

// only through the plane or by long copper (decap_far); else notes of
// one farther from its pin than its length, or whose copper from the
// pin reaches a series part (a bead) before it; and notes of a series
// part against its ground pad.
static void decaps(struct check *ck)
{
	struct pcb_area *a = NULL;

	decap_stmts(ck);
	for (size_t r = 0; r < ck->b.nregion; r++) {
		if (ck->b.region[r].area && !a) {
			a = pcb_areas(&ck->b, 0);
		}
	}
	for (size_t q = 0; q < ck->b.npart; q++) {
		struct pcb_decap dc;
		long first = -1;

		memset(&dc, 0, sizeof dc);
		if (!pcb_decap(&ck->b, q, &dc) || !own_decap(ck, &dc)) {
			continue;
		}
		if (!decap_far(ck, &dc, a)) {
			if (dc.far > dc.len) {
				tell(ck, "%s: note: %s decouples %s from %.1f mm "
				       "away\n",
				       ck->b.file, label(ck, &ck->b.part[q]),
				       pin_label(ck, dc.pin), dc.far);
			}
			first = first_part(ck, &dc);
			if (first >= 0 && (size_t)first != q &&
			    in_series(&ck->b, &dc, (size_t)first)) {
				tell(ck, "%s: note: %s decouples %s, but %s "
				       "comes before it\n",
				       ck->b.file, label(ck, &ck->b.part[q]),
				       pin_label(ck, dc.pin),
				       label(ck, &ck->b.part[first]));
			}
		}
		against_ground(ck, &dc);
	}
	if (a) {
		pcb_free_areas(&ck->b, a);
	}
}

// How far box o is out from courtyard c on side s (0 above, 1 below, 2
// left, 3 right).
static double side_gap(const double c[4], const double o[4], int s)
{
	switch (s) {
	case 0:
		return o[1] - c[3];
	case 1:
		return c[1] - o[3];
	case 2:
		return c[0] - o[2];
	default:
		return o[0] - c[2];
	}
}

// The free room of a side of courtyard c out to box o: how far o is, if
// it faces that side (0 if it overlaps c), else *room as it was.
static void room_to(const double c[4], const double o[4], int side,
		    double *room)
{
	int across = side == 0 || side == 1; // above, below: along x
	int faces = across ? !(o[2] <= c[0] || o[0] >= c[2]) :
			     !(o[3] <= c[1] || o[1] >= c[3]);
	double d = NAN;

	if (!faces) {
		return;
	}
	if (o[0] < c[2] && o[2] > c[0] && o[1] < c[3] && o[3] > c[1]) {
		*room = 0;
		return;
	}
	d = side_gap(c, o, side);
	if (d >= 0 && d < *room) {
		*room = d;
	}
}

// The room of each side r of courtyard c out to box o.
static void rooms_to(const double c[4], const double o[4], double r[4])
{
	for (int s = 0; s < 4; s++) {
		room_to(c, o, s, &r[s]);
	}
}

// The room of each side r of courtyard c of a part on a side (bottom or
// not) out to part op: its courtyard on that side, its openings, and the
// keep-outs of its holes.
static void part_rooms(const struct pcb *b, const struct pcb_part *op,
		       int bottom, const double c[4], double r[4])
{
	double oc[4];

	pcb_court(op, oc);
	if (op->bottom == bottom) {
		rooms_to(c, oc, r);
	}
	for (size_t k = 0; k < op->fp->npad; k++) {
		struct pcb_end at = { (size_t)(op - b->part), k };
		struct pcb_disk d = { NAN, NAN, NAN };
		double ob[4];

		if (pcb_opening(b, at, bottom, ob)) {
			rooms_to(c, ob, r);
		}
		if (pcb_keepout(b, op, k, &d)) {
			const double kb[4] = { d.x - d.r, d.y - d.r, d.x + d.r,
					       d.y + d.r };

			rooms_to(c, kb, r);
		}
	}
}

// The room of each side r of courtyard c out to the board's edge rule:
// its outline and its cutouts.
static void edge_rooms(const struct pcb *b, const double c[4], double r[4])
{
	const double e = b->edge;
	const double rim[4] = { b->board[3] - e - c[3], c[1] - b->board[1] - e,
				c[0] - b->board[0] - e,
				b->board[2] - e - c[2] };

	for (int s = 0; s < 4; s++) {
		r[s] = fmax(0, fmin(r[s], rim[s]));
	}
	for (size_t k = 0; k < b->ncut; k++) {
		const double *ct = b->cut[k];
		const double cb[4] = { ct[0] - e, ct[1] - e, ct[2] + e,
				       ct[3] + e };

		rooms_to(c, cb, r);
	}
}

// Prints, for each part placed, the free room on each side of its
// courtyard, in mm out to ROOM_MOST: to the courtyards and the openings
// of the mask of the other parts of its side, the keep-outs of the holes
// and the board's edge rule.
static void rooms(const struct check *ck)
{
	static const char *const sides[] = { "above", "below", "left",
					     "right" };
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		double c[4];
		double r[4] = { ROOM_MOST, ROOM_MOST, ROOM_MOST, ROOM_MOST };

		if (!p->placed || !p->fp) {
			continue;
		}
		pcb_court(p, c);
		edge_rooms(b, c, r);
		for (size_t o = 0; o < b->npart; o++) {
			const struct pcb_part *op = &b->part[o];

			if (o != q && op->placed && op->fp) {
				part_rooms(b, op, p->bottom, c, r);
			}
		}
		printf("room %s %s", p->name, pcb_ref(p));
		for (int s = 0; s < 4; s++) {
			printf(" %s %.2f", sides[s], r[s]);
		}
		printf("\n");
	}
}

// Whether the group is a copy or in one, whose source is noted.
static int of_copy(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->ncopy; i++) {
		if (in_group(group, b->copy[i].group,
			     strlen(b->copy[i].group))) {
			return 1;
		}
	}
	return 0;
}

// A note for each group of three parts placed or more, loose in the
// round of block s (of no block in it): it is to be a block of its own.
static void loose_in_block(struct check *ck, size_t s)
{
	const struct pcb_stmt *st = &ck->b.stmt[s];
	char **g = NULL;
	size_t *n = NULL;
	size_t ng = 0;

	for (size_t k = 0; k < ck->b.npart; k++) {
		const char *name = ck->b.part[k].name;
		size_t at = strlen(st->w[1]) + 1;

		if (!ck->b.part[k].placed ||
		    pcb_block_stmt(&ck->b, name) != (long)s) {
			continue;
		}
		for (const char *d = strchr(name + at, '.'); d;
		     d = strchr(d + 1, '.')) {
			size_t len = (size_t)(d - name);
			size_t i = 0;

			while (i < ng && (strlen(g[i]) != len ||
					  strncmp(g[i], name, len) != 0)) {
				i++;
			}
			if (i == ng) {
				g = (char **)pcb_grow((void *)g, ng, sizeof *g);
				n = pcb_grow(n, ng, sizeof *n);
				g[ng] = pcb_alloc(len + 1);
				memcpy(g[ng], name, len);
				g[ng][len] = 0;
				n[ng++] = 0;
			}
			n[i]++;
		}
	}
	for (size_t i = 0; i < ng; i++) {
		if (n[i] >= LOOSE_FEWEST) {
			tell(ck, "%s:%d: note: %s has %zu parts loose in the "
			       "round of %s; lay it out as a block of its own "
			       "(block %s)\n",
			       ck->b.file, st->line, g[i], n[i], st->w[1], g[i]);
		}
		free(g[i]);
	}
	free((void *)g);
	free(n);
}

// Notes, not faults: each group not placed yet, and each net that waits
// for it: a plane net checked so far among its placed parts alone, any
// other net not routed till the group is placed.
static void notes(struct check *ck)
{
	for (size_t s = 0; s < ck->b.nstmt; s++) {
		if (!strcmp(ck->b.stmt[s].w[0], "unplaced") &&
		    ck->b.stmt[s].n == 2 &&
		    (!ck->group || in_group(ck->b.stmt[s].w[1], ck->group,
					    strlen(ck->group)))) {
			tell(ck, "%s:%d: note: %s is not placed yet\n",
			       ck->b.file, ck->b.stmt[s].line,
			       ck->b.stmt[s].w[1]);
		}
	}
	for (size_t k = 0; k < ck->b.nnet; k++) {
		if (ck->b.net[k].waits && ck->b.net[k].nend &&
		    own_net(ck, (int)k)) {
			tell(ck, "%s: note: net %s waits for parts not placed\n",
			       ck->b.file, ck->b.net[k].name);
		}
	}
	for (size_t s = 0; s < ck->b.nstmt; s++) {
		const struct pcb_stmt *st = &ck->b.stmt[s];

		if (!strcmp(st->w[0], "block") && st->n == 2 &&
		    strchr(st->w[1], '.') && !of_copy(&ck->b, st->w[1]) &&
		    (!ck->group || !strcmp(st->w[1], ck->group))) {
			loose_in_block(ck, s);
		}
	}
}

// A note for each two tracks of one net on one layer that run side by
// side, the one doubling the other (pcb_side_by_side): copper that is
// there twice, told from the end of the stretch of the lesser x (of x
// alike, the lesser y) to the other.
static void doubled(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = i + 1; j < b->ntrack; j++) {
			const struct pcb_track *u = &b->track_[j];
			struct pcb_seg s = { { 0, 0 }, { 0, 0 } };
			int up = 0;

			if (u->net != t->net || u->layer != t->layer ||
			    (!own_track(ck, t) && !own_track(ck, u)) ||
			    !pcb_side_by_side(t, u, &s)) {
				continue;
			}
			up = s.a.x > s.b.x + SLACK ||
			     (fabs(s.a.x - s.b.x) <= SLACK && s.a.y > s.b.y);
			tell(ck, "%s: note: net %s: two tracks run side by side "
			       "from %.3f %.3f to %.3f %.3f\n",
			       b->file, b->net[t->net].name, up ? s.b.x : s.a.x,
			       up ? s.b.y : s.a.y, up ? s.a.x : s.b.x,
			       up ? s.a.y : s.b.y);
		}
	}
}

// How far point p is from the tracks of net n on the top, less half
// the width of the nearest: to the edge of its copper.
static double off_net(const struct pcb *b, int n, struct pcb_pt p)
{
	double best = FAR;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		for (size_t j = 1; t->net == n && t->layer == 0 && j < t->n;
		     j++) {
			struct pcb_seg s = {
				{ t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
				{ t->xy[2 * j], t->xy[(2 * j) + 1] }
			};

			best = fmin(best, pcb_seg_dist(p, s) - (t->w / 2));
		}
	}
	return best;
}

// Notes the nets of each pair statement (pair NET NET [GAP]) that run
// apart: the second's tracks on the top are walked in steps of
// PAIR_STEP, a step beside the first while its copper is no farther
// from the first's than twice the gap; of each track, the way from its
// first step beside to its last is common, and the steps not beside in
// it are apart.  A pair apart for more than a tenth of its common way,
// or beside nowhere, is noted, with where it first parts.
static void paired(const struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		long n[2] = { -1, -1 };
		double gap = b->clearance;
		double common = 0;
		double apart = 0;
		struct pcb_pt at = { 0, 0 };

		if (strcmp(st->w[0], "pair") != 0 || st->n < 3 || st->n > 4) {
			continue;
		}
		for (size_t k = 0; k < b->nnet; k++) {
			n[0] = !strcmp(b->net[k].name, st->w[1]) ? (long)k : n[0];
			n[1] = !strcmp(b->net[k].name, st->w[2]) ? (long)k : n[1];
		}
		if (n[0] < 0 || n[1] < 0 || b->net[n[0]].waits ||
		    b->net[n[1]].waits || !own_net(ck, (int)n[1])) {
			continue;
		}
		if (st->n == 4) {
			gap = strtod(st->w[3], NULL);
		}
		for (size_t t = 0; t < b->ntrack; t++) {
			const struct pcb_track *u = &b->track_[t];
			double off = 0; // Apart since the last step beside.
			struct pcb_pt from = { 0, 0 };
			int met = 0;

			for (size_t j = 1; u->net == n[1] && u->layer == 0 &&
					   j < u->n;
			     j++) {
				const double *e = &u->xy[(2 * j) - 2];
				double len = hypot(e[2] - e[0], e[3] - e[1]);
				int steps = 1 + (int)(len / PAIR_STEP);

				for (int k = 0; k < steps; k++) {
					struct pcb_pt p = {
						e[0] + ((e[2] - e[0]) * k / steps),
						e[1] + ((e[3] - e[1]) * k / steps)
					};

					if (off_net(b, (int)n[0], p) -
						    (u->w / 2) >
					    (2 * gap) + SLACK) {
						from = off > 0 ? from : p;
						off += met ? len / steps : 0;
						continue;
					}
					if (off > 0 && apart <= 0) {
						at = from;
					}
					common += off + (len / steps);
					apart += off;
					off = 0;
					met = 1;
				}
			}
		}
		if (common <= 0) {
			tell(ck, "%s:%d: note: the pair %s and %s run nowhere "
			       "side by side\n",
			       b->file, st->line, st->w[1], st->w[2]);
		} else if (apart > common / PAIR_SHARE) {
			tell(ck, "%s:%d: note: the pair %s and %s run apart for "
			       "%.1f mm of %.1f, first from %.3f %.3f\n",
			       b->file, st->line, st->w[1], st->w[2], apart,
			       common, at.x, at.y);
		}
	}
}

// Whether part p is a test point: of the symbol testpoint, or a part
// of one pad whose designator begins with TP (a symbol tpleft).
static int is_testpoint(const struct pcb_part *p)
{
	return (p->type && !strcmp(p->type, TESTPOINT)) ||
	       (p->fp && p->fp->npad == 1 && p->ref &&
		!strncmp(p->ref, TP_REF, strlen(TP_REF)));
}

// Whether part p is flat, no obstacle to a probe: a test point, or a
// part of contact pads alone (no paste, no hole: a fiducial).
static int is_flat(const struct pcb_part *p)
{
	if (is_testpoint(p)) {
		return 1;
	}
	for (size_t k = 0; k < p->fp->npad; k++) {
		if (!p->fp->pad[k].nopaste || p->fp->pad[k].hole) {
			return 0;
		}
	}
	return 1;
}

// Whether net n is a rail: of class power, a supply or a ground.
static int is_rail(const struct pcb *b, int n)
{
	return n >= 0 && b->net[n].klass && !strcmp(b->net[n].klass, POWER);
}

// Whether net n has copper of its own: a plane, a region or an area.
static int has_pour(const struct pcb *b, int n)
{
	if (b->net[n].plane >= 0) {
		return 1;
	}
	for (size_t l = 0; l < b->nregion; l++) {
		if (b->region[l].net == n) {
			return 1;
		}
	}
	return 0;
}

// Whether the point (x, y) of a track of net n on layer l lies on the
// copper of an area of the net there; a holds the areas laid, or NULL.
static int on_area(const struct pcb *b, const struct pcb_area *a, int n, int l,
		   double x, double y)
{
	for (size_t r = 0; a && r < b->nregion; r++) {
		const struct pcb_region *g = &b->region[r];
		long p = 0;

		if (!g->area || g->net != n || g->layer != l) {
			continue;
		}
		p = pg_piece_at(&a[r].cut, x, y);
		if (p >= 0 && a[r].kept[p]) {
			return 1;
		}
	}
	return 0;
}

// The length of track t off the areas of its net, by steps of
// RAIL_STEP.
static double bare_length(const struct pcb *b, const struct pcb_area *a,
			  const struct pcb_track *t)
{
	double len = 0;

	for (size_t j = 1; j < t->n; j++) {
		const double *p = &t->xy[(2 * j) - 2];
		double l = hypot(p[2] - p[0], p[3] - p[1]);
		int m = 1 + (int)(l / RAIL_STEP);

		for (int i = 0; i < m; i++) {
			double u = (i + 0.5) / m;

			if (!on_area(b, a, t->net, t->layer,
				     p[0] + (u * (p[2] - p[0])),
				     p[1] + (u * (p[3] - p[1])))) {
				len += l / m;
			}
		}
	}
	return len;
}

// Whether any area is of a rail.
static int rail_areas(const struct pcb *b)
{
	for (size_t r = 0; r < b->nregion; r++) {
		if (b->region[r].area && is_rail(b, b->region[r].net)) {
			return 1;
		}
	}
	return 0;
}

// The track copper of connection l off the areas of its net, its layer
// and its first point to *layer and at; its length.
static double link_length(const struct pcb *b, const struct pcb_area *a,
			  size_t l, int *layer, double at[2])
{
	double len = 0;
	int first = 1;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		if (t->link != (int)l || t->n < 2) {
			continue;
		}
		if (first) {
			*layer = t->layer;
			at[0] = t->xy[0];
			at[1] = t->xy[1];
			first = 0;
		}
		len += bare_length(b, a, t);
	}
	return len;
}

// Whether a decap statement names the pads a and c, either way: a join
// allowed its length.
static int decap_named(const struct pcb *b, struct pcb_end a, struct pcb_end c)
{
	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end e[2];

		if (strcmp(st->w[0], "decap") != 0 || st->n != 4 ||
		    !pcb_pin(b, st->w[1], &e[0]) ||
		    !pcb_pin(b, st->w[2], &e[1])) {
			continue;
		}
		if ((stmt_pad(b, e[0], a) && stmt_pad(b, e[1], c)) ||
		    (stmt_pad(b, e[0], c) && stmt_pad(b, e[1], a))) {
			return 1;
		}
	}
	return 0;
}

// Faults a connection of a rail longer than rule railtrack in track, on
// a board with inner layers, where a rail is a plane, a region or an
// area: its necks aside (pad to via, pad to plane), a tap to a test
// point, and the join of a decap statement; the nets told go to told.
static void long_rails(struct check *ck, const struct pcb_area *a, char *told)
{
	const struct pcb *b = &ck->b;

	for (size_t l = 0; l < b->nlink; l++) {
		const struct pcb_link *lk = &b->link[l];
		struct pcb_end e[2];
		double at[2] = { 0, 0 };
		int layer = 0;
		double len = 0;
		char msg[LONG_MSG_LEN];
		char hint[LONG_MSG_LEN];
		char *w[2];
		char *g[2];
		const char *ln = NULL;

		if (!is_rail(b, lk->net) || !strcmp(lk->b, "via") ||
		    !strcmp(lk->b, "plane") ||
		    !link_pad(ck, lk->net, lk->a, &e[0]) ||
		    !link_pad(ck, lk->net, lk->b, &e[1]) ||
		    is_testpoint(&b->part[e[0].part]) ||
		    is_testpoint(&b->part[e[1].part]) ||
		    decap_named(b, e[0], e[1])) {
			continue;
		}
		len = link_length(b, a, l, &layer, at);
		if (len <= b->railtrack + SLACK) {
			continue;
		}
		told[lk->net] = 1;
		ln = b->layer[layer].name;
		for (int i = 0; i < 2; i++) {
			w[i] = pin_word(b, e[i].part, e[i].pad);
			g[i] = source_name(b, b->part[e[i].part].name);
		}
		(void)snprintf(msg, sizeof msg,
			       "net %s, a rail, is a track %.1f mm long from "
			       "%s to %s on %s, over rule railtrack %.1f: on a "
			       "board with inner layers a rail is a plane, a "
			       "region or an area",
			       b->net[lk->net].name, len,
			       pad_name(ck, e[0].part, e[0].pad),
			       pad_name(ck, e[1].part, e[1].pad), ln,
			       b->railtrack);
		(void)snprintf(hint, sizeof hint,
			       "; try: layer LAYER plane %s over %s %s, or "
			       "area %s on %s over %s %s",
			       b->net[lk->net].name, g[0], g[1],
			       b->net[lk->net].name, ln, w[0], w[1]);
		fault_hint(ck, msg, at[0], at[1], hint);
		for (int i = 0; i < 2; i++) {
			free(w[i]);
			free(g[i]);
		}
	}
}

// Faults a rail with no plane, region or area, on a board with inner
// layers, of more than RAIL_PADS pads or whose pads lie farther apart
// than rule railtrack (its test points aside): a rail not told already
// for a long track.
static void bare_rails(struct check *ck, const char *told)
{
	const struct pcb *b = &ck->b;

	for (size_t n = 0; n < b->nnet; n++) {
		const struct pcb_net *nt = &b->net[n];
		size_t pads = 0;
		double span = 0;
		struct pcb_spot far[2];
		char msg[LONG_MSG_LEN];

		if (told[n] || !is_rail(b, (int)n) || nt->waits ||
		    !own_net(ck, (int)n) ||
		    has_pour(b, (int)n)) {
			continue;
		}
		for (size_t i = 0; i < nt->nend; i++) {
			const struct pcb_part *p = &b->part[nt->end[i].part];
			struct pcb_spot s;

			if (!p->placed || !p->fp || is_testpoint(p)) {
				continue;
			}
			pcb_spot(b, p, nt->end[i].pad, &s);
			if (!pads++) {
				far[0] = far[1] = s;
			}
			for (size_t j = 0; j < i; j++) {
				const struct pcb_part *o =
					&b->part[nt->end[j].part];
				struct pcb_spot t;

				if (!o->placed || !o->fp || is_testpoint(o)) {
					continue;
				}
				pcb_spot(b, o, nt->end[j].pad, &t);
				if (hypot(s.x - t.x, s.y - t.y) > span) {
					span = hypot(s.x - t.x, s.y - t.y);
					far[0] = s;
					far[1] = t;
				}
			}
		}
		if (pads < 2 || (pads <= RAIL_PADS &&
				 span <= b->railtrack + SLACK)) {
			continue;
		}
		(void)snprintf(msg, sizeof msg,
			       "net %s, a rail of %zu pads %.1f mm apart, has "
			       "no plane, region or area: on a board with inner "
			       "layers a rail is one; try: layer LAYER plane %s "
			       "over THING..., or area %s on LAYER over "
			       "THING...",
			       nt->name, pads, span, nt->name, nt->name);
		fault(ck, msg, far[0].x, far[0].y);
	}
}

// The rails of a board with inner layers: planes, regions or areas,
// never long tracks.
static void check_rails(struct check *ck)
{
	struct pcb_area *a = NULL;
	char *told = NULL;

	if (ck->b.nlayer <= 2) {
		return;
	}
	if (rail_areas(&ck->b)) {
		a = pcb_areas(&ck->b, 0);
	}
	told = pcb_alloc(ck->b.nnet + 1);
	long_rails(ck, a, told);
	bare_rails(ck, told);
	free(told);
	if (a) {
		pcb_free_areas(&ck->b, a);
	}
}

// The gap from point p to segment s, into *d if less, and then the
// middle of p and its foot on s into at.
static void foot(struct pcb_pt p, struct pcb_seg s, double *d, double at[2])
{
	double dx = s.b.x - s.a.x;
	double dy = s.b.y - s.a.y;
	double ll = (dx * dx) + (dy * dy);
	double t = ll > 0 ? (((p.x - s.a.x) * dx) + ((p.y - s.a.y) * dy)) / ll :
			    0;
	double fx = s.a.x + (fmin(1, fmax(0, t)) * dx);
	double fy = s.a.y + (fmin(1, fmax(0, t)) * dy);
	double g = hypot(p.x - fx, p.y - fy);

	if (g < *d) {
		*d = g;
		at[0] = (p.x + fx) / 2;
		at[1] = (p.y + fy) / 2;
	}
}

// Edge i of ring r, from point i to the next, in mm, and its box.
static struct pcb_seg ring_edge(const struct pg_ring *r, size_t i, double c[4])
{
	const struct pg_pt *p = &r->p[i];
	const struct pg_pt *q = &r->p[(i + 1) % r->n];
	struct pcb_seg e = { { (double)p->x * PG_UNIT, (double)p->y * PG_UNIT },
			     { (double)q->x * PG_UNIT,
			       (double)q->y * PG_UNIT } };

	c[0] = fmin(e.a.x, e.b.x);
	c[1] = fmin(e.a.y, e.b.y);
	c[2] = fmax(e.a.x, e.b.x);
	c[3] = fmax(e.a.y, e.b.y);
	return e;
}

// The point where the segments e and f cross, into at.
static void cross_at(struct pcb_seg e, struct pcb_seg f, double at[2])
{
	double ex = e.b.x - e.a.x;
	double ey = e.b.y - e.a.y;
	double fx = f.b.x - f.a.x;
	double fy = f.b.y - f.a.y;
	double den = (ex * fy) - (ey * fx);
	double t = fabs(den) > 0 ?
			   (((f.a.x - e.a.x) * fy) - ((f.a.y - e.a.y) * fx)) /
				   den :
			   0;

	at[0] = e.a.x + (t * ex);
	at[1] = e.a.y + (t * ey);
}

// The box of ring r, in mm.
static void ring_box(const struct pg_ring *r, double c[4])
{
	for (int i = 0; i < 4; i++) {
		c[i] = (double)r->box[i] * PG_UNIT;
	}
}

// The least gap between rings r and o, if less than *d, into *d, and
// the middle of the place into at.
static void ring_gap(const struct pg_ring *r, const struct pg_ring *o,
		     double *d, double at[2])
{
	double rb[4];
	double ob[4];

	ring_box(r, rb);
	ring_box(o, ob);
	for (size_t i = 0; pcb_box_gap(rb, ob) < *d && i < r->n; i++) {
		double ec[4];
		struct pcb_seg e = ring_edge(r, i, ec);

		for (size_t j = 0; pcb_box_gap(ec, ob) < *d && j < o->n; j++) {
			double fc[4];
			struct pcb_seg f = ring_edge(o, j, fc);
			struct pcb_seg two[2] = { e, f };
			double g = *d;

			if (pcb_box_gap(ec, fc) >= *d) {
				continue;
			}
			foot(e.a, f, &g, at);
			foot(e.b, f, &g, at);
			foot(f.a, e, &g, at);
			foot(f.b, e, &g, at);
			if (pcb_seg_seg(two) <= 0) {
				cross_at(e, f, at);
				g = 0;
			}
			*d = g;
		}
	}
}

// Whether a point of a kept outline of zone a lies in a kept piece of
// zone o, the two overlapping, into at.
static int zone_in(const struct pcb_area *a, const struct pcb_area *o,
		   double at[2])
{
	for (size_t i = 0; i < a->cut.n; i++) {
		const struct pg_ring *r = &a->cut.r[i];
		long p = -1;

		if (r->hole || !a->kept[r->piece] || !r->n) {
			continue;
		}
		at[0] = (double)r->p[0].x * PG_UNIT;
		at[1] = (double)r->p[0].y * PG_UNIT;
		p = pg_piece_at(&o->cut, at[0], at[1]);
		if (p >= 0 && o->kept[p]) {
			return 1;
		}
	}
	return 0;
}

// The least gap between the copper of zones a and o, as drawn, if less
// than most, else most; the middle of the place into at.
static double zone_gap(const struct pcb_area *a, const struct pcb_area *o,
		       double most, double at[2])
{
	double d = most;

	if (zone_in(a, o, at) || zone_in(o, a, at)) {
		return 0;
	}
	for (size_t i = 0; i < a->cut.n; i++) {
		for (size_t j = 0; a->kept[a->cut.r[i].piece] && j < o->cut.n;
		     j++) {
			if (o->kept[o->cut.r[j].piece]) {
				ring_gap(&a->cut.r[i], &o->cut.r[j], &d, at);
			}
		}
	}
	return d;
}

// The zones of two nets on one layer, the regions of planes and the
// areas as drawn, keep rule zonegap apart: one fault a pair of
// statements, at the nearest place.  A region's copper as drawn lies in
// its box as cut, no nearer another zone than that, so a region is laid
// and measured as drawn only where it is nearer than the rule as cut.
// A whole layer's plane shares its layer with no other zone (pcb_read
// faults one), so it meets none.
static void check_zonegap(struct check *ck)
{
	const struct pcb *b = &ck->b;
	struct pcb_area *a = pcb_areas(b, 0);
	struct pcb_area *drawn = NULL;
	struct pcb_area *z = pcb_alloc((b->nregion + 1) * sizeof *z);
	size_t most_pieces = 0;
	char *all = NULL;

	for (size_t i = 0; i < b->nregion; i++) {
		size_t n = b->region[i].cut.npiece;

		most_pieces = n > most_pieces ? n : most_pieces;
	}
	all = pcb_alloc(most_pieces + 1);
	memset(all, 1, most_pieces + 1);
	// A region as cut: every piece of it copper.
	for (size_t i = 0; i < b->nregion; i++) {
		const struct pcb_region *r = &b->region[i];
		const struct pcb_area cut = { r->cut, all };

		z[i] = r->area ? a[i] : cut;
	}
	for (size_t i = 0; i < b->nregion; i++) {
		const struct pcb_region *r = &b->region[i];
		double most = pcb_zonegap(b, r->layer) - ZONE_SLACK;

		for (size_t j = i + 1; z[i].cut.n && j < b->nregion; j++) {
			const struct pcb_region *o = &b->region[j];
			double at[2] = { 0, 0 };
			double d = NAN;
			char msg[LONG_MSG_LEN];

			if (o->layer != r->layer || !z[j].cut.n ||
			    !strcmp(o->name, r->name) ||
			    (!own_net(ck, r->net) && !own_net(ck, o->net)) ||
			    !(zone_gap(&z[i], &z[j], most, at) < most)) {
				continue;
			}
			if (!drawn) {
				drawn = pcb_areas(b, 1);
			}
			d = zone_gap(&drawn[i], &drawn[j], most, at);
			if (d < most) {
				(void)snprintf(msg, sizeof msg,
					       "%s and %s on %s are %.3f mm "
					       "apart, nearer than rule "
					       "zonegap %.3f: line %d (%s) "
					       "and line %d (%s)",
					       r->name, o->name,
					       b->layer[r->layer].name, d,
					       pcb_zonegap(b, r->layer),
					       r->line, r->by, o->line, o->by);
				fault(ck, msg, at[0], at[1]);
			}
		}
	}
	free(all);
	free(z);
	pcb_free_areas(b, drawn);
	pcb_free_areas(b, a);
}

// Faults test point q against part o of the top: its pad under o's
// courtyard, or nearer it than rule probe.
static void probe_room(struct check *ck, size_t q, size_t o)
{
	const struct pcb *b = &ck->b;
	const struct pcb_part *p = &b->part[q];
	const struct pcb_part *op = &b->part[o];
	char msg[LONG_MSG_LEN];

	for (size_t k = 0; k < p->fp->npad; k++) {
		struct pcb_spot s;
		// The pad by its shape, a round one a disk, as the rules
		// measure copper (pcbgeom.h); the courtyard by its pieces,
		// a box or a disk.
		struct pcb_piece pad = pcb_pad_piece(b, q, k);
		double gap = HUGE_VAL;
		int under = 0;

		pcb_spot(b, p, k, &s);
		for (size_t i = 0; i < pcb_ncourt(op); i++) {
			struct fp_court a = pcb_court_piece(op, i);
			struct pcb_piece yard = pad;

			yard.rect = !a.round;
			yard.ax = a.v[0];
			yard.ay = a.v[1];
			yard.bx = a.round ? a.v[0] : a.v[2];
			yard.by = a.round ? a.v[1] : a.v[3];
			yard.r = a.round ? a.v[2] : 0;
			gap = fmin(gap, pcb_gap(&pad, &yard));
			under = under ||
				(a.round ? hypot(s.x - a.v[0], s.y - a.v[1]) <
						   a.v[2] :
					   s.x > a.v[0] && s.x < a.v[2] &&
						   s.y > a.v[1] && s.y < a.v[3]);
		}
		if (under) {
			(void)snprintf(msg, sizeof msg,
				       "test point %s lies under the courtyard "
				       "of %s: no probe reaches it",
				       label(ck, p), label(ck, op));
		} else if (gap < b->probe - SLACK) {
			(void)snprintf(msg, sizeof msg,
				       "the courtyard of %s comes %.2f mm from "
				       "the pad of test point %s, under rule "
				       "probe %.2f: a probe needs open room "
				       "round it",
				       label(ck, op), gap, label(ck, p),
				       b->probe);
		} else {
			continue;
		}
		fault(ck, msg, s.x, s.y);
		return;
	}
}

// Test points to probe: each on the top, its pad in open room, rule
// probe from the courtyard of every other part of the top that is not
// flat (is_flat), and under none (a plug-in module).
static void check_probes(struct check *ck)
{
	const struct pcb *b = &ck->b;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		char msg[LONG_MSG_LEN];

		if (!p->placed || !p->fp || !is_testpoint(p) ||
		    (p->bottom && !own_part(ck, q))) {
			continue;
		}
		if (p->bottom) {
			(void)snprintf(msg, sizeof msg,
				       "test point %s is on the bottom: a probe "
				       "reaches it from the top",
				       label(ck, p));
			fault(ck, msg, p->x, p->y);
			continue;
		}
		for (size_t o = 0; o < b->npart; o++) {
			const struct pcb_part *op = &b->part[o];

			if (o != q && op->placed && op->fp && !op->bottom &&
			    !is_flat(op) && (own_part(ck, q) || own_part(ck, o))) {
				probe_room(ck, q, o);
			}
		}
	}
}

// The area of the board: its outline less its cutouts, their corners
// round.
static double board_area(const struct pcb *b)
{
	const double *o = b->board;
	double a = (o[2] - o[0]) * (o[3] - o[1]);

	for (size_t i = 0; i < b->ncut; i++) {
		const double *c = b->cut[i];

		a -= ((c[2] - c[0]) * (c[3] - c[1])) -
		     ((4 - M_PI) * b->cutr[i] * b->cutr[i]);
	}
	return a;
}

// The area of the courtyard of part p inside the box x0 y0 x1 y1 (its
// box cut to the outline): of one box piece, the box; else by points of
// AREA_STEP.
static double court_area(const struct pcb_part *p, double x0, double y0,
			 double x1, double y1)
{
	double a = 0;

	if (pcb_ncourt(p) == 1 && !pcb_court_piece(p, 0).round) {
		return (x1 - x0) * (y1 - y0);
	}
	size_t nx = (size_t)ceil((x1 - x0) / AREA_STEP);
	size_t ny = (size_t)ceil((y1 - y0) / AREA_STEP);

	for (size_t j = 0; j < ny; j++) {
		for (size_t i = 0; i < nx; i++) {
			double x = x0 + (((double)i + 0.5) * AREA_STEP);
			double y = y0 + (((double)j + 0.5) * AREA_STEP);

			if (x < x1 && y < y1 && pcb_court_dist(p, x, y) <= 0) {
				a += AREA_STEP * AREA_STEP;
			}
		}
	}
	return a;
}

// The cells of FILL_CELL of the board's outline, w by h, each set where
// it is taken: its middle off the outline, in a cutout, or in the
// courtyard of a placed part of either side; and the summed area of
// those courtyards, each cut to the outline, to *court.
static char *fill_cells(const struct pcb *b, size_t w, size_t h, double *court)
{
	const double *o = b->board;
	char *t = pcb_alloc((w * h) + 1);

	*court = 0;
	for (size_t i = 0; i < b->ncut; i++) {
		for (size_t y = 0; y < h; y++) {
			for (size_t x = 0; x < w; x++) {
				double cx = o[0] + (((double)x + 0.5) * FILL_CELL);
				double cy = o[1] + (((double)y + 0.5) * FILL_CELL);
				const double *c = b->cut[i];

				if (cx > c[0] && cx < c[2] && cy > c[1] &&
				    cy < c[3]) {
					t[(y * w) + x] = 1;
				}
			}
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		double c[4];
		double x0 = 0;
		double y0 = 0;
		double x1 = 0;
		double y1 = 0;

		if (!b->part[q].placed || !b->part[q].fp) {
			continue;
		}
		pcb_court(&b->part[q], c);
		x0 = fmax(c[0], o[0]);
		y0 = fmax(c[1], o[1]);
		x1 = fmin(c[2], o[2]);
		y1 = fmin(c[3], o[3]);
		if (x1 <= x0 || y1 <= y0) {
			continue;
		}
		*court += court_area(&b->part[q], x0, y0, x1, y1);
		for (size_t y = (size_t)((y0 - o[1]) / FILL_CELL);
		     y < h && o[1] + ((double)y * FILL_CELL) < y1; y++) {
			for (size_t x = (size_t)((x0 - o[0]) / FILL_CELL);
			     x < w && o[0] + ((double)x * FILL_CELL) < x1; x++) {
				double cx = o[0] + (((double)x + 0.5) * FILL_CELL);
				double cy = o[1] + (((double)y + 0.5) * FILL_CELL);

				// A cell of a box courtyard's box is in it, as
				// it always was; else by its middle.
				if (pcb_ncourt(&b->part[q]) == 1 &&
				    !pcb_court_piece(&b->part[q], 0).round) {
					t[(y * w) + x] = 1;
				} else if (pcb_court_dist(&b->part[q], cx, cy) <=
					   0) {
					t[(y * w) + x] = 1;
				}
			}
		}
	}
	return t;
}

// The largest rectangle of cells free in t, w by h, by the heights of
// the free columns over each row: its cells x0 y0 x1 y1 (x1, y1 past
// it) into r.
static void largest_free(const char *t, size_t w, size_t h, size_t r[4])
{
	size_t *ht = pcb_alloc((w + 1) * sizeof *ht);
	size_t *st = pcb_alloc((w + 2) * sizeof *st);
	size_t best = 0;

	memset(r, 0, 4 * sizeof *r);
	for (size_t y = 0; y < h; y++) {
		size_t n = 0;

		for (size_t x = 0; x < w; x++) {
			ht[x] = t[(y * w) + x] ? 0 : ht[x] + 1;
		}
		ht[w] = 0;
		for (size_t x = 0; x <= w; x++) {
			while (n && ht[st[n - 1]] >= ht[x]) {
				size_t top = ht[st[--n]];
				size_t left = n ? st[n - 1] + 1 : 0;

				if (top * (x - left) > best) {
					best = top * (x - left);
					r[0] = left;
					r[1] = y + 1 - top;
					r[2] = x;
					r[3] = y + 1;
				}
			}
			st[n++] = x;
		}
	}
	free(ht);
	free(st);
}

// Notes how full the board is: the summed courtyards of its parts, both
// sides, over its area, and its largest empty rectangle, clear of the
// courtyards of both sides and of the cutouts, on a grid of FILL_CELL.
static void fill_note(const struct check *ck)
{
	const struct pcb *b = &ck->b;
	const double *o = b->board;
	double area = board_area(b);
	double court = 0;
	size_t w = 0;
	size_t h = 0;
	size_t r[4];
	char *t = NULL;

	if (o[2] <= o[0] || o[3] <= o[1] || area <= 0) {
		return;
	}
	w = (size_t)((o[2] - o[0]) / FILL_CELL);
	h = (size_t)((o[3] - o[1]) / FILL_CELL);
	t = fill_cells(b, w, h, &court);
	largest_free(t, w, h, r);
	free(t);
	tell(ck, "%s: note: the courtyards of the parts, both sides, cover %.0f%% "
	       "of the board (%.0f of %.0f mm2); its largest empty rectangle "
	       "is %.2f x %.2f mm, from %.3f %.3f to %.3f %.3f\n",
	       b->file, 100 * court / area, court, area,
	       (double)(r[2] - r[0]) * FILL_CELL,
	       (double)(r[3] - r[1]) * FILL_CELL,
	       o[0] + ((double)r[0] * FILL_CELL),
	       o[1] + ((double)r[1] * FILL_CELL),
	       o[0] + ((double)r[2] * FILL_CELL),
	       o[1] + ((double)r[3] * FILL_CELL));
}

// Whether a block statement makes group a block, no copy: a copy's
// section is its source's, checked by the source's.
static int block_named(const struct pcb *b, const char *group)
{
	for (size_t s = 0; s < b->nown; s++) {
		if (!strcmp(b->stmt[s].w[0], "block") && b->stmt[s].n == 2 &&
		    !strcmp(b->stmt[s].w[1], group)) {
			return 1;
		}
	}
	return 0;
}

// Prints the length of the tracks of each net and its vias.
static void print_lengths(const struct pcb *b)
{
	for (size_t k = 0; k < b->nnet; k++) {
		double len = 0;
		int nv = 0;

		for (size_t t = 0; t < b->ntrack; t++) {
			const double *xy = b->track_[t].xy;

			for (size_t j = 1;
			     b->track_[t].net == (int)k && j < b->track_[t].n;
			     j++) {
				len += hypot(xy[2 * j] - xy[(2 * j) - 2],
					     xy[(2 * j) + 1] - xy[(2 * j) - 1]);
			}
		}
		for (size_t v = 0; v < b->nvia; v++) {
			nv += b->via[v].net == (int)k;
		}
		printf("length %s %.3f vias %d\n", b->net[k].name, len, nv);
	}
}

// Frees the labels and the faults told of ck.
static void free_check(struct check *ck)
{
	for (size_t k = 0; ck->labels && k < ck->b.npart; k++) {
		free(ck->labels[k]);
	}
	free((void *)ck->labels);
	for (size_t k = 0; k < ck->ntold; k++) {
		free(ck->told[k]);
	}
	free((void *)ck->told);
}

// Whether the round round block g, the board's or its block's, has
// placed none of its parts: then g is judged by its own section.
static int judged_alone(const struct pcb *b, const char *g)
{
	long s = pcb_block_stmt(b, g);
	const char *t = pcb_section(b, s >= 0 ? b->stmt[s].w[1] : NULL);

	for (size_t q = 0; q < b->npart; q++) {
		size_t n = strlen(g);

		if (!strncmp(b->part[q].name, g, n) &&
		    b->part[q].name[n] == '.' &&
		    (s >= 0 ? t && sec_places(t, b->part[q].name) :
			      b->part[q].placed)) {
			return 0;
		}
	}
	return pcb_section(b, g) != NULL;
}

// Checks the round of group (NULL, the board's) by its section of the
// lock, from its start, if any (a board's section read); of the board
// with none, only the parts that no section places.  Returns whether
// it found a fault.
static int check_round(const char *file, struct pcb_lib *lib, FILE *lock,
		       const char *group, int any, int lengths, int room)
{
	struct check ctx;

	memset(&ctx, 0, sizeof ctx);
	ctx.group = group;
	ctx.bare = !any;
	if (!stream_rewind(lock)) {
		pcb_die("cannot read the lock again");
	}
	pcb_read(&ctx.b, file, lib, lock, group);
	if (!group) {
		pcb_tell_copies(&ctx.b);
	}
	if (!ctx.bare) {
		// A block alone does not tell the board's planes.
		pcb_regions(&ctx.b, !group);
		ctx.areas = pcb_areas(&ctx.b, 0);
		gather(&ctx);
		check_copper(&ctx);
		check_links(&ctx);
		check_viagap(&ctx);
		check_drillgap(&ctx);
		check_keepouts(&ctx);
		check_maskweb(&ctx);
		check_thermal(&ctx);
		check_ends(&ctx);
		check_widths(&ctx);
		check_closed(&ctx);
		check_on(&ctx);
		check_tracks(&ctx);
		check_zoned(&ctx);
		check_silk(&ctx);
		check_parts(&ctx);
		check_outline(&ctx);
	}
	check_lock(&ctx);
	if (!ctx.bare) {
		check_nets(&ctx);
		check_rails(&ctx);
		check_zonegap(&ctx);
		decaps(&ctx);
		check_probes(&ctx);
		notes(&ctx);
		doubled(&ctx);
		paired(&ctx);
	}
	if (!group && !ctx.bare) {
		fill_note(&ctx);
		if (room) {
			rooms(&ctx);
		}
		if (lengths) {
			print_lengths(&ctx.b);
			loops(&ctx);
		}
	}
	// The blocks the round round them has not placed yet, by their own
	// sections, the outer first.
	for (size_t s = 0; !group && s < ctx.b.nown; s++) {
		const struct pcb_stmt *st = &ctx.b.stmt[s];

		if (!strcmp(st->w[0], "block") && st->n == 2 &&
		    block_named(&ctx.b, st->w[1]) &&
		    judged_alone(&ctx.b, st->w[1])) {
			ctx.faults |= check_round(file, lib, lock, st->w[1],
						  1, 0, 0);
		}
	}
	pcb_free_areas(&ctx.b, ctx.areas);
	free_check(&ctx);
	ctx.faults |= ctx.b.failed;
	pcb_free(&ctx.b);
	return ctx.faults;
}

int main(int argc, char **argv)
{
	static const char usage[] = "usage: pcbcheck [-l] [-r] [-L LIB]... "
				    "board.pcb < board.lock";
	struct pcb_lib lib = { NULL, 0, NULL, 0, 0, 0 };
	FILE *lock = tmpfile();
	char line[BUFSIZ];
	int any = 0; // Whether the lock has the board's section.
	int head = 1;
	int i = 1;
	int lengths = 0;
	int room = 0;
	int failed = 0;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if (!strcmp(argv[i], "-l")) {
			lengths = 1;
		} else if (!strcmp(argv[i], "-r")) {
			room = 1;
		} else if (!strcmp(argv[i], "-L") && i + 1 < argc) {
			pcb_add_lib(&lib, argv[++i]);
		} else {
			pcb_die("%s", usage);
		}
	}
	if (i != argc - 1) {
		pcb_die("%s", usage);
	}
	if (!lock) {
		pcb_die("cannot write a temporary file");
	}
	// Each round reads the lock anew; the board's section comes first.
	while (fgets(line, sizeof line, stdin)) {
		head = head && strncmp(line, "group ", 6) != 0;
		any = any || (head && line[0] != '#' && line[0] != '\n');
		if (fputs(line, lock) == EOF) {
			pcb_die("cannot write a temporary file");
		}
	}
	failed = check_round(argv[i], &lib, lock, NULL, any, lengths, room);
	(void)fclose(lock);
	pcb_free_lib(&lib);
	return failed;
}
