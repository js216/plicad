// SPDX-License-Identifier: GPL-3.0-only
// pcbgeom.h -- The shapes of copper and the rules between them
// Copyright (c) 2026 Jakob Kastelic

// One set of shapes and distances for the router and the checker, so
// the router lays no copper the checker faults: a pad by its shape (a
// box, or a disk for a round pad), a track as a segment with round ends,
// a via as a disk, to the copper and to the openings of the mask alike.

#ifndef PCBGEOM_H
#define PCBGEOM_H

#include "pcbsrc.h"

#define PCB_SLACK 1e-6 // What a rule lets go of rounding, in mm.
#define PCB_TOUCH 1e-9 // Copper this near touches, in mm.

// A piece of copper: a segment from a to b (a point, for a round pad or
// a via) grown by r, or with rect the box a-b; on a layer (-1 every
// layer); its net; a via, or a pad (part and pad, else -1), or a segment
// of a track of connection link (else -1); and what it is, for a
// message: a pad's part, a track's net, "a via".
struct pcb_piece {
	int net, layer, rect, via;
	double ax, ay, bx, by, r;
	const char *what;
	long part, pad, link;
};

// The piece of pad k of placed part q.
struct pcb_piece pcb_pad_piece(const struct pcb *b, size_t q, size_t k);
// The piece of segment j (from point j - 1 to j) of track t.
struct pcb_piece pcb_seg_piece(const struct pcb *b, const struct pcb_track *t,
			       size_t j);
// The piece of via v.
struct pcb_piece pcb_via_piece(const struct pcb *b, const struct pcb_via *v);
// The piece of a track of net n on layer l from a to c, of width w; of
// a via (l < 0), a disk at a of diameter w.
struct pcb_piece pcb_new_piece(int n, int l, struct pcb_seg s, double w);
// The distance between two segments.
double pcb_seg_seg(const struct pcb_seg st[2]);
// The gap between two pieces of copper, 0 where they touch or overlap.
double pcb_gap(const struct pcb_piece *a, const struct pcb_piece *b);
// Whether two pieces share a layer.
int pcb_same_layer(const struct pcb_piece *a, const struct pcb_piece *b);
// The distance between two boxes, x0 y0 x1 y1; 0 if they overlap.
double pcb_box_gap(const double *a, const double *c);

// A rule a piece of copper breaks: its name (clearance, edge, viagap,
// maskweb, drillgap, keepout, strip), its value and the distance; what
// it comes near, as the router names what is in the way (a part NAME
// (REF), a net, "the edge", a statement) and as a fault names it (pad
// PART.PAD (REF), a track of NET); and where.
struct pcb_breach {
	const char *rule;
	double limit, d;
	char who[1200];
	char what[1200];
	double at[2];
};

// Whether piece p (a track's segment, or a via) keeps every rule of
// copper against the board as it stands, the copper of other nets and
// the pads of its own: the clearance from the copper of other nets on
// its layer; with edge, the edge rule (a group laid out alone has no
// outline); of a via, the via gap from the pads of its net soldered,
// the mask web from every opening soldered, rule drillgap from every
// other drill and the keep-outs of the holes; of a track, the boxes
// closed to its net and, on an outer layer, the keep-outs of the holes
// of other nets.  The first rule broken goes to br, if not NULL.
int pcb_piece_legal(const struct pcb *b, const struct pcb_piece *p, int edge,
		    struct pcb_breach *br);
// The same of all the copper of connection l.
int pcb_link_legal(const struct pcb *b, long l, int edge,
		   struct pcb_breach *br);
// The words of breach br: "comes D mm from WHAT at X Y, under RULE V",
// or of a rule of no distance what it is in, into buf of n.
void pcb_breach_text(const struct pcb_breach *br, char *buf, size_t n);
// Whether piece p, a segment of a track on an outer layer (the top or
// the bottom, where a screw's head and washer sit), comes into the
// keep-out of a hole of another net (pcbfp(5)): the hole, as PART.PAD
// (REF), into why of n, and the point of p nearest it into at; returns
// its part plus 1, or 0.
int pcb_track_keepout(const struct pcb *b, const struct pcb_piece *p,
		      char *why, size_t n, double at[2]);
// Whether connection l (-1 none) is a neck: the track from a pad to its
// via (of a plane, or of a layer change) or to its plane, the one copper
// that may be narrower than the connections of its pad, as wide as
// pcb_neck_width says and held to that alone.
int pcb_is_neck(const struct pcb *b, long l);
// Whether area l of b is laid in the round read: of the board's, any;
// of a block's, one of things all the round knows (pcb_round_knows;
// another is the board's, where what crosses it may cut it).
int pcb_zone_here(const struct pcb *b, size_t l);
// The area of its own net, of the copper a laid (pcb_areas), here
// (pcb_zone_here), that a
// segment of track t lies on whole, its width and all, in one piece the
// area keeps; its index into *j; or NULL.  The area joins what the
// segment joins, so the segment doubles it.  A neck, a pad's to its via
// or plane, is none.
const struct pcb_region *pcb_track_zoned(const struct pcb *b,
					 const struct pcb_area *a,
					 const struct pcb_track *t, size_t *j);

// The index of a board's copper by place, b->index: a grid of cells
// over the board, each listing the pads, the segments of tracks and the
// vias whose boxes reach into it, so pcb_piece_legal and
// pcb_track_keepout look at the copper about a piece alone, not at the
// whole board, and come to the same answer.  It holds while the parts
// stand still and their pads keep their nets; copper added since is
// indexed as it is first looked at; copper taken off or changed is
// told by pcb_index_stale, and the index is then made anew.
void pcb_index_build(struct pcb *b);
// Tells the index of b, if any, that copper was taken off or changed.
void pcb_index_stale(const struct pcb *b);
// Frees the index of b, if any.
void pcb_index_free(struct pcb *b);

#endif
