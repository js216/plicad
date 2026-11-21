// SPDX-License-Identifier: GPL-3.0-only
// pcbsrc.h -- The board source, its netlist, footprints and lock
// Copyright (c) 2026 Jakob Kastelic

// The reader of pcbplace, pcbroute, pcbcheck and pcbgerber: see pcb(5)
// and pcbfp(5).  Lengths are in mm, y up; angles in degrees.

#ifndef PCBSRC_H
#define PCBSRC_H

#include "pgon.h"
#include <stdio.h>
#include <stdlib.h>

enum { PAD_RECT, PAD_RRECT, PAD_CIRCLE }; // The shapes of pads.
enum { LAYER_SIGNAL, LAYER_PLANE }; // The kinds of copper layers.
enum { PCB_CUTS = 8 }; // The most cutouts of a board.

// A pad of a footprint: its name (the pin number), its shape and its
// box from the origin of the footprint, as seen from the top; a hole
// pad is drilled and plated, on every copper layer.  A pad without paste
// (nopaste) is a contact pad, never soldered.  A hole a screw goes
// through has a keep-out, a circle of diameter keep round it (0 for
// none), which keeps the parts of both sides off, and the vias.
struct fp_pad {
	char *name;
	int shape, hole, nopaste;
	double x, y, w, h, drill, keep;
};

// A line of the silkscreen of a footprint: its width and points.
struct fp_line {
	double w, *xy;
	size_t n;
};

// A piece of a courtyard: a box, x0 y0 x1 y1, or, round, a circle,
// x y r.
struct fp_court {
	int round;
	double v[4];
};

struct fp {
	char *name;
	struct fp_pad *pad;
	size_t npad;
	// The courtyard, which keeps other parts off: the union of its
	// pieces, and their box.
	struct fp_court *court_piece;
	size_t ncourt;
	double court[4];
	struct fp_line *silk;
	size_t nsilk;
};

// A part: its name from the schematic (ch1.gain.rf), its designator,
// values and footprint, where it stands (rot a multiple of 90), and the
// statement that placed it, as its words, once known.
struct pcb_part {
	char *name, *ref, *type, *value, *mpn, *pins;
	struct fp *fp;
	double x, y;
	int rot, bottom, placed, line;
	int unplaced; // Of a group an unplaced statement names: no footprint.
	// Fixed outside the group laid out on the board: placed by its fix
	// statement, never written in the group's section; or, of
	// PCB_FOREIGN_PART, of another block whose place the round knows,
	// an obstacle.
	int outside;
	char *by;
};

// A pad of a part on a net: the part and the index of its pad.
struct pcb_end {
	size_t part, pad;
};

// A point on the board.
struct pcb_pt {
	double x, y;
};

// A segment from a to b.
struct pcb_seg {
	struct pcb_pt a, b;
};

// A disk: its center and radius.
struct pcb_disk {
	double x, y, r;
};

// A net: its name, the layer of its plane (of the first region of its
// plane; -1 for none), the width of its tracks and its pads; global, and its class (NULL for none), as the
// netlist says.
struct pcb_net {
	char *name, *klass;
	int global, plane;
	int waits; // It has pins on parts unplaced, and so is not whole.
	double width;
	struct pcb_end *end;
	size_t nend;
};

struct pcb_layer {
	char *name;
	int kind;
	// Its rule zonegap D on LAYER, and that statement's line (0 for
	// none: the board's).
	double zonegap;
	int zoneline;
};

// A region of a plane, of a statement layer NAME plane NET [over
// THING...], its line and words: its layer, its net (-1 for none of the
// netlist) and the net's name; whole, the whole layer, or the box of
// the things named (each a part or a group, their parts' courtyards as
// they stand, or a pin, its pads), grown by rule planemargin
// (pcb_regions).  A box of no part placed has box[2] < box[0].  Open,
// a region of things not all placed in a block's round, not laid there:
// its box is the whole layer and it is drawn by no plot.
// An area (area NET on LAYER over THING... [GAP]) is a region too, of a
// signal layer: the box of its things, grown by its gap, filled with
// copper of its net, which is no plane's for it; or, of area NET on
// LAYER poly X Y... of PART, the polygon of the npoly points poly (x and
// y by turns) of the part, its one thing, turned and moved with it as
// its pads are, and box the polygon's box on the board.  Cut, of a
// region of a plane over things, is its box less the box of each region
// before it of another net on its layer grown by rule zonegap
// (pcb_regions), the region as cut, which a via must stand in whole.
struct pcb_region {
	int layer, net, line, whole, open;
	char *name, *by;
	char **thing;
	size_t nthing;
	double box[4];
	int area;
	double gap;
	double *poly;
	size_t npoly;
	struct pg_set cut;
};

// How far a plane keeps in from the outline and the cutouts, in mm.
#define PCB_PLANE_INSET 0.3

// The copper of an area, or of a region of a plane over things, as laid
// (pcb_areas): cut, its pieces, each one outline and its holes; kept[p]
// whether piece p is copper.  An area is its polygon or box, cut back by
// rule edge from the outline and the cutouts, less the clearance round
// the pads, holes, tracks and vias of other nets on its layer, and less
// rule zonegap round the copper of each area before it of another net
// there; a piece of it that holds no pad or hole of its net, nor a via
// of a connection of the round, is dropped.  A region is
// its box as cut, PCB_PLANE_INSET in from the edge, less the clearance
// round what is not of its net and round each pad of its net it
// relieves; every piece of it is copper.
struct pcb_area {
	struct pg_set cut;
	char *kept;
};


// A connection of a net: the copper from one pad to another (a and b,
// each PART.PAD), or from a pad to its via (b "via"), of width w; or,
// a tee, from pad a to the point at on the copper of the connection
// whose first pad is b.  The lock keeps the copper by connection, so an
// edit makes anew only the connections it touches.
struct pcb_link {
	int net;
	char *a, *b;
	double w;
	int tee;
	struct pcb_pt at;
};

// The copper the router makes, each of a connection (link, -1 none; or
// PCB_FOREIGN, of another block whose place the round knows, an
// obstacle never written).
enum { PCB_FOREIGN = -2, PCB_FOREIGN_PART = 2 };
struct pcb_track {
	int net, layer, link;
	double w, *xy;
	size_t n;
};

struct pcb_via {
	int net, link;
	double x, y, dia, drill;
};

// A statement of the source: its words and line.
struct pcb_stmt {
	char **w;
	int n, line;
};

// A block copied from another (block GROUP as GROUP): the copy, its
// source and the line; whether the two are of the same parts and nets
// (ok), and then the net of the copy for each net of the source (-1 for
// none); and the statements of the copy placing what one of its
// source's places, each replaced by the source's (by index), and the
// lines they were on.
struct pcb_copy {
	char *group, *src;
	int line, ok;
	long *net;
	long link_net; // Of the copy of a section: the net of the link last.
	size_t *dup, ndup;
	int *dup_line;
};

// A box of the board closed to tracks by a statement, its line and
// words: to the tracks of the net, on every layer (pass, layer -1); or,
// net -1, to those of every net with no pad on the part, on the layer
// of the part's side (clear).
struct pcb_closed {
	double box[4];
	int net, line;
	char *by;
	size_t part;
	int layer;
};

struct pcb {
	const char *file;
	double board[4]; // The outline, a rectangle.
	// The cutouts, rectangles through the board, which are edge like
	// the outline, and the radii of their corners.
	double cut[PCB_CUTS][4], cutr[PCB_CUTS];
	size_t ncut;
	double clearance, track, via_dia, via_drill, edge;
	// The classes of class CLASS width W: their names and widths.
	char **klass;
	double *class_width;
	size_t nclass;
	// From a pad's edge to the ring of a via of its net (the via joined
	// to it by a neck track), and the least web of solder mask between
	// two openings, or between an opening and a via, which is tented.
	double viagap, maskweb;
	// The least web of board between the walls of two drills, of any
	// nets: vias, plated and unplated holes.
	double drillgap;
	// The longest track of a supply in one connection, on a board with
	// inner layers, where a rail is a plane, a region or an area.
	double railtrack;
	// The most copper from a decoupling capacitor's pad to its pin.
	double decap;
	// The least room from a test point's pad to another part's courtyard.
	double probe;
	// The size of a designator, which the rule tries first and a ref
	// statement takes when it says none.
	double refsize;
	// The least gap between two zones of other nets on one layer: the
	// planes, the regions of planes and the areas.
	double zonegap;
	int zoneline; // The line of rule zonegap, 0 for none.
	char **edge_except;
	size_t nexcept;
	struct pcb_layer *layer;
	size_t nlayer;
	// The regions of the planes, in the order of the source, and how
	// far one reaches past the courtyards it is laid over.
	struct pcb_region *region;
	size_t nregion;
	double planemargin;
	struct pcb_part *part;
	size_t npart;
	struct pcb_net *net;
	size_t nnet;
	struct pcb_track *track_;
	size_t ntrack;
	struct pcb_via *via;
	size_t nvia;
	struct pcb_link *link;
	size_t nlink;
	struct pcb_stmt *stmt;
	// The first nown are the source's own; a copy's, after them, are
	// told no fault of: the statement it was taken from is.
	size_t nstmt, nown;
	// The copies: the statements of each source's parts and nets, renamed,
	// are among the statements, so each program reads a copy's parts as
	// placed and routed like its source's.
	struct pcb_copy *copy;
	size_t ncopy;
	// The blocks with no part fixed laid out where they stand, two of
	// their parts placed against parts fixed outside them (pcb_fixed_in).
	char **rooted;
	size_t nrooted;
	// The boxes closed to tracks, once pcb_closed has made them.
	struct pcb_closed *closed;
	size_t nclosed;
	// The copper by place, while a program keeps one (pcbgeom.h), or
	// NULL.
	struct pcb_index *index;
	// For each net, the words its copper was made from, and its pads as
	// they stood then, a line each (pcb_net_pads).
	char **netby, ***netpad;
	size_t *nnetpad;
	int failed; // Set by pcb_error.
	// A part of a group is placed in the board's round, in no block, or
	// a page is made a block: the board's round is not laid out.
	int loose;
	// The group laid out holds a part fixed: it is laid out where it
	// stands, on the board, among the parts fixed outside it.
	int onboard;
	int mute; // A read after the first: pcb_error prints nothing.
	// The section of the lock read and written (a group laid out alone,
	// or NULL for the board), and the other sections as they were read,
	// by name ("" the board's), passed on unchanged.
	const char *group;
	char **sec_name, **sec_text;
	size_t nsec;
	// Of each section read, whether it is current: each block its round
	// places whole stands in it as that block's section has it now (0
	// not told yet, 1 current, 2 not); nsec_now of them.
	int *sec_now;
	size_t nsec_now;
	// The parts are placed in this run (pcbplace): a block whose place
	// leans on the parts of the group laid out is not seen in its round.
	int placing;
};

// A pad as it stands on the board: its center, its size along x and y,
// the copper layer it is on (0 the top, nlayer - 1 the bottom; -1 every
// layer, for a hole), and its shape.
struct pcb_spot {
	double x, y, w, h, drill;
	int layer, shape;
};

// The footprint library of a run: the directories of the footprints of
// each library (-L LIB, LIB/footprints), and the footprints read so far,
// by name, which every board read shares; whether a read has told the
// faults of the source, which each pass reads anew; and whether the
// program places the parts (pcb, placing).
struct pcb_lib {
	char **dir;
	size_t ndir;
	struct fp **fp;
	size_t nfp;
	int told;
	int placing;
};
// Adds the footprints of the library at path to l.
void pcb_add_lib(struct pcb_lib *l, const char *path);
// Frees the directories of l.
void pcb_free_lib(struct pcb_lib *l);

void *pcb_alloc(size_t n);
void *pcb_grow(void *p, size_t n, size_t size);
char *pcb_strdup(const char *s);
void pcb_warn(const char *fmt, ...);
#define pcb_die(...) (pcb_warn(__VA_ARGS__), exit(EXIT_FAILURE))
// Prints a fault of the source and goes on; the exit status will be 1.
// It begins with the name it is about, as pcb_named finds it in the
// fault's own words (past the statement it quotes), else in all of it.
void pcb_error(struct pcb *b, int line, const char *fmt, ...);
// The length of the name of a thing of the board that word w, n long,
// is or starts: a net, a part or a group of parts, or of a pin, its
// part's; 0 for none.
size_t pcb_names(const struct pcb *b, const char *w, size_t n);
// Prints the message s to f after the first name of a thing of the
// board (pcb_names) in it from w on, so a grep of a net's or a group's
// name finds it; returns 0, printing nothing, if there is none.
int pcb_named(FILE *f, const struct pcb *b, const char *s, const char *w);

// Reads the source, its netlist and footprints (from the directory
// footprints next to the source, then those of lib), and the lock from
// f (which may be NULL): its section of the group (group GROUP up to the
// next), or for a NULL group the board's (before any group line); the
// other sections are kept as they are.
void pcb_read(struct pcb *b, const char *file, struct pcb_lib *lib, FILE *lock,
	      const char *group);
// Frees what pcb_read and the programs made of the board, but the
// footprints, which every board read shares.
void pcb_free(struct pcb *b);
// Writes the lock: the section read made anew (the parts placed and the
// copper), the others as they were, the board's first and the groups'
// in the order of their names.
void pcb_write_lock(const struct pcb *b, FILE *f);
// A run of a program over the lock of the source file, its footprints
// from lib: over one section, the group's (NULL, the board's), read from
// in (which may be NULL: nothing locked yet), the whole lock written to
// out; and the program's own, ctx, the same for every pass.
struct pcb_run {
	const char *file;
	struct pcb_lib *lib;
	const char *group;
	FILE *in;
	FILE *out;
	void *ctx;
};
// A pass of a program over the section of r; returns non-zero on a
// fault.
typedef int pcb_pass(const struct pcb_run *r);
// Runs pass over the one round of r: the group's (a group of a block
// statement), or the board's (group NULL).  A copy is no pass: its
// sections become its source's, renamed part for part and net for net.
// Of a group of no block statement, or of one in a copy, the lock is
// written as it was read, with a note.  The lock is read from the in of
// r and written to its out.  Returns non-zero if the pass failed.
int pcb_round(const struct pcb_run *r, pcb_pass *pass);
// Tells the faults of the copies (block GROUP as GROUP): a source that
// is no block, or is or holds a copy; a copy and source of which one
// holds the other, or the source shallower; the two not of the same
// parts and nets; a statement of the copy placing what one of its
// source's places.
void pcb_tell_copies(struct pcb *b);
// The block statement of the deepest group below its page that holds
// the part or group of the name, or -1.
long pcb_block_stmt(const struct pcb *b, const char *name);
// Whether a fix statement fixes a part of the group, or the group is
// or holds a block laid where it stands by its roots (rooted).
int pcb_fixed_in(const struct pcb *b, const char *group);
// Whether the round of block g sees block o (pcb(5), Blocks): the
// places on the board of both are known before the round, neither holds
// the other, no block holding o that the round sees holds it, and, of a
// board read placing (placing), o's place leans on no part of g.
int pcb_sees(const struct pcb *b, const char *g, const char *o);
// Whether net n is routed in the round of group scope (NULL, the
// board's): all its pads of the group; of a group laid out on the
// board, in no other block, some, the rest on parts fixed outside it
// of no block.
int pcb_net_routed(const struct pcb *b, const char *scope, size_t n);
// Whether the round of block home (NULL, the board's) knows where thing
// stands, a part, pin or group: one of home; of a block in no other
// with a fixed part and no copy, a part fixed outside it, or its pin.
// A deeper block's round knows not where the parts of the rounds round
// it stand.
int pcb_round_knows(const struct pcb *b, const char *thing, const char *home);
// The block whose round lays statement st of tracks, or NULL for that
// of its net (pcb_net_routed): of the pins it names in order, the first
// whose deepest block, or a block holding that one, holds them all,
// the deepest such (pcb(5), Blocks).
const char *pcb_stmt_home(const struct pcb *b, const struct pcb_stmt *st);
// The statement that places part k: a place or fix statement naming it
// (the last), else one placing a group of it whole (the first), or NULL.
const struct pcb_stmt *pcb_placed_by(const struct pcb *b, size_t k);
// Reads the words w of the command line from w[i] on (n in all):
// GROUP, the source and the lock (the file, stdin for none, NULL for a
// file that is not there: nothing locked yet) into r; dies with usage
// on any other, and on a GROUP that is a file, the group left out.
void pcb_round_args(struct pcb_run *r, int n, char **w, int i, const char *u);
// Whether connection l (or -1) has a pad that stands elsewhere than
// when its copper was made, by its net's record of its pads: the router
// makes it anew, so its copper is no obstacle to placing.
int pcb_link_anew(const struct pcb *b, int l);
// The text of a section of the lock as read, or NULL.
char *pcb_section(const struct pcb *b, const char *group);
// Where pad k of part q stands: its footprint turned by the part's rot,
// on the bottom mirrored about its x axis first (pcb(5)).
void pcb_spot(const struct pcb *b, const struct pcb_part *q, size_t k,
	      struct pcb_spot *s);
// The courtyard of a placed part, on the board, mirrored and turned as
// its pads are (pcb_spot): the box of it.
void pcb_court(const struct pcb_part *q, double c[4]);
// The pieces of the courtyard of a placed part, on the board as
// pcb_court: how many, and piece i (one, the box, for a footprint of no
// court record).
size_t pcb_ncourt(const struct pcb_part *q);
struct fp_court pcb_court_piece(const struct pcb_part *q, size_t i);
// Whether the courtyards of placed parts q and o, whatever their sides,
// overlap by more than eps; whether the courtyard of q overlaps box c
// (x0 y0 x1 y1) by more than eps.
int pcb_courts_meet(const struct pcb_part *q, const struct pcb_part *o,
		    double eps);
int pcb_court_meets_box(const struct pcb_part *q, const double c[4],
			double eps);
// The distance from (x, y) to the courtyard of q, 0 inside it.
double pcb_court_dist(const struct pcb_part *q, double x, double y);
// The least distance from the courtyard of q, shrunk by in, to the
// edge, as pcb_edge_dist measures it.
double pcb_court_edge(const struct pcb *b, const struct pcb_part *q, double in);
// The distance from a piece of copper to the edge, the outline and the
// cutouts with their round corners: from the segment s (x0 y0 x1 y1)
// grown by r, or with box set from the box s; 0 where it crosses into a
// cutout, less than 0 off the outline or into a round corner.  The
// point of the piece nearest the edge goes to at, unless NULL.
double pcb_edge_dist(const struct pcb *b, int box, const double s[4], double r,
		     double at[2]);
// Makes the boxes the pass and clear statements close to tracks, of the
// parts as they stand: of pass NET WAY of THING, the strip from the box
// of THING (cutout [N]; a part's courtyard; a group's, the box of its
// parts' courtyards; a pin's, its pads') straight out, the way opposite
// WAY, past the board's edge, or with to THING2 up to the near side of
// THING2's box (a fault if that is not on that side); of clear PART|GROUP, the courtyard of the part, or of
// each part of the group, on the layer of its side.  A statement that names no
// net, way, thing or part is a fault, told for the board; one of a
// thing not placed here, or of a cutout for a group alone, closes
// nothing.
void pcb_closed(struct pcb *b);
// Makes the boxes of the regions of the planes, of the parts as they
// stand: a whole layer's past any board; of over THING..., the box of
// the courtyards of the parts named, or of the groups', or of the pads
// of the pins, grown by rule planemargin.  For a group laid out alone every region is open, and
// for a group laid out on the board each of things not all placed in
// its round: the regions hold on the board.  Then each region over
// things as cut (its cut).  With tell, the faults: a thing that is no
// part, group or pin, and a net not of the netlist.
void pcb_regions(struct pcb *b, int tell);
// Whether the region g of a plane holds the disk at (x, y) of radius r
// whole: in its box as cut (its cut).
int pcb_region_holds(const struct pcb *b, const struct pcb_region *g,
		     double x, double y, double r);
// The region of the plane of net n on layer l (on any layer, for l < 0)
// that holds the disk at (x, y) of radius r, or NULL; an area is none.
const struct pcb_region *pcb_region_at(const struct pcb *b, int n, int l,
				       double x, double y, double r);
// Marks in on, by piece, each piece of the clean set cut on layer that
// holds pad e of a placed part, on that layer or a hole: their copper
// overlaps by more than a sliver, the piece reaching into the pad's
// core, its shape less rule clearance all round (but no more than a
// quarter of its width or height); a pad whose middle is on the edge
// of a piece, or a little off it, is held.  The pour keeps an area's
// pieces so and pcbcheck joins a pad to them so.
void pcb_pad_pieces(const struct pcb *b, const struct pg_set *cut, int layer,
		    struct pcb_end e, char *on);
// The copper of each region of b as laid, by its index: of each area,
// laid in the order of the source, and with planes of each region of a
// plane over things; of any other region none (no rings).  Freed by
// pcb_free_areas.
struct pcb_area *pcb_areas(const struct pcb *b, int planes);
void pcb_free_areas(const struct pcb *b, struct pcb_area *a);
// Whether box c is closed to the tracks of net n.
int pcb_closed_to(const struct pcb *b, const struct pcb_closed *c, int n);
// Makes of a box the strip a net passing it on the way (0 right, 1 up,
// 2 left, 3 down) may not take: from its side away from the way
// straight out, past the edge of any board.
void pcb_strip(double box[4], int way);
// The box closed to the tracks of net n on layer l that the segment s
// (x0 y0 x1 y1) of one, r from its middle to its edge, comes into, or
// NULL; the point of the segment nearest the box goes to at, unless
// NULL.
const struct pcb_closed *pcb_in_closed(const struct pcb *b, int n, int l,
				       const double s[4], double r,
				       double at[2]);
// The layer the copper between pads a and c of net n runs on: of a
// statement on LAYER PIN PIN naming their pins, either first; else of on
// LAYER NET; else the layer of pad a, or, a a hole, of pad c, or, both
// holes, the top.
int pcb_on_layer(const struct pcb *b, int n, struct pcb_end a,
		 struct pcb_end c);
// The statement on LAYER PIN PIN whose first pin is the pin of pad k of
// part q, or via PIN by PIN2 naming it, or NULL: the pad is joined by
// the track of that statement, or of the one via PIN by PIN2 asks for.
const struct pcb_stmt *pcb_on_from(const struct pcb *b, size_t q, size_t k);
// The same of every pad at once, t[q][k], made in one pass over the
// statements; freed by pcb_free_on_table.
const struct pcb_stmt ***pcb_on_table(const struct pcb *b);
void pcb_free_on_table(const struct pcb *b, const struct pcb_stmt ***t);
// The distance a via statement via PIN WAY DIST says, in mm, or NAN
// for none or no number above 0 and below VIA_DIST_MAX.
#define VIA_DIST_MAX 10.0
double pcb_via_dist(const struct pcb_stmt *st);
// Whether st is a via statement of a form that is one: via PIN WAY, via
// PIN WAY DIST, or via PIN at DX DY of PART.
int pcb_is_via(const struct pcb_stmt *st);
// Whether st is via PIN by PIN2: PIN has no via of its own, and joins
// its plane through PIN2's (pcb_on_table marks it).
int pcb_is_via_by(const struct pcb_stmt *st);
// Whether pin word s names one pad of its pin, PART.PIN/N (pcb_pin: the
// N-th pad of the pin, as the lock names it), not all of them.
int pcb_one_pad(const char *s);
// The place on the board of the via of via PIN at DX DY of PART: the
// point DX DY of PART's frame (pcb_part_pt), into *p; returns 0 if st
// is none of that form, of numbers and a part placed.
int pcb_via_point(const struct pcb *b, const struct pcb_stmt *st,
		  struct pcb_pt *p);
// The zone gap of layer l: its rule zonegap D on LAYER, else the
// board's.
double pcb_zonegap(const struct pcb *b, int l);
// A statement track PIN PIN [on LAYER] [width W] poly X Y [via X Y]...
// of PART, read: the pads of its two pins, their net, the layer said
// (-1 for none), the width said (NAN for none), the part, and its n
// points (x and y by turns in xy, in the part's frame), via[i] set of
// a point where a via takes the track to the other layer.
struct pcb_trackst {
	struct pcb_end pin[2];
	int net, layer;
	double w;
	size_t part, n;
	double *xy;
	char *via;
};
// Reads statement st as a track statement into t (freed by
// pcb_free_trackst); returns 0 if it is none, and of one that is
// malformed puts the fault into why of room len, unless why is NULL.
int pcb_trackst(const struct pcb *b, const struct pcb_stmt *st,
		struct pcb_trackst *t, char *why, size_t len);
void pcb_free_trackst(struct pcb_trackst *t);
// The point (x, y) of the frame of part q on the board: turned and
// moved with the part as its pads are.
struct pcb_pt pcb_part_pt(const struct pcb_part *q, double x, double y);
// The layer a track statement's run goes on to at a via, from layer l:
// the bottom from the top, else the top.
int pcb_trackst_other(const struct pcb *b, int l);
// A run of the copper of a track statement: its layer and its n points
// on the board, x and y by turns.
struct pcb_trackrun {
	int layer;
	double *xy;
	size_t n;
};
// The copper of track statement t, its parts placed, as it stands: from
// the center of its first pin's pad through its points to the center of
// its second's, a run on each layer, each but the last ended by a via
// (at its last point) to the next; the first on the layer said, else
// that of the first pad (a hole: the top).  The runs go to run (room
// for t->n + 1), their number to *nrun.  Returns 0, the fault in why of
// room len, if a pad is not on the layer of its end of the copper; the
// runs are then freed.
int pcb_trackst_runs(const struct pcb *b, const struct pcb_trackst *t,
		     struct pcb_trackrun *run, size_t *nrun, char *why,
		     size_t len);
// The keep-out of pad k of part q, a hole a screw goes through: its
// center and radius on the board; returns 0 if it has none.
int pcb_keepout(const struct pcb *b, const struct pcb_part *q, size_t k,
		struct pcb_disk *d);
// Whether placed parts q and o clash: their courtyards overlap on one
// side, or a keep-out of either overlaps the courtyard of the other
// (a keep-out is on both sides), whatever their nets.  The fault, in
// words that name both, goes to why, of room n.
int pcb_clash(const struct pcb *b, const struct pcb_part *q,
	      const struct pcb_part *o, char *why, size_t n);
// Whether a circle at (x, y) of radius rad (a via) overlaps the keep-out
// of a hole of placed part o; which goes to why, of room n.
int pcb_keeps(const struct pcb *b, const struct pcb_part *o, double x, double y,
	      double rad, char *why, size_t n);
// Whether such a circle overlaps the keep-out of a hole of any placed
// part of the board.
int pcb_in_keepout(const struct pcb *b, double x, double y, double rad,
		   char *why, size_t n);
// Finds a pin, PART.PIN (by number, or by name for a part with pin
// names): the part, and the first pad of the pin; returns 0 if none.
int pcb_pin(const struct pcb *b, const char *s, struct pcb_end *at);
// The net of pad k of part q, or -1.
int pcb_net_of(const struct pcb *b, size_t q, size_t k);
// The words of a statement, joined.
char *pcb_words(char **w, int n);
// What part k is placed by, as the lock keeps it: the nets of its pads,
// pad by pad, and the statement's words ("nets 1 GND 2 OUT by place
// ..."), so the part is placed again when either changes (its turn
// depends on its nets).
char *pcb_by(const struct pcb *b, size_t k, const struct pcb_stmt *st);
// The pads of net k as they stand, a line each ("ch1.gain.rf.1 90.5500
// -126.5500 0.8000 0.9500 top": the pad by its part and name, its
// center, its size along x and y, and its layer, top, bottom or all),
// in the order of the net, those placed alone (a group laid out alone
// places only its own).  The count goes to *n.
char **pcb_net_pads(const struct pcb *b, size_t k, size_t *n);
// The statements about net k as a whole (path, fork, via, on), joined by " ; ":
// what its copper is made from.  The widths are each connection's.
char *pcb_net_words(const struct pcb *b, size_t k);
// The name of pad k of part q as the lock and the links name it:
// PART.PAD.
char *pcb_pad_key(const struct pcb *b, size_t q, size_t k);
// The width of the copper between pads a and b of net n (PART.PAD; b
// "via" for a pad's via): of a statement width PIN PIN W naming them,
// else the net's (width NET W), else its class's (class CLASS width W),
// else rule track.
double pcb_link_width(const struct pcb *b, int n, const char *a,
		      const char *bb);
// The width of the neck of pad k of part q on net n, to its via, or of
// a plane's net to its plane, or its net's copper with a via (no room
// for its own): the net's, but no wider than the pad (its narrow side),
// so it clears the pads beside it; of a plane's net on a part of two
// pins, which takes heat alike at its two pads, no wider than the copper
// that joins its other pad (the widest of its tracks, or its own neck
// on a plane too).
double pcb_neck_width(const struct pcb *b, size_t q, size_t k, int n);
// The width of the copper of net n from pad e, of key a, to pad bb (or
// a tee on the connection of pad bb): of a plane's net its neck
// (pcb_neck_width: the track by which a pad with no room for its via
// joins its net's copper, or a decoupling capacitor its pin), but for
// the track of a statement on LAYER PIN PIN or path naming the two (of
// path, one after the other); that and
// the copper of any other net pcb_link_width.  The router lays it and
// the checker holds it to it.
double pcb_pads_width(const struct pcb *b, int n, struct pcb_end e,
		      const char *a, const char *bb);
// Adds a connection; returns its index.
int pcb_add_link(struct pcb *b, int n, const char *a, const char *bb, double w);
// The designator of a part, or its name if it has none: for the lock,
// the messages and the traces, which name a part by both.
const char *pcb_ref(const struct pcb_part *q);
// The layer of a name, or -1.
int pcb_layer(const struct pcb *b, const char *name);
// A stroke of the silkscreen on the board: its width, its ends, the
// part it belongs to (of a text statement, the number of parts and the
// statement's index), and its side.
struct pcb_stroke {
	double w, x0, y0, x1, y1;
	size_t part;
	int ref; // A stroke of a text (a designator, a text statement); 2
		// of a designator that found no room.
	int bottom;
};
// A designator as a text of the stroke font: the part, its side, the
// text (the part's), its capitals size high, its baseline's left end at
// (x, y), turned angle degrees counterclockwise, mirrored left for right
// about that end before it turns (on the bottom, read from below);
// shrunk if the rule made it smaller than full size, which no ref
// statement asked for.  Its strokes are those of its part with ref set.
struct pcb_text {
	size_t part;
	int bottom, mirror, shrunk;
	const char *text;
	double size, x, y, angle;
};
// The strokes of the silkscreen: n of them at s; and the designators,
// nt of them at t, as texts (freed with s).
struct pcb_strokes {
	struct pcb_stroke *s;
	size_t n;
	struct pcb_text *t;
	size_t nt;
};
// The silkscreen of the board, in the stroke font (stroke.h): the lines
// of each placed part's footprint (mirrored and turned as its pads
// are, pcb_spot), its designator, and the text of each
// text statement (its baseline's left end at X Y, its capitals H high).
// A designator of a ref statement (the part's, else its narrowest
// group's) stands where it says.  Any other takes
// the first place with room: from full size down to 0.5 mm; at each size
// on the long sides of its courtyard, then the short; reading along the
// long side (turned for a part taller than wide), then the other way;
// as near the courtyard as fits.  Room is clear of the mask openings and the
// courtyards of the other parts of its side, of the designators of its
// side placed before it, and inside the board by the edge rule; the
// designators with the fewest places clear choose first; with none
// clear, a designator takes its first place.  Nothing moves for them.
// On the bottom a text reads from below.  Returns the strokes, and the
// designators as texts.
struct pcb_strokes pcb_silk(const struct pcb *b);
// The box of the designator of part q among the strokes, if it has one.
int pcb_ref_box(const struct pcb_strokes *ss, size_t q, double box[4]);
// What would give the designator of part q room among the strokes, for
// a fault, into buf, at full size alone: the first place clear at the
// gap, "; try: ref PART SIDE [ALIGN] [rot 90]"; else what is in the way
// on the two sides least taken (on each its place least taken, of
// three alignments and two turns, the first two things named), "; REF
// needs W x H mm; SIDE it is taken by THING and THING; SIDE by THING".
void pcb_ref_hint(const struct pcb *b, const struct pcb_strokes *ss, size_t q,
		  char *buf, size_t len);
// The opening of the solder mask round the pad at, as a box; 0 if the
// pad is not on that side (bottom or not).
int pcb_opening(const struct pcb *b, struct pcb_end at, int bottom,
		double box[4]);
// The distance from (x, y) to the copper of a pad, 0 inside it.
double pcb_spot_dist(const struct pcb_spot *s, double x, double y);
// The points of a pad a track joins it at: its center; but for a pad at
// least twice as long as wide (a long pad) its two ends, each a half
// width in from the end, and any point of the line between them.
// Returns the number of points given, 1 or 2.
int pcb_pad_ends(const struct pcb_spot *s, double p[2][2]);
// Whether pad k of part q is soldered: a pad with paste, or a plated
// hole; a contact pad (nopaste) is not.  The via gap keeps vias off the
// pads soldered, against solder wicking down them.
int pcb_soldered(const struct pcb_part *q, size_t k);
// The gap from the box c (x0 y0 x1 y1) to the disk at (x, y) of
// radius r, a via's ring: 0 where they meet.
double pcb_box_disk_gap(const double c[4], double x, double y, double r);
// A drill of the board: a via's or a pad's hole, at (x, y) of diameter
// d; of via (an index of b->via) or, for -1, of pad k of part q.
struct pcb_drill {
	double x, y, d;
	long via;
	size_t q, k;
};
// The drills of the board, *n of them, each once (a via and a hole
// stand at one point but once); freed by the caller.
struct pcb_drill *pcb_drills(const struct pcb *b, size_t *n);
// The web of board between the walls of drills a and c.
double pcb_drill_web(const struct pcb_drill *a, const struct pcb_drill *c);
// Whether part q is a small part of two pins (each pad 1 mm2 or less: an
// 0402, an 0603), whose pads must take heat alike when soldered.
int pcb_small_two_pin(const struct pcb_part *q);
// Whether pad k of part q stands in a region of the plane of its own
// net, on its layer, but keeps out of its pour, joined by a neck track
// instead (a thermal relief): a pad of a small part of two pins, so it
// heats as its other pad does.
int pcb_relieved(const struct pcb *b, size_t q, size_t k);
// Whether net n is a ground: its name holds GND.
int pcb_ground(const struct pcb *b, int n);
// A decoupling capacitor: the part, its pad on the supply net, and the
// pin it decouples, the supply pin of the net nearest its center; how
// far its center is from the pin's copper, and its length, its pads end
// to end.  It stands at its pin when it is no farther than its length.
struct pcb_decap {
	size_t part, pad;
	int net;
	struct pcb_end pin;
	double far, len;
};
// Whether placed part q is a decoupling capacitor, a capacitor (its
// symbol capacitor) of two pins, one on a ground and the other on a
// supply (a net of class power, no ground) that reaches a supply pin (a
// pad of a placed part of three pads or more), into dc.
int pcb_decap(const struct pcb *b, size_t q, struct pcb_decap *dc);
// The distance from p to the segment s.
double pcb_seg_dist(struct pcb_pt p, struct pcb_seg s);
// Whether tracks t and u (of one net, on one layer) run side by side,
// the one doubling the other: a segment of each, the two parallel and
// their copper closer than the narrower width apart, along a stretch
// longer than that width.  The stretch of a segment of either beside
// the other track, the longest, goes to *s (NULL: not wanted).
int pcb_side_by_side(const struct pcb_track *t, const struct pcb_track *u,
		     struct pcb_seg *s);

#endif
