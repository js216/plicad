// SPDX-License-Identifier: GPL-3.0-only
// r4k.h -- The board of router4k, in arrays of fixed size
// Copyright (c) 2026 Jakob Kastelic

// router4k(1) reads the source (pcb(5)), its netlist (netlist(5)) and
// footprints (pcbfp(5)) and the lock into the arrays of r4kread.c,
// whose sizes are fixed here: its memory is the same for every board,
// and a board past one of them is a fault.

#ifndef R4K_H
#define R4K_H

#include <stdio.h>

enum {
	N_PART = 4096,
	N_NET = 4096,
	N_END = 32768,
	N_FP = 512,
	N_FPPAD = 16384,
	N_COURT = 2048,
	N_STMT = 8192,
	N_WORD = 262144,
	N_LINK = 32768,
	N_TRACK = 32768,
	N_PT = 1048576,
	N_VIA = 16384,
	N_SEC = 1024,
	N_REGION = 512,
	N_LAYER = 16,
	N_CLASS = 64,
	N_EXCEPT = 256,
	N_CUT = 8,
	N_POOL = 1 << 24, // Bytes of names and words.
	N_LOCK = 1 << 24 // Bytes of the lock as read.
};

enum { SH_RECT, SH_RRECT, SH_CIRCLE };

// The role of a part in the round: not in it, loose in its group, of a
// child group, fixed outside the group, of a section locked before.
enum { R_NONE, R_LOOSE, R_CHILD, R_FIXED, R_LOCKED };

struct pad {
	char *name;
	int shape, hole, nopaste;
	double x, y, w, h, drill, keep;
};

struct court {
	int round; // A circle x y r, else a box x0 y0 x1 y1.
	double v[4];
};

struct fp {
	char *name;
	struct pad *pad;
	struct court *court;
	int npad, ncourt;
};

struct part {
	char *name, *ref, *type, *mpn, *pins, *by;
	struct fp *fp;
	double x, y;
	int rot, bottom, placed, unplaced, role, kid, fix;
	int *net; // The net of each pad, or -1.
};

struct net {
	char *name, *cls;
	double width;
	int plane, nend;
	int *part, *pad; // Its pads.
};

struct stmt {
	char **w;
	int n, line;
};

// A connection: from pad a (PART.PAD) to pad b, or b "via"; a tee ends
// at (tx, ty) on the copper of the connection whose first pad is b.
struct link {
	int net, tee, written, sec;
	char *a, *b;
	double w, tx, ty;
};

struct track {
	int link, layer, n;
	double w, *xy;
};

struct via {
	int link;
	double x, y, dia, drill;
};

// A section of the lock: its group, its text (but its group line), and
// of its hash line the hash, whether it is on the board, its root.
struct sec {
	const char *name, *root;
	char *text;
	unsigned long long hash;
	int onboard;
};

// A region of a plane (layer NAME plane NET over THING...): its
// statement, layer, net; its box once its things stand in the round.
struct region {
	int st, layer, net, known;
	double box[4];
};

// A pad as it stands on the board: center, size along x and y, layer
// (0 the top, -1 every layer, a hole).
struct spot {
	double x, y, w, h;
	int layer, shape;
};

struct board {
	const char *file;
	double box[4], cut[N_CUT][4];
	int ncut;
	double clearance, trackw, viadia, drill, edge, viagap, drillgap, margin;
	char *layer[N_LAYER];
	int plane[N_LAYER], nlayer;
	char *except[N_EXCEPT];
	int nexcept;
	struct part part[N_PART];
	struct net net[N_NET];
	struct stmt st[N_STMT];
	struct link link[N_LINK];
	struct track track[N_TRACK];
	struct via via[N_VIA];
	struct sec sec[N_SEC];
	struct region region[N_REGION];
	int npart, nnet, nst, nlink, ntrack, nvia, nsec, nregion;
};

extern struct board bd;
extern int faults;

void die(const char *fmt, ...);
void fault(const char *fmt, ...);
char *str(const char *s, long n);
// Reads the source, its netlist and footprints (next to it, then in
// the libraries), and the lock from f (NULL: nothing locked).
void read_board(const char *file, char **lib, int nlib, FILE *f);
int in_group(const char *name, const char *g);
long find_sec(const char *g);
long find_part(const char *name);
long find_net(const char *name);
int find_layer(const char *name);
// The pin PART.PIN[/N]: its part and first pad (the N-th); 0 if none.
int find_pin(const char *s, int *q, int *k);
// The name of pad k of part q as the lock names it, PART.PAD[/N].
const char *pad_key(int q, int k, char *buf, size_t n);
void spot(int q, int k, struct spot *s);
// The point (x, y) of part q's frame on the board.
void part_pt(int q, double x, double y, double *px, double *py);
// The box of part q's courtyard, and piece i of it.
void court_box(int q, double c[4]);
struct court court_piece(int q, int i);
unsigned long long hash_group(const char *g, int nprev);
// Loads section s: its parts, moved by dx dy, of role (but a part with
// a role), and with copper its copper, moved too, written or not.
void load_sec(int s, double dx, double dy, int role, int kid, int copper,
	      int written);
int add_link(int net, const char *a, const char *b, double w);
void add_track(int l, int layer, double w, const double *xy, int n);
void add_via(int l, double x, double y);
void drop_links(int l); // Takes off connections l on, and their copper.
// What part q is placed by, as the lock keeps it: "nets PAD NET ... by
// WORDS", the words of statement st (none for -1).
char *part_by(int q, int st);
// Writes the lock: the section of g made anew, the others as read.
void write_lock(FILE *f, const char *g, unsigned long long hash, int onboard,
		const char *root);

#endif
