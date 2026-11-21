// SPDX-License-Identifier: GPL-3.0-only
// pcbsrc.c -- Read a board source, its netlist, footprints and lock
// Copyright (c) 2026 Jakob Kastelic

// See pcb(5) for the source and the lock, pcbfp(5) for the footprints
// and netlist(5) for the netlist.  Each fault names its file and line
// and the reading goes on, so one run lists them all.

#include "pcbsrc.h"
#include "stroke.h"
#include "util.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	LINE = 1U << 16U, // Room for a line.
	WORDS = 4096, // The most words of a line.
	NAME_LEN = 1024, // Room for a pin, PART.PIN.
	PIN_NAME_LEN = 64, // Room for the number of a pin of a name.
	TURN = 360, // A whole turn, and a quarter, in degrees.
	QUARTER = 90,
	KEY_SPARE = 32, // Room in a key beyond its names.
	RECT_WORDS = 6, // The words of board rect and cutout rect,
	ROUND_WORDS = 8, // and of cutout rect with round R.
	PART_WORDS = 7, // The words of a part record of the lock, past them
	// the words of what placed it;
	PAD_WORDS = 6, // of a pad record kept, of the REF left out;
	LINK_WORDS = 5, // of a link record, and of a tee's (at X Y more);
	TEE_WORDS = 8,
	TRACK_WORDS = 8, // the least of a track record;
	VIA_WORDS = 6, // of a via record.
	VIA_AT_WORDS = 7, // of via PIN at DX DY of PART.
	PLACE_OF_WORDS = 5, // The words of place PART WAY of PART,
	PASS_WORDS = 5, // and of pass NET WAY of THING, a cutout's N more;
	FIX_AT_WORDS = 5, // of fix PART at X Y, before rot and bottom.
	OVER_WORDS = 5, // The words of layer NAME plane NET over, things more.
	ON_WORDS = 4, // The words of on LAYER PIN PIN; of on LAYER NET, one less.
	AREA_WORDS = 6, // The least words of area NET on LAYER over THING.
	POLY_LEAST = 3, // The least points of an area's polygon.
	DECIMAL = 10, // The base of a count.
	WHY_LEN = 2048, // Room for a fault of a copy.
	PAD_REC_WORDS = 7, // The words of a pad record of a footprint,
	HOLE_REC_WORDS = 6, // of a hole record,
	SILK_REC_WORDS = 6, // the least of a silk record,
	COURT_REC_WORDS = 5, // and of a court record.
	BY_SPARE = 16, // Room in the words of what placed a part beyond them.
	BOX_PTS = 4, // The corners of a box.
	// The word of a part record of the lock where its place starts
	// (X Y ROT), and its side.
	LOCK_X = 3,
	LOCK_SIDE = 6,
	VIA_X = 2 // The word of a via record where its center starts.
};
#define EPS 1e-9 // Lengths closer than this are one, in mm.
#define REF_MIN 0.5 // The least size of a designator, in mm,
#define REF_MAX 0.8 // and the most.
#define MASK_GROW 0.05 // The mask's growth round a pad.
#define FAR 1e300 // Beyond any box, for a box of nothing yet.
#define OUT 1e4 // Past the edge of any board, in mm.
#define PARALLEL 0.05 // The sine of the angle of two segments run parallel.
#define GROUND "GND" // A net whose name holds this is a ground.
#define POWER "power" // The class of a supply net.
#define CAPACITOR "capacitor" // The symbol of a capacitor.
#define SUPPLY_PINS 3 // A part of this many pads or more has supply pins.

void *pcb_alloc(size_t n)
{
	void *p = calloc(1, n ? n : 1);

	if (!p) {
		pcb_die("out of memory");
	}
	return p;
}

void *pcb_grow(void *p, size_t n, size_t size)
{
	void *q = realloc(p, (n + 1) * size);

	if (!q) {
		pcb_die("out of memory");
	}
	memset((char *)q + (n * size), 0, size);
	return q;
}

char *pcb_strdup(const char *s)
{
	size_t n = strlen(s) + 1;
	char *d = pcb_alloc(n);

	memcpy(d, s, n);
	return d;
}

void pcb_warn(const char *fmt, ...)
{
	va_list ap;

	(void)fflush(stdout);
	va_start(ap, fmt);
	(void)vfprintf(stderr, fmt, ap);
	va_end(ap);
	(void)fputc('\n', stderr);
}

size_t pcb_names(const struct pcb *b, const char *w, size_t n)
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

int pcb_named(FILE *f, const struct pcb *b, const char *s, const char *w)
{
	for (size_t n = 0; *w; w += n) {
		size_t m = 0;

		w += strspn(w, " (");
		n = strcspn(w, " ");
		while (n && strchr(":,;)", w[n - 1])) {
			n--;
		}
		m = n ? pcb_names(b, w, n) : 0;
		if (m) {
			(void)fprintf(f, "%.*s: %s", (int)m, w, s);
			return 1;
		}
		n += !n;
	}
	return 0;
}

void pcb_error(struct pcb *b, int line, const char *fmt, ...)
{
	va_list ap;
	char *s = NULL;
	const char *own = NULL;
	int n = 0;

	b->failed = 1;
	if (b->mute) {
		return;
	}
	(void)fflush(stdout);
	n = line ? snprintf(NULL, 0, "%s:%d: ", b->file, line) :
		   snprintf(NULL, 0, "%s: ", b->file);
	va_start(ap, fmt);
	s = pcb_alloc((size_t)n + (size_t)vsnprintf(NULL, 0, fmt, ap) + 2);
	va_end(ap);
	(void)(line ? sprintf(s, "%s:%d: ", b->file, line) :
		      sprintf(s, "%s: ", b->file));
	va_start(ap, fmt);
	(void)vsprintf(s + n, fmt, ap);
	va_end(ap);
	(void)strcat(s, "\n");
	// The fault's own words, past the statement it quotes.
	own = strstr(s + n, ": ");
	if (!(own && pcb_named(stderr, b, s, own + 2)) &&
	    !pcb_named(stderr, b, s, s + n)) {
		(void)fputs(s, stderr);
	}
	free(s);
}

// Splits a line into words at blanks, up to a #.
static int split(char *s, char **w)
{
	int n = 0;

	for (;;) {
		while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') {
			s++;
		}
		if (!*s || *s == '#' || n == WORDS) {
			return n;
		}
		w[n++] = s;
		while (*s && *s != ' ' && *s != '\t' && *s != '\r' &&
		       *s != '\n') {
			s++;
		}
		if (*s) {
			*s++ = 0;
		}
	}
}

char *pcb_words(char **w, int n)
{
	size_t len = 1;
	char *s = NULL;

	for (int i = 0; i < n; i++) {
		len += strlen(w[i]) + 1;
	}
	s = pcb_alloc(len);
	len = 0;
	for (int i = 0; i < n; i++) {
		size_t m = strlen(w[i]);

		if (i) {
			s[len++] = ' ';
		}
		memcpy(s + len, w[i], m);
		len += m;
	}
	return s;
}

static int number(const char *s, double *v)
{
	char *end = NULL;

	*v = strtod(s, &end);
	return end != s && !*end && isfinite(*v);
}

// Reads the n numbers of the words w into v, up to the first that is
// none; returns whether all are.
static int numbers(char **w, int n, double *v)
{
	for (int i = 0; i < n; i++) {
		if (!number(w[i], &v[i])) {
			return 0;
		}
	}
	return 1;
}

int pcb_layer(const struct pcb *b, const char *name)
{
	for (size_t i = 0; i < b->nlayer; i++) {
		if (!strcmp(b->layer[i].name, name)) {
			return (int)i;
		}
	}
	return -1;
}

static long part_named(const struct pcb *b, const char *name)
{
	for (size_t i = 0; i < b->npart; i++) {
		if (!strcmp(b->part[i].name, name)) {
			return (long)i;
		}
	}
	return -1;
}

static long net_named(const struct pcb *b, const char *name)
{
	for (size_t i = 0; i < b->nnet; i++) {
		if (!strcmp(b->net[i].name, name)) {
			return (long)i;
		}
	}
	return -1;
}

void pcb_add_lib(struct pcb_lib *l, const char *path)
{
	static const char fps[] = "/footprints";
	size_t room = strlen(path) + sizeof(fps);

	l->dir = (char **)pcb_grow((void *)l->dir, l->ndir, sizeof *l->dir);
	l->dir[l->ndir] = pcb_alloc(room);
	(void)snprintf(l->dir[l->ndir++], room, "%s%s", path, fps);
}

void pcb_free_lib(struct pcb_lib *l)
{
	for (size_t k = 0; k < l->ndir; k++) {
		free(l->dir[k]);
	}
	free((void *)l->dir);
	l->dir = NULL;
	l->ndir = 0;
}

// Where the footprints of a source are read from: the directories, the
// project's own next to the source first, and the library, which keeps
// those read.
struct fp_search {
	char **dir;
	size_t ndir;
	struct pcb_lib *lib;
};

static FILE *open_in(const struct fp_search *fs, const char *name)
{
	for (size_t i = 0; i < fs->ndir; i++) {
		size_t room = strlen(fs->dir[i]) + strlen(name) + 2;
		char *p = pcb_alloc(room);
		FILE *f = NULL;

		(void)snprintf(p, room, "%s/%s", fs->dir[i], name);
		f = fopen(p, "r");
		free(p);
		if (f) {
			return f;
		}
	}
	return NULL;
}

// The shape of a pad of the word w.
static int pad_shape(const char *w)
{
	if (!strcmp(w, "rect")) {
		return PAD_RECT;
	}
	return !strcmp(w, "rrect") ? PAD_RRECT : PAD_CIRCLE;
}

// Reads a record of a pad (pad NAME SHAPE X Y W H [nopaste]) or a hole
// (hole NAME X Y D DRILL [keep K]) of the n words w into p; returns 0
// if it is neither.
static int pad_record(char **w, int n, struct fp_pad *p)
{
	double v[4];

	if (!strcmp(w[0], "pad") &&
	    (n == PAD_REC_WORDS || (n == PAD_REC_WORDS + 1 &&
				    !strcmp(w[PAD_REC_WORDS], "nopaste"))) &&
	    numbers(w + 3, 4, v)) {
		p->nopaste = n == PAD_REC_WORDS + 1;
		p->shape = pad_shape(w[2]);
		p->x = v[0];
		p->y = v[1];
		p->w = v[2];
		p->h = v[3];
		return 1;
	}
	if (!strcmp(w[0], "hole") &&
	    (n == HOLE_REC_WORDS ||
	     (n == HOLE_REC_WORDS + 2 && !strcmp(w[HOLE_REC_WORDS], "keep") &&
	      number(w[HOLE_REC_WORDS + 1], &p->keep) && p->keep > 0)) &&
	    numbers(w + 2, 4, v)) {
		p->shape = PAD_CIRCLE;
		p->hole = 1;
		p->x = v[0];
		p->y = v[1];
		p->w = p->h = v[2];
		p->drill = v[3];
		return 1;
	}
	return 0;
}

// Reads a silk record (silk W X Y X Y...) of the n words w into f;
// returns 0 if it is bad.
static int silk_record(struct fp *f, char **w, int n)
{
	struct fp_line ln = { 0, NULL, 0 };
	int ok = number(w[1], &ln.w);

	ln.xy = pcb_alloc((size_t)(n - 2) * sizeof *ln.xy);
	for (int i = 2; ok && i < n; i++) {
		ok = number(w[i], &ln.xy[i - 2]);
	}
	if (!ok) {
		free(ln.xy);
		return 0;
	}
	ln.n = (size_t)(n - 2) / 2;
	f->silk = pcb_grow(f->silk, f->nsilk, sizeof *f->silk);
	f->silk[f->nsilk++] = ln;
	return 1;
}

// Reads a court record (court X0 Y0 X1 Y1, or court circle X Y R) of
// the n words w into f, a piece more of its courtyard, and grows the
// box of it; returns 0 if it is bad.
static int court_record(struct fp *f, char **w, int n)
{
	struct fp_court c = { 0, { 0, 0, 0, 0 } };
	double b[4];

	if (n != COURT_REC_WORDS) {
		return 0;
	}
	c.round = !strcmp(w[1], "circle");
	if (!numbers(w + 1 + c.round, 4 - c.round, c.v) ||
	    (c.round && !(c.v[2] > 0))) {
		return 0;
	}
	if (c.round) {
		b[0] = c.v[0] - c.v[2];
		b[1] = c.v[1] - c.v[2];
		b[2] = c.v[0] + c.v[2];
		b[3] = c.v[1] + c.v[2];
	} else {
		b[0] = fmin(c.v[0], c.v[2]);
		b[1] = fmin(c.v[1], c.v[3]);
		b[2] = fmax(c.v[0], c.v[2]);
		b[3] = fmax(c.v[1], c.v[3]);
		memcpy(c.v, b, sizeof b);
	}
	for (int i = 0; i < 4; i++) {
		f->court[i] = !f->ncourt  ? b[i] :
			      i < 2	  ? fmin(f->court[i], b[i]) :
					    fmax(f->court[i], b[i]);
	}
	f->court_piece =
		pcb_grow(f->court_piece, f->ncourt, sizeof *f->court_piece);
	f->court_piece[f->ncourt++] = c;
	return 1;
}

// Reads the footprint of the name from in into f, the faults told at
// the line of b.
static void read_fp(struct pcb *b, int line, FILE *in, struct fp *f)
{
	char *buf = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);

	while (fgets(buf, LINE, in)) {
		int n = split(buf, w);
		struct fp_pad p;

		if (!n) {
			continue;
		}
		memset(&p, 0, sizeof p);
		if (pad_record(w, n, &p)) {
			p.name = pcb_strdup(w[1]);
			f->pad = pcb_grow(f->pad, f->npad, sizeof *f->pad);
			f->pad[f->npad++] = p;
		} else if (!strcmp(w[0], "silk") && n >= SILK_REC_WORDS &&
			   n % 2 == 0) {
			if (!silk_record(f, w, n)) {
				pcb_error(b, line, "%s: a bad silk line",
					  f->name);
			}
		} else if (!strcmp(w[0], "court")) {
			if (!court_record(f, w, n)) {
				pcb_error(b, line, "%s: a bad courtyard",
					  f->name);
			}
		} else {
			pcb_error(b, line, "%s: a bad record %s", f->name,
				  w[0]);
		}
	}
	free(buf);
	free((void *)w);
}

static struct fp *footprint(struct pcb *b, const struct fp_search *fs,
			    const char *name, int line)
{
	struct pcb_lib *lib = fs->lib;
	struct fp *f = NULL;
	FILE *in = NULL;

	for (size_t i = 0; i < lib->nfp; i++) {
		if (!strcmp(lib->fp[i]->name, name)) {
			return lib->fp[i];
		}
	}
	in = open_in(fs, name);
	if (!in) {
		pcb_error(b, line, "no footprint %s", name);
		return NULL;
	}
	f = pcb_alloc(sizeof *f);
	f->name = pcb_strdup(name);
	read_fp(b, line, in, f);
	(void)fclose(in);
	lib->fp = (struct fp **)pcb_grow((void *)lib->fp, lib->nfp,
					 sizeof *lib->fp);
	lib->fp[lib->nfp++] = f;
	return f;
}

// The pins of each net as the netlist gives them: part and number,
// until the footprints say which pads they are.
struct pend_net {
	size_t *part;
	char **num;
	size_t n;
};

// The pins pending, net by net.
struct pending {
	struct pend_net *net;
};

// Sets the word *field to v, a new string, the old one freed.
static void set_word(char **field, char *v)
{
	free(*field);
	*field = v;
}

// Reads a part record of the netlist, of the n words w; a part marked
// board no is left out.
static void netlist_part(struct pcb *b, char **w, int n)
{
	struct pcb_part q;
	int off = 0;

	memset(&q, 0, sizeof q);
	q.ref = pcb_strdup(w[1]);
	q.type = pcb_strdup(w[2]);
	q.name = q.ref;
	for (int i = 3; i + 1 < n; i += 2) {
		char *v = pcb_strdup(w[i + 1]);

		if (!strcmp(w[i], "name")) {
			if (q.name != q.ref) {
				free(q.name);
			}
			q.name = v;
		} else if (!strcmp(w[i], "value")) {
			set_word(&q.value, v);
		} else if (!strcmp(w[i], "mpn")) {
			set_word(&q.mpn, v);
		} else if (!strcmp(w[i], "pins")) {
			set_word(&q.pins, v);
		} else {
			// A part of the bill of materials alone is not on
			// the board.
			off = off || (!strcmp(w[i], "board") && !strcmp(v, "no"));
			free(v);
		}
	}
	if (off) {
		free(q.ref);
		if (q.name != q.ref) {
			free(q.name);
		}
		free(q.type);
		free(q.value);
		free(q.mpn);
		free(q.pins);
		return;
	}
	b->part = pcb_grow(b->part, b->npart, sizeof *b->part);
	b->part[b->npart++] = q;
}

// Reads the net record r of the netlist of path: the net, and its pins
// pending in pd; a pin of no part is a fault of the line of b.
static void netlist_net(struct pcb *b, const struct pcb_stmt *r,
			const char *path, struct pending *pd)
{
	char **w = r->w;
	int n = r->n;
	struct pcb_net t;
	struct pend_net *pn = NULL;
	size_t k = b->nnet;
	int first = 2;

	memset(&t, 0, sizeof t);
	t.name = pcb_strdup(w[1]);
	t.plane = -1;
	if (first < n && !strcmp(w[first], "global")) {
		t.global = 1;
		first++;
	}
	if (first + 1 < n && !strcmp(w[first], "class")) {
		t.klass = pcb_strdup(w[first + 1]);
		first += 2;
	}
	b->net = pcb_grow(b->net, k, sizeof *b->net);
	b->net[b->nnet++] = t;
	pd->net = pcb_grow(pd->net, k, sizeof *pd->net);
	pn = &pd->net[k];
	pn->part = pcb_alloc((size_t)n * sizeof *pn->part);
	pn->num = (char **)pcb_alloc((size_t)n * sizeof *pn->num);
	for (int i = first; i < n; i++) {
		char *dot = strrchr(w[i], '.');
		size_t q = 0;

		if (!dot) {
			continue;
		}
		*dot = 0;
		while (q < b->npart && strcmp(b->part[q].ref, w[i]) != 0) {
			q++;
		}
		if (q == b->npart) {
			pcb_error(b, r->line, "%s: a pin of no part, %s", path,
				  w[i]);
			continue;
		}
		pn->part[pn->n] = q;
		pn->num[pn->n++] = pcb_strdup(dot + 1);
	}
}

// Reads the netlist: the parts and their nets, the pins pending in pd.
static void read_netlist(struct pcb *b, const char *path, int line,
			 struct pending *pd)
{
	char *buf = NULL;
	char **w = NULL;
	FILE *f = fopen(path, "r");

	if (!f) {
		pcb_error(b, line, "cannot read %s", path);
		return;
	}
	buf = pcb_alloc(LINE);
	w = (char **)pcb_alloc(WORDS * sizeof *w);
	while (fgets(buf, LINE, f)) {
		struct pcb_stmt r = { w, split(buf, w), line };

		if (r.n >= 3 && !strcmp(w[0], "part")) {
			netlist_part(b, w, r.n);
		} else if (r.n >= 2 && !strcmp(w[0], "net")) {
			netlist_net(b, &r, path, pd);
		}
	}
	(void)fclose(f);
	free(buf);
	free((void *)w);
}

// Gives each net the pads of its pins: every pad of the footprint that
// bears the pin number.
// The parts of each group an unplaced statement names (by its name at a
// dot) are not on the board: no footprint, so no pads, so no copper; a
// net that had pins on them waits for them.
static void leave_unplaced(struct pcb *b, const struct pending *pd)
{
	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		size_t n = st->n == 2 ? strlen(st->w[1]) : 0;
		size_t hit = 0;

		if (strcmp(st->w[0], "unplaced") != 0) {
			continue;
		}
		for (size_t i = 0; n && i < b->npart; i++) {
			if (!strncmp(b->part[i].name, st->w[1], n) &&
			    b->part[i].name[n] == '.') {
				b->part[i].fp = NULL;
				b->part[i].unplaced = 1;
				hit++;
			}
		}
		if (!hit) {
			pcb_error(b, st->line, "unplaced GROUP, of parts");
		}
	}
	// The nets and their pins pending come of the netlist together.
	for (size_t k = 0; pd->net && k < b->nnet; k++) {
		const struct pend_net *pn = &pd->net[k];

		for (size_t j = 0; j < pn->n; j++) {
			b->net[k].waits = b->net[k].waits ||
					  b->part[pn->part[j]].unplaced;
		}
	}
}

static void give_pads(struct pcb *b, struct pending *pd)
{
	for (size_t k = 0; pd->net && k < b->nnet; k++) {
		struct pcb_net *t = &b->net[k];
		struct pend_net *pn = &pd->net[k];

		for (size_t j = 0; j < pn->n; j++) {
			const struct pcb_part *q = &b->part[pn->part[j]];

			for (size_t p = 0; q->fp && p < q->fp->npad; p++) {
				if (!strcmp(q->fp->pad[p].name, pn->num[j])) {
					t->end = pcb_grow(t->end, t->nend,
							  sizeof *t->end);
					t->end[t->nend].part = pn->part[j];
					t->end[t->nend++].pad = p;
				}
			}
			free(pn->num[j]);
		}
		free((void *)pn->num);
		free(pn->part);
	}
	free(pd->net);
	pd->net = NULL;
	b->netby = (char **)pcb_alloc((b->nnet + 1) * sizeof *b->netby);
	b->netpad = (char ***)pcb_alloc((b->nnet + 1) * sizeof *b->netpad);
	b->nnetpad = pcb_alloc((b->nnet + 1) * sizeof *b->nnetpad);
}

int pcb_net_of(const struct pcb *b, size_t q, size_t k)
{
	for (size_t i = 0; i < b->nnet; i++) {
		for (size_t j = 0; j < b->net[i].nend; j++) {
			if (b->net[i].end[j].part == q &&
			    b->net[i].end[j].pad == k) {
				return (int)i;
			}
		}
	}
	return -1;
}

int pcb_pin(const struct pcb *b, const char *s, struct pcb_end *at)
{
	char name[NAME_LEN];
	char *dot = NULL;
	char *slash = NULL;
	long q = 0;
	long nth = 1;
	const char *num = NULL;

	if (strlen(s) >= sizeof name) {
		return 0;
	}
	(void)snprintf(name, sizeof name, "%s", s);
	dot = strrchr(name, '.');
	if (!dot) {
		return 0;
	}
	*dot++ = 0;
	// One pad of a pin of several, by its place among them (j.2/1).
	slash = strchr(dot, '/');
	if (slash) {
		char *end = NULL;

		*slash++ = 0;
		nth = strtol(slash, &end, 10);
		if (!isdigit((unsigned char)*slash) || *end || nth < 1) {
			return 0;
		}
	}
	q = part_named(b, name);
	if (q < 0 || !b->part[q].fp) {
		return 0;
	}
	num = dot;
	// A pin name, from the pins of the netlist (in-:2,out:6).
	if (b->part[q].pins) {
		const char *p = b->part[q].pins;
		size_t len = strlen(dot);
		static char buf[PIN_NAME_LEN];

		while (*p) {
			const char *c = strchr(p, ':');
			const char *e = strchr(p, ',');

			if (!e) {
				e = p + strlen(p);
			}
			if (c && (size_t)(c - p) == len &&
			    !strncmp(p, dot, len) &&
			    (size_t)(e - c - 1) < sizeof buf) {
				memcpy(buf, c + 1, (size_t)(e - c - 1));
				buf[e - c - 1] = 0;
				num = buf;
				break;
			}
			p = *e ? e + 1 : e;
		}
	}
	for (size_t k = 0; k < b->part[q].fp->npad; k++) {
		if (!strcmp(b->part[q].fp->pad[k].name, num) && --nth == 0) {
			at->part = (size_t)q;
			at->pad = k;
			return 1;
		}
	}
	return 0;
}

int pcb_one_pad(const char *s)
{
	const char *dot = strrchr(s, '.');

	return dot && strchr(dot, '/') != NULL;
}

// The point p turned by rot degrees, a multiple of 90.
static struct pcb_pt turn(int rot, struct pcb_pt p)
{
	switch (((rot % TURN) + TURN) % TURN) {
	case QUARTER:
		return (struct pcb_pt){ -p.y, p.x };
	case 2 * QUARTER:
		return (struct pcb_pt){ -p.x, -p.y };
	case 3 * QUARTER:
		return (struct pcb_pt){ p.y, -p.x };
	default:
		return p;
	}
}

// Where the point p of the footprint of part q stands from the part's
// origin: on the bottom mirrored about the footprint's x axis (y for
// -y), as the part is seen from the top through the board, then turned
// by its rot (pcb(5)).
static struct pcb_pt fp_at(const struct pcb_part *q, struct pcb_pt p)
{
	return turn(q->rot, (struct pcb_pt){ p.x, q->bottom ? -p.y : p.y });
}

void pcb_spot(const struct pcb *b, const struct pcb_part *q, size_t k,
	      struct pcb_spot *s)
{
	const struct fp_pad *p = &q->fp->pad[k];
	struct pcb_pt d = fp_at(q, (struct pcb_pt){ p->x, p->y });
	int quarter = (q->rot / QUARTER) % 2;

	s->x = q->x + d.x;
	s->y = q->y + d.y;
	s->w = quarter ? p->h : p->w;
	s->h = quarter ? p->w : p->h;
	s->drill = p->drill;
	s->shape = p->shape;
	s->layer = q->bottom ? (int)b->nlayer - 1 : 0;
	if (p->hole) {
		s->layer = -1;
	}
}

int pcb_keepout(const struct pcb *b, const struct pcb_part *q, size_t k,
		struct pcb_disk *d)
{
	struct pcb_spot s;

	if (!q->fp->pad[k].hole || !(q->fp->pad[k].keep > 0)) {
		return 0;
	}
	pcb_spot(b, q, k, &s);
	d->x = s.x;
	d->y = s.y;
	d->r = q->fp->pad[k].keep / 2;
	return 1;
}

// The distance from (x, y) to the box c, 0 inside it.
static double box_dist(const double c[4], double x, double y)
{
	return hypot(fmax(fmax(c[0] - x, x - c[2]), 0),
		     fmax(fmax(c[1] - y, y - c[3]), 0));
}

static char *pad_key(const struct pcb_part *p, size_t k);

// Whether a keep-out of part h, a circle, overlaps the courtyard of
// part o; what, for the message, goes to why.
static int keep_in(const struct pcb *b, const struct pcb_part *h,
		   const struct pcb_part *o, char *why, size_t n)
{
	for (size_t k = 0; k < h->fp->npad; k++) {
		struct pcb_disk d = { NAN, NAN, NAN };

		if (pcb_keepout(b, h, k, &d) &&
		    pcb_court_dist(o, d.x, d.y) < d.r - EPS) {
			char *key = pad_key(h, k);

			(void)snprintf(
				why, n,
				"the courtyard of %s (%s) in the keep-out of "
				"hole %s (%s)",
				o->name, pcb_ref(o), key, pcb_ref(h));
			free(key);
			return 1;
		}
	}
	return 0;
}

int pcb_clash(const struct pcb *b, const struct pcb_part *q,
	      const struct pcb_part *o, char *why, size_t n)
{
	if (!q->placed || !o->placed || !q->fp || !o->fp || q == o) {
		return 0;
	}
	if (q->bottom == o->bottom && pcb_courts_meet(q, o, EPS)) {
		(void)snprintf(why, n,
			       "the courtyards of %s (%s) and %s (%s) overlap",
			       q->name, pcb_ref(q), o->name, pcb_ref(o));
		return 1;
	}
	return keep_in(b, o, q, why, n) || keep_in(b, q, o, why, n);
}

int pcb_keeps(const struct pcb *b, const struct pcb_part *o, double x, double y,
	      double rad, char *why, size_t n)
{
	for (size_t k = 0; o->placed && o->fp && k < o->fp->npad; k++) {
		struct pcb_disk d = { NAN, NAN, NAN };

		if (pcb_keepout(b, o, k, &d) &&
		    hypot(x - d.x, y - d.y) < d.r + rad - EPS) {
			char *key = pad_key(o, k);

			(void)snprintf(why, n, "the keep-out of hole %s (%s)",
				       key, pcb_ref(o));
			free(key);
			return 1;
		}
	}
	return 0;
}

int pcb_in_keepout(const struct pcb *b, double x, double y, double rad,
		   char *why, size_t n)
{
	for (size_t i = 0; i < b->npart; i++) {
		if (pcb_keeps(b, &b->part[i], x, y, rad, why, n)) {
			return 1;
		}
	}
	return 0;
}

// The distance from (x, y) to the segment a-b; its point nearest goes
// to at.
static double seg_near(double x, double y, const double *a, const double *b,
		       double at[2])
{
	double dx = b[0] - a[0];
	double dy = b[1] - a[1];
	double l = (dx * dx) + (dy * dy);
	double t = NAN;

	t = l > 0 ? ((x - a[0]) * dx + (y - a[1]) * dy) / l : 0;
	if (t < 0) {
		t = 0;
	} else if (t > 1) {
		t = 1;
	}
	at[0] = a[0] + t * dx;
	at[1] = a[1] + t * dy;
	return hypot(x - at[0], y - at[1]);
}

// A shape: a segment of its two ends, or a box of its four corners in
// turn (filled).  The distance from p to it, 0 inside; its point
// nearest goes to at.
static double shape_near(const double *v, int n, struct pcb_pt p, double at[2])
{
	double x = p.x;
	double y = p.y;

	if (n == 4) {
		const double *far = v + 4; // The corner across from v.

		at[0] = fmin(fmax(x, fmin(v[0], far[0])), fmax(v[0], far[0]));
		at[1] = fmin(fmax(y, fmin(v[1], far[1])), fmax(v[1], far[1]));
		return hypot(x - at[0], y - at[1]);
	}
	return seg_near(x, y, v, v + 2, at);
}

// Whether segments a-b and c-d cross.
static int crosses(const double *a, const double *b, const double *c,
		   const double *d)
{
	double d1 = ((b[0] - a[0]) * (c[1] - a[1])) -
		    ((b[1] - a[1]) * (c[0] - a[0]));
	double d2 = ((b[0] - a[0]) * (d[1] - a[1])) -
		    ((b[1] - a[1]) * (d[0] - a[0]));
	double d3 = ((d[0] - c[0]) * (a[1] - c[1])) -
		    ((d[1] - c[1]) * (a[0] - c[0]));
	double d4 = ((d[0] - c[0]) * (b[1] - c[1])) -
		    ((d[1] - c[1]) * (b[0] - c[0]));

	return d1 * d2 < 0 && d3 * d4 < 0;
}

// The distance between shapes s (n corners) and t (m corners), 0 where
// they meet: the least from a corner of one to the other, as both are
// convex; the point of s nearest t goes to at.
static double shapes_dist(const double *s, int n, const double *t, int m,
			  double at[2])
{
	double best = HUGE_VAL;
	double p[2];
	size_t ns = (size_t)n;
	size_t ms = (size_t)m;

	for (size_t i = 0; i < ns; i++) {
		struct pcb_pt c = { s[2 * i], s[(2 * i) + 1] };
		double d = shape_near(t, m, c, p);

		if (d < best) {
			best = d;
			at[0] = s[2 * i];
			at[1] = s[(2 * i) + 1];
		}
	}
	for (size_t j = 0; j < ms; j++) {
		struct pcb_pt c = { t[2 * j], t[(2 * j) + 1] };
		double d = shape_near(s, n, c, p);

		if (d < best) {
			best = d;
			at[0] = p[0];
			at[1] = p[1];
		}
	}
	for (size_t i = 0; i < (ns == 4 ? 4 : 1); i++) {
		for (size_t j = 0; j < (ms == 4 ? 4 : 1); j++) {
			if (crosses(s + (2 * i), s + (2 * ((i + 1) % ns)),
				    t + (2 * j), t + (2 * ((j + 1) % ms)))) {
				return 0;
			}
		}
	}
	return best;
}

double pcb_edge_dist(const struct pcb *b, int box, const double s[4], double r,
		     double at[2])
{
	double v[2 * BOX_PTS];
	double p[2];
	double here[2];
	double best = HUGE_VAL;
	int n = box ? BOX_PTS : 2;

	at = at ? at : here;
	if (box) {
		const double c[2 * BOX_PTS] = { s[0], s[1], s[2], s[1],
						s[2], s[3], s[0], s[3] };

		memcpy(v, c, sizeof c);
	} else {
		memcpy(v, s, 4 * sizeof *v);
	}
	// The outline, a rectangle round the copper: from its side nearest a
	// corner or end.
	for (size_t i = 0; i < (size_t)n; i++) {
		double x = v[2 * i];
		double y = v[(2 * i) + 1];
		double d = fmin(fmin(x - b->board[0], b->board[2] - x),
				fmin(y - b->board[1], b->board[3] - y)) -
			   r;

		if (d < best) {
			best = d;
			at[0] = x;
			at[1] = y;
		}
	}
	// A cutout: the box of its corners' centers, grown by their radius.
	for (size_t k = 0; k < b->ncut; k++) {
		const double *c = b->cut[k];
		double cr = b->cutr[k];
		double d = NAN;
		const double in[2 * BOX_PTS] = { c[0] + cr, c[1] + cr,
						 c[2] - cr, c[1] + cr,
						 c[2] - cr, c[3] - cr,
						 c[0] + cr, c[3] - cr };

		d = shapes_dist(v, n, in, 4, p) - r - cr;
		if (d < best) {
			best = d;
			at[0] = p[0];
			at[1] = p[1];
		}
	}
	return best;
}

void pcb_court(const struct pcb_part *q, double c[4])
{
	const double *k = q->fp->court;
	struct pcb_pt a = fp_at(q, (struct pcb_pt){ k[0], k[1] });
	struct pcb_pt e = fp_at(q, (struct pcb_pt){ k[2], k[3] });

	c[0] = q->x + fmin(a.x, e.x);
	c[1] = q->y + fmin(a.y, e.y);
	c[2] = q->x + fmax(a.x, e.x);
	c[3] = q->y + fmax(a.y, e.y);
}

size_t pcb_ncourt(const struct pcb_part *q)
{
	return q->fp->ncourt ? q->fp->ncourt : 1;
}

struct fp_court pcb_court_piece(const struct pcb_part *q, size_t i)
{
	struct fp_court c = { 0, { 0, 0, 0, 0 } };

	if (!q->fp->ncourt) {
		pcb_court(q, c.v);
		return c;
	}
	c = q->fp->court_piece[i];
	if (c.round) {
		struct pcb_pt a = fp_at(q, (struct pcb_pt){ c.v[0], c.v[1] });

		c.v[0] = q->x + a.x;
		c.v[1] = q->y + a.y;
	} else {
		struct pcb_pt a = fp_at(q, (struct pcb_pt){ c.v[0], c.v[1] });
		struct pcb_pt e = fp_at(q, (struct pcb_pt){ c.v[2], c.v[3] });

		c.v[0] = q->x + fmin(a.x, e.x);
		c.v[1] = q->y + fmin(a.y, e.y);
		c.v[2] = q->x + fmax(a.x, e.x);
		c.v[3] = q->y + fmax(a.y, e.y);
	}
	return c;
}

// The distance from (x, y) to piece c, 0 inside it.
static double piece_dist(const struct fp_court *c, double x, double y)
{
	return c->round ? fmax(hypot(x - c->v[0], y - c->v[1]) - c->v[2], 0) :
			  box_dist(c->v, x, y);
}

// Whether pieces a and c overlap by more than eps.
static int pieces_meet(const struct fp_court *a, const struct fp_court *c,
		       double eps)
{
	if (a->round && c->round) {
		return hypot(a->v[0] - c->v[0], a->v[1] - c->v[1]) <
		       a->v[2] + c->v[2] - eps;
	}
	if (a->round || c->round) {
		const struct fp_court *o = a->round ? a : c;
		const struct fp_court *x = a->round ? c : a;

		return box_dist(x->v, o->v[0], o->v[1]) < o->v[2] - eps;
	}
	return a->v[0] < c->v[2] - eps && c->v[0] < a->v[2] - eps &&
	       a->v[1] < c->v[3] - eps && c->v[1] < a->v[3] - eps;
}

int pcb_courts_meet(const struct pcb_part *q, const struct pcb_part *o,
		    double eps)
{
	double c[4];
	double d[4];

	pcb_court(q, c);
	pcb_court(o, d);
	if (!(c[0] < d[2] - eps && d[0] < c[2] - eps && c[1] < d[3] - eps &&
	      d[1] < c[3] - eps)) {
		return 0;
	}
	for (size_t i = 0; i < pcb_ncourt(q); i++) {
		struct fp_court a = pcb_court_piece(q, i);

		for (size_t k = 0; k < pcb_ncourt(o); k++) {
			struct fp_court e = pcb_court_piece(o, k);

			if (pieces_meet(&a, &e, eps)) {
				return 1;
			}
		}
	}
	return 0;
}

int pcb_court_meets_box(const struct pcb_part *q, const double c[4],
			double eps)
{
	struct fp_court x = { 0, { c[0], c[1], c[2], c[3] } };

	for (size_t i = 0; i < pcb_ncourt(q); i++) {
		struct fp_court a = pcb_court_piece(q, i);

		if (pieces_meet(&a, &x, eps)) {
			return 1;
		}
	}
	return 0;
}

double pcb_court_dist(const struct pcb_part *q, double x, double y)
{
	double d = HUGE_VAL;

	for (size_t i = 0; i < pcb_ncourt(q); i++) {
		struct fp_court a = pcb_court_piece(q, i);

		d = fmin(d, piece_dist(&a, x, y));
	}
	return d;
}

double pcb_court_edge(const struct pcb *b, const struct pcb_part *q, double in)
{
	double d = HUGE_VAL;

	for (size_t i = 0; i < pcb_ncourt(q); i++) {
		struct fp_court a = pcb_court_piece(q, i);

		if (a.round) {
			const double s[4] = { a.v[0], a.v[1], a.v[0], a.v[1] };

			d = fmin(d, pcb_edge_dist(b, 0, s, a.v[2] - in, NULL));
		} else {
			const double s[4] = { a.v[0] + in, a.v[1] + in,
					      a.v[2] - in, a.v[3] - in };

			d = fmin(d, pcb_edge_dist(b, 1, s, 0, NULL));
		}
	}
	return d;
}

char *pcb_net_words(const struct pcb *b, size_t k)
{
	char *s = pcb_strdup("");

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int about = 0;

		if ((!strcmp(st->w[0], "path") || !strcmp(st->w[0], "fork")) &&
		    st->n >= 2) {
			about = !strcmp(st->w[1], b->net[k].name);
		} else if (!strcmp(st->w[0], "pair") && st->n >= 3) {
			// The second net's copper is made beside the first's.
			about = !strcmp(st->w[2], b->net[k].name);
		} else if (pcb_is_via(st) || pcb_is_via_by(st)) {
			struct pcb_end at = { 0, 0 };

			about = pcb_pin(b, st->w[1], &at) &&
				pcb_net_of(b, at.part, at.pad) == (int)k;
		} else if (!strcmp(st->w[0], "on") && st->n == ON_WORDS) {
			struct pcb_end at = { 0, 0 };

			about = pcb_pin(b, st->w[2], &at) &&
				pcb_net_of(b, at.part, at.pad) == (int)k;
		} else if (!strcmp(st->w[0], "on") && st->n == ON_WORDS - 1) {
			about = !strcmp(st->w[2], b->net[k].name);
		} else if (!strcmp(st->w[0], "hop") && st->n >= 4) {
			struct pcb_end at = { 0, 0 };

			about = !strcmp(st->w[1], b->net[k].name) ||
				(pcb_pin(b, st->w[1], &at) &&
				 pcb_net_of(b, at.part, at.pad) == (int)k);
		} else if (!strcmp(st->w[0], "track") && st->n >= 3) {
			struct pcb_end at = { 0, 0 };

			about = pcb_pin(b, st->w[1], &at) &&
				pcb_net_of(b, at.part, at.pad) == (int)k;
		}
		if (about) {
			char *w = pcb_words(st->w, st->n);
			size_t room = strlen(s) + strlen(w) + 4;
			char *t = pcb_alloc(room);

			(void)snprintf(t, room, "%s%s%s", s, *s ? " ; " : "",
				       w);
			free(s);
			free(w);
			s = t;
		}
	}
	return s;
}

// The key of pad k of part p, as pcb_pad_key gives it.
static char *pad_key(const struct pcb_part *p, size_t k)
{
	size_t room = strlen(p->name) + strlen(p->fp->pad[k].name) + KEY_SPARE;
	char *s = pcb_alloc(room);
	size_t same = 0;
	size_t nth = 0;

	// A pin of several pads: each by its place among them, j.2/1.
	for (size_t i = 0; i < p->fp->npad; i++) {
		if (!strcmp(p->fp->pad[i].name, p->fp->pad[k].name)) {
			same++;
			nth += i <= k;
		}
	}
	if (same > 1) {
		(void)snprintf(s, room, "%s.%s/%zu", p->name,
			       p->fp->pad[k].name, nth);
	} else {
		(void)snprintf(s, room, "%s.%s", p->name, p->fp->pad[k].name);
	}
	return s;
}

char *pcb_pad_key(const struct pcb *b, size_t q, size_t k)
{
	return pad_key(&b->part[q], k);
}

// The key (PART.PAD) of the pad of pin s (PART.PIN), or NULL; a new
// string.
static char *pin_key(const struct pcb *b, const char *s)
{
	struct pcb_end at = { 0, 0 };

	return pcb_pin(b, s, &at) ? pcb_pad_key(b, at.part, at.pad) : NULL;
}

// Whether the keys of a statement's two pins, k1 and k2, are a and bb,
// either way.
static int keys_are(const char *const k[2], const char *a, const char *bb)
{
	return k[0] && k[1] &&
	       ((!strcmp(k[0], a) && !strcmp(k[1], bb)) ||
		(!strcmp(k[0], bb) && !strcmp(k[1], a)));
}

// The word W of statement st, a track statement saying width W
// (track PIN PIN [on LAYER] width W poly ...), or NULL.
static const char *track_width_word(const struct pcb_stmt *st)
{
	if (strcmp(st->w[0], "track") != 0) {
		return NULL;
	}
	for (int i = 3; i + 1 < st->n && i < 6; i++) {
		if (!strcmp(st->w[i], "width")) {
			return st->w[i + 1];
		}
	}
	return NULL;
}

double pcb_link_width(const struct pcb *b, int n, const char *a, const char *bb)
{
	double w = b->net[n].width;
	int stated = 0;

	// A track statement's width W holds over a width statement's.
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		const char *tw = track_width_word(st);
		char *k[2] = { NULL, NULL };
		int hit = 0;

		if ((stated || strcmp(st->w[0], "width") != 0 || st->n != 4) &&
		    !tw) {
			continue;
		}
		k[0] = pin_key(b, st->w[1]);
		k[1] = pin_key(b, st->w[2]);
		hit = keys_are((const char *const *)k, a, bb);
		free(k[0]);
		free(k[1]);
		if (hit && tw) {
			return strtod(tw, NULL);
		}
		if (hit) {
			w = strtod(st->w[3], NULL);
			stated = 1;
		}
	}
	return w;
}

// The width of the copper that joins pad k of part q on net o, not a
// plane's: the widest of its tracks, each of a width statement naming the
// pad, else of the net's width.
static double joint_width(const struct pcb *b, size_t q, size_t k, int o)
{
	char *key = pcb_pad_key(b, q, k);
	double w = 0;
	size_t named = 0;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		char *e[2] = { NULL, NULL };

		if (strcmp(st->w[0], "width") != 0 || st->n != 4) {
			continue;
		}
		e[0] = pin_key(b, st->w[1]);
		e[1] = pin_key(b, st->w[2]);
		if ((e[0] && !strcmp(e[0], key)) ||
		    (e[1] && !strcmp(e[1], key))) {
			w = fmax(w, strtod(st->w[3], NULL));
			named++;
		}
		free(e[0]);
		free(e[1]);
	}
	free(key);
	if (named + 1 < b->net[o].nend) {
		w = fmax(w, b->net[o].width);
	}
	return w;
}

double pcb_neck_width(const struct pcb *b, size_t q, size_t k, int n)
{
	const struct pcb_part *p = &b->part[q];
	double w = b->net[n].width;
	int o = -1;

	if (!p->fp) {
		return w;
	}
	// No wider than the pad it leaves, so it clears the next.
	w = fmin(w, fmin(p->fp->pad[k].w, p->fp->pad[k].h));
	if (p->fp->npad != 2 || b->net[n].plane < 0) {
		return w;
	}
	// A part of two pins heats alike at its pads: no wider than the
	// copper of its other pad.
	o = pcb_net_of(b, q, 1 - k);
	if (o < 0) {
		return w;
	}
	if (b->net[o].plane >= 0) {
		return fmin(w, b->net[o].width);
	}
	return fmin(w, joint_width(b, q, 1 - k, o));
}

// Whether a statement that lays a track from pad to pad names pads a
// and bb, either way: on LAYER PIN PIN, or path naming them one after
// the other.
static int on_names(const struct pcb *b, const char *a, const char *bb)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int on = !strcmp(st->w[0], "on") && st->n == ON_WORDS;
		int path = !strcmp(st->w[0], "path") && st->n >= 4;
		int hit = 0;

		for (int j = 2; (on || path) && !hit && j + 1 < st->n; j++) {
			char *k[2] = { NULL, NULL };

			k[0] = pin_key(b, st->w[j]);
			k[1] = pin_key(b, st->w[j + 1]);
			hit = keys_are((const char *const *)k, a, bb);
			free(k[0]);
			free(k[1]);
		}
		if (hit) {
			return 1;
		}
	}
	return 0;
}

double pcb_pads_width(const struct pcb *b, int n, struct pcb_end e,
		      const char *a, const char *bb)
{
	if (b->net[n].plane >= 0 && !on_names(b, a, bb)) {
		return pcb_neck_width(b, e.part, e.pad, n);
	}
	return pcb_link_width(b, n, a, bb);
}

int pcb_add_link(struct pcb *b, int n, const char *a, const char *bb, double w)
{
	struct pcb_link l;

	l.net = n;
	l.a = pcb_strdup(a);
	l.b = pcb_strdup(bb);
	l.w = w;
	l.tee = 0;
	l.at.x = 0;
	l.at.y = 0;
	b->link = pcb_grow(b->link, b->nlink, sizeof *b->link);
	b->link[b->nlink] = l;
	return (int)b->nlink++;
}

const char *pcb_ref(const struct pcb_part *q)
{
	return q->ref && *q->ref ? q->ref : q->name;
}

// Whether a connection of net k joins the pad of key.
static int joined(const struct pcb *b, size_t k, const char *key)
{
	for (size_t l = 0; l < b->nlink; l++) {
		if (b->link[l].net == (int)k && (!strcmp(b->link[l].a, key) ||
						 !strcmp(b->link[l].b, key))) {
			return 1;
		}
	}
	return 0;
}

char **pcb_net_pads(const struct pcb *b, size_t k, size_t *n)
{
	char **p = (char **)pcb_alloc((b->net[k].nend + 1) * sizeof *p);

	*n = 0;
	for (size_t j = 0; j < b->net[k].nend; j++) {
		const struct pcb_part *q = &b->part[b->net[k].end[j].part];
		size_t pad = b->net[k].end[j].pad;
		struct pcb_spot s;
		char *key = NULL;
		const char *side = "bottom";
		int len = 0;

		// A plane's pads fixed outside the group are not its own: each
		// joins its plane on its own, but one a connection of the
		// group's joins (a capacitor's joined by an on statement); an
		// obstacle's are none.
		if (!q->placed || q->outside == PCB_FOREIGN_PART) {
			continue;
		}
		key = pcb_pad_key(b, b->net[k].end[j].part, pad);
		if (q->outside && b->net[k].plane >= 0 && !joined(b, k, key)) {
			free(key);
			continue;
		}
		pcb_spot(b, q, pad, &s);
		if (s.layer < 0) {
			side = "all";
		} else if (s.layer == 0) {
			side = "top";
		}
		len = snprintf(NULL, 0, "%s %.4f %.4f %.4f %.4f %s", key, s.x,
			       s.y, s.w, s.h, side);
		if (len < 0) {
			pcb_die("%s: a pad that cannot be told", key);
		}
		p[*n] = pcb_alloc((size_t)len + 1);
		(void)snprintf(p[(*n)++], (size_t)len + 1,
			       "%s %.4f %.4f %.4f %.4f %s", key, s.x, s.y, s.w,
			       s.h, side);
		free(key);
	}
	return p;
}

double pcb_spot_dist(const struct pcb_spot *s, double x, double y)
{
	if (s->shape == PAD_CIRCLE) {
		return fmax(hypot(x - s->x, y - s->y) - (s->w / 2), 0);
	}
	return hypot(fmax(fabs(x - s->x) - (s->w / 2), 0),
		     fmax(fabs(y - s->y) - (s->h / 2), 0));
}

int pcb_pad_ends(const struct pcb_spot *s, double p[2][2])
{
	double lo = fmin(s->w, s->h);
	double hi = fmax(s->w, s->h);
	double u = (hi - lo) / 2;

	if (s->shape == PAD_CIRCLE || hi < 2 * lo) {
		p[0][0] = s->x;
		p[0][1] = s->y;
		return 1;
	}
	p[0][0] = s->x - (s->w > s->h ? u : 0);
	p[0][1] = s->y - (s->w > s->h ? 0 : u);
	p[1][0] = s->x + (s->w > s->h ? u : 0);
	p[1][1] = s->y + (s->w > s->h ? 0 : u);
	return 2;
}

int pcb_soldered(const struct pcb_part *q, size_t k)
{
	return q->fp->pad[k].hole || !q->fp->pad[k].nopaste;
}

// Whether drill a is one in the n drills of d already: at its point.
static int drill_known(const struct pcb_drill *d, size_t n,
		       const struct pcb_drill *a)
{
	for (size_t i = 0; i < n; i++) {
		if (hypot(d[i].x - a->x, d[i].y - a->y) < EPS) {
			return 1;
		}
	}
	return 0;
}

struct pcb_drill *pcb_drills(const struct pcb *b, size_t *n)
{
	size_t m = b->nvia + 1;
	struct pcb_drill *d = NULL;

	for (size_t q = 0; q < b->npart; q++) {
		m += b->part[q].fp ? b->part[q].fp->npad : 0;
	}
	d = pcb_alloc(m * sizeof *d);
	*n = 0;
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_drill a = { b->via[i].x, b->via[i].y,
					     b->via[i].drill, (long)i, 0, 0 };

		if (!drill_known(d, *n, &a)) {
			d[(*n)++] = a;
		}
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot s;
			struct pcb_drill a = { 0, 0, 0, -1, q, k };

			pcb_spot(b, p, k, &s);
			a.x = s.x;
			a.y = s.y;
			a.d = s.drill;
			if (s.drill > 0 && !drill_known(d, *n, &a)) {
				d[(*n)++] = a;
			}
		}
	}
	return d;
}

double pcb_box_disk_gap(const double c[4], double x, double y, double r)
{
	return fmax(box_dist(c, x, y) - r, 0);
}

double pcb_drill_web(const struct pcb_drill *a, const struct pcb_drill *c)
{
	return hypot(a->x - c->x, a->y - c->y) - (a->d / 2) - (c->d / 2);
}

int pcb_small_two_pin(const struct pcb_part *q)
{
	if (!q->fp || q->fp->npad != 2) {
		return 0;
	}
	for (size_t k = 0; k < 2; k++) {
		const struct fp_pad *p = &q->fp->pad[k];

		if (p->hole || p->w * p->h > 1.0 + EPS) {
			return 0;
		}
	}
	return 1;
}

int pcb_relieved(const struct pcb *b, size_t q, size_t k)
{
	struct pcb_spot s;
	int n = pcb_net_of(b, q, k);

	if (n < 0 || b->net[n].plane < 0 || !pcb_small_two_pin(&b->part[q])) {
		return 0;
	}
	pcb_spot(b, &b->part[q], k, &s);
	return s.layer >= 0 && pcb_region_at(b, n, s.layer, s.x, s.y, 0);
}

int pcb_ground(const struct pcb *b, int n)
{
	return n >= 0 && strstr(b->net[n].name, GROUND) != NULL;
}

// Whether net n is a supply: of class power, and no ground.
static int is_supply(const struct pcb *b, int n)
{
	return n >= 0 && b->net[n].klass && !strcmp(b->net[n].klass, POWER) &&
	       !pcb_ground(b, n);
}

// The supply pin of the net of dc nearest the center (x, y) of its
// capacitor: a pad of a placed part of SUPPLY_PINS pads or more; 0 if
// there is none.
static int supply_pin(const struct pcb *b, struct pcb_decap *dc, double x,
		      double y)
{
	const struct pcb_net *nt = &b->net[dc->net];
	int found = 0;

	dc->far = FAR;
	for (size_t i = 0; i < nt->nend; i++) {
		const struct pcb_part *p = &b->part[nt->end[i].part];
		struct pcb_spot s;
		double d = 0;

		if (nt->end[i].part == dc->part || !p->placed || !p->fp ||
		    p->fp->npad < SUPPLY_PINS) {
			continue;
		}
		pcb_spot(b, p, nt->end[i].pad, &s);
		d = pcb_spot_dist(&s, x, y);
		if (d < dc->far) {
			dc->far = d;
			dc->pin = nt->end[i];
			found = 1;
		}
	}
	return found;
}

int pcb_decap(const struct pcb *b, size_t q, struct pcb_decap *dc)
{
	const struct pcb_part *p = &b->part[q];
	int n0 = 0;
	int n1 = 0;
	struct pcb_spot s0;
	struct pcb_spot s1;

	if (!p->placed || !p->fp || p->fp->npad != 2 ||
	    strcmp(p->type, CAPACITOR) != 0) {
		return 0;
	}
	n0 = pcb_net_of(b, q, 0);
	n1 = pcb_net_of(b, q, 1);
	if (is_supply(b, n0) && pcb_ground(b, n1)) {
		dc->pad = 0;
	} else if (pcb_ground(b, n0) && is_supply(b, n1)) {
		dc->pad = 1;
	} else {
		return 0;
	}
	dc->part = q;
	dc->net = dc->pad ? n1 : n0;
	pcb_spot(b, p, 0, &s0);
	pcb_spot(b, p, 1, &s1);
	dc->len = fmax(fabs(s0.x - s1.x) + ((s0.w + s1.w) / 2),
		       fabs(s0.y - s1.y) + ((s0.h + s1.h) / 2));
	return supply_pin(b, dc, (s0.x + s1.x) / 2, (s0.y + s1.y) / 2);
}

double pcb_seg_dist(struct pcb_pt p, struct pcb_seg s)
{
	double x = p.x;
	double y = p.y;
	double ax = s.a.x;
	double ay = s.a.y;
	double bx = s.b.x;
	double by = s.b.y;
	double dx = bx - ax;
	double dy = by - ay;
	double l = (dx * dx) + (dy * dy);
	double t = NAN;

	t = l > 0 ? ((x - ax) * dx + (y - ay) * dy) / l : 0;
	if (t < 0) {
		t = 0;
	} else if (t > 1) {
		t = 1;
	}
	return hypot(x - (ax + t * dx), y - (ay + t * dy));
}

// A segment of a track and its width.
struct wide_seg {
	struct pcb_seg s;
	double w;
};

// The stretch of segment s beside segment o, both parallel and their
// copper closer than the narrower width apart: its ends along s, in mm
// from s.a, into t; whether it is longer than the narrower width.
static int seg_beside(const struct wide_seg *s, const struct wide_seg *o,
		      double t[2])
{
	double dx = s->s.b.x - s->s.a.x;
	double dy = s->s.b.y - s->s.a.y;
	double ex = o->s.b.x - o->s.a.x;
	double ey = o->s.b.y - o->s.a.y;
	double l = hypot(dx, dy);
	double m = hypot(ex, ey);
	double narrow = fmin(s->w, o->w);
	double near = ((s->w + o->w) / 2) + narrow;
	double u0 = NAN;
	double u1 = NAN;

	if (l < EPS || m < EPS ||
	    fabs((dx * ey) - (dy * ex)) / (l * m) > PARALLEL) {
		return 0;
	}
	u0 = (((o->s.a.x - s->s.a.x) * dx) + ((o->s.a.y - s->s.a.y) * dy)) / l;
	u1 = (((o->s.b.x - s->s.a.x) * dx) + ((o->s.b.y - s->s.a.y) * dy)) / l;
	t[0] = fmax(fmin(u0, u1), 0);
	t[1] = fmin(fmax(u0, u1), l);
	if (t[1] - t[0] <= narrow) {
		return 0;
	}
	for (int k = 0; k < 2; k++) {
		struct pcb_pt p = { s->s.a.x + (dx * t[k] / l),
				    s->s.a.y + (dy * t[k] / l) };

		if (pcb_seg_dist(p, o->s) >= near) {
			return 0;
		}
	}
	return 1;
}

// Segment j of track t.
static struct wide_seg seg_of(const struct pcb_track *t, size_t j)
{
	struct wide_seg s = { { { t->xy[(2 * j) - 2], t->xy[(2 * j) - 1] },
				{ t->xy[2 * j], t->xy[(2 * j) + 1] } },
			      t->w };

	return s;
}

// The longest stretch of a segment of t beside track u, each segment's
// the span of all its stretches beside u, into *best, its length *len.
static void beside_track(const struct pcb_track *t, const struct pcb_track *u,
			 struct pcb_seg *best, double *len)
{
	for (size_t j = 1; j < t->n; j++) {
		struct wide_seg s = seg_of(t, j);
		double l = hypot(s.s.b.x - s.s.a.x, s.s.b.y - s.s.a.y);
		double span[2] = { FAR, -FAR };

		for (size_t k = 1; k < u->n; k++) {
			struct wide_seg o = seg_of(u, k);
			double at[2];

			if (seg_beside(&s, &o, at)) {
				span[0] = fmin(span[0], at[0]);
				span[1] = fmax(span[1], at[1]);
			}
		}
		if (span[1] - span[0] > *len) {
			*len = span[1] - span[0];
			best->a.x =
				s.s.a.x + ((s.s.b.x - s.s.a.x) * span[0] / l);
			best->a.y =
				s.s.a.y + ((s.s.b.y - s.s.a.y) * span[0] / l);
			best->b.x =
				s.s.a.x + ((s.s.b.x - s.s.a.x) * span[1] / l);
			best->b.y =
				s.s.a.y + ((s.s.b.y - s.s.a.y) * span[1] / l);
		}
	}
}

int pcb_side_by_side(const struct pcb_track *t, const struct pcb_track *u,
		     struct pcb_seg *s)
{
	struct pcb_seg best = { { 0, 0 }, { 0, 0 } };
	double len = 0;

	beside_track(t, u, &best, &len);
	beside_track(u, t, &best, &len);
	if (s) {
		*s = best;
	}
	return len > 0;
}

// The words of a ref statement: whether they are as pcb(5) says.
static int ref_words(char **w, int n)
{
	int k = 3;
	char *e = NULL;

	if (n >= 7 && !strcmp(w[2], "at")) {
		// ref PART at DX DY [rot R] [size H] of THING
		(void)strtod(w[3], &e);
		k = *e ? n : 5;
		(void)strtod(w[4], &e);
		k = *e ? n : k;
		if (k + 1 < n && !strcmp(w[k], "rot")) {
			long r = strtol(w[k + 1], &e, DECIMAL);

			k = *e || r < 0 || r >= TURN || r % QUARTER ? n : k + 2;
		}
		if (k + 1 < n && !strcmp(w[k], "size")) {
			double h = strtod(w[k + 1], &e);

			k = *e || h < REF_MIN || h > REF_MAX ? n : k + 2;
		}
		return k + 2 == n && !strcmp(w[k], "of");
	}
	if (n < 3 ||
	    (strcmp(w[2], "above") != 0 && strcmp(w[2], "below") != 0 &&
	     strcmp(w[2], "left") != 0 && strcmp(w[2], "right") != 0)) {
		return 0;
	}
	if (k < n && (!strcmp(w[k], "start") || !strcmp(w[k], "middle") ||
		      !strcmp(w[k], "end"))) {
		k++;
	}
	if (k + 1 < n && !strcmp(w[k], "rot") && !strcmp(w[k + 1], "90")) {
		k += 2;
	}
	if (k + 1 < n && !strcmp(w[k], "size")) {
		double h = strtod(w[k + 1], &e);

		if (*e || h < REF_MIN || h > REF_MAX) {
			return 0;
		}
		k += 2;
	}
	return k == n;
}

// A place of a text on the silkscreen: the lower left of its box, the
// box's size, the capital height of its text, and whether it is turned
// to read upward.
struct place {
	double x, y, w, h, size;
	int rot;
};

static char *free_text(const struct pcb_stmt *st, struct place *at,
		       int *bottom);

// Whether a text statement is as pcb(5) says.
static int text_ok(const struct pcb_stmt *st)
{
	struct place at;
	int bottom = 0;
	char *t = free_text(st, &at, &bottom);

	free(t);
	return t != NULL;
}

// Reads one statement of the source that the reader itself carries out:
// the netlist, the board, layers, rules, footprints and widths.  The
// rest are kept for the programs.
// The statement board rect X0 Y0 X1 Y1.
static void st_board(struct pcb *b, const struct pcb_stmt *st)
{
	for (int i = 0; i < 4; i++) {
		if (!number(st->w[i + 2], &b->board[i])) {
			pcb_error(b, st->line, "board rect X0 Y0 X1 Y1");
		}
	}
}

// The statement cutout rect X0 Y0 X1 Y1 [round R].
static void st_cutout(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	size_t k = b->ncut < PCB_CUTS ? b->ncut : PCB_CUTS - 1;
	double *c = b->cut[k];

	b->cutr[k] = 0;
	for (int i = 0; i < 4; i++) {
		if (!number(w[i + 2], &c[i])) {
			pcb_error(b, st->line,
				  "cutout rect X0 Y0 X1 Y1 [round R]");
		}
	}
	if (st->n == ROUND_WORDS &&
	    (strcmp(w[RECT_WORDS], "round") != 0 ||
	     !number(w[RECT_WORDS + 1], &b->cutr[k]) || b->cutr[k] < 0 ||
	     2 * b->cutr[k] > fmin(c[2] - c[0], c[3] - c[1]))) {
		pcb_error(b, st->line, "cutout rect X0 Y0 X1 Y1 [round R]");
	}
	if (b->ncut == PCB_CUTS) {
		pcb_error(b, st->line, "more than 8 cutouts");
	}
	b->ncut += b->ncut < PCB_CUTS;
}

// The statement layer NAME signal | plane [NET [over THING...]]: a copper
// layer (a plane with no net holds regions alone); or, of a plane, a
// region of the layer, one more of a layer whose planes are all laid
// over things.
static void st_layer(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	int plane = !strcmp(w[2], "plane");
	int over = st->n > OVER_WORDS && !strcmp(w[OVER_WORDS - 1], "over");
	int l = pcb_layer(b, w[1]);
	struct pcb_layer ly = { NULL, plane ? LAYER_PLANE : LAYER_SIGNAL, 0,
				0 };
	struct pcb_region r = { 0, -1, st->line, !over, 0, NULL, NULL, NULL, 0,
				{ 0 }, 0, 0, NULL, 0, { NULL, 0, 0 } };

	if ((!plane && strcmp(w[2], "signal") != 0) ||
	    (plane && st->n >= OVER_WORDS && !over)) {
		pcb_error(b, st->line,
			  "layer NAME signal | plane [NET [over THING...]]");
		return;
	}
	for (size_t i = 0; l >= 0 && i < b->nregion; i++) {
		over = over && !(b->region[i].layer == l && b->region[i].whole);
	}
	if (l >= 0 && (!over || b->layer[l].kind != LAYER_PLANE)) {
		pcb_error(b, st->line,
			  "layer %s again: only planes laid over things "
			  "share a layer",
			  w[1]);
		return;
	}
	if (l < 0) {
		ly.name = pcb_strdup(w[1]);
		b->layer = pcb_grow(b->layer, b->nlayer, sizeof *b->layer);
		l = (int)b->nlayer;
		b->layer[b->nlayer++] = ly;
	}
	if (!plane || st->n < OVER_WORDS - 1) {
		return;
	}
	r.layer = l;
	r.name = pcb_strdup(w[3]);
	r.by = pcb_words(w, st->n);
	r.thing = (char **)pcb_alloc((size_t)st->n * sizeof *r.thing);
	for (int i = OVER_WORDS; i < st->n; i++) {
		r.thing[r.nthing++] = pcb_strdup(w[i]);
	}
	b->region = pcb_grow(b->region, b->nregion, sizeof *b->region);
	b->region[b->nregion++] = r;
}

// Whether the segments a-b and c-d of the points p (x and y by turns)
// meet.
static int edges_meet(const double *p, size_t a, size_t bb, size_t c,
		      size_t d)
{
	const double *e[4] = { &p[2 * a], &p[2 * bb], &p[2 * c], &p[2 * d] };
	double o[4];

	// The side of each end of one segment from the line of the other.
	for (int i = 0; i < 4; i++) {
		const double *u = e[i < 2 ? 2 : 0];
		const double *v = e[i < 2 ? 3 : 1];
		const double *t = e[i];

		o[i] = ((v[0] - u[0]) * (t[1] - u[1])) -
		       ((v[1] - u[1]) * (t[0] - u[0]));
	}
	if (fabs(o[0]) < EPS && fabs(o[1]) < EPS) {
		// In one line: they meet where they overlap.
		int k = fabs(e[1][0] - e[0][0]) > fabs(e[1][1] - e[0][1]) ? 0 :
									      1;

		return fmax(e[0][k], e[1][k]) > fmin(e[2][k], e[3][k]) + EPS &&
		       fmax(e[2][k], e[3][k]) > fmin(e[0][k], e[1][k]) + EPS;
	}
	return o[0] * o[1] <= 0 && o[2] * o[3] <= 0;
}

// Whether the closed polygon of the n points p crosses itself: two of
// its edges that are not side by side meet.
static int poly_crosses(const double *p, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		for (size_t j = i + 1; j < n; j++) {
			size_t i1 = (i + 1) % n;
			size_t j1 = (j + 1) % n;

			if (j != i1 && i != j1 && edges_meet(p, i, i1, j, j1)) {
				return 1;
			}
		}
	}
	return 0;
}

// The form area NET on LAYER poly X Y... of PART, of n words, into r;
// returns 0, telling why, if it is not one.
static int area_poly(struct pcb *b, const struct pcb_stmt *st, int n,
		     struct pcb_region *r)
{
	char **w = st->w;
	int m = n - AREA_WORDS - 1; // The numbers, between poly and of.

	if (m < 2 * POLY_LEAST || m % 2 || strcmp(w[n - 2], "of") != 0) {
		pcb_error(b, st->line,
			  "area NET on LAYER poly X Y X Y X Y... of PART, "
			  "three points or more");
		return 0;
	}
	r->poly = pcb_alloc((size_t)m * sizeof *r->poly);
	r->npoly = (size_t)m / 2;
	if (!numbers(&w[AREA_WORDS - 1], m, r->poly)) {
		pcb_error(b, st->line,
			  "area NET on LAYER poly X Y X Y X Y... of PART, "
			  "three points or more");
	} else if (poly_crosses(r->poly, r->npoly)) {
		pcb_error(b, st->line,
			  "area: its outline crosses itself (no two of its "
			  "edges but those side by side may meet)");
	} else {
		r->gap = 0;
		r->thing = (char **)pcb_alloc(sizeof *r->thing);
		r->thing[r->nthing++] = pcb_strdup(w[n - 1]);
		return 1;
	}
	free(r->poly);
	r->poly = NULL;
	return 0;
}

// The statement area NET on LAYER over THING... [GAP], or area NET on
// LAYER poly X Y... of PART: a region of a signal layer filled with
// copper of the net.
static void st_area(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	int n = st->n;
	struct pcb_region r = { 0, -1, st->line, 0, 0, NULL, NULL, NULL, 0,
				{ 0 }, 1, -1, NULL, 0, { NULL, 0, 0 } };
	int poly = n >= AREA_WORDS && !strcmp(w[4], "poly");

	if (!poly && n > AREA_WORDS && number(w[n - 1], &r.gap)) {
		n--;
	}
	r.layer = n > AREA_WORDS - 1 ? pcb_layer(b, w[3]) : -1;
	if (n < AREA_WORDS || strcmp(w[2], "on") != 0 ||
	    (!poly && strcmp(w[4], "over") != 0)) {
		pcb_error(b, st->line,
			  "area NET on LAYER over THING... [GAP], or area NET "
			  "on LAYER poly X Y... of PART");
		return;
	}
	if (r.layer < 0 || b->layer[r.layer].kind != LAYER_SIGNAL) {
		pcb_error(b, st->line,
			  "area: no signal layer %s (the layers come first)",
			  w[3]);
		return;
	}
	if (poly && !area_poly(b, st, n, &r)) {
		return;
	}
	r.name = pcb_strdup(w[1]);
	r.by = pcb_words(w, st->n);
	for (int i = AREA_WORDS - 1; !poly && i < n; i++) {
		r.thing = pcb_grow(r.thing, r.nthing, sizeof *r.thing);
		r.thing[r.nthing++] = pcb_strdup(w[i]);
	}
	b->region = pcb_grow(b->region, b->nregion, sizeof *b->region);
	b->region[b->nregion++] = r;
}

// The statement rule edge D [except NET]...: the nets the edge rule
// leaves alone.
static void rule_except(struct pcb *b, const struct pcb_stmt *st)
{
	for (int i = 3; i < st->n; i++) {
		if (!strcmp(st->w[i], "except")) {
			continue;
		}
		b->edge_except = (char **)pcb_grow((void *)b->edge_except,
						   b->nexcept,
						   sizeof *b->edge_except);
		b->edge_except[b->nexcept++] = pcb_strdup(st->w[i]);
	}
}

static void keep_stmt(struct pcb *b, const struct pcb_stmt *st);

// The statement rule NAME V [V], or rule zonegap D on LAYER, which is
// kept for layer_zonegaps.
static void st_rule(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	int n = st->n;
	double v[2] = { NAN, NAN };
	int ok = 1;

	int on = n == 5 && !strcmp(w[1], "zonegap") && !strcmp(w[3], "on");

	for (int i = 2; i < n && i < (on ? 3 : 4); i++) {
		ok = number(w[i], &v[i - 2]) && ok;
	}
	if (!ok && strcmp(w[1], "edge") != 0) {
		pcb_error(b, st->line, "a rule takes numbers");
	} else if (!strcmp(w[1], "clearance")) {
		b->clearance = v[0];
	} else if (!strcmp(w[1], "track")) {
		b->track = v[0];
	} else if (!strcmp(w[1], "via") && n == 4) {
		b->via_dia = v[0];
		b->via_drill = v[1];
	} else if (!strcmp(w[1], "viagap") && n == 3) {
		b->viagap = v[0];
	} else if (!strcmp(w[1], "maskweb") && n == 3) {
		b->maskweb = v[0];
	} else if (!strcmp(w[1], "drillgap") && n == 3) {
		b->drillgap = v[0];
	} else if (!strcmp(w[1], "planemargin") && n == 3) {
		b->planemargin = v[0];
	} else if (!strcmp(w[1], "railtrack") && n == 3) {
		b->railtrack = v[0];
	} else if (!strcmp(w[1], "decap") && n == 3) {
		b->decap = v[0];
	} else if (!strcmp(w[1], "probe") && n == 3) {
		b->probe = v[0];
	} else if (!strcmp(w[1], "refsize") && n == 3) {
		b->refsize = v[0];
		if (!(v[0] >= REF_MIN - EPS && v[0] <= REF_MAX + EPS)) {
			pcb_error(
				b, st->line,
				"rule refsize %s: a designator's size, %.1f to "
				"%.1f mm",
				w[2], REF_MIN, REF_MAX);
			b->refsize = REF_MAX;
		}
	} else if (!strcmp(w[1], "zonegap") && n == 3) {
		b->zonegap = v[0];
		b->zoneline = st->line;
	} else if (on) {
		keep_stmt(b, st);
	} else if (!strcmp(w[1], "edge") && number(w[2], &b->edge)) {
		rule_except(b, st);
	} else {
		pcb_error(b, st->line,
			  "rule clearance|track|via|viagap|maskweb|drillgap|"
			  "planemargin|railtrack|decap|probe|refsize|zonegap|"
			  "edge ... (rule zonegap D [on LAYER])");
	}
}

// The statement class CLASS width W: the width of the tracks of the
// nets of a class.
static void st_class(struct pcb *b, const struct pcb_stmt *st)
{
	char **w = st->w;
	size_t k = b->nclass;
	double v = NAN;

	if (st->n != 4 || strcmp(w[2], "width") != 0 || !number(w[3], &v) ||
	    v <= 0) {
		pcb_error(b, st->line, "class CLASS width W");
		return;
	}
	for (size_t i = 0; i < k; i++) {
		if (!strcmp(b->klass[i], w[1])) {
			pcb_error(b, st->line, "class %s again", w[1]);
			return;
		}
	}
	b->klass = (char **)pcb_grow((void *)b->klass, k, sizeof *b->klass);
	b->class_width = pcb_grow(b->class_width, k, sizeof *b->class_width);
	b->klass[k] = pcb_strdup(w[1]);
	b->class_width[k] = v;
	b->nclass++;
}

// The statement netlist FILE, the file next to the source unless it is
// absolute.
static void st_netlist(struct pcb *b, const struct pcb_stmt *st,
		       struct pending *pd)
{
	const char *name = st->w[1];
	size_t room = strlen(b->file) + strlen(name) + 2;
	char *path = pcb_alloc(room);
	const char *slash = strrchr(b->file, '/');

	if (name[0] != '/' && slash) {
		(void)snprintf(path, room, "%.*s/%s", (int)(slash - b->file),
			       b->file, name);
	} else {
		(void)snprintf(path, room, "%s", name);
	}
	read_netlist(b, path, st->line, pd);
	free(path);
}

// The statement footprint TYPE|MPN NAME: the footprint of the parts of
// the type or part number.
static void st_footprint(struct pcb *b, const struct pcb_stmt *st,
			 const struct fp_search *fs)
{
	char **w = st->w;
	struct fp *f = footprint(b, fs, w[2], st->line);
	int used = 0;

	for (size_t i = 0; i < b->npart; i++) {
		struct pcb_part *q = &b->part[i];

		if ((q->mpn && !strcmp(q->mpn, w[1])) ||
		    (!q->mpn && !strcmp(q->type, w[1]))) {
			q->fp = f;
			used = 1;
		}
	}
	if (!used) {
		pcb_error(b, st->line, "no part is a %s", w[1]);
	}
}

// Keeps a statement for the programs: a copy of its words.
static void keep_stmt(struct pcb *b, const struct pcb_stmt *st)
{
	struct pcb_stmt k = { NULL, st->n, st->line };

	k.w = (char **)pcb_alloc((size_t)st->n * sizeof *k.w);
	for (int i = 0; i < st->n; i++) {
		k.w[i] = pcb_strdup(st->w[i]);
	}
	b->stmt = pcb_grow(b->stmt, b->nstmt, sizeof *b->stmt);
	b->stmt[b->nstmt++] = k;
}

// row A B C... [GAP], or column: kept as place B row of A [GAP], place
// C row of B [GAP] and so on, on its line.
static void st_row(struct pcb *b, const struct pcb_stmt *st)
{
	char place[] = "place";
	char of[] = "of";
	double gap = 0;
	int n = st->n - (number(st->w[st->n - 1], &gap) ? 1 : 0);
	char *w[] = { place, NULL, st->w[0], of, NULL, st->w[st->n - 1] };
	struct pcb_stmt k = { w, PLACE_OF_WORDS + (n < st->n), st->line };

	if (n < 3) {
		pcb_error(b, st->line, "%s A B... [GAP]", st->w[0]);
	}
	for (int i = 2; i < n; i++) {
		w[1] = st->w[i];
		w[4] = st->w[i - 1];
		keep_stmt(b, &k);
	}
}

// Reads one statement of the source that the reader itself carries out:
// the netlist, the board, layers, rules, footprints and widths.  The
// rest are kept for the programs, the footprints read from fs and the
// pins of the netlist pending in pd.
static void statement(struct pcb *b, const struct pcb_stmt *st,
		      const struct fp_search *fs, struct pending *pd)
{
	char **w = st->w;
	int n = st->n;

	if (!strcmp(w[0], "board") && n == RECT_WORDS &&
	    !strcmp(w[1], "rect")) {
		st_board(b, st);
	} else if (!strcmp(w[0], "cutout") &&
		   (n == RECT_WORDS || n == ROUND_WORDS) &&
		   !strcmp(w[1], "rect")) {
		st_cutout(b, st);
	} else if (!strcmp(w[0], "layer") && n >= 3) {
		st_layer(b, st);
	} else if (!strcmp(w[0], "area")) {
		st_area(b, st);
	} else if (!strcmp(w[0], "rule") && n >= 3) {
		st_rule(b, st);
	} else if (!strcmp(w[0], "class")) {
		st_class(b, st);
	} else if (!strcmp(w[0], "netlist") && n == 2) {
		st_netlist(b, st, pd);
	} else if (!strcmp(w[0], "footprint") && n == 3) {
		st_footprint(b, st, fs);
	} else if (!strcmp(w[0], "note")) {
		return;
	} else if (!strcmp(w[0], "row") || !strcmp(w[0], "column")) {
		st_row(b, st);
	} else if (!strcmp(w[0], "text") && !text_ok(st)) {
		pcb_error(b, st->line, "text TEXT at X Y [size H] [bottom]");
	} else if (!strcmp(w[0], "ref") && !ref_words(w, n)) {
		pcb_error(b, st->line,
			  "ref PART|GROUP above|below|left|right "
			  "[start|middle|end] [rot 90] [size 0.5 to 0.8], or "
			  "ref PART at DX DY [rot 0|90|180|270] [size H] of "
			  "PART");
	} else {
		keep_stmt(b, st);
	}
}

// The record part NAME REF X Y ROT SIDE [BY...] of the lock: where the
// part was placed.
static void lock_part(struct pcb *b, const struct pcb_stmt *r)
{
	char **w = r->w;
	int n = r->n;
	double v[3] = { NAN, NAN, NAN };
	long q = 0;

	// The designator (w[2]) is for the reader; the name keys.
	if (!numbers(w + LOCK_X, 3, v)) {
		return;
	}
	q = part_named(b, w[1]);
	if (q < 0 || !b->part[q].fp) {
		return; // Stale: told by pcbcheck.
	}
	b->part[q].x = v[0];
	b->part[q].y = v[1];
	b->part[q].rot = (int)v[2];
	b->part[q].bottom = !strcmp(w[LOCK_SIDE], "bottom");
	b->part[q].placed = 1;
	b->part[q].by = n > PART_WORDS ?
				pcb_words(w + PART_WORDS, n - PART_WORDS) :
				pcb_strdup("");
}

// The record pad NET PART.PIN REF X Y W H LAYER of the lock, the REF
// left out.
static void lock_pad(struct pcb *b, const struct pcb_stmt *r)
{
	char **w = r->w;
	long k = net_named(b, w[1]);

	if (k >= 0) {
		char *t[PAD_WORDS];

		// The pad, then its center, size and layer.
		t[0] = w[2];
		for (int i = 1; i < PAD_WORDS; i++) {
			t[i] = w[3 + i];
		}

		b->netpad[k] = (char **)pcb_grow((void *)b->netpad[k],
						 b->nnetpad[k],
						 sizeof *b->netpad[k]);
		b->netpad[k][b->nnetpad[k]++] = pcb_words(t, PAD_WORDS);
	}
}

// The record track NET LAYER W X Y X Y... of the lock, of the connection
// link (or -1).
static void lock_track(struct pcb *b, const struct pcb_stmt *r, int link)
{
	char **w = r->w;
	struct pcb_track t;
	long k = net_named(b, w[1]);
	double v = NAN;

	if (k < 0 || pcb_layer(b, w[2]) < 0 || !number(w[3], &v)) {
		return;
	}
	t.net = (int)k;
	t.link = link >= 0 && b->link[link].net == k ? link : -1;
	t.layer = pcb_layer(b, w[2]);
	t.w = v;
	t.n = (size_t)(r->n - 4) / 2;
	t.xy = pcb_alloc(2 * t.n * sizeof *t.xy);
	for (size_t i = 0; i < 2 * t.n; i++) {
		t.xy[i] = strtod(w[4 + i], NULL);
	}
	b->track_ = pcb_grow(b->track_, b->ntrack, sizeof *b->track_);
	b->track_[b->ntrack++] = t;
}

// The record via NET X Y DIA DRILL of the lock, of the connection link
// (or -1).
static void lock_via(struct pcb *b, const struct pcb_stmt *r, int link)
{
	char **w = r->w;
	struct pcb_via vi;
	long k = net_named(b, w[1]);

	if (k < 0) {
		return;
	}
	vi.net = (int)k;
	vi.link = link >= 0 && b->link[link].net == k ? link : -1;
	vi.x = strtod(w[VIA_X], NULL);
	vi.y = strtod(w[VIA_X + 1], NULL);
	vi.dia = strtod(w[VIA_X + 2], NULL);
	vi.drill = strtod(w[VIA_X + 3], NULL);
	b->via = pcb_grow(b->via, b->nvia, sizeof *b->via);
	b->via[b->nvia++] = vi;
}

// The record link NET PAD PAD|via|plane W [at X Y] of the lock, W read
// as width; returns the connection, or -1.
static int lock_link(struct pcb *b, const struct pcb_stmt *r, double width)
{
	char **w = r->w;
	long k = net_named(b, w[1]);
	int l = -1;
	double at[2] = { 0, 0 };

	if (k < 0) {
		return -1;
	}
	if (r->n == TEE_WORDS && (strcmp(w[LINK_WORDS], "at") != 0 ||
				  !number(w[LINK_WORDS + 1], &at[0]) ||
				  !number(w[LINK_WORDS + 2], &at[1]))) {
		return -1;
	}
	l = pcb_add_link(b, (int)k, w[2], w[3], width);
	if (r->n == TEE_WORDS) {
		b->link[l].tee = 1;
		b->link[l].at.x = at[0];
		b->link[l].at.y = at[1];
	}
	return l;
}

// Reads the record r of the lock; returns the connection the copper
// that follows is of, link before it.
static int lock_record(struct pcb *b, const struct pcb_stmt *r, int link)
{
	char **w = r->w;
	int n = r->n;
	double v = NAN;

	if (!strcmp(w[0], "part") && n >= PART_WORDS) {
		lock_part(b, r);
	} else if (!strcmp(w[0], "net") && n >= 3 && !strcmp(w[2], "by")) {
		long k = net_named(b, w[1]);

		if (k >= 0) {
			b->netby[k] = pcb_words(w + 3, n - 3);
		}
		return -1;
	} else if (!strcmp(w[0], "link") &&
		   (n == LINK_WORDS || n == TEE_WORDS) && number(w[4], &v)) {
		return lock_link(b, r, v);
	} else if (!strcmp(w[0], "pad") && n == PAD_WORDS + 3) {
		lock_pad(b, r);
	} else if (!strcmp(w[0], "track") && n >= TRACK_WORDS &&
		   (n - 4) % 2 == 0) {
		lock_track(b, r, link);
	} else if (!strcmp(w[0], "via") && n == VIA_WORDS) {
		lock_via(b, r, link);
	}
	return link;
}

// Reads the lock: parts where they were placed, and copper.
static void read_lock(struct pcb *b, FILE *f)
{
	char *buf = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);
	int ln = 0;
	int link = -1; // The connection the copper read is of.

	while (fgets(buf, LINE, f)) {
		struct pcb_stmt r = { w, split(buf, w), 0 };

		ln++;
		r.line = ln;
		if (r.n) {
			link = lock_record(b, &r, link);
		}
	}
	free(buf);
	free((void *)w);
}

// The store of the section of a name, made if new.
static size_t store_of(struct pcb *b, const char *name)
{
	for (size_t i = 0; i < b->nsec; i++) {
		if (!strcmp(b->sec_name[i], name)) {
			return i;
		}
	}
	b->sec_name = (char **)pcb_grow((void *)b->sec_name, b->nsec,
					sizeof *b->sec_name);
	b->sec_text = (char **)pcb_grow((void *)b->sec_text, b->nsec,
					sizeof *b->sec_text);
	b->sec_name[b->nsec] = pcb_strdup(name);
	b->sec_text[b->nsec] = pcb_strdup("");
	return b->nsec++;
}

// Splits the lock into its sections: the group's (the board's, "",
// for none) goes to the stream returned, the rest to the stores.
static FILE *sections(struct pcb *b, FILE *lock, const char *group)
{
	static const char head[] = "# lock of ";
	char *line = pcb_alloc(LINE);
	char name[NAME_LEN] = "";
	FILE *mine = tmpfile();

	if (!mine) {
		pcb_die("cannot write a temporary file");
	}
	while (fgets(line, LINE, lock)) {
		size_t k = 0;
		size_t room = 0;
		char *t = NULL;

		if (sscanf(line, "group %1023s", name) == 1 ||
		    !strncmp(line, head, sizeof(head) - 1)) {
			continue; // A section begins; the header is written anew.
		}
		if (!strcmp(name, group ? group : "")) {
			(void)fputs(line, mine);
			continue;
		}
		k = store_of(b, name);
		room = strlen(b->sec_text[k]) + strlen(line) + 1;
		t = pcb_alloc(room);
		(void)snprintf(t, room, "%s%s", b->sec_text[k], line);
		free(b->sec_text[k]);
		b->sec_text[k] = t;
	}
	free(line);
	if (!stream_rewind(mine)) {
		pcb_die("cannot write a temporary file");
	}
	return mine;
}

// The depth of a group: its dots.
static size_t depth(const char *g)
{
	size_t n = 0;

	for (; *g; g++) {
		n += *g == '.';
	}
	return n;
}

// Whether a name is of a group: GROUP.REST.
static int of_group(const char *name, const char *group)
{
	size_t n = strlen(group);

	return !strncmp(name, group, n) && name[n] == '.';
}

// A name of the source in the copy: the copy's group for the source's,
// GROUP.REST of the copy for GROUP.REST of the source; any other name
// as it is.
static char *moved(const struct pcb_copy *cp, const char *w)
{
	char *s = NULL;
	size_t room = 0;

	if (strcmp(w, cp->src) != 0 && !of_group(w, cp->src)) {
		return pcb_strdup(w);
	}
	room = strlen(cp->group) + strlen(w) + 1;
	s = pcb_alloc(room);
	(void)snprintf(s, room, "%s%s", cp->group, w + strlen(cp->src));
	return s;
}

// A word of the source in the copy: a net of the source, the copy's
// net; else as moved.
static char *in_copy(const struct pcb *b, const struct pcb_copy *cp,
		     const char *w)
{
	long k = net_named(b, w);

	if (k >= 0 && cp->net[k] >= 0) {
		return pcb_strdup(b->net[cp->net[k]].name);
	}
	return moved(cp, w);
}

// The name of the net of pad p of part q, "-" for none.
static const char *net_word(const struct pcb *b, size_t q, size_t p)
{
	int n = pcb_net_of(b, q, p);

	return n >= 0 ? b->net[n].name : "-";
}

// A check of the groups of a copy cp of board b: the map back from the
// nets of the copy to the source's, and the fault found ("" for none).
struct alike {
	struct pcb *b;
	struct pcb_copy *cp;
	long *back;
	char why[WHY_LEN];
};

// The fault of the groups of the copy themselves, if any, to why: one
// holds the other, the source is or holds a copy, is no block, or is
// shallower.
static void groups_fault(struct alike *al)
{
	const struct pcb *b = al->b;
	const char *c = al->cp->group;
	const char *s = al->cp->src;
	int block = 0;
	int held = 0;

	for (size_t i = 0; i < b->nstmt; i++) {
		block = block ||
			(!strcmp(b->stmt[i].w[0], "block") &&
			 b->stmt[i].n == 2 && !strcmp(b->stmt[i].w[1], s));
	}
	for (size_t i = 0; i < b->ncopy; i++) {
		held = held || !strcmp(b->copy[i].group, s) ||
		       of_group(b->copy[i].group, s);
	}
	if (!strcmp(c, s) || of_group(c, s) || of_group(s, c)) {
		(void)snprintf(al->why, sizeof al->why,
			       "the one holds the other");
	} else if (held) {
		(void)snprintf(al->why, sizeof al->why,
			       "%s is or holds a copy; copy a block that is "
			       "none",
			       s);
	} else if (!block) {
		(void)snprintf(al->why, sizeof al->why, "%s is no block", s);
	} else if (depth(s) < depth(c)) {
		(void)snprintf(al->why, sizeof al->why,
			       "%s is shallower than %s, so laid out after it",
			       s, c);
	}
}

// Maps the nets of the pads of part tw[0] of the source to those of its
// twin tw[1] of the copy, or tells to why where they differ.
static int leaves(const struct pcb *b, int n, const char *group)
{
	for (size_t j = 0; n >= 0 && j < b->net[n].nend; j++) {
		if (!of_group(b->part[b->net[n].end[j].part].name, group)) {
			return 1;
		}
	}
	return 0;
}

static void twin_nets(struct alike *al, const size_t tw[2])
{
	const struct pcb *b = al->b;
	long *net = al->cp->net;
	const struct fp *f = b->part[tw[0]].fp;

	for (size_t p = 0; !*al->why && f && p < f->npad; p++) {
		int ns = pcb_net_of(b, tw[0], p);
		int nc = pcb_net_of(b, tw[1], p);
		// A net that leaves both blocks is matched pad for pad: the
		// copy's may be another net than the source's, the first pad's
		// naming it in the statements.
		int out = leaves(b, ns, al->cp->src) && leaves(b, nc, al->cp->group);

		if ((ns < 0) != (nc < 0) ||
		    (ns >= 0 && !out &&
		     ((net[ns] >= 0 && net[ns] != nc) ||
		      (al->back[nc] >= 0 && al->back[nc] != ns)))) {
			char *ks = pcb_pad_key(b, tw[0], p);
			char *kc = pcb_pad_key(b, tw[1], p);

			(void)snprintf(al->why, sizeof al->why,
				       "not of the same nets (%s on %s, %s "
				       "on %s)",
				       ks, net_word(b, tw[0], p), kc,
				       net_word(b, tw[1], p));
			free(ks);
			free(kc);
		} else if (ns >= 0 && net[ns] < 0) {
			net[ns] = nc;
			al->back[nc] = al->back[nc] < 0 ? ns : al->back[nc];
		}
	}
}

// Checks part i, of either group of the copy, against its twin in the
// other: there, of the same footprint, and of the source, its pads on
// nets that go with the twin's.
static void part_twin(struct alike *al, size_t i)
{
	const struct pcb *b = al->b;
	const char *c = al->cp->group;
	const char *s = al->cp->src;
	const char *name = b->part[i].name;
	int mine = of_group(name, c);
	size_t room = strlen(name) + strlen(c) + strlen(s);
	char *o = NULL;
	long j = 0;

	if (!mine && !of_group(name, s)) {
		return;
	}
	o = pcb_alloc(room);
	(void)snprintf(o, room, "%s%s", mine ? s : c,
		       name + strlen(mine ? c : s));
	j = part_named(b, o);
	if (j < 0 || b->part[j].fp != b->part[i].fp) {
		(void)snprintf(al->why, sizeof al->why,
			       "not of the same parts (%s %s %s)", name,
			       j < 0 ? "and no" : "of another footprint than",
			       o);
	}
	free(o);
	if (!*al->why && !mine) {
		const size_t tw[2] = { i, (size_t)j };

		twin_nets(al, tw);
	}
}

// Whether the two groups of a copy are of the same parts (by name past
// the group, of one footprint) and nets, pad for pad, making the map of
// the nets; the fault, if any, told if tell is set.
static int copy_alike(struct pcb *b, struct pcb_copy *cp, int tell)
{
	struct alike al;

	al.b = b;
	al.cp = cp;
	al.back = pcb_alloc((b->nnet + 1) * sizeof *al.back);
	al.why[0] = 0;
	free(cp->net);
	cp->net = pcb_alloc((b->nnet + 1) * sizeof *cp->net);
	for (size_t k = 0; k < b->nnet; k++) {
		cp->net[k] = al.back[k] = -1;
	}
	groups_fault(&al);
	for (size_t i = 0; !*al.why && i < b->npart; i++) {
		part_twin(&al, i);
	}
	if (*al.why && tell) {
		pcb_error(b, cp->line, "block %s as %s: %s", cp->group, cp->src,
			  al.why);
	}
	free(al.back);
	return !*al.why;
}

// Whether statement st of the source is the copy's too, renamed: a
// block statement of a group in the source; a place statement of a
// part or group of the source against one of it; a ref, width, path,
// fork, pair, pass, clear, via, on, area, hop or track statement
// naming a part, pin or net of the source (a net the copy has another
// of) and no part or pin outside it.
static int copied(const struct pcb *b, const struct pcb_copy *cp,
		  const struct pcb_stmt *st)
{
	const char *k = st->w[0];
	int in = 0;

	if (!strcmp(k, "block")) {
		return st->n == 2 && of_group(st->w[1], cp->src);
	}
	if (!strcmp(k, "place")) {
		const char *to = st->n >= PLACE_OF_WORDS ? st->w[4] : "";

		if (st->n < 4 || !of_group(st->w[1], cp->src)) {
			return 0;
		}
		if (!strcmp(st->w[2], "near")) {
			to = st->w[3];
		} else if (!strcmp(st->w[2], "at")) {
			to = st->w[st->n - 1];
		}
		return of_group(to, cp->src);
	}
	if (strcmp(k, "ref") != 0 && strcmp(k, "width") != 0 &&
	    strcmp(k, "path") != 0 && strcmp(k, "fork") != 0 &&
	    strcmp(k, "pair") != 0 && strcmp(k, "pass") != 0 &&
	    strcmp(k, "clear") != 0 && strcmp(k, "via") != 0 &&
	    strcmp(k, "on") != 0 && strcmp(k, "area") != 0 &&
	    strcmp(k, "hop") != 0 && strcmp(k, "track") != 0) {
		return 0;
	}
	for (int i = 1; i < st->n; i++) {
		long n = net_named(b, st->w[i]);
		struct pcb_end at = { 0, 0 };

		if (of_group(st->w[i], cp->src) || !strcmp(st->w[i], cp->src) ||
		    (n >= 0 && cp->net[n] >= 0 && cp->net[n] != n)) {
			in = 1;
		} else if (part_named(b, st->w[i]) >= 0 ||
			   pcb_pin(b, st->w[i], &at)) {
			return 0;
		}
	}
	return in;
}

// Whether two statements place the same thing (place or fix), or its
// designator (ref), or make the same block.
static int same_place(const struct pcb_stmt *a, const struct pcb_stmt *o)
{
	int pa = !strcmp(a->w[0], "place") || !strcmp(a->w[0], "fix");
	int po = !strcmp(o->w[0], "place") || !strcmp(o->w[0], "fix");

	int same = 0;

	if (pa) {
		same = po;
	} else {
		same = (!strcmp(a->w[0], "ref") || !strcmp(a->w[0], "block")) &&
		       !strcmp(a->w[0], o->w[0]);
	}
	return a->n >= 2 && o->n >= 2 && !strcmp(a->w[1], o->w[1]) && same;
}

// Reads the copies (block GROUP as GROUP), each its statement made
// block GROUP; then gives each copy of the same parts and nets as its
// source the source's statements, renamed, on the copy's line, each in
// place of the copy's own statement placing the same (a fault).
static void read_copies(struct pcb *b)
{
	size_t n0 = b->nstmt;

	b->nown = n0;
	for (size_t i = 0; i < n0; i++) {
		struct pcb_stmt *st = &b->stmt[i];
		struct pcb_copy cp;

		if (strcmp(st->w[0], "block") != 0 || st->n != 4 ||
		    strcmp(st->w[2], "as") != 0) {
			continue;
		}
		memset(&cp, 0, sizeof cp);
		cp.group = pcb_strdup(st->w[1]);
		cp.src = st->w[3];
		cp.line = st->line;
		free(st->w[2]);
		st->n = 2;
		b->copy = pcb_grow(b->copy, b->ncopy, sizeof *b->copy);
		b->copy[b->ncopy++] = cp;
	}
	for (size_t c = 0; c < b->ncopy; c++) {
		struct pcb_copy *cp = &b->copy[c];

		cp->ok = copy_alike(b, cp, 0);
		for (size_t i = 0; cp->ok && i < n0; i++) {
			struct pcb_stmt st;
			size_t u = 0;

			if (!copied(b, cp, &b->stmt[i])) {
				continue;
			}
			st.n = b->stmt[i].n;
			st.line = cp->line;
			st.w = (char **)pcb_alloc((size_t)st.n * sizeof *st.w);
			for (int j = 0; j < st.n; j++) {
				st.w[j] = in_copy(b, cp, b->stmt[i].w[j]);
			}
			while (u < n0 && !same_place(&b->stmt[u], &st)) {
				u++;
			}
			if (u < n0) {
				cp->dup = pcb_grow(cp->dup, cp->ndup,
						   sizeof *cp->dup);
				cp->dup_line = pcb_grow(cp->dup_line, cp->ndup,
							sizeof *cp->dup_line);
				cp->dup[cp->ndup] = u;
				cp->dup_line[cp->ndup++] = b->stmt[u].line;
				for (int j = 0; j < b->stmt[u].n; j++) {
					free(b->stmt[u].w[j]);
				}
				free((void *)b->stmt[u].w);
				b->stmt[u] = st;
				continue;
			}
			b->stmt = pcb_grow(b->stmt, b->nstmt, sizeof *b->stmt);
			b->stmt[b->nstmt++] = st;
		}
	}
}

void pcb_strip(double box[4], int way)
{
	box[(way + 2) % 4] = box[way];
	box[way] = way < 2 ? -OUT : OUT;
}

static int thing_box(const struct pcb *b, const char *thing, double box[4]);

// Whether thing is a pin of a part the lock does not place yet.
static int pin_unplaced(const struct pcb *b, const char *thing)
{
	struct pcb_end at = { 0, 0 };

	return part_named(b, thing) < 0 && pcb_pin(b, thing, &at) &&
	       !b->part[at.part].placed;
}

// The box of the thing of a pass statement at its word *i, cutout [N]
// (a group alone knows none), a part, a group or a pin, into box (the
// box of nothing, if it is not here), *i moved past it.  Returns 0 if
// it names none.
static int pass_box(const struct pcb *b, const struct pcb_stmt *st, int *i,
		    double box[4])
{
	const char *w = st->w[(*i)++];
	long k = 1;

	box[0] = box[1] = FAR;
	box[2] = box[3] = -FAR;
	if (strcmp(w, "cutout") != 0) {
		return thing_box(b, w, box);
	}
	if (*i < st->n && strcmp(st->w[*i], "to") != 0) {
		k = strtol(st->w[(*i)++], NULL, DECIMAL);
	}
	if (k < 1 || (size_t)k > b->ncut) {
		return 0;
	}
	if (!b->group || b->onboard) {
		memcpy(box, b->cut[k - 1], 4 * sizeof *box);
	}
	return 1;
}

// The statement pass NET WAY of THING [to THING2]: closes to the net
// the strip from the box of THING out, the way opposite WAY, to the
// edge, or to the near side of THING2's box.  Returns 0 if it names no
// net, way or thing, -1 if THING2 does not lie that way of THING.
static int st_pass(struct pcb *b, const struct pcb_stmt *st)
{
	static const char *const ways[] = { "right", "up", "left", "down" };
	struct pcb_closed c = { { 0 }, -1, st->line, NULL, 0, -1 };
	double to[4];
	int way = 0;
	int i = PASS_WORDS - 1;
	int far = 0;

	if (st->n < PASS_WORDS || strcmp(st->w[3], "of") != 0) {
		return 0;
	}
	c.net = (int)net_named(b, st->w[1]);
	while (way < 4 && strcmp(st->w[2], ways[way]) != 0) {
		way++;
	}
	if (c.net < 0 || way == 4 || !pass_box(b, st, &i, c.box)) {
		return 0;
	}
	if (i < st->n) {
		i++;
		if (strcmp(st->w[i - 1], "to") != 0 || i >= st->n ||
		    !pass_box(b, st, &i, to) || i < st->n) {
			return 0;
		}
		far = 1;
	}
	if (c.box[2] < c.box[0] || (far && to[2] < to[0])) {
		return 1;
	}
	if (far && (way < 2 ? to[(way + 2) % 4] > c.box[way] + EPS :
			      to[(way + 2) % 4] < c.box[way] - EPS)) {
		return -1;
	}
	pcb_strip(c.box, way);
	if (far) {
		c.box[way] = to[(way + 2) % 4];
	}
	c.by = pcb_words(st->w, st->n);
	b->closed = pcb_grow(b->closed, b->nclosed, sizeof *b->closed);
	b->closed[b->nclosed++] = c;
	return 1;
}

// The statement clear PART|GROUP: closes the courtyard of the part, or
// of each part of the group, on the layer of its side, to the nets with
// no pad on it.  Returns 0 if it names no part.
static int st_clear(struct pcb *b, const struct pcb_stmt *st)
{
	int any = 0;

	for (size_t q = 0; st->n == 2 && q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		struct pcb_closed c = { { 0 }, -1, st->line, NULL, q, 0 };

		if (strcmp(p->name, st->w[1]) != 0 &&
		    !of_group(p->name, st->w[1])) {
			continue;
		}
		any = 1;
		if (p->placed && p->fp) {
			c.layer = p->bottom ? (int)b->nlayer - 1 : 0;
			pcb_court(p, c.box);
			c.by = pcb_words(st->w, st->n);
			b->closed = pcb_grow(b->closed, b->nclosed,
					     sizeof *b->closed);
			b->closed[b->nclosed++] = c;
		}
	}
	return any;
}

// Tells the fault of pass NET WAY of THING to THING2 whose THING2 does
// not lie on the side of THING its strip runs to.
static void pass_wrong(struct pcb *b, const struct pcb_stmt *st)
{
	static const char *const sides[] = { "left of", "below", "right of",
					     "above" };
	static const char *const ways[] = { "right", "up", "left", "down" };
	int way = 0;
	int to = PASS_WORDS;
	char *two = NULL;

	while (strcmp(st->w[2], ways[way]) != 0) {
		way++;
	}
	while (strcmp(st->w[to], "to") != 0) {
		to++;
	}
	two = pcb_words(st->w + to + 1, st->n - to - 1);
	pcb_error(b, st->line,
		  "%s does not lie %s %s, where the strip the statement "
		  "closes runs; name a thing on that side",
		  two, sides[way], st->w[4]);
	free(two);
}

void pcb_closed(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int tell = !b->group && i < b->nown;

		int ps = strcmp(st->w[0], "pass") != 0 ? 1 : st_pass(b, st);

		for (int k = PASS_WORDS - 1; ps == 0 && tell && k < st->n;
		     k++) {
			if (pin_unplaced(b, st->w[k])) {
				char *all = pcb_words(st->w, st->n);

				pcb_error(b, st->line,
					  "%s: no place yet for the part of "
					  "pin %s",
					  all, st->w[k]);
				free(all);
				ps = 1;
			}
		}
		if (ps == 0 && tell) {
			pcb_error(b, st->line,
				  "pass NET WAY of THING [to THING]: a net, "
				  "up, down, left or right, and cutout [N], a "
				  "part, a group or a pin");
		}
		if (ps < 0 && tell) {
			pass_wrong(b, st);
		}
		if (!strcmp(st->w[0], "clear") && !st_clear(b, st) && tell) {
			pcb_error(b, st->line,
				  "clear PART|GROUP: a part or a group");
		}
	}
}

int pcb_closed_to(const struct pcb *b, const struct pcb_closed *c, int n)
{
	const struct pcb_part *p = &b->part[c->part];

	if (c->net >= 0) {
		return c->net == n;
	}
	for (size_t k = 0; k < p->fp->npad; k++) {
		if (pcb_net_of(b, c->part, k) == n) {
			return 0;
		}
	}
	return 1;
}

const struct pcb_closed *pcb_in_closed(const struct pcb *b, int n, int l,
				       const double s[4], double r,
				       double at[2])
{
	double here[2];

	for (size_t i = 0; i < b->nclosed; i++) {
		const struct pcb_closed *c = &b->closed[i];
		const double *x = c->box;
		const double box[2 * BOX_PTS] = { x[0], x[1], x[2], x[1],
						  x[2], x[3], x[0], x[3] };

		if ((c->layer < 0 || c->layer == l) &&
		    shapes_dist(s, 2, box, BOX_PTS, at ? at : here) < r - EPS &&
		    pcb_closed_to(b, c, n)) {
			return c;
		}
	}
	return NULL;
}

void pcb_tell_copies(struct pcb *b)
{
	for (size_t c = 0; c < b->ncopy; c++) {
		struct pcb_copy *cp = &b->copy[c];

		if (!copy_alike(b, cp, 1)) {
			continue;
		}
		for (size_t i = 0; i < cp->ndup; i++) {
			pcb_error(b, cp->dup_line[i],
				  "%s is of the copy %s, laid out as in its "
				  "source %s",
				  b->stmt[cp->dup[i]].w[1], cp->group, cp->src);
		}
	}
}

const struct pcb_stmt *pcb_placed_by(const struct pcb *b, size_t k)
{
	const char *name = b->part[k].name;
	const struct pcb_stmt *by = NULL;

	for (size_t s = 0; s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];

		if ((!strcmp(st->w[0], "place") || !strcmp(st->w[0], "fix")) &&
		    st->n >= 2 && !strcmp(st->w[1], name)) {
			by = st;
		}
	}
	for (size_t s = 0; !by && s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];

		if (!strcmp(st->w[0], "place") &&
		    ((st->n >= PLACE_OF_WORDS && !strcmp(st->w[3], "from")) ||
		     (st->n >= 4 && !strcmp(st->w[2], "near"))) &&
		    of_group(name, st->w[1])) {
			by = st;
		}
	}
	return by;
}

// A part record of a section of the source's lock, in the copy, to f:
// the part renamed, by its statement now.
static void copy_part(const struct pcb *b, const struct pcb_copy *cp, char **w,
		      FILE *f)
{
	char *name = moved(cp, w[1]);
	long k = part_named(b, name);
	const struct pcb_stmt *st = k >= 0 ? pcb_placed_by(b, (size_t)k) : NULL;

	if (st) {
		char *by = pcb_by(b, (size_t)k, st);

		(void)fprintf(f, "part %s %s %s %s %s %s %s\n", name,
			      pcb_ref(&b->part[k]), w[LOCK_X], w[LOCK_X + 1],
			      w[LOCK_X + 2], w[LOCK_SIDE], by);
		free(by);
	}
	free(name);
}

// A net record of a section of the source's lock, in the copy, to f: the
// net renamed, by its words now.
static void copy_net(const struct pcb *b, const struct pcb_copy *cp, char **w,
		     FILE *f)
{
	char *name = in_copy(b, cp, w[1]);
	long k = net_named(b, name);
	char *by = k >= 0 ? pcb_net_words(b, (size_t)k) : pcb_strdup("");

	(void)fprintf(f, "net %s by%s%s\n", name, *by ? " " : "", by);
	free(name);
	free(by);
}

// The designator, in the copy, of the part of the pad PART.PAD of the
// source: a new string.
static char *copy_ref(const struct pcb *b, const struct pcb_copy *cp,
		      const char *pad)
{
	char *part = in_copy(b, cp, pad);
	char *dot = strrchr(part, '.');
	long k = 0;
	char *ref = NULL;

	if (dot) {
		*dot = 0;
	}
	k = part_named(b, part);
	ref = pcb_strdup(k >= 0 ? pcb_ref(&b->part[k]) : "-");
	free(part);
	return ref;
}

// The net in the copy of a record, the copper of a pad (link, pad) of
// key the second word, or a track or via of the link before: the net of
// the pad's twin, so a net matched pad for pad (twin_nets) is each
// pad's own; -1 for the net map.
static long twin_net(const struct pcb *b, struct pcb_copy *cp,
		     const char *kind, const char *key)
{
	char *pin = NULL;
	char *slash = NULL;
	struct pcb_end at = { 0, 0 };
	long n = -1;

	if (!strcmp(kind, "track") || !strcmp(kind, "via")) {
		return cp->link_net;
	}
	if (strcmp(kind, "link") != 0 && strcmp(kind, "pad") != 0) {
		return -1;
	}
	pin = moved(cp, key);
	slash = strchr(pin, '/');
	if (slash) {
		*slash = 0;
	}
	if (pcb_pin(b, pin, &at)) {
		n = pcb_net_of(b, at.part, at.pad);
	}
	free(pin);
	if (!strcmp(kind, "link")) {
		cp->link_net = n;
	}
	return n;
}

// A line of a section of the source's lock, in the copy: its parts and
// nets renamed; a part by its statement now and a net by its words now.
static void copy_line(const struct pcb *b, struct pcb_copy *cp,
		      const struct pcb_stmt *r, FILE *f)
{
	char **w = r->w;
	int n = r->n;
	int last = 1;

	if (!strcmp(w[0], "part") && n >= PART_WORDS) {
		copy_part(b, cp, w, f);
		return;
	}
	if (!strcmp(w[0], "net") && n >= 3) {
		cp->link_net = -1;
		copy_net(b, cp, w, f);
		return;
	}
	if (!strcmp(w[0], "link")) {
		last = 3;
	} else if (!strcmp(w[0], "pad")) {
		last = 2;
	}
	for (int i = 0; i < n; i++) {
		char *t = NULL;
		long twin = i == 1 && n > 2 ? twin_net(b, cp, w[0], w[2]) : -1;

		// A pad's designator: its part's in the copy.
		if (!strcmp(w[0], "pad") && i == 3 && n == PAD_WORDS + 3) {
			t = copy_ref(b, cp, w[2]);
		} else if (twin >= 0) {
			t = pcb_strdup(b->net[twin].name);
		} else if (i && i <= last) {
			t = in_copy(b, cp, w[i]);
		} else {
			t = pcb_strdup(w[i]);
		}
		(void)fprintf(f, "%s%s", i ? " " : "", t);
		free(t);
	}
	(void)fputc('\n', f);
}

// The text of a section of the source's lock, in the copy.
static char *copy_text(const struct pcb *b, struct pcb_copy *cp,
		       const char *text)
{
	char *out = NULL;
	char *line = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);
	FILE *f = tmpfile();

	if (!f) {
		pcb_die("cannot write a temporary file");
	}
	while (*text) {
		size_t l = strcspn(text, "\n");
		struct pcb_stmt r = { w, 0, 0 };

		if (l >= LINE) {
			pcb_die("%s: a line of the lock is too long", b->file);
		}
		memcpy(line, text, l);
		line[l] = 0;
		text += l + (text[l] == '\n');
		r.n = split(line, w);
		if (r.n) {
			copy_line(b, cp, &r, f);
		}
	}
	out = stream_text(f);
	if (!out) {
		pcb_die("cannot write a temporary file");
	}
	free(line);
	free((void *)w);
	return out;
}

// The copy of a group, or NULL.
static const struct pcb_copy *copy_of(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->ncopy; i++) {
		if (!strcmp(b->copy[i].group, group)) {
			return &b->copy[i];
		}
	}
	return NULL;
}

// The pass of a copy: the lock with the copy's sections (its group's and
// those of groups in it) the source's, in the copy, in place of what
// they were; nothing is placed or routed.
static int copy_lock(const struct pcb_run *r)
{
	struct pcb b;
	struct pcb_copy *cp = NULL;
	const char *group = r->group;
	size_t n = 0;

	pcb_read(&b, r->file, r->lib, r->in, NULL);
	for (size_t i = 0; i < b.ncopy; i++) {
		cp = !strcmp(b.copy[i].group, group) ? &b.copy[i] : cp;
	}
	for (size_t i = 0; i < b.nsec; i++) {
		if (!strcmp(b.sec_name[i], group) ||
		    of_group(b.sec_name[i], group)) {
			free(b.sec_name[i]);
			free(b.sec_text[i]);
			continue;
		}
		b.sec_name[n] = b.sec_name[i];
		b.sec_text[n++] = b.sec_text[i];
	}
	b.nsec = n;
	for (size_t i = 0; cp && cp->ok && i < n; i++) {
		if (!strcmp(b.sec_name[i], cp->src) ||
		    of_group(b.sec_name[i], cp->src)) {
			char *name = moved(cp, b.sec_name[i]);
			char *text = copy_text(&b, cp, b.sec_text[i]);
			size_t k = store_of(&b, name);

			free(b.sec_text[k]);
			b.sec_text[k] = text;
			free(name);
		}
	}
	pcb_write_lock(&b, r->out);
	pcb_free(&b);
	return 0;
}

// Whether a group is laid out by no pass: a copy not alike its source,
// or a group in a copy.
static int no_pass(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->ncopy; i++) {
		if (of_group(group, b->copy[i].group) ||
		    (!b->copy[i].ok && !strcmp(group, b->copy[i].group))) {
			return 1;
		}
	}
	return 0;
}

// Whether a block statement (block GROUP) makes group a block.
static int is_block(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		if (!strcmp(b->stmt[i].w[0], "block") && b->stmt[i].n == 2 &&
		    !strcmp(b->stmt[i].w[1], group)) {
			return 1;
		}
	}
	return 0;
}

// Whether a part of the board is of group.
static int names_part(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->npart; i++) {
		if (of_group(b->part[i].name, group)) {
			return 1;
		}
	}
	return 0;
}

// Copies the lock from in to out as it is (nothing locked yet if in is
// NULL).
static void lock_through(FILE *in, FILE *out)
{
	char buf[BUFSIZ];
	size_t n = 0;

	while (in && (n = fread(buf, 1, sizeof buf, in)) > 0) {
		if (fwrite(buf, 1, n, out) != n) {
			pcb_die("cannot write the lock");
		}
	}
}

int pcb_round(const struct pcb_run *r, pcb_pass *pass)
{
	struct pcb src;
	const struct pcb_copy *cp = NULL;
	int failed = 0;

	pcb_read(&src, r->file, r->lib, NULL, NULL);
	cp = r->group ? copy_of(&src, r->group) : NULL;
	if (cp && cp->ok) {
		failed = copy_lock(r);
	} else if (r->group && !names_part(&src, r->group)) {
		pcb_error(&src, 0, "%s: no part of the board is of it; name a "
				   "group as schgroups(1) names it, or board",
			  r->group);
		failed = 1;
	} else if (r->group &&
		   (!is_block(&src, r->group) || no_pass(&src, r->group))) {
		// A group of no block is laid out in the round round it.
		(void)fprintf(stderr,
			      "%s: note: %s is no block laid out alone: "
			      "its parts are laid out in the round of the "
			      "block round it, or of the board; the lock "
			      "is as it was\n",
			      r->file, r->group);
		lock_through(r->in, r->out);
	} else {
		failed = pass(r);
	}
	pcb_free(&src);
	return failed;
}

void pcb_round_args(struct pcb_run *r, int argc, char **argv, int i,
		    const char *usage)
{
	FILE *f = i + 2 == argc || i + 3 == argc ? fopen(argv[i], "r") : NULL;

	if (f || (i + 2 != argc && i + 3 != argc)) {
		pcb_die("%s; GROUP, named first, is one group as schgroups(1) "
			"names it, or board for the board's round",
			usage);
	}
	r->group = strcmp(argv[i], "board") != 0 ? argv[i] : NULL;
	r->file = argv[i + 1];
	r->in = i + 3 == argc ? fopen(argv[i + 2], "r") : stdin;
}

char *pcb_section(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->nsec; i++) {
		if (!strcmp(b->sec_name[i], group ? group : "")) {
			return b->sec_text[i];
		}
	}
	return NULL;
}

// The defaults of the rules, in mm.
#define CLEARANCE 0.2
#define TRACK 0.2
#define VIA_DIA 0.6
#define VIA_DRILL 0.3
#define EDGE 0.5
#define VIAGAP 0.3
#define MASKWEB 0.1
#define DRILLGAP 0.25
#define PLANEMARGIN 0.5
#define RAILTRACK 10.0
#define DECAP 2.5
#define PROBE 1.5
// Two zones of other nets on one layer, an ordinary pour or split
// plane's gap: KiCad's zone clearance, and room for the etch of wide
// copper and the registration of the inner layers.
#define ZONEGAP 0.5

// Reads the statements of the source f, the footprints from fs and the
// pins of the netlist pending in pd.
static void read_source(struct pcb *b, FILE *f, const struct fp_search *fs,
			struct pending *pd)
{
	char *buf = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);
	int ln = 0;

	while (fgets(buf, LINE, f)) {
		struct pcb_stmt st = { w, split(buf, w), 0 };

		ln++;
		st.line = ln;
		if (st.n) {
			statement(b, &st, fs, pd);
		}
	}
	free(buf);
	free((void *)w);
}

// Gives each net its width, its class's or rule track, and its plane.
static void net_widths(struct pcb *b)
{
	for (size_t k = 0; k < b->nnet; k++) {
		b->net[k].width = b->track;
		for (size_t i = 0; b->net[k].klass && i < b->nclass; i++) {
			if (!strcmp(b->klass[i], b->net[k].klass)) {
				b->net[k].width = b->class_width[i];
			}
		}
	}
	for (size_t i = 0; i < b->nregion; i++) {
		struct pcb_region *r = &b->region[i];

		r->net = (int)net_named(b, r->name);
		if (r->net >= 0 && !r->area &&
		    (r->whole || b->net[r->net].plane < 0)) {
			b->net[r->net].plane = r->layer;
		}
	}
}

// The box of the courtyards of the placed parts of thing, a part or a
// group, taken into box; or of the pads of the pin it names; returns 0
// if it names none.
static int thing_box(const struct pcb *b, const char *thing, double box[4])
{
	struct pcb_end at = { 0, 0 };
	int any = 0;

	if (part_named(b, thing) < 0 && pcb_pin(b, thing, &at) &&
	    b->part[at.part].placed) {
		const struct fp *f = b->part[at.part].fp;

		for (size_t k = 0; k < f->npad; k++) {
			struct pcb_spot s;

			if (strcmp(f->pad[k].name, f->pad[at.pad].name) != 0) {
				continue;
			}
			pcb_spot(b, &b->part[at.part], k, &s);
			box[0] = fmin(box[0], s.x - (s.w / 2));
			box[1] = fmin(box[1], s.y - (s.h / 2));
			box[2] = fmax(box[2], s.x + (s.w / 2));
			box[3] = fmax(box[3], s.y + (s.h / 2));
		}
		return 1;
	}

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		double t[4];

		if (strcmp(p->name, thing) != 0 && !of_group(p->name, thing)) {
			continue;
		}
		any = 1;
		if (p->placed && p->fp) {
			pcb_court(p, t);
			box[0] = fmin(box[0], t[0]);
			box[1] = fmin(box[1], t[1]);
			box[2] = fmax(box[2], t[2]);
			box[3] = fmax(box[3], t[3]);
		}
	}
	return any;
}

// Point i of the polygon of area r on the board, its part placed q.
static struct pcb_pt poly_at(const struct pcb_region *r,
			     const struct pcb_part *q, size_t i)
{
	return pcb_part_pt(q, r->poly[2 * i], r->poly[(2 * i) + 1]);
}

struct pcb_pt pcb_part_pt(const struct pcb_part *q, double x, double y)
{
	struct pcb_pt d = fp_at(q, (struct pcb_pt){ x, y });

	return (struct pcb_pt){ q->x + d.x, q->y + d.y };
}

// The box of the polygon of area r on the board, into its box (as it
// is, the box of nothing, if its part is not placed); returns 0 if r
// names no part.
static int poly_box(const struct pcb *b, struct pcb_region *r)
{
	long q = part_named(b, r->thing[0]);

	for (size_t i = 0; q >= 0 && b->part[q].placed && i < r->npoly; i++) {
		struct pcb_pt p = poly_at(r, &b->part[q], i);

		r->box[0] = fmin(r->box[0], p.x);
		r->box[1] = fmin(r->box[1], p.y);
		r->box[2] = fmax(r->box[2], p.x);
		r->box[3] = fmax(r->box[3], p.y);
	}
	return q >= 0;
}

// Whether a part of thing, a part, a group or a pin, is not placed: of
// a block laid out on the board, one of another block, whose round
// knows it not.
static int thing_unplaced(const struct pcb *b, const char *thing)
{
	struct pcb_end at = { 0, 0 };

	if (part_named(b, thing) < 0 && pcb_pin(b, thing, &at)) {
		return !b->part[at.part].placed;
	}
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		if ((!strcmp(p->name, thing) || of_group(p->name, thing)) &&
		    !p->unplaced && (!p->placed || !p->fp)) {
			return 1;
		}
	}
	return 0;
}

// How far region r reaches past its things: rule planemargin, or the
// gap of an area that says one.
static double margin(const struct pcb *b, const struct pcb_region *r)
{
	return r->area && r->gap >= 0 ? r->gap : b->planemargin;
}

// Whether region o, before region r, cuts it: a region of a plane
// laid, of another net on its layer.
static int cuts(const struct pcb_region *o, const struct pcb_region *r)
{
	return !o->area && !r->area && !o->whole && !r->whole && !o->open &&
	       !r->open && o->layer == r->layer &&
	       strcmp(o->name, r->name) != 0 && o->box[2] >= o->box[0];
}

// Region g of a plane over things as cut: its box less the box of each
// region before it that cuts it, grown by rule zonegap.
static void region_cut(const struct pcb *b, struct pcb_region *g)
{
	struct pg_set box = { NULL, 0, 0 };
	struct pg_set less = { NULL, 0, 0 };

	pg_free(&g->cut);
	if (g->area || g->whole || g->open || g->box[2] < g->box[0]) {
		return;
	}
	pg_box(&box, g->box, 0);
	for (const struct pcb_region *o = b->region; o < g; o++) {
		if (cuts(o, g)) {
			pg_box(&less, o->box, pcb_zonegap(b, g->layer));
		}
	}
	g->cut = pg_op(&box, &less, PG_DIFF);
	pg_free(&box);
	pg_free(&less);
}

void pcb_regions(struct pcb *b, int tell)
{
	for (size_t i = 0; i < b->nregion; i++) {
		struct pcb_region *r = &b->region[i];
		const double all[4] = { -OUT, -OUT, OUT, OUT };
		const double none[4] = { FAR, FAR, -FAR, -FAR };

		// A block laid out alone knows no region of a plane: its
		// vias are checked against them on the board.  A block's
		// round knows a region of things all placed in it, its own
		// parts and, on the board, the parts fixed.
		int open = b->group && !b->onboard && !r->area;

		for (size_t k = 0; !open && b->group && k < r->nthing; k++) {
			open = thing_unplaced(b, r->thing[k]);
		}
		r->open = open && !r->whole;
		memcpy(r->box, r->whole || open ? all : none, sizeof all);
		if (tell && r->net < 0 && !r->whole) {
			pcb_error(b, r->line, "%s: no net %s", r->by, r->name);
		}
		if (r->poly && !open) {
			if (!poly_box(b, r) && tell) {
				pcb_error(b, r->line, "%s: no part %s", r->by,
					  r->thing[0]);
			}
			continue;
		}
		for (size_t k = 0; !open && !r->whole && k < r->nthing; k++) {
			if (!thing_box(b, r->thing[k], r->box) && tell) {
				const char *why =
					pin_unplaced(b, r->thing[k]) ?
						"no place yet for the part of pin" :
						"no part, group or pin";

				pcb_error(b, r->line, "%s: %s %s", r->by, why,
					  r->thing[k]);
			}
		}
		if (r->whole || open || r->box[2] < r->box[0]) {
			continue;
		}
		r->box[0] -= margin(b, r);
		r->box[1] -= margin(b, r);
		r->box[2] += margin(b, r);
		r->box[3] += margin(b, r);
	}
	for (size_t i = 0; i < b->nregion; i++) {
		region_cut(b, &b->region[i]);
	}
}

int pcb_region_holds(const struct pcb *b, const struct pcb_region *g,
		     double x, double y, double r)
{
	(void)b;
	if (g->whole || g->open) {
		return x - r >= g->box[0] && x + r <= g->box[2] &&
		       y - r >= g->box[1] && y + r <= g->box[3];
	}
	return pg_holds(&g->cut, x, y, r);
}

const struct pcb_region *pcb_region_at(const struct pcb *b, int n, int l,
				       double x, double y, double r)
{
	for (size_t i = 0; i < b->nregion; i++) {
		const struct pcb_region *g = &b->region[i];

		if (g->net == n && n >= 0 && !g->area &&
		    (l < 0 || g->layer == l) &&
		    pcb_region_holds(b, g, x, y, r)) {
			return g;
		}
	}
	return NULL;
}

// Whether the width statement st, width PIN PIN W, is of two pins of one
// net.
static int pins_width_ok(const struct pcb *b, const struct pcb_stmt *st)
{
	struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
	double v = NAN;

	return pcb_pin(b, st->w[1], &p[0]) && pcb_pin(b, st->w[2], &p[1]) &&
	       pcb_net_of(b, p[0].part, p[0].pad) >= 0 &&
	       pcb_net_of(b, p[0].part, p[0].pad) ==
		       pcb_net_of(b, p[1].part, p[1].pad) &&
	       number(st->w[3], &v);
}

// Carries out the width statements: width NET W sets the width of the
// net; width PIN PIN W, of a connection, is checked.
static void read_widths(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		double v = NAN;
		long k = 0;

		if (strcmp(st->w[0], "width") != 0) {
			continue;
		}
		if (st->n == 4) {
			// The copper between two pins of one net.
			if (i < b->nown && !pins_width_ok(b, st)) {
				pcb_error(
					b, st->line,
					"width PIN PIN W, of two pins of one net");
			}
			continue;
		}
		k = st->n == 3 ? net_named(b, st->w[1]) : -1;
		if (k < 0 || !number(st->w[2], &v)) {
			if (i >= b->nown) {
				continue;
			}
			pcb_error(
				b, st->line,
				"width NET W, of a net of the netlist; or width "
				"PIN PIN W");
			continue;
		}
		b->net[k].width = v;
	}
}

// Whether pads a and c are of one pin of one part.
static int same_pin(const struct pcb *b, struct pcb_end a, struct pcb_end c)
{
	const struct fp *f = b->part[a.part].fp;

	return a.part == c.part &&
	       !strcmp(f->pad[a.pad].name, f->pad[c.pad].name);
}

// The layer pad e stands on, -1 for a hole.
static int pad_layer(const struct pcb *b, struct pcb_end e)
{
	struct pcb_spot s;

	pcb_spot(b, &b->part[e.part], e.pad, &s);
	return s.layer;
}

// The signal layer of a name, or -1.
static int signal_layer(const struct pcb *b, const char *name)
{
	int l = pcb_layer(b, name);

	return l >= 0 && b->layer[l].kind == LAYER_SIGNAL ? l : -1;
}

int pcb_on_layer(const struct pcb *b, int n, struct pcb_end a, struct pcb_end c)
{
	int la = pad_layer(b, a);
	int lc = pad_layer(b, c);

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p = { 0, 0 };
		struct pcb_end q = { 0, 0 };

		if (!strcmp(st->w[0], "on") && st->n == ON_WORDS &&
		    pcb_pin(b, st->w[2], &p) && pcb_pin(b, st->w[3], &q) &&
		    ((same_pin(b, p, a) && same_pin(b, q, c)) ||
		     (same_pin(b, p, c) && same_pin(b, q, a))) &&
		    signal_layer(b, st->w[1]) >= 0) {
			return signal_layer(b, st->w[1]);
		}
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];

		if (!strcmp(st->w[0], "on") && st->n == ON_WORDS - 1 &&
		    !strcmp(st->w[2], b->net[n].name) &&
		    signal_layer(b, st->w[1]) >= 0) {
			return signal_layer(b, st->w[1]);
		}
	}
	if (la >= 0) {
		return la;
	}
	return lc >= 0 ? lc : 0;
}

// Whether part q is a capacitor of two pads.
static int capacitor(const struct pcb *b, size_t q)
{
	const struct pcb_part *p = &b->part[q];

	return p->fp && p->fp->npad == 2 && p->type &&
	       !strcmp(p->type, CAPACITOR);
}

// The word of statement st, an on or path statement, naming the pin a
// via statement (via PIN WAY) names; 0 for none.
static int via_named(const struct pcb *b, const struct pcb_stmt *st)
{
	for (int j = 2; j < st->n; j++) {
		struct pcb_end p = { 0, 0 };

		for (size_t i = 0; pcb_pin(b, st->w[j], &p) && i < b->nstmt;
		     i++) {
			const struct pcb_stmt *v = &b->stmt[i];
			struct pcb_end o = { 0, 0 };

			if (pcb_is_via(v) && pcb_pin(b, v->w[1], &o) &&
			    same_pin(b, o, p)) {
				return j;
			}
		}
	}
	return 0;
}

const struct pcb_stmt *pcb_on_from(const struct pcb *b, size_t q, size_t k)
{
	const struct pcb_end e = { q, k };

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p = { 0, 0 };

		if (pcb_is_via_by(st) && pcb_pin(b, st->w[1], &p) &&
		    (pcb_one_pad(st->w[1]) ? p.pad == e.pad :
					     same_pin(b, p, e))) {
			return st; // It shares PIN2's via.
		}
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int on = !strcmp(st->w[0], "on") && st->n == ON_WORDS;
		long n = st->n >= 2 ? net_named(b, st->w[1]) : -1;
		int path = !strcmp(st->w[0], "path") && st->n >= 4 && n >= 0 &&
			   b->net[n].plane >= 0;
		struct pcb_end p = { 0, 0 };
		int other = 0; // A pin of it on no capacitor.
		int mine = 0; // Its pin of e, on a capacitor.
		int named = (on || path) ? via_named(b, st) : 0;

		// The pin a via statement names has the via, whatever the
		// order of the pins; the others are joined to it.
		for (int j = 2; named && j < st->n; j++) {
			if (j != named && pcb_pin(b, st->w[j], &p) &&
			    same_pin(b, p, e)) {
				return st;
			}
		}
		if (named) {
			continue;
		}
		for (int j = 2; (on || path) && j < st->n; j++) {
			if (!pcb_pin(b, st->w[j], &p)) {
				continue;
			}
			other = other || !capacitor(b, p.part);
			mine = mine || (same_pin(b, p, e) && capacitor(b, q));
		}
		if (mine && other) {
			return st; // A capacitor joined to its pin.
		}
		// Else the first pin of an on statement, but one whose
		// second is a capacitor's, joined instead.
		if (on && pcb_pin(b, st->w[2], &p) && same_pin(b, p, e) &&
		    !(pcb_pin(b, st->w[3], &p) && capacitor(b, p.part) &&
		      !capacitor(b, q))) {
			return st;
		}
	}
	return NULL;
}

// Gives the pads of part p.part of the pin of p statement st in t, but
// those that have one.
static void on_mark(const struct pcb *b, const struct pcb_stmt ***t,
		    struct pcb_end p, const struct pcb_stmt *st)
{
	const struct fp *f = b->part[p.part].fp;

	for (size_t k = 0; k < f->npad; k++) {
		if (!t[p.part][k] &&
		    !strcmp(f->pad[k].name, f->pad[p.pad].name)) {
			t[p.part][k] = st;
		}
	}
}

const struct pcb_stmt ***pcb_on_table(const struct pcb *b)
{
	const struct pcb_stmt ***t = pcb_alloc((b->npart + 1) * sizeof *t);
	struct pcb_end *via = pcb_alloc((b->nstmt + 1) * sizeof *via);
	struct pcb_end *pin = NULL;
	int *ok = NULL;
	size_t nvia = 0;
	int most = 0;

	for (size_t q = 0; q < b->npart; q++) {
		size_t np = b->part[q].fp ? b->part[q].fp->npad : 0;

		t[q] = pcb_alloc((np + 1) * sizeof **t);
		memset((void *)t[q], 0, (np + 1) * sizeof **t);
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *v = &b->stmt[i];

		most = v->n > most ? v->n : most;
		if (pcb_is_via(v) && pcb_pin(b, v->w[1], &via[nvia])) {
			nvia++;
		}
	}
	pin = pcb_alloc(((size_t)most + 1) * sizeof *pin);
	ok = pcb_alloc(((size_t)most + 1) * sizeof *ok);
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p = { 0, 0 };

		// The pin of via PIN by PIN2 shares PIN2's via; PIN/N, that
		// pad of it alone.
		if (pcb_is_via_by(st) && pcb_pin(b, st->w[1], &p)) {
			if (pcb_one_pad(st->w[1])) {
				t[p.part][p.pad] = st;
			} else {
				on_mark(b, t, p, st);
			}
		}
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int on = !strcmp(st->w[0], "on") && st->n == ON_WORDS;
		long n = st->n >= 2 ? net_named(b, st->w[1]) : -1;
		int path = !strcmp(st->w[0], "path") && st->n >= 4 && n >= 0 &&
			   b->net[n].plane >= 0;
		int named = 0;
		int other = 0;

		if (!on && !path) {
			continue;
		}
		for (int j = 2; j < st->n; j++) {
			ok[j] = pcb_pin(b, st->w[j], &pin[j]);
			other = other || (ok[j] && !capacitor(b, pin[j].part));
			for (size_t u = 0; ok[j] && !named && u < nvia; u++) {
				named = same_pin(b, via[u], pin[j]) ? j : 0;
			}
		}
		for (int j = 2; j < st->n; j++) {
			if (named ? j != named && ok[j] :
				    other && ok[j] &&
					    capacitor(b, pin[j].part)) {
				on_mark(b, t, pin[j], st);
			}
		}
		if (!named && on && ok[2] &&
		    !(ok[3] && capacitor(b, pin[3].part) &&
		      !capacitor(b, pin[2].part))) {
			on_mark(b, t, pin[2], st);
		}
	}
	free(via);
	free(pin);
	free(ok);
	return t;
}

void pcb_free_on_table(const struct pcb *b, const struct pcb_stmt ***t)
{
	for (size_t q = 0; t && q < b->npart; q++) {
		free((void *)t[q]);
	}
	free((void *)t);
}

// The form of a track statement, for its faults.
#define TRACK_WHY 512 // Room for the fault of a track statement.
#define TRACK_FORM                                                   \
	"track PIN PIN [on LAYER] [width W] poly X Y [via X Y]... of " \
	"PART"

void pcb_free_trackst(struct pcb_trackst *t)
{
	free(t->xy);
	free(t->via);
	t->xy = NULL;
	t->via = NULL;
	t->n = 0;
}

int pcb_trackst_other(const struct pcb *b, int l)
{
	return l == 0 ? (int)b->nlayer - 1 : 0;
}

// Reads the points of track statement st, from word i (after poly) up
// to its last two words (of PART), into t; returns 0 if they are no
// pairs of numbers, each pair after the word via or not.
static int track_points(const struct pcb_stmt *st, int i,
			struct pcb_trackst *t)
{
	size_t room = (size_t)st->n;

	t->xy = pcb_alloc(room * sizeof *t->xy);
	t->via = pcb_alloc(room);
	while (i < st->n - 2) {
		int via = !strcmp(st->w[i], "via");

		i += via;
		if (i + 1 >= st->n - 2 ||
		    !numbers(&st->w[i], 2, &t->xy[2 * t->n])) {
			return 0;
		}
		t->via[t->n++] = (char)via;
		i += 2;
	}
	return t->n > 0;
}

int pcb_trackst(const struct pcb *b, const struct pcb_stmt *st,
		struct pcb_trackst *t, char *why, size_t len)
{
	int i = 3;
	long q = -1;
	int k = -1;
	char scrap[2];

	memset(t, 0, sizeof *t);
	t->layer = -1;
	t->w = NAN;
	if (!why) {
		why = scrap;
		len = sizeof scrap;
	}
	*why = '\0';
	if (strcmp(st->w[0], "track") != 0) {
		return 0;
	}
	if (st->n > i + 1 && !strcmp(st->w[i], "on")) {
		t->layer = pcb_layer(b, st->w[i + 1]);
		if (t->layer < 0 || b->layer[t->layer].kind != LAYER_SIGNAL) {
			(void)snprintf(why, len, "track: no signal layer %s",
				       st->w[i + 1]);
			return 0;
		}
		i += 2;
	}
	if (st->n > i + 1 && !strcmp(st->w[i], "width")) {
		if (!number(st->w[i + 1], &t->w) || !(t->w > 0)) {
			(void)snprintf(why, len, "track: width %s: no width",
				       st->w[i + 1]);
			return 0;
		}
		i += 2;
	}
	if (st->n < i + 5 || strcmp(st->w[i], "poly") != 0 ||
	    strcmp(st->w[st->n - 2], "of") != 0 ||
	    !track_points(st, i + 1, t)) {
		(void)snprintf(why, len, "%s", TRACK_FORM);
		pcb_free_trackst(t);
		return 0;
	}
	q = part_named(b, st->w[st->n - 1]);
	if (q < 0 || !b->part[q].fp) {
		(void)snprintf(why, len, "track: %s is no part",
			       st->w[st->n - 1]);
		pcb_free_trackst(t);
		return 0;
	}
	t->part = (size_t)q;
	if (!pcb_pin(b, st->w[1], &t->pin[0]) ||
	    !pcb_pin(b, st->w[2], &t->pin[1]) ||
	    same_pin(b, t->pin[0], t->pin[1]) ||
	    (k = pcb_net_of(b, t->pin[0].part, t->pin[0].pad)) < 0 ||
	    k != pcb_net_of(b, t->pin[1].part, t->pin[1].pad)) {
		(void)snprintf(why, len, "%s, of two pins of one net",
			       TRACK_FORM);
		pcb_free_trackst(t);
		return 0;
	}
	t->net = k;
	if (b->net[k].plane >= 0) {
		(void)snprintf(why, len,
			       "track: %s has a plane; say on LAYER PIN PIN "
			       "for a track of it",
			       b->net[k].name);
		pcb_free_trackst(t);
		return 0;
	}
	return 1;
}

// Adds point p to run r, its xy with room for it.
static void run_add(struct pcb_trackrun *r, struct pcb_pt p)
{
	r->xy[2 * r->n] = p.x;
	r->xy[(2 * r->n) + 1] = p.y;
	r->n++;
}

int pcb_trackst_runs(const struct pcb *b, const struct pcb_trackst *t,
		     struct pcb_trackrun *run, size_t *nrun, char *why,
		     size_t len)
{
	const struct pcb_part *q = &b->part[t->part];
	struct pcb_spot s[2];
	size_t m = t->n + 2; // The most points of a run.
	int ly = t->layer;

	for (int k = 0; k < 2; k++) {
		pcb_spot(b, &b->part[t->pin[k].part], t->pin[k].pad, &s[k]);
	}
	if (ly < 0) {
		ly = s[0].layer >= 0 ? s[0].layer : 0;
	}
	*nrun = 1;
	run[0].layer = ly;
	run[0].n = 0;
	run[0].xy = pcb_alloc(2 * m * sizeof *run[0].xy);
	run_add(&run[0], (struct pcb_pt){ s[0].x, s[0].y });
	for (size_t i = 0; i < t->n; i++) {
		struct pcb_pt p =
			pcb_part_pt(q, t->xy[2 * i], t->xy[(2 * i) + 1]);
		struct pcb_trackrun *r = &run[*nrun - 1];

		run_add(r, p);
		if (t->via[i]) {
			r = &run[(*nrun)++];
			r->layer = pcb_trackst_other(b, r[-1].layer);
			r->n = 0;
			r->xy = pcb_alloc(2 * m * sizeof *r->xy);
			run_add(r, p);
		}
	}
	run_add(&run[*nrun - 1], (struct pcb_pt){ s[1].x, s[1].y });
	for (int k = 0; k < 2; k++) {
		int at = k ? run[*nrun - 1].layer : run[0].layer;

		if (s[k].layer >= 0 && s[k].layer != at) {
			char *key = pad_key(&b->part[t->pin[k].part],
					    t->pin[k].pad);

			(void)snprintf(why, len,
				       "track: the pad %s (%s) is on %s, the "
				       "track at it on %s; put a via X Y "
				       "among the points, or say on LAYER",
				       key, pcb_ref(&b->part[t->pin[k].part]),
				       b->layer[s[k].layer].name,
				       b->layer[at].name);
			free(key);
			for (size_t i = 0; i < *nrun; i++) {
				free(run[i].xy);
			}
			*nrun = 0;
			return 0;
		}
	}
	return 1;
}

// Checks the track statements (pcb_trackst); a copy's is told of its
// source's alone.
static void read_tracks(struct pcb *b)
{
	for (size_t i = 0; i < b->nown; i++) {
		struct pcb_trackst t;
		char why[TRACK_WHY];

		if (strcmp(b->stmt[i].w[0], "track") != 0) {
			continue;
		}
		if (pcb_trackst(b, &b->stmt[i], &t, why, sizeof why)) {
			pcb_free_trackst(&t);
		} else {
			pcb_error(b, b->stmt[i].line, "%s", why);
		}
	}
}

// Checks the on statements: on LAYER NET, of a signal layer and a net
// with no plane; on LAYER PIN PIN, of a signal layer and two pins of
// one net.  A copy's statement is told of its source's alone.
static void read_ons(struct pcb *b)
{
	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
		int l = st->n > 1 ? pcb_layer(b, st->w[1]) : -1;
		long k = st->n == ON_WORDS - 1 ? net_named(b, st->w[2]) : -1;

		if (strcmp(st->w[0], "on") != 0) {
			continue;
		}
		if (st->n != ON_WORDS && st->n != ON_WORDS - 1) {
			pcb_error(b, st->line,
				  "on LAYER NET, or on LAYER PIN PIN");
		} else if (l < 0 || b->layer[l].kind != LAYER_SIGNAL) {
			pcb_error(b, st->line, "on %s: no signal layer %s",
				  st->w[1], st->w[1]);
		} else if (st->n == ON_WORDS - 1 &&
			   (k < 0 || b->net[k].plane >= 0)) {
			pcb_error(b, st->line,
				  k < 0 ? "on LAYER NET: no net %s" :
					  "on LAYER NET: %s has a plane; say "
					  "on LAYER PIN PIN for a track of it",
				  st->w[2]);
		} else if (st->n == ON_WORDS &&
			   (!pcb_pin(b, st->w[2], &p[0]) ||
			    !pcb_pin(b, st->w[3], &p[1]) ||
			    same_pin(b, p[0], p[1]) ||
			    pcb_net_of(b, p[0].part, p[0].pad) < 0 ||
			    pcb_net_of(b, p[0].part, p[0].pad) !=
				    pcb_net_of(b, p[1].part, p[1].pad))) {
			pcb_error(b, st->line,
				  "on LAYER PIN PIN, of two pins of one net");
		}
	}
}

// The statements rule zonegap D on LAYER: each the zone gap of its
// layer, the last of a layer holding; a layer that is none, or a gap
// less than rule clearance, is a fault.
static void layer_zonegaps(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		int l = st->n == 5 ? pcb_layer(b, st->w[4]) : -1;
		double d = NAN;

		if (strcmp(st->w[0], "rule") != 0 || st->n != 5 ||
		    strcmp(st->w[1], "zonegap") != 0 ||
		    strcmp(st->w[3], "on") != 0 || !number(st->w[2], &d)) {
			continue;
		}
		if (l < 0) {
			pcb_error(b, st->line,
				  "rule zonegap D on %s: no layer %s", st->w[4],
				  st->w[4]);
			continue;
		}
		if (d < b->clearance) {
			pcb_error(b, st->line,
				  "rule zonegap %.3f on %s: less than rule "
				  "clearance %.3f",
				  d, st->w[4], b->clearance);
			d = b->clearance;
		}
		b->layer[l].zonegap = d;
		b->layer[l].zoneline = st->line;
	}
}

double pcb_zonegap(const struct pcb *b, int l)
{
	return l >= 0 && (size_t)l < b->nlayer && b->layer[l].zoneline ?
		       b->layer[l].zonegap :
		       b->zonegap;
}

int pcb_is_via_by(const struct pcb_stmt *st)
{
	return !strcmp(st->w[0], "via") && st->n == 4 &&
	       !strcmp(st->w[2], "by");
}

int pcb_is_via(const struct pcb_stmt *st)
{
	return !strcmp(st->w[0], "via") && !pcb_is_via_by(st) &&
	       (st->n == 3 || st->n == 4 ||
		(st->n == VIA_AT_WORDS && !strcmp(st->w[2], "at") &&
		 !strcmp(st->w[5], "of")));
}

int pcb_via_point(const struct pcb *b, const struct pcb_stmt *st,
		  struct pcb_pt *p)
{
	double d[2] = { 0, 0 };
	long q = st->n == VIA_AT_WORDS && pcb_is_via(st) ?
			 part_named(b, st->w[6]) :
			 -1;

	if (q < 0 || !b->part[q].placed || !number(st->w[3], &d[0]) ||
	    !number(st->w[4], &d[1])) {
		return 0;
	}
	*p = pcb_part_pt(&b->part[q], d[0], d[1]);
	return 1;
}

double pcb_via_dist(const struct pcb_stmt *st)
{
	char *end = NULL;
	double d = st->n == 4 ? strtod(st->w[3], &end) : NAN;

	return end && end != st->w[3] && !*end && d > 0 && d < VIA_DIST_MAX ?
		       d :
		       NAN;
}

// Checks the via statements: via PIN WAY [DIST], of a pin, one of the
// four ways and a distance in mm.  A copy's statement is told of its
// source's alone.
// Whether statement st lays copper between the pins of pads a and c:
// decap, on LAYER PIN PIN, path, track or width naming the two.
static int joins_pins(const struct pcb *b, const struct pcb_stmt *st,
		      struct pcb_end a, struct pcb_end c)
{
	const char *k = st->w[0];
	int from = 0;
	int to = 0;
	int sa = 0;
	int sc = 0;

	if ((!strcmp(k, "decap") || !strcmp(k, "width")) && st->n == 4) {
		from = 1;
		to = 3;
	} else if (!strcmp(k, "on") && st->n == ON_WORDS) {
		from = 2;
		to = 4;
	} else if (!strcmp(k, "path") && st->n >= 4) {
		from = 2;
		to = st->n;
	} else if (!strcmp(k, "track") && st->n >= 3) {
		from = 1;
		to = 3;
	}
	for (int j = from; j < to; j++) {
		struct pcb_end p = { 0, 0 };

		if (pcb_pin(b, st->w[j], &p)) {
			sa = sa || same_pin(b, p, a);
			sc = sc || same_pin(b, p, c);
		}
	}
	return sa && sc;
}

// The faults of via PIN by PIN2, st: two pins of one net, PIN2 by no
// other pin, and a statement that joins the two.
static void read_via_by(struct pcb *b, const struct pcb_stmt *st)
{
	struct pcb_end p[2] = { { 0, 0 }, { 0, 0 } };
	int n[2] = { -1, -1 };
	int joined = 0;

	if (!pcb_pin(b, st->w[1], &p[0]) || !pcb_pin(b, st->w[3], &p[1])) {
		pcb_error(b, st->line, "via PIN by PIN2: two pins");
		return;
	}
	n[0] = pcb_net_of(b, p[0].part, p[0].pad);
	n[1] = pcb_net_of(b, p[1].part, p[1].pad);
	if (n[0] != n[1]) {
		pcb_error(b, st->line,
			  "via %s by %s: the two pins are of different nets "
			  "(%s, %s)",
			  st->w[1], st->w[3],
			  n[0] < 0 ? "none" : b->net[n[0]].name,
			  n[1] < 0 ? "none" : b->net[n[1]].name);
		return;
	}
	if (pcb_one_pad(st->w[1]) || pcb_one_pad(st->w[3]) ?
		    p[0].part == p[1].part && p[0].pad == p[1].pad :
		    same_pin(b, p[0], p[1])) {
		pcb_error(b, st->line, "via %s by %s: a pin by itself",
			  st->w[1], st->w[3]);
		return;
	}
	// Two pads of one pin join inside the part (pcbfp(5)): the tab
	// takes the via of its lead with no statement.
	joined = same_pin(b, p[0], p[1]);
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *o = &b->stmt[i];
		struct pcb_end e = { 0, 0 };

		if (o != st && pcb_is_via_by(o) && pcb_pin(b, o->w[1], &e) &&
		    (pcb_one_pad(o->w[1]) || pcb_one_pad(st->w[3]) ?
			     e.part == p[1].part && e.pad == p[1].pad :
			     same_pin(b, e, p[1]))) {
			pcb_error(b, st->line,
				  "via %s by %s: %s is itself by another pin "
				  "(line %d); no chains: name the pin whose "
				  "via it shares",
				  st->w[1], st->w[3], st->w[3], o->line);
			return;
		}
		joined = joined || joins_pins(b, o, p[0], p[1]);
	}
	if (!joined) {
		pcb_error(b, st->line,
			  "via %s by %s: no statement joins them; write one "
			  "(decap/on/track)",
			  st->w[1], st->w[3]);
	}
}

// Whether pin p, of net n, has a via for a via statement to turn: its
// net has a plane, or an on statement may lay its connection on a layer
// its pad is not on (on LAYER NET of n, or on LAYER PIN PIN of p).
static int via_to_turn(const struct pcb *b, struct pcb_end p, int n)
{
	for (size_t i = 0; n >= 0 && b->net[n].plane < 0 && i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end o = { 0, 0 };

		if (strcmp(st->w[0], "on") != 0) {
			continue;
		}
		if ((st->n == ON_WORDS - 1 &&
		     !strcmp(st->w[2], b->net[n].name)) ||
		    (st->n == ON_WORDS &&
		     ((pcb_pin(b, st->w[2], &o) && same_pin(b, o, p)) ||
		      (pcb_pin(b, st->w[3], &o) && same_pin(b, o, p))))) {
			return 1;
		}
	}
	return n < 0 || b->net[n].plane >= 0;
}

static void read_vias(struct pcb *b)
{
	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		struct pcb_end p = { 0, 0 };
		double d[2] = { 0, 0 };

		if (strcmp(st->w[0], "via") != 0) {
			continue;
		}
		if (pcb_is_via_by(st)) {
			read_via_by(b, st);
		} else if (!pcb_is_via(st)) {
			pcb_error(b, st->line,
				  "via PIN WAY, via PIN WAY DIST, via PIN at "
				  "DX DY of PART, or via PIN by PIN2");
		} else if (st->n == VIA_AT_WORDS &&
			   (!pcb_pin(b, st->w[1], &p) ||
			    !number(st->w[3], &d[0]) ||
			    !number(st->w[4], &d[1]) ||
			    part_named(b, st->w[6]) < 0)) {
			pcb_error(b, st->line,
				  "via PIN at DX DY of PART: a pin, the point "
				  "of the via in mm in PART's frame, and a "
				  "part");
		} else if (st->n == 4 && (!pcb_pin(b, st->w[1], &p) ||
					  (strcmp(st->w[2], "right") != 0 &&
					   strcmp(st->w[2], "up") != 0 &&
					   strcmp(st->w[2], "left") != 0 &&
					   strcmp(st->w[2], "down") != 0) ||
					  isnan(pcb_via_dist(st)))) {
			pcb_error(b, st->line,
				  "via PIN WAY DIST: a pin, right, up, left or "
				  "down, and the distance of the via from the "
				  "pad's center, in mm (above 0, below %g)",
				  (double)VIA_DIST_MAX);
		} else if (pcb_pin(b, st->w[1], &p) &&
			   !via_to_turn(b, p, pcb_net_of(b, p.part, p.pad))) {
			char *all = pcb_words(st->w, st->n);

			pcb_error(b, st->line,
				  "%s: %s has no via to turn: a via statement "
				  "turns a pad's via to its net's plane, and "
				  "net %s has none; a via to another layer is "
				  "made by on LAYER PIN PIN",
				  all, st->w[1],
				  b->net[pcb_net_of(b, p.part, p.pad)].name);
			free(all);
		}
	}
}

// Whether box c, grown by g, meets box d.
static int boxes_meet(const double c[4], double g, const double d[4])
{
	return c[0] - g <= d[2] && c[2] + g >= d[0] && c[1] - g <= d[3] &&
	       c[3] + g >= d[1];
}

// Takes into s what is cut from region r near box c: the pads, holes,
// tracks and vias of the other nets on its layer, each grown by the
// clearance (a pad by its shape, its corners round; a track a stadium
// along each segment; a via and a round pad a disk), and of a region of
// a plane the pads of its net it relieves.
static void pour_cuts(const struct pcb *b, const struct pcb_region *r,
		      const double c[4], struct pg_set *s)
{
	double g = b->clearance;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];

		for (size_t k = 0; p->placed && p->fp && k < p->fp->npad; k++) {
			struct pcb_spot sp;
			struct pcb_disk d;
			int n = pcb_net_of(b, q, k);
			double t[4];

			pcb_spot(b, p, k, &sp);
			// No area of another net under a screw's head or washer,
			// on the outer layers.
			if (r->area && n != r->net &&
			    (r->layer == 0 || r->layer + 1 == (int)b->nlayer) &&
			    pcb_keepout(b, p, k, &d)) {
				const double at[4] = { d.x, d.y, d.x, d.y };

				if (boxes_meet(at, d.r, c)) {
					pg_disk(s, d.x, d.y, d.r);
				}
			}
			t[0] = sp.x - (sp.w / 2);
			t[1] = sp.y - (sp.h / 2);
			t[2] = sp.x + (sp.w / 2);
			t[3] = sp.y + (sp.h / 2);
			if ((sp.layer >= 0 && sp.layer != r->layer) ||
			    (n >= 0 && n == r->net &&
			     (r->area || !pcb_relieved(b, q, k))) ||
			    !boxes_meet(t, g, c)) {
				continue;
			}
			if (sp.shape == PAD_CIRCLE) {
				pg_disk(s, sp.x, sp.y, (sp.w / 2) + g);
			} else {
				pg_box(s, t, g);
			}
		}
	}
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		double w = (t->w / 2) + g;

		for (size_t j = 1;
		     t->net != r->net && t->layer == r->layer && j < t->n;
		     j++) {
			const double *e = &t->xy[(2 * j) - 2];
			const double d[4] = { fmin(e[0], e[2]), fmin(e[1], e[3]),
					      fmax(e[0], e[2]),
					      fmax(e[1], e[3]) };

			if (boxes_meet(d, w, c)) {
				pg_stadium(s, e, w);
			}
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const double d[4] = { v->x, v->y, v->x, v->y };

		if (v->net != r->net && boxes_meet(d, (v->dia / 2) + g, c)) {
			pg_disk(s, v->x, v->y, (v->dia / 2) + g);
		}
	}
}

// Takes into s the cutouts of the board grown by e: each the box of its
// corners' centers grown by their radius and e.
static void pour_cutouts(const struct pcb *b, double e, struct pg_set *s)
{
	for (size_t k = 0; k < b->ncut; k++) {
		const double *c = b->cut[k];
		double cr = fmin(b->cutr[k],
				 fmin(c[2] - c[0], c[3] - c[1]) / 2);
		const double in[4] = { c[0] + cr, c[1] + cr, c[2] - cr,
				       c[3] - cr };

		pg_box(s, in, cr + e);
	}
}

// The box of the rings of s, in mm, into c.
static void set_box(const struct pg_set *s, double c[4])
{
	c[0] = c[1] = FAR;
	c[2] = c[3] = -FAR;
	for (size_t i = 0; i < s->n; i++) {
		c[0] = fmin(c[0], (double)s->r[i].box[0] * PG_UNIT);
		c[1] = fmin(c[1], (double)s->r[i].box[1] * PG_UNIT);
		c[2] = fmax(c[2], (double)s->r[i].box[2] * PG_UNIT);
		c[3] = fmax(c[3], (double)s->r[i].box[3] * PG_UNIT);
	}
}

// Takes into s the pieces of a kept grown by g (pg_grown), as far as
// they reach box c: each ring of them that comes within g of c, and a
// stadium along each of its edges that does; the rest is off c.
static void kept_grown(const struct pcb_area *a, double g, const double c[4],
		       struct pg_set *s)
{
	for (size_t i = 0; i < a->cut.n; i++) {
		const struct pg_ring *r = &a->cut.r[i];
		struct pg_set one = { &a->cut.r[i], 1, 0 };
		double rb[4];

		set_box(&one, rb);
		if (!a->kept[r->piece] || !boxes_meet(rb, g, c)) {
			continue;
		}
		pg_add(s, &one);
		for (size_t j = 0; j < r->n; j++) {
			const struct pg_pt *u = &r->p[j];
			const struct pg_pt *v = &r->p[(j + 1) % r->n];
			const double xy[4] = { (double)u->x * PG_UNIT,
					       (double)u->y * PG_UNIT,
					       (double)v->x * PG_UNIT,
					       (double)v->y * PG_UNIT };
			const double e[4] = { fmin(xy[0], xy[2]),
					      fmin(xy[1], xy[3]),
					      fmax(xy[0], xy[2]),
					      fmax(xy[1], xy[3]) };

			if (boxes_meet(e, g, c)) {
				pg_stadium(s, xy, g);
			}
		}
	}
}

// The statement's own shape of region r: an area's polygon or box, or a
// region's box as cut.
static void pour_shape(const struct pcb *b, const struct pcb_region *r,
		       struct pg_set *s)
{
	long q = r->poly ? part_named(b, r->thing[0]) : -1;

	if (!r->area) {
		pg_add(s, &r->cut);
	} else if (!r->poly) {
		pg_box(s, r->box, 0);
	} else if (q >= 0) {
		double *xy = pcb_alloc((2 * r->npoly + 1) * sizeof *xy);

		for (size_t i = 0; i < r->npoly; i++) {
			struct pcb_pt p = poly_at(r, &b->part[q], i);

			xy[2 * i] = p.x;
			xy[(2 * i) + 1] = p.y;
		}
		pg_poly(s, xy, r->npoly);
		free(xy);
	}
}

void pcb_pad_pieces(const struct pcb *b, const struct pg_set *cut, int layer,
		    struct pcb_end e, char *on)
{
	struct pcb_spot s;
	struct pg_set core = { NULL, 0, 0 };
	struct pg_ring *rs = NULL;
	double d = 0;
	double c[4];

	if (!b->part[e.part].placed) {
		return;
	}
	pcb_spot(b, &b->part[e.part], e.pad, &s);
	if (s.layer >= 0 && s.layer != layer) {
		return;
	}
	d = fmin(b->clearance, fmin(s.w, s.h) / 4);
	c[0] = s.x - (s.w / 2) + d;
	c[1] = s.y - (s.h / 2) + d;
	c[2] = s.x + (s.w / 2) - d;
	c[3] = s.y + (s.h / 2) - d;
	if (s.shape == PAD_CIRCLE) {
		pg_disk(&core, s.x, s.y, (s.w / 2) - d);
	} else {
		pg_box(&core, c, 0);
	}
	// A copy of the rings, a piece of them a set of its own: its
	// outline, then its holes.
	rs = pcb_alloc((cut->n + 1) * sizeof *rs);
	memcpy(rs, cut->r, cut->n * sizeof *rs);
	for (size_t i = 0; i < cut->n; i++) {
		struct pg_set piece = { &rs[i], 1, 1 };
		struct pg_set both = { NULL, 0, 0 };
		const int64_t *o = cut->r[i].box;

		while (i + piece.n < cut->n && cut->r[i + piece.n].hole) {
			piece.n++;
		}
		if (!on[cut->r[i].piece] && (double)o[0] * PG_UNIT < c[2] &&
		    (double)o[2] * PG_UNIT > c[0] &&
		    (double)o[1] * PG_UNIT < c[3] &&
		    (double)o[3] * PG_UNIT > c[1]) {
			both = pg_op(&core, &piece, PG_COMMON);
			on[cut->r[i].piece] = both.n > 0;
			pg_free(&both);
		}
		i += piece.n - 1;
	}
	free(rs);
	pg_free(&core);
}

// The copper of region r as laid, done[i] that of each region i before
// it (no rings for none).
static struct pcb_area pour(const struct pcb *b, const struct pcb_region *r,
			    const struct pcb_area *done)
{
	struct pcb_area a = { { NULL, 0, 0 }, NULL };
	struct pg_set shape = { NULL, 0, 0 };
	struct pg_set edge = { NULL, 0, 0 };
	struct pg_set on = { NULL, 0, 0 };
	struct pg_set less = { NULL, 0, 0 };
	double e = r->area ? b->edge : PCB_PLANE_INSET;
	// A block laid out alone stands in its own frame, where the
	// outline and the cutouts are not.
	int alone = b->group && !b->onboard;
	const double in[4] = { alone ? -OUT : b->board[0] + e,
			       alone ? -OUT : b->board[1] + e,
			       alone ? OUT : b->board[2] - e,
			       alone ? OUT : b->board[3] - e };
	double c[4];

	pour_shape(b, r, &shape);
	pg_box(&edge, in, 0);
	on = pg_op(&shape, &edge, PG_COMMON);
	set_box(&on, c);
	if (!alone) {
		pour_cutouts(b, e, &less);
	}
	pour_cuts(b, r, c, &less);
	for (const struct pcb_region *o = b->region; r->area && o < r; o++) {
		const struct pcb_area *d = &done[o - b->region];

		if (o->area && o->layer == r->layer && d->cut.n &&
		    strcmp(o->name, r->name) != 0 &&
		    boxes_meet(o->box, 2 * pcb_zonegap(b, r->layer), c)) {
			kept_grown(d, pcb_zonegap(b, r->layer), c, &less);
		}
	}
	a.cut = pg_op(&on, &less, PG_DIFF);
	a.kept = pcb_alloc(a.cut.npiece + 1);
	memset(a.kept, !r->area, a.cut.npiece + 1);
	// A piece of an area is kept by a pad or hole of its net that it
	// holds (pcb_pad_pieces), or a via of a connection of the round,
	// which joins it to a pad.
	for (size_t j = 0; r->area && r->net >= 0 && j < b->net[r->net].nend;
	     j++) {
		pcb_pad_pieces(b, &a.cut, r->layer, b->net[r->net].end[j],
			       a.kept);
	}
	for (size_t i = 0; r->area && i < b->nvia; i++) {
		long p = b->via[i].net == r->net && b->via[i].link >= 0 ?
				 pg_piece_at(&a.cut, b->via[i].x, b->via[i].y) :
				 -1;

		if (p >= 0) {
			a.kept[p] = 1;
		}
	}
	pg_free(&shape);
	pg_free(&edge);
	pg_free(&on);
	pg_free(&less);
	return a;
}

struct pcb_area *pcb_areas(const struct pcb *b, int planes)
{
	struct pcb_area *a = pcb_alloc((b->nregion + 1) * sizeof *a);

	memset(a, 0, (b->nregion + 1) * sizeof *a);
	for (size_t i = 0; i < b->nregion; i++) {
		const struct pcb_region *r = &b->region[i];

		if (!r->open && !r->whole && r->box[2] >= r->box[0] &&
		    (r->area || planes)) {
			a[i] = pour(b, r, a);
		}
	}
	return a;
}

void pcb_free_areas(const struct pcb *b, struct pcb_area *a)
{
	for (size_t i = 0; a && i < b->nregion; i++) {
		pg_free(&a[i].cut);
		free(a[i].kept);
	}
	free(a);
}

// Reads the section of the group of the lock into b.
static void read_section(struct pcb *b, FILE *lock, const char *group)
{
	FILE *mine = sections(b, lock, group);

	read_lock(b, mine);
	(void)fclose(mine);
}

long pcb_block_stmt(const struct pcb *b, const char *name)
{
	long best = -1;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];

		if (!strcmp(st->w[0], "block") && st->n == 2 &&
		    strchr(st->w[1], '.') && of_group(name, st->w[1]) &&
		    (best < 0 || depth(st->w[1]) > depth(b->stmt[best].w[1]))) {
			best = (long)i;
		}
	}
	return best;
}

int pcb_fixed_in(const struct pcb *b, const char *group)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];

		if (!strcmp(st->w[0], "fix") && st->n >= 2 &&
		    of_group(st->w[1], group) && part_named(b, st->w[1]) >= 0) {
			return 1;
		}
	}
	for (size_t i = 0; i < b->nrooted; i++) {
		if (!strcmp(b->rooted[i], group) ||
		    of_group(b->rooted[i], group)) {
			return 1;
		}
	}
	return 0;
}

// The group of a part's name below its page (PAGE.GROUP of
// PAGE.GROUP...PART) into g, n long; 0 for a part of no group.
static int top_group(const char *name, char *g, size_t n)
{
	const char *dot = strchr(name, '.');

	dot = dot ? strchr(dot + 1, '.') : NULL;
	if (!dot || (size_t)(dot - name) >= n) {
		return 0;
	}
	memcpy(g, name, (size_t)(dot - name));
	g[dot - name] = 0;
	return 1;
}

// The faults of a layout made in one go: a part of a group of the
// schematic placed by a place statement in the board's round, in no
// block, told once for each group below the page; and a block of a
// page, which is no group.  Either keeps the board's round from being
// laid out (loose).
static void loose_parts(struct pcb *b)
{
	char **told = NULL;
	size_t ntold = 0;

	for (size_t i = 0; i < b->nown; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		long k = st->n >= 2 ? part_named(b, st->w[1]) : -1;
		char g[WHY_LEN];
		int again = 0;

		if (!strcmp(st->w[0], "block") && st->n == 2 &&
		    !strchr(st->w[1], '.')) {
			b->loose = 1;
			pcb_error(b, st->line,
				  "block %s: %s is a page, not a group; write "
				  "a block for each group of it",
				  st->w[1], st->w[1]);
			continue;
		}
		if (strcmp(st->w[0], "place") != 0 || k < 0 ||
		    !top_group(st->w[1], g, sizeof g) ||
		    pcb_block_stmt(b, st->w[1]) >= 0) {
			continue;
		}
		b->loose = 1;
		for (size_t j = 0; j < ntold; j++) {
			again = again || !strcmp(told[j], g);
		}
		if (again) {
			continue;
		}
		told = (char **)pcb_grow((void *)told, ntold, sizeof *told);
		told[ntold++] = pcb_strdup(g);
		pcb_error(b, st->line,
			  "%s (%s) is placed in the board's round, but its "
			  "group %s is no block; a board is laid out block "
			  "by block (pcb(5), Blocks): write \"block %s\" and "
			  "lay it out first: pcbplace %s",
			  st->w[1], pcb_ref(&b->part[k]), g, g, g);
	}
	for (size_t j = 0; j < ntold; j++) {
		free(told[j]);
	}
	free((void *)told);
}

int pcb_net_routed(const struct pcb *b, const char *scope, size_t n)
{
	int own = !scope;
	int top = scope && b->onboard && pcb_block_stmt(b, scope) < 0;

	for (size_t j = 0; scope && j < b->net[n].nend; j++) {
		const struct pcb_part *q = &b->part[b->net[n].end[j].part];

		if (of_group(q->name, scope)) {
			own = 1;
		} else if (!top || !q->outside ||
			   pcb_block_stmt(b, q->name) >= 0) {
			return 0;
		}
	}
	return own;
}

// The group of the deepest block holding name, or NULL.
static const char *home_block(const struct pcb *b, const char *name)
{
	long s = pcb_block_stmt(b, name);

	return s < 0 ? NULL : b->stmt[s].w[1];
}

// Whether part q is fixed (a fix statement places it) and not of group.
static int fixed_outside(const struct pcb *b, size_t q, const char *group)
{
	const struct pcb_stmt *st = pcb_placed_by(b, q);

	return st && !strcmp(st->w[0], "fix") &&
	       !of_group(b->part[q].name, group);
}

// Whether group is a copy (block GROUP as SRC) or in one.
static int block_in_copy(const struct pcb *b, const char *group)
{
	for (size_t c = 0; c < b->ncopy; c++) {
		if (!strcmp(group, b->copy[c].group) ||
		    of_group(group, b->copy[c].group)) {
			return 1;
		}
	}
	return 0;
}

int pcb_round_knows(const struct pcb *b, const char *thing, const char *home)
{
	struct pcb_end at = { 0, 0 };
	long q = -1;

	if (!home || of_group(thing, home)) {
		return 1;
	}
	q = part_named(b, thing);
	if (q < 0 && pcb_pin(b, thing, &at)) {
		q = (long)at.part;
	}
	return q >= 0 && fixed_outside(b, (size_t)q, home) &&
	       pcb_block_stmt(b, home) < 0 && pcb_fixed_in(b, home) &&
	       !block_in_copy(b, home);
}

// Whether the round of block home, one with a fixed part and no copy,
// knows every pin statement st names, from word from to word to
// (pcb_round_knows).
static int stmt_held(const struct pcb *b, const struct pcb_stmt *st,
		     int from, int to, const char *home)
{
	for (int k = from; k < to; k++) {
		struct pcb_end at = { 0, 0 };

		if (pcb_pin(b, st->w[k], &at) &&
		    !pcb_round_knows(b, st->w[k], home)) {
			return 0;
		}
	}
	return pcb_fixed_in(b, home) && !block_in_copy(b, home);
}

const char *pcb_stmt_home(const struct pcb *b, const struct pcb_stmt *st)
{
	int track = !strcmp(st->w[0], "track");
	int from = strcmp(st->w[0], "width") != 0 && !track ? 2 : 1;
	int to = track ? 3 : st->n; // A track statement's pins alone.

	for (int j = from; j < to; j++) {
		struct pcb_end at = { 0, 0 };
		const char *home = NULL;

		if (!pcb_pin(b, st->w[j], &at)) {
			continue;
		}
		for (home = home_block(b, b->part[at.part].name); home;
		     home = home_block(b, home)) {
			if (stmt_held(b, st, from, to, home)) {
				return home;
			}
		}
	}
	return NULL;
}

// Places each part fixed outside the group laid out on the board, as
// its fix statement says: outside, so never written in the group's
// section.
static void fix_outside(struct pcb *b)
{
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		long k = st->n >= FIX_AT_WORDS ? part_named(b, st->w[1]) : -1;
		struct pcb_part *q = NULL;

		if (strcmp(st->w[0], "fix") != 0 || k < 0 ||
		    strcmp(st->w[2], "at") != 0 || !b->part[k].fp ||
		    of_group(st->w[1], b->group)) {
			continue;
		}
		q = &b->part[k];
		q->x = strtod(st->w[3], NULL);
		q->y = strtod(st->w[4], NULL);
		q->rot = 0;
		for (int j = FIX_AT_WORDS; j + 1 < st->n; j++) {
			if (!strcmp(st->w[j], "rot")) {
				q->rot = (int)strtol(st->w[j + 1], NULL,
						     DECIMAL);
			}
		}
		q->bottom = !strcmp(st->w[st->n - 1], "bottom");
		q->placed = 1;
		q->outside = 1;
	}
}

// The record of a part in a section of the lock: where it stands, its
// turn, and the words of what placed it (nets ... by STATEMENT).
struct sec_rec {
	double x, y;
	int rot;
	char *by;
};

// The record of the part named in the section of group g (NULL, the
// board's) into r, its words allocated; 0 if the section has none.  The
// section of the round read is its own parts, as read.
static int sec_rec(const struct pcb *b, const char *g, const char *name,
		   struct sec_rec *r)
{
	size_t nl = strlen(name);
	const char *t = NULL;

	if (g ? b->group && !strcmp(g, b->group) : !b->group) {
		long q = part_named(b, name);
		const struct pcb_part *p = q >= 0 ? &b->part[q] : NULL;

		if (!p || !p->placed || p->outside || !p->by) {
			return 0;
		}
		r->x = p->x;
		r->y = p->y;
		r->rot = p->rot;
		r->by = pcb_strdup(p->by);
		return 1;
	}
	t = pcb_section(b, g ? g : "");
	while (t && *t) {
		const char *nl_at = strchr(t, '\n');
		size_t len = nl_at ? (size_t)(nl_at - t) : strlen(t);

		if (len > nl + 5 && !strncmp(t, "part ", 5) &&
		    !strncmp(t + 5, name, nl) && t[5 + nl] == ' ') {
			char *buf = pcb_alloc(len + 1);
			char **w = (char **)pcb_alloc(WORDS * sizeof *w);
			int n = 0;
			int ok = 0;

			memcpy(buf, t, len);
			buf[len] = 0;
			n = split(buf, w);
			ok = n >= PART_WORDS;
			if (ok) {
				r->x = strtod(w[LOCK_X], NULL);
				r->y = strtod(w[LOCK_X + 1], NULL);
				r->rot = (int)strtol(w[LOCK_X + 2], NULL,
						     DECIMAL);
				r->by = n > PART_WORDS ?
						pcb_words(w + PART_WORDS,
							  n - PART_WORDS) :
						pcb_strdup("");
			}
			free(buf);
			free((void *)w);
			return ok;
		}
		t = nl_at ? nl_at + 1 : t + len;
	}
	return 0;
}

// The word of statement st naming what it places against: the PART of
// place PART at DX DY [rot R] of PART, the THING of WAY of THING and of
// near THING, the PIN of WAY from PIN; NULL for none (a fix statement).
static const char *anchor_word(const struct pcb_stmt *st)
{
	if (!st || strcmp(st->w[0], "place") != 0 || st->n < 4) {
		return NULL;
	}
	if (!strcmp(st->w[2], "at")) {
		for (int i = 5; i + 1 < st->n; i++) {
			if (!strcmp(st->w[i], "of")) {
				return st->w[i + 1];
			}
		}
		return NULL;
	}
	if (!strcmp(st->w[2], "near") || !strcmp(st->w[2], "between")) {
		return st->w[3];
	}
	return st->n >= PLACE_OF_WORDS ? st->w[4] : NULL;
}

// The blocks laid out where they stand with no part fixed: two of
// their parts or more placed against parts fixed outside them.
static void read_rooted(struct pcb *b)
{
	size_t *n = pcb_alloc((b->nstmt + 1) * sizeof *n);
	char *fixed = pcb_alloc(b->npart + 1);

	for (size_t i = 0; i < b->nstmt; i++) {
		long q = !strcmp(b->stmt[i].w[0], "fix") && b->stmt[i].n > 1 ?
				 part_named(b, b->stmt[i].w[1]) :
				 -1;

		if (q >= 0) {
			fixed[q] = 1;
		}
	}
	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		const char *a = anchor_word(st);
		struct pcb_end at = { 0, 0 };
		long q = a ? part_named(b, a) : -1;

		if (q < 0 && a && pcb_pin(b, a, &at)) {
			q = (long)at.part;
		}
		for (size_t g = 0; q >= 0 && fixed[q] && g < b->nstmt; g++) {
			const struct pcb_stmt *bs = &b->stmt[g];

			n[g] += !strcmp(bs->w[0], "block") && bs->n == 2 &&
				of_group(st->w[1], bs->w[1]) &&
				!of_group(b->part[q].name, bs->w[1]);
		}
	}
	for (size_t g = 0; g < b->nstmt; g++) {
		if (n[g] >= 2) {
			b->rooted = (char **)pcb_grow((void *)b->rooted,
						      b->nrooted,
						      sizeof *b->rooted);
			b->rooted[b->nrooted++] = b->stmt[g].w[1];
		}
	}
	free(fixed);
	free(n);
}

// The root of the movable block g: its part placed against what is
// outside it, by statement *by; -1 for none.
static long block_root(const struct pcb *b, const char *g,
		       const struct pcb_stmt **by)
{
	for (size_t k = 0; k < b->npart; k++) {
		const struct pcb_stmt *st = NULL;
		const char *a = NULL;

		if (!of_group(b->part[k].name, g) || !b->part[k].fp) {
			continue;
		}
		st = pcb_placed_by(b, k);
		a = anchor_word(st);
		if (a && strcmp(a, b->part[k].name) != 0 &&
		    !of_group(a, g)) {
			*by = st;
			return (long)k;
		}
	}
	return -1;
}

// How deep the places known lean on each other, at most: a chain longer
// is taken for a loop, and its places for not known.
enum { KNOWN_DEEP = 32 };

static int block_known(const struct pcb *b, const char *g, double off[2],
		       int deep);

// A part record of a section: its name (in the section's text, ended
// by a space), where it stands, its turn and side.
struct sec_part {
	const char *name;
	size_t len;
	double x, y;
	int rot, bottom;
};

static int by_sec_name(const void *lhs, const void *rhs)
{
	const struct sec_part *a = lhs;
	const struct sec_part *c = rhs;
	size_t n = a->len < c->len ? a->len : c->len;
	int d = strncmp(a->name, c->name, n);

	return d ? d : (a->len > c->len) - (a->len < c->len);
}

// The part records of section text t, in the order of their names;
// their number goes to *n.
static struct sec_part *sec_parts(const char *t, size_t *n)
{
	struct sec_part *p = NULL;

	*n = 0;
	while (t && *t) {
		const char *nl = strchr(t, '\n');
		size_t len = nl ? (size_t)(nl - t) : strlen(t);

		if (len > 5 && !strncmp(t, "part ", 5)) {
			struct sec_part q = { t + 5, 0, 0, 0, 0, 0 };
			const char *c = q.name;
			char *e = NULL;

			while ((size_t)(c - t) < len && *c != ' ') {
				c++;
			}
			q.len = (size_t)(c - q.name);
			// Past the designator: X Y ROT SIDE.
			c = strchr(c + 1, ' ');
			if (c && (size_t)(c - t) < len) {
				q.x = strtod(c, &e);
				q.y = strtod(e, &e);
				q.rot = (int)strtol(e, &e, DECIMAL);
				q.bottom = !strncmp(e, " bottom", 7);
				p = pcb_grow(p, *n, sizeof *p);
				p[(*n)++] = q;
			}
		}
		t = nl ? nl + 1 : t + len;
	}
	if (*n) {
		qsort(p, *n, sizeof *p, by_sec_name);
	}
	return p;
}

// How near two places of the lock are one, in mm: the lock writes
// 0.1 um, and a block moved whole adds the rounding of its offset.
#define SEC_SAME 2e-4

// Whether the parts q (nq of them) of a block's section stand in its
// round round's section, parts r (nr), as the block placed whole there:
// moved, unturned, all by one offset; or none of them, a block that
// round found no place for, which stands nowhere.
static int sec_holds(const struct sec_part *q, size_t nq,
		     const struct sec_part *r, size_t nr)
{
	double off[2] = { 0, 0 };
	size_t held = 0;

	for (size_t i = 0; i < nq; i++) {
		held += bsearch(&q[i], r, nr, sizeof *r, by_sec_name) ? 1 : 0;
	}
	if (!held) {
		return 1;
	}
	for (size_t i = 0; i < nq; i++) {
		const struct sec_part *at =
			bsearch(&q[i], r, nr, sizeof *r, by_sec_name);

		if (!at || at->rot != q[i].rot || at->bottom != q[i].bottom) {
			return 0;
		}
		if (!i) {
			off[0] = at->x - q[i].x;
			off[1] = at->y - q[i].y;
		} else if (fabs(at->x - q[i].x - off[0]) > SEC_SAME ||
			   fabs(at->y - q[i].y - off[1]) > SEC_SAME) {
			return 0;
		}
	}
	return 1;
}

// Whether the section of round (the board's, NULL) is current: every
// block its round places whole (its blocks in no deeper block of it)
// stands in it as the block's section has it now, so no block of it was
// laid out anew since that round ran.
static int section_current(const struct pcb *b, const char *round)
{
	const char *name = round ? round : "";
	size_t si = b->nsec;
	size_t nr = 0;
	struct sec_part *r = NULL;
	int ok = 1;

	for (size_t i = 0; i < b->nsec; i++) {
		si = !strcmp(b->sec_name[i], name) ? i : si;
	}
	if (si == b->nsec) {
		return 0;
	}
	if (si < b->nsec_now && b->sec_now[si]) {
		return b->sec_now[si] == 1;
	}
	r = sec_parts(b->sec_text[si], &nr);
	for (size_t s = 0; ok && s < b->nstmt; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		long up = -1;
		const char *t = NULL;
		struct sec_part *q = NULL;
		size_t nq = 0;

		if (strcmp(st->w[0], "block") != 0 || st->n < 2) {
			continue;
		}
		up = pcb_block_stmt(b, st->w[1]);
		if (up >= 0 ? !round || strcmp(b->stmt[up].w[1], round) != 0 :
			      round != NULL) {
			continue;
		}
		t = pcb_section(b, st->w[1]);
		q = sec_parts(t, &nq);
		ok = sec_holds(q, nq, r, nr);
		free(q);
	}
	free(r);
	if (si < b->nsec_now) {
		b->sec_now[si] = ok ? 1 : 2;
	}
	return ok;
}

// Whether the place on the board of part k is known before a round: a
// part fixed, where its fix statement puts it; of a block whose place
// is known, as the block's section has it; of no block, as the board's
// round placed it by its statement now.  Its place goes to p, its turn
// to *rot.
static int part_known(const struct pcb *b, size_t k, double p[2], int *rot,
		      int deep)
{
	const struct pcb_stmt *st = pcb_placed_by(b, k);
	long s = pcb_block_stmt(b, b->part[k].name);
	const char *g = s >= 0 ? b->stmt[s].w[1] : NULL;
	double off[2] = { 0, 0 };
	struct sec_rec r = { 0, 0, 0, NULL };
	int ok = 0;

	if (st && !strcmp(st->w[0], "fix") && st->n >= FIX_AT_WORDS &&
	    !strcmp(st->w[2], "at")) {
		p[0] = strtod(st->w[3], NULL);
		p[1] = strtod(st->w[4], NULL);
		*rot = 0;
		for (int j = FIX_AT_WORDS; j + 1 < st->n; j++) {
			if (!strcmp(st->w[j], "rot")) {
				*rot = (int)strtol(st->w[j + 1], NULL,
						   DECIMAL);
			}
		}
		return 1;
	}
	if (deep > KNOWN_DEEP || !st ||
	    (g && !block_known(b, g, off, deep + 1)) ||
	    !sec_rec(b, g, b->part[k].name, &r)) {
		return 0;
	}
	ok = 1;
	if (!g) {
		char *by = pcb_by(b, k, st);

		ok = !strcmp(by, r.by);
		free(by);
	}
	p[0] = r.x + off[0];
	p[1] = r.y + off[1];
	*rot = r.rot;
	free(r.by);
	return ok;
}

// Whether the place on the board of block g is known before its round,
// and by how much its section is moved there, into off: a block with a
// fixed part, its section on the board; a movable block whose root (at
// the origin of its section) stands at an offset of a part whose place
// is known; or one whose root the section of the round round it (the
// board's, or its block's, of a place known) holds where the root's
// statement now placed it, that section current (section_current).
// Never a copy, nor a group in one.
static int block_known(const struct pcb *b, const char *g, double off[2],
		       int deep)
{
	const struct pcb_stmt *st = NULL;
	long k = -1;
	long s = -1;
	const char *round = NULL;
	double up[2] = { 0, 0 };
	struct sec_rec r = { 0, 0, 0, NULL };
	char *by = NULL;
	int ok = 0;

	off[0] = off[1] = 0;
	if (deep > KNOWN_DEEP || copy_of(b, g) || no_pass(b, g)) {
		return 0;
	}
	if (pcb_fixed_in(b, g)) {
		return 1;
	}
	k = block_root(b, g, &st);
	if (k < 0) {
		return 0;
	}
	if (!strcmp(st->w[2], "at") && st->n >= PLACE_OF_WORDS) {
		long a = part_named(b, anchor_word(st));
		double pa[2] = { 0, 0 };
		int ra = 0;
		struct pcb_pt d = { strtod(st->w[3], NULL),
				    strtod(st->w[4], NULL) };

		if (a < 0 || !part_known(b, (size_t)a, pa, &ra, deep + 1)) {
			return 0;
		}
		d = turn(ra, d);
		off[0] = pa[0] + d.x;
		off[1] = pa[1] + d.y;
		return 1;
	}
	s = pcb_block_stmt(b, g);
	round = s >= 0 ? b->stmt[s].w[1] : NULL;
	if ((round && !block_known(b, round, up, deep + 1)) ||
	    !section_current(b, round) ||
	    !sec_rec(b, round, b->part[k].name, &r)) {
		return 0;
	}
	by = pcb_by(b, (size_t)k, st);
	ok = !strcmp(by, r.by);
	off[0] = r.x + up[0];
	off[1] = r.y + up[1];
	free(by);
	free(r.by);
	return ok;
}

static int block_leans(const struct pcb *b, const char *o, const char *g,
		       int deep);

// Whether the place of thing a, a word naming what a part is placed
// against, leans on the parts of group g: a is of g, or holds it (a
// group's box), or its place leans so (block_leans); of a part of no
// block, by what its statement places it against.  out is the block
// whose root a is placed against, whose own parts lean on its place.
static int thing_leans(const struct pcb *b, const char *a, const char *g,
		       const char *out, int deep)
{
	long q = -1;
	long s = -1;
	const struct pcb_stmt *st = NULL;

	if (!a || deep > KNOWN_DEEP) {
		return 0;
	}
	if (!strcmp(a, g) || of_group(a, g) || of_group(g, a)) {
		return 1;
	}
	q = part_named(b, a);
	if (q < 0) {
		// A pin, PART.PIN, leans as its part does.
		const char *dot = strrchr(a, '.');
		char *part = dot ? pcb_strdup(a) : NULL;

		if (part) {
			part[dot - a] = 0;
			q = part_named(b, part);
			free(part);
		}
	}
	for (size_t i = 0; q < 0 && i < b->nstmt; i++) {
		// A block named whole: its box leans as its place does.
		if (!strcmp(b->stmt[i].w[0], "block") && b->stmt[i].n >= 2 &&
		    !strcmp(b->stmt[i].w[1], a)) {
			return block_leans(b, a, g, deep + 1);
		}
	}
	s = pcb_block_stmt(b, q >= 0 ? b->part[q].name : a);
	if (s >= 0 && !(out && (!strcmp(b->stmt[s].w[1], out) ||
				of_group(out, b->stmt[s].w[1])))) {
		return block_leans(b, b->stmt[s].w[1], g, deep + 1);
	}
	if (q < 0) {
		return 0;
	}
	// A part fixed is placed against nothing.
	st = pcb_placed_by(b, (size_t)q);
	return thing_leans(b, anchor_word(st), g, out, deep + 1);
}

// Whether the place of block o leans on the parts of group g: a block
// with no fixed part whose root, or the root of a block that holds it,
// is placed against a thing whose place does (thing_leans).
static int block_leans(const struct pcb *b, const char *o, const char *g,
		       int deep)
{
	const struct pcb_stmt *st = NULL;
	long s = pcb_block_stmt(b, o);

	if (deep > KNOWN_DEEP || pcb_fixed_in(b, o)) {
		return 0;
	}
	if (s >= 0 && block_leans(b, b->stmt[s].w[1], g, deep + 1)) {
		return 1;
	}
	return block_root(b, o, &st) >= 0 &&
	       thing_leans(b, anchor_word(st), g, o, deep + 1);
}

// Faults block g if its root stands at an offset of a part of another
// block whose place is not known yet: that block's round has not run,
// or ran on what has changed since, and the order of the rounds is the
// schematic's (schgroups).
static void anchor_unknown(struct pcb *b, const char *g)
{
	const struct pcb_stmt *st = NULL;
	long k = block_root(b, g, &st);
	long a = k >= 0 && !strcmp(st->w[2], "at") ?
			 part_named(b, anchor_word(st)) :
			 -1;
	long s = a >= 0 ? pcb_block_stmt(b, b->part[a].name) : -1;
	const char *h = s >= 0 ? b->stmt[s].w[1] : NULL;
	double p[2];
	int rot = 0;

	if (h && !of_group(g, h) && !part_known(b, (size_t)a, p, &rot, 0)) {
		// Of two depths, schgroups lays out the deeper first.
		int later = depth(h) < depth(g);

		pcb_error(b, st->line,
			  "%s (%s) stands at an offset of %s (%s), whose block "
			  "%s has no current section in the lock: lay out %s "
			  "first, %s",
			  b->part[k].name, pcb_ref(&b->part[k]),
			  b->part[a].name, pcb_ref(&b->part[a]), h, h,
			  later ? "which schgroups(1) puts after this one, "
				  "as it is shallower; or place this root of "
				  "a part laid out before it" :
				  "or move it before this one in the "
				  "schematic");
	}
}

int pcb_sees(const struct pcb *b, const char *g, const char *o)
{
	double off[2];

	if (!strcmp(g, o) || of_group(o, g) || of_group(g, o) ||
	    !block_known(b, g, off, 0) || !block_known(b, o, off, 0)) {
		return 0;
	}
	// Placing the parts of g anew, its round knows no place that leans
	// on them: the lock has it from their places before.
	if (b->placing && block_leans(b, o, g, 0)) {
		return 0;
	}
	// A block in another that the round sees is seen in that one's
	// section.
	for (size_t s = 0; s < b->nown; s++) {
		const struct pcb_stmt *st = &b->stmt[s];

		if (!strcmp(st->w[0], "block") && st->n == 2 &&
		    of_group(o, st->w[1]) && pcb_sees(b, g, st->w[1])) {
			return 0;
		}
	}
	return 1;
}

// Whether the pad of key (PART.PAD) of a part placed stands elsewhere
// than at x y, its center by the lock's record of the pad, the part
// moved by d since; 0 if no part placed has the pad.
static int pad_moved(const struct pcb *b, const char *key, double x,
		     double y, const double d[2])
{
	const char *dot = strrchr(key, '.');
	char *part = dot ? pcb_strdup(key) : NULL;
	long q = -1;

	if (!part) {
		return 0;
	}
	part[dot - key] = 0;
	q = part_named(b, part);
	free(part);
	for (size_t k = 0; q >= 0 && b->part[q].placed && b->part[q].fp &&
			   k < b->part[q].fp->npad;
	     k++) {
		char *pk = pad_key(&b->part[q], k);
		int same = !strcmp(pk, key);

		free(pk);
		if (same) {
			struct pcb_spot sp;

			pcb_spot(b, &b->part[q], k, &sp);
			return fabs(sp.x - d[0] - x) > SEC_SAME ||
			       fabs(sp.y - d[1] - y) > SEC_SAME;
		}
	}
	return 0;
}

// Whether the end key of a connection of the copper of a section, of
// the pad records pads (np of them, each pad NET KEY REF X Y W H SIDE,
// split into words), is a pad of a part of the section (its parts moved
// by d) that stands elsewhere now: the router makes the connection
// anew.  A via or plane end is none.
static int end_moved(const struct pcb *b, char ***pads, size_t np,
		     const char *key, const double d[2])
{
	for (size_t i = 0; i < np; i++) {
		if (!strcmp(pads[i][2], key)) {
			long q = -1;
			const char *dot = strrchr(key, '.');
			char *part = dot ? pcb_strdup(key) : NULL;

			if (part) {
				part[dot - key] = 0;
				q = part_named(b, part);
				free(part);
			}
			return q >= 0 &&
			       b->part[q].outside == PCB_FOREIGN_PART &&
			       pad_moved(b, key, strtod(pads[i][4], NULL),
					 strtod(pads[i][5], NULL), d);
		}
	}
	return 0;
}

// Whether pad key of net n stands elsewhere than its net's record has
// it from when its copper was made.
static int record_moved(const struct pcb *b, int n, const char *key)
{
	static const double none[2] = { 0, 0 };
	size_t len = strlen(key);

	for (size_t i = 0; b->netpad && i < b->nnetpad[n]; i++) {
		const char *p = b->netpad[n][i];

		if (!strncmp(p, key, len) && p[len] == ' ') {
			char *e = NULL;
			double x = strtod(p + len, &e);
			double y = strtod(e, NULL);

			return pad_moved(b, key, x, y, none);
		}
	}
	return 0;
}

int pcb_link_anew(const struct pcb *b, int l)
{
	const struct pcb_link *k = l >= 0 ? &b->link[l] : NULL;

	return k && (record_moved(b, k->net, k->a) ||
		     record_moved(b, k->net, k->b));
}

// Takes in, as obstacles of the round, the parts and copper of section
// t, moved by d: its parts not placed here outside (PCB_FOREIGN_PART),
// its copper of no connection here (link PCB_FOREIGN), so neither is
// written.
static void take_section(struct pcb *b, const char *t, const double d[2])
{
	char *buf = pcb_alloc(LINE);
	char **w = (char **)pcb_alloc(WORDS * sizeof *w);
	// The pad records of the net read, their lines and words, and
	// whether the connection read is made anew (its copper no obstacle).
	char **line = NULL;
	char ***pads = NULL;
	size_t np = 0;
	int anew = 0;

	while (t && *t) {
		const char *nl = strchr(t, '\n');
		size_t len = nl ? (size_t)(nl - t) : strlen(t);
		struct pcb_stmt r = { w, 0, 0 };
		size_t nt = b->ntrack;
		size_t nv = b->nvia;
		long q = -1;
		const char *at = t;

		len = len < LINE - 1 ? len : LINE - 1;
		memcpy(buf, t, len);
		buf[len] = 0;
		t = nl ? nl + 1 : t + len;
		r.n = split(buf, w);
		q = r.n >= 2 ? part_named(b, w[1]) : -1;
		if (r.n >= PART_WORDS && !strcmp(w[0], "part") && q >= 0 &&
		    !b->part[q].placed) {
			lock_part(b, &r);
			b->part[q].outside = PCB_FOREIGN_PART;
			b->part[q].x += d[0];
			b->part[q].y += d[1];
		} else if (r.n >= 2 && !strcmp(w[0], "net")) {
			for (size_t i = 0; i < np; i++) {
				free(line[i]);
				free((void *)pads[i]);
			}
			np = 0;
			anew = 0;
		} else if (r.n == PAD_WORDS + 3 && !strcmp(w[0], "pad")) {
			line = (char **)pcb_grow((void *)line, np, sizeof *line);
			pads = (char ***)pcb_grow((void *)pads, np, sizeof *pads);
			line[np] = pcb_alloc(len + 1);
			memcpy(line[np], at, len);
			pads[np] = (char **)pcb_alloc(WORDS * sizeof **pads);
			(void)split(line[np], pads[np]);
			np++;
		} else if (r.n >= LINK_WORDS && !strcmp(w[0], "link")) {
			// Copper whose pads a part of the section no longer
			// has where it was made, the router makes anew.
			anew = end_moved(b, pads, np, w[2], d) ||
			       end_moved(b, pads, np, w[3], d);
		} else if (anew) {
			continue;
		} else if (r.n >= TRACK_WORDS && !strcmp(w[0], "track") &&
			   (r.n - 4) % 2 == 0) {
			lock_track(b, &r, -1);
		} else if (r.n == VIA_WORDS && !strcmp(w[0], "via")) {
			lock_via(b, &r, -1);
		}
		for (; nt < b->ntrack; nt++) {
			b->track_[nt].link = PCB_FOREIGN;
			for (size_t j = 0; j < b->track_[nt].n; j++) {
				b->track_[nt].xy[2 * j] += d[0];
				b->track_[nt].xy[(2 * j) + 1] += d[1];
			}
		}
		for (; nv < b->nvia; nv++) {
			b->via[nv].link = PCB_FOREIGN;
			b->via[nv].x += d[0];
			b->via[nv].y += d[1];
		}
	}
	for (size_t i = 0; i < np; i++) {
		free(line[i]);
		free((void *)pads[i]);
	}
	free((void *)line);
	free((void *)pads);
	free(buf);
	free((void *)w);
}

// Takes in, as obstacles of the round of the group read, whose section
// is moved by own on the board, the parts and copper of every block
// whose place it knows (pcb_sees), as their sections have them, moved
// to where they stand: so they stand where it works.  Of a movable
// block, the parts fixed outside it are obstacles too, there.
static void known_blocks(struct pcb *b, const double own[2])
{
	if (!b->onboard) {
		for (size_t i = 0; i < b->npart; i++) {
			struct pcb_part *q = &b->part[i];

			if (q->outside) {
				q->outside = PCB_FOREIGN_PART;
				q->x -= own[0];
				q->y -= own[1];
			}
		}
	}
	for (size_t s = 0; s < b->nown; s++) {
		const struct pcb_stmt *st = &b->stmt[s];
		double off[2] = { 0, 0 };
		double d[2] = { 0, 0 };

		if (strcmp(st->w[0], "block") != 0 || st->n != 2 ||
		    !pcb_sees(b, b->group, st->w[1]) ||
		    !block_known(b, st->w[1], off, 0)) {
			continue;
		}
		d[0] = off[0] - own[0];
		d[1] = off[1] - own[1];
		take_section(b, pcb_section(b, st->w[1]), d);
	}
}

void pcb_read(struct pcb *b, const char *file, struct pcb_lib *lib, FILE *lock,
	      const char *group)
{
	static const char own[] = "/footprints";
	struct fp_search fs = { NULL, lib->ndir + 1, lib };
	struct pending pd = { NULL };
	const char *slash = strrchr(file, '/');
	size_t dn = slash ? (size_t)(slash - file) : 1;
	FILE *f = fopen(file, "r");

	memset(b, 0, sizeof *b);
	b->file = file;
	b->group = group;
	b->placing = lib->placing;
	// Every pass reads the source anew: the first read tells its faults.
	b->mute = lib->told;
	lib->told = 1;
	b->clearance = CLEARANCE;
	b->track = TRACK;
	b->via_dia = VIA_DIA;
	b->via_drill = VIA_DRILL;
	b->edge = EDGE;
	b->viagap = VIAGAP;
	b->maskweb = MASKWEB;
	b->drillgap = DRILLGAP;
	b->planemargin = PLANEMARGIN;
	b->railtrack = RAILTRACK;
	b->decap = DECAP;
	b->probe = PROBE;
	b->refsize = REF_MAX;
	b->zonegap = NAN;
	// The project's own footprints come first: those next to the source.
	fs.dir = (char **)pcb_alloc(fs.ndir * sizeof *fs.dir);
	fs.dir[0] = pcb_alloc(dn + sizeof(own));
	memcpy(fs.dir[0], slash ? file : ".", dn);
	memcpy(fs.dir[0] + dn, own, sizeof(own));
	if (lib->ndir) {
		memcpy((void *)(fs.dir + 1), (const void *)lib->dir,
		       lib->ndir * sizeof *lib->dir);
	}
	if (!f) {
		pcb_die("%s: cannot read", file);
	}
	read_source(b, f, &fs, &pd);
	(void)fclose(f);
	// The copper lies on the layers the source names; with no signal
	// layer there is no layer for a track.
	size_t sig = 0;

	for (size_t i = 0; i < b->nlayer; i++) {
		sig += b->layer[i].kind == LAYER_SIGNAL;
	}
	if (!sig) {
		pcb_die("%s: no signal layer: name the copper layers, top "
			"first (layer top signal ... layer bottom signal)",
			file);
	}
	// The zones keep at least the clearance apart.
	if (isnan(b->zonegap)) {
		b->zonegap = fmax(ZONEGAP, b->clearance);
	} else if (b->zonegap < b->clearance) {
		pcb_error(b, b->zoneline,
			  "rule zonegap %.3f: less than rule clearance %.3f",
			  b->zonegap, b->clearance);
		b->zonegap = b->clearance;
	}
	layer_zonegaps(b);
	leave_unplaced(b, &pd);
	for (size_t i = 0; i < b->npart; i++) {
		if (!b->part[i].fp && !b->part[i].unplaced) {
			pcb_error(b, 0, "%s (%s, %s) has no footprint",
				  b->part[i].name, pcb_ref(&b->part[i]),
				  b->part[i].mpn ? b->part[i].mpn :
						   b->part[i].type);
		}
	}
	give_pads(b, &pd);
	read_copies(b);
	read_rooted(b);
	net_widths(b);
	read_widths(b);
	read_ons(b);
	read_tracks(b);
	read_vias(b);
	loose_parts(b);
	b->mute = 0;
	if (lock) {
		read_section(b, lock, group);
	}
	b->nsec_now = b->nsec;
	b->sec_now = pcb_alloc((b->nsec + 1) * sizeof *b->sec_now);
	// A block with a fixed part is laid out where it stands, on the
	// board, among the parts fixed outside it; it, and a movable block
	// whose place is known, among the parts and copper of the blocks
	// whose places are known (pcb_sees), moved to stand where it works.
	if (group) {
		double at[2] = { 0, 0 };

		b->onboard = pcb_fixed_in(b, group);
		if (b->onboard || block_known(b, group, at, 0)) {
			fix_outside(b);
			known_blocks(b, at);
		} else {
			anchor_unknown(b, group);
		}
	}
	free(fs.dir[0]);
	free((void *)fs.dir);
}

void pcb_free(struct pcb *b)
{
	free(b->sec_now);
	free((void *)b->rooted);
	for (size_t i = 0; i < b->nexcept; i++) {
		free(b->edge_except[i]);
	}
	free((void *)b->edge_except);
	for (size_t i = 0; i < b->nclass; i++) {
		free(b->klass[i]);
	}
	free((void *)b->klass);
	free(b->class_width);
	for (size_t i = 0; i < b->nlayer; i++) {
		free(b->layer[i].name);
	}
	free(b->layer);
	for (size_t i = 0; i < b->nregion; i++) {
		struct pcb_region *r = &b->region[i];

		for (size_t k = 0; k < r->nthing; k++) {
			free(r->thing[k]);
		}
		free((void *)r->thing);
		free(r->name);
		free(r->by);
		free(r->poly);
		pg_free(&r->cut);
	}
	free(b->region);
	for (size_t i = 0; i < b->npart; i++) {
		struct pcb_part *q = &b->part[i];

		if (q->name != q->ref) {
			free(q->name);
		}
		free(q->ref);
		free(q->type);
		free(q->value);
		free(q->mpn);
		free(q->pins);
		free(q->by);
	}
	free(b->part);
	for (size_t k = 0; k < b->nnet; k++) {
		free(b->net[k].name);
		free(b->net[k].klass);
		free(b->net[k].end);
		if (b->netby) {
			free(b->netby[k]);
		}
		for (size_t j = 0; b->netpad && j < b->nnetpad[k]; j++) {
			free(b->netpad[k][j]);
		}
		if (b->netpad) {
			free((void *)b->netpad[k]);
		}
	}
	free(b->net);
	free((void *)b->netby);
	free((void *)b->netpad);
	free(b->nnetpad);
	for (size_t i = 0; i < b->ntrack; i++) {
		free(b->track_[i].xy);
	}
	free(b->track_);
	free(b->via);
	for (size_t i = 0; i < b->nlink; i++) {
		free(b->link[i].a);
		free(b->link[i].b);
	}
	free(b->link);
	for (size_t i = 0; i < b->nstmt; i++) {
		for (int j = 0; j < b->stmt[i].n; j++) {
			free(b->stmt[i].w[j]);
		}
		free((void *)b->stmt[i].w);
	}
	free(b->stmt);
	for (size_t i = 0; i < b->ncopy; i++) {
		free(b->copy[i].group);
		free(b->copy[i].src);
		free(b->copy[i].net);
		free(b->copy[i].dup);
		free(b->copy[i].dup_line);
	}
	free(b->copy);
	for (size_t i = 0; i < b->nclosed; i++) {
		free(b->closed[i].by);
	}
	free(b->closed);
	for (size_t i = 0; i < b->nsec; i++) {
		free(b->sec_name[i]);
		free(b->sec_text[i]);
	}
	free((void *)b->sec_name);
	free((void *)b->sec_text);
	memset(b, 0, sizeof *b);
}

// A part or a net by its name, to sort.
struct named {
	const char *name;
	size_t i;
};

static int by_name(const void *lhs, const void *rhs)
{
	const struct named *x = lhs;
	const struct named *y = rhs;
	int c = strcmp(x->name, y->name);

	if (c) {
		return c;
	}
	return (x->i > y->i) - (x->i < y->i);
}

// The parts or the nets in the order of their names, so a lock lists
// them the same way whatever the netlist's order.
static size_t *sorted(const struct pcb *b, int parts)
{
	size_t n = parts ? b->npart : b->nnet;
	struct named *v = pcb_alloc((n + 1) * sizeof *v);
	size_t *o = pcb_alloc((n + 1) * sizeof *o);

	for (size_t i = 0; i < n; i++) {
		v[i].name = parts ? b->part[i].name : b->net[i].name;
		v[i].i = i;
	}
	qsort(v, n, sizeof *v, by_name);
	for (size_t i = 0; i < n; i++) {
		o[i] = v[i].i;
	}
	free(v);
	return o;
}

// Writes the tracks and vias of net k of connection l (-1: of none).
static void write_copper(const struct pcb *b, FILE *f, int k, int l)
{
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		if (t->net != k || t->link != l) {
			continue;
		}
		(void)fprintf(f, "track %s %s %.4f", b->net[k].name,
			      b->layer[t->layer].name, t->w);
		for (size_t j = 0; j < t->n; j++) {
			(void)fprintf(f, " %.4f %.4f", t->xy[2 * j],
				      t->xy[(2 * j) + 1]);
		}
		(void)fprintf(f, "\n");
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		if (v->net == k && v->link == l) {
			(void)fprintf(f, "via %s %.4f %.4f %.4f %.4f\n",
				      b->net[k].name, v->x, v->y, v->dia,
				      v->drill);
		}
	}
}

static int by_text(const void *lhs, const void *rhs)
{
	return strcmp(*(char *const *)lhs, *(char *const *)rhs);
}

// Writes the section read, made anew.
static void write_section(const struct pcb *b, FILE *f);

void pcb_write_lock(const struct pcb *b, FILE *f)
{
	const char **names =
		(const char **)pcb_alloc((b->nsec + 2) * sizeof *names);
	size_t n = 0;
	int mine_done = 0;

	(void)fprintf(
		f, "# lock of %s: made by the programs; edit the source\n",
		strrchr(b->file, '/') ? strrchr(b->file, '/') + 1 : b->file);
	for (size_t i = 0; i < b->nsec; i++) {
		names[n++] = b->sec_name[i];
	}
	names[n++] = b->group ? b->group : "";
	qsort((void *)names, n, sizeof *names, by_text);
	for (size_t i = 0; i < n; i++) {
		int mine = !strcmp(names[i], b->group ? b->group : "");
		const char *t = pcb_section(b, names[i]);

		if (i && !strcmp(names[i], names[i - 1])) {
			continue;
		}
		if (*names[i]) {
			(void)fprintf(f, "group %s\n", names[i]);
		}
		if (mine && !mine_done) {
			write_section(b, f);
			mine_done = 1;
		} else if (t) {
			(void)fputs(t, f);
		}
	}
	free((void *)names);
}

// Writes the pads of net k as they stood when its copper was made, each
// by its part and name, then its part's designator.
static void write_pads(const struct pcb *b, FILE *f, size_t k)
{
	for (size_t i = 0; i < b->nnetpad[k]; i++) {
		const char *p = b->netpad[k][i];
		const char *sp = strchr(p, ' ');
		char *part = NULL;
		char *dot = NULL;
		long q = 0;

		if (!sp) {
			continue;
		}
		part = pcb_strdup(p);
		part[sp - p] = 0;
		dot = strrchr(part, '.');
		if (dot) {
			*dot = 0;
		}
		q = part_named(b, part);
		free(part);
		(void)fprintf(f, "pad %s %.*s %s%s\n", b->net[k].name,
			      (int)(sp - p), p,
			      q >= 0 ? pcb_ref(&b->part[q]) : "-", sp);
	}
}

// Writes the copper of net k: of no connection, then of each of its
// connections, after the connection.
static void write_links(const struct pcb *b, FILE *f, size_t k)
{
	for (long l = -1; l < (long)b->nlink; l++) {
		if (l >= 0 && b->link[l].net != (int)k) {
			continue;
		}
		if (l >= 0) {
			const struct pcb_link *lk = &b->link[l];

			(void)fprintf(f, "link %s %s %s %.4f", b->net[k].name,
				      lk->a, lk->b, lk->w);
			if (lk->tee) {
				(void)fprintf(f, " at %.4f %.4f", lk->at.x,
					      lk->at.y);
			}
			(void)fprintf(f, "\n");
		}
		write_copper(b, f, (int)k, (int)l);
	}
}

static void write_section(const struct pcb *b, FILE *f)
{
	size_t *po = sorted(b, 1);
	size_t *no = sorted(b, 0);

	for (size_t o = 0; o < b->npart; o++) {
		const struct pcb_part *q = &b->part[po[o]];

		if (q->placed && !q->outside) {
			(void)fprintf(f, "part %s %s %.4f %.4f %d %s %s\n",
				      q->name, pcb_ref(q), q->x, q->y, q->rot,
				      q->bottom ? "bottom" : "top",
				      q->by ? q->by : "by");
		}
	}
	for (size_t o = 0; o < b->nnet; o++) {
		size_t k = no[o];

		if (!b->netby[k]) {
			continue;
		}
		(void)fprintf(f, "net %s by%s%s\n", b->net[k].name,
			      *b->netby[k] ? " " : "", b->netby[k]);
		write_pads(b, f, k);
		write_links(b, f, k);
	}
	free(po);
	free(no);
}

int pcb_opening(const struct pcb *b, struct pcb_end at, int bottom,
		double box[4])
{
	struct pcb_spot s;

	pcb_spot(b, &b->part[at.part], at.pad, &s);
	if (s.layer >= 0 && (s.layer != 0) != bottom) {
		return 0;
	}
	box[0] = s.x - (s.w / 2) - MASK_GROW;
	box[1] = s.y - (s.h / 2) - MASK_GROW;
	box[2] = s.x + (s.w / 2) + MASK_GROW;
	box[3] = s.y + (s.h / 2) + MASK_GROW;
	return 1;
}

#define SILK_H 0.8 // The height of a designator.
#define SILK_GAP 0.15 // From the courtyard to the designator.
#define SILK_STEP 0.1 // The step of the sizes and gaps a designator tries.
#define NEAR_PADS 1.0 // How near a box of text a part's openings matter.

static int overlap(const double a[4], const double c[4])
{
	return a[0] < c[2] && c[0] < a[2] && a[1] < c[3] && c[1] < a[3];
}

// The boxes of text placed: their boxes, sides, and parts (owner, NULL
// for none), n of them.
struct texts {
	double (*box)[4];
	int *side;
	size_t *owner;
	size_t n;
};

// Whether box t of text is outside the board less the edge rule, of
// the outline and the cutouts.
static int off_board(const struct pcb *b, const double t[4])
{
	// A group laid out alone, with no fixed part, has no outline.
	if (b->group && !b->onboard) {
		return 0;
	}
	return pcb_edge_dist(b, 1, t, 0, NULL) < b->edge;
}

// Whether box t of text on a side (bottom or not) runs into part p: its
// courtyard, but for part q's own, or its openings.
static int part_in_way(const struct pcb *b, size_t q, int bottom,
		       const double t[4], size_t p)
{
	const struct pcb_part *o = &b->part[p];
	double oc[4];
	double g[4];

	if (!o->placed || !o->fp) {
		return 0;
	}
	pcb_court(o, oc);
	if (p != q && o->bottom == bottom && pcb_court_meets_box(o, t, 0)) {
		return 1;
	}
	// The openings of a part far from the box are no matter.
	g[0] = oc[0] - NEAR_PADS;
	g[1] = oc[1] - NEAR_PADS;
	g[2] = oc[2] + NEAR_PADS;
	g[3] = oc[3] + NEAR_PADS;
	for (size_t k = 0; overlap(t, g) && k < o->fp->npad; k++) {
		struct pcb_end at = { p, k };

		if (pcb_opening(b, at, bottom, oc) && overlap(t, oc)) {
			return 1;
		}
	}
	return 0;
}

// Whether a box of text on a side (bottom or not) is clear: of the
// openings, the courtyards of the parts of its side but part q (its
// own; b->npart for none), the boxes of text of its side placed (done),
// and inside the board by the edge rule.
static int text_clear(const struct pcb *b, size_t q, int bottom,
		      const double t[4], const struct texts *done)
{
	if (off_board(b, t)) {
		return 0;
	}
	for (size_t i = 0; i < done->n; i++) {
		if (done->side[i] == bottom && overlap(t, done->box[i])) {
			return 0;
		}
	}
	for (size_t p = 0; p < b->npart; p++) {
		if (part_in_way(b, q, bottom, t, p)) {
			return 0;
		}
	}
	return 1;
}

// The strokes of a silkscreen under way.
struct strokes {
	struct pcb_stroke *s;
	size_t n;
};

static void stroke(struct strokes *ss, struct pcb_stroke st)
{
	ss->s = pcb_grow(ss->s, ss->n, sizeof *ss->s);
	ss->s[ss->n++] = st;
}

// The ref statement of the part of the name, or NULL: its own, else
// that of its narrowest group (a word that names a part is no group).
static const struct pcb_stmt *ref_of(const struct pcb *b, const char *name)
{
	const struct pcb_stmt *group = NULL;
	size_t most = 0;

	for (size_t i = 0; i < b->nstmt; i++) {
		const struct pcb_stmt *st = &b->stmt[i];
		size_t n = 0;

		if (strcmp(st->w[0], "ref") != 0) {
			continue;
		}
		if (!strcmp(st->w[1], name)) {
			return st;
		}
		n = strlen(st->w[1]);
		if (n > most && of_group(name, st->w[1]) &&
		    part_named(b, st->w[1]) < 0) {
			group = st;
			most = n;
		}
	}
	return group;
}

// The height of the designator of a ref statement: its size, or else
// rule refsize's.
static double ref_size(const struct pcb *b, const struct pcb_stmt *rs)
{
	for (int k = 3; k + 1 < rs->n; k++) {
		if (!strcmp(rs->w[k], "size")) {
			return strtod(rs->w[k + 1], NULL);
		}
	}
	return b->refsize;
}

// Whether a ref statement turns its designator.
static int ref_turned(const struct pcb_stmt *rs)
{
	for (int k = 3; k < rs->n; k++) {
		if (!strcmp(rs->w[k], "rot")) {
			return 1;
		}
	}
	return 0;
}

// Where a ref statement aligns its designator: 0 at the start of its
// side, 1 in the middle, 2 at the end.
static int ref_align(const struct pcb_stmt *rs)
{
	const char *al = rs->n > 3 ? rs->w[3] : "";

	if (!strcmp(al, "start")) {
		return 0;
	}
	return !strcmp(al, "end") ? 2 : 1;
}

// The size of a box.
struct dims {
	double w, h;
};

// Of a box of length len along the side from lo to hi, where it starts:
// at the start (a 0), the end (a 2) or in the middle.
static double aligned(int a, double lo, double hi, double len)
{
	if (a == 0) {
		return lo;
	}
	return a == 2 ? hi - len : (lo + hi - len) / 2;
}

// The lower left corner of a designator's box, of size d, by the
// courtyard c: on the side sd, at the gap, from the start of the side
// (its left or top end), its middle or its end (a, as ref_align).
static void ref_at(const char *sd, int a, const double c[4], struct dims d,
		   double at[2])
{
	int across = !strcmp(sd, "above") || !strcmp(sd, "below");

	if (across) {
		at[0] = aligned(a, c[0], c[2], d.w);
		at[1] = !strcmp(sd, "above") ? c[3] + SILK_GAP :
					       c[1] - SILK_GAP - d.h;
	} else {
		at[0] = !strcmp(sd, "left") ? c[0] - SILK_GAP - d.w :
					      c[2] + SILK_GAP;
		at[1] = aligned(2 - a, c[1], c[3], d.h);
	}
}

enum {
	RULE_SIZES = 4, // The sizes a designator by rule tries, at most:
	// rule refsize, 0.8 at most, down by 0.1 to 0.5.
	RULE_GAPS = 9, // The gaps it tries: SILK_GAP, out by 0.1 mm.
	// The places at a size: 4 sides, 2 ways, each gap; at all sizes.
	SIZE_PLACES = 8 * RULE_GAPS,
	RULE_PLACES = SIZE_PLACES * RULE_SIZES,
	// The places a hint tries on a side: 2 ways, 3 alignments.
	SIDE_TRIES = 6
};

// The box of the text t at place q, of its capital height, turned or
// not.
static struct dims ref_dims(const char *t, const struct place *q)
{
	double h = q->size;
	double tw = stroke_width(t, h);
	double dn = stroke_descends(t) ? h / 3 : 0;
	struct dims d = { tw, h + dn };

	if (q->rot) {
		d.w = h + dn;
		d.h = tw;
	}
	return d;
}

// Sets the box of place q of the text t from its size and turn.
static void place_dims(struct place *q, const char *t)
{
	struct dims d = ref_dims(t, q);

	q->w = d.w;
	q->h = d.h;
}

// The places of a designator with no ref statement, in the order it
// takes them: from full size, top (rule refsize), down by 0.1 mm to no
// less than 0.5 mm, at each size on the long
// sides first, then on the short ones; on either of a pair, its text
// along the courtyard's long side (turned for a part taller than wide),
// then the other way, and so as near the courtyard as fits, centered on
// the side.  Returns their number.
static size_t ref_places(const struct pcb_part *p, const char *ref, double top,
			 struct place *o)
{
	double c[4];
	int tall = 0;
	int nz = 0;

	pcb_court(p, c);
	tall = c[3] - c[1] > c[2] - c[0];
	while (nz < RULE_SIZES && top - (SILK_STEP * nz) > REF_MIN - EPS) {
		nz++;
	}
	for (int k = 0; k < nz * SIZE_PLACES; k++) {
		struct place *q = &o[k];
		int side = k % 2;
		int r = (k / (2 * RULE_GAPS)) % 2;
		double gap = SILK_GAP + (SILK_STEP * ((k / 2) % RULE_GAPS));
		// Across the long axis (the long sides) or along it.
		int across = tall == ((k / (4 * RULE_GAPS)) % 2);

		int z = k / SIZE_PLACES;

		q->size = top - (SILK_STEP * z);
		q->rot = tall != r;
		place_dims(q, ref);
		if (across) {
			q->x = (c[0] + c[2] - q->w) / 2;
			q->y = side ? c[1] - gap - q->h : c[3] + gap;
		} else {
			q->y = (c[1] + c[3] - q->h) / 2;
			q->x = side ? c[2] + gap : c[0] - gap - q->w;
		}
	}
	return (size_t)nz * SIZE_PLACES;
}

// The box of a place, its pen round it.
static void place_box(const struct place *q, double t[4])
{
	double pen = STROKE_PEN * q->size;

	t[0] = q->x - pen;
	t[1] = q->y - pen;
	t[2] = q->x + q->w + pen;
	t[3] = q->y + q->h + pen;
}

// Writes the strokes of a text in its place: from the box's lower left,
// its baseline a descender up; turned, reading upward; on the bottom,
// read from below, mirrored about the box's middle; of the part, side
// and kind (ref) of pen.
static void text_strokes(struct strokes *ss, const struct pcb_stroke *pen,
			 const char *text, const struct place *at)
{
	double *sg = NULL;
	double dn = stroke_descends(text) ? at->size / 3 : 0;
	size_t ns = stroke_text(text, at->size, &sg);

	for (size_t k = 0; k < ns; k++) {
		struct pcb_stroke st = *pen;
		double xy[4];

		for (size_t e = 0; e < 4; e += 2) {
			double lx = sg[(4 * k) + e];
			double ly = sg[(4 * k) + e + 1] + dn;

			xy[e] = at->x + (at->rot ? at->w - ly : lx);
			xy[e + 1] = at->y + (at->rot ? lx : ly);
			if (pen->bottom) {
				xy[e] = (2 * at->x) + at->w - xy[e];
			}
		}
		st.w = STROKE_PEN * at->size;
		st.x0 = xy[0];
		st.y0 = xy[1];
		st.x1 = xy[2];
		st.y1 = xy[3];
		stroke(ss, st);
	}
	free(sg);
}

// The designator text of part q in its place, as text_strokes draws
// it: the baseline's left end a descender up from the box's lower left;
// turned, at its lower right, reading upward; on the bottom mirrored,
// from the right end of the box, or turned, from its lower left reading
// downward.
static struct pcb_text ref_text(const char *text, const struct place *at,
				size_t q, int bottom)
{
	double dn = stroke_descends(text) ? at->size / 3 : 0;
	struct pcb_text t = { q,	bottom, bottom, 0, text,
			      at->size, at->x,	at->y,	0 };

	if (!at->rot) {
		t.x = at->x + (bottom ? at->w : 0);
		t.y = at->y + dn;
	} else if (!bottom) {
		t.x = at->x + at->w - dn;
		t.angle = QUARTER;
	} else {
		t.x = at->x + dn;
		t.angle = -QUARTER;
	}
	return t;
}

// The words of a text statement: text TEXT at X Y [size H] [bottom];
// its place goes to at, its side to bottom, and its text to the caller
// to free.  Returns NULL if they are not so.
static char *free_text(const struct pcb_stmt *st, struct place *at, int *bottom)
{
	int k = st->n - 1;
	int a = 0;
	double v[3];
	char *t = NULL;

	*bottom = k >= 0 && !strcmp(st->w[k], "bottom");
	k -= *bottom;
	at->size = SILK_H;
	if (k >= 1 && !strcmp(st->w[k - 1], "size")) {
		if (!number(st->w[k], &v[2]) || !(v[2] > 0)) {
			return NULL;
		}
		at->size = v[2];
		k -= 2;
	}
	a = k - 2;
	if (a < 2 || strcmp(st->w[a], "at") != 0 ||
	    !number(st->w[a + 1], &v[0]) || !number(st->w[a + 2], &v[1])) {
		return NULL;
	}
	t = pcb_words(st->w + 1, a - 1);
	at->x = v[0];
	at->rot = 0;
	place_dims(at, t);
	at->y = v[1] - (stroke_descends(t) ? at->size / 3 : 0);
	return t;
}

// The silkscreen under way: of board b, the boxes of the designators
// placed, the place of each part's (at), whether it has one (has: 1, 2
// for one that found no room), and the strokes.
struct silk {
	const struct pcb *b;
	struct texts done;
	struct place *at;
	char *has;
	struct strokes out;
	struct pcb_text *ref;
	size_t nref;
};

// Takes the place at of a designator, of a side, among those done.
static void take_place(struct silk *sk, const struct place *at, int bottom)
{
	struct texts *d = &sk->done;

	place_box(at, d->box[d->n]);
	d->side[d->n++] = bottom;
}

// The place at, its size set, of the designator text of ref PART at DX
// DY [rot R] [size H] of THING: its middle at the point of THING's
// frame, turned with THING (mirrored too on the bottom, which keeps it
// reading upward); 0 if THING is no part placed, or the statement is of
// a group, not of the part named.
static int ref_framed(const struct pcb *b, const struct pcb_stmt *rs,
		      const char *name, const char *text, struct place *at)
{
	long t = part_named(b, rs->w[rs->n - 1]);
	long r = !strcmp(rs->w[5], "rot") ? strtol(rs->w[6], NULL, DECIMAL) : 0;
	struct pcb_pt c = { 0, 0 };

	if (t < 0 || !b->part[t].placed || strcmp(rs->w[1], name) != 0) {
		return 0;
	}
	c = pcb_part_pt(&b->part[t], strtod(rs->w[3], NULL),
			strtod(rs->w[4], NULL));
	at->rot = (int)(((b->part[t].rot + r) / QUARTER) % 2);
	place_dims(at, text);
	at->x = c.x - (at->w / 2);
	at->y = c.y - (at->h / 2);
	return 1;
}

// Places the designators that a ref statement says where; returns the
// number of the rest, in order.
static size_t refs_by_statement(struct silk *sk, size_t *order)
{
	const struct pcb *b = sk->b;
	size_t nrule = 0;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *p = &b->part[q];
		const char *ref = p->ref ? p->ref : "";
		const struct pcb_stmt *rs = ref_of(b, p->name);
		struct place *at = &sk->at[q];
		double c[4];
		double ra[2];

		if (!p->placed || !p->fp || !*ref) {
			continue;
		}
		if (!rs) {
			order[nrule++] = q;
			continue;
		}
		at->size = ref_size(b, rs);
		if (!strcmp(rs->w[2], "at")) {
			if (!ref_framed(b, rs, p->name, ref, at)) {
				order[nrule++] = q;
				continue;
			}
		} else {
			pcb_court(p, c);
			at->rot = ref_turned(rs);
			place_dims(at, ref);
			ref_at(rs->w[2], ref_align(rs), c,
			       (struct dims){ at->w, at->h }, ra);
			at->x = ra[0];
			at->y = ra[1];
		}
		take_place(sk, at, p->bottom);
		sk->has[q] = 1;
	}
	return nrule;
}

// Orders the nrule parts of order, whose designators go by rule, the
// most cramped first: by the places each has clear of all but the
// designators, room for each.
static void rank_by_room(const struct pcb *b, size_t *order, size_t nrule,
			 struct place *o)
{
	static const struct texts none = { NULL, NULL, NULL, 0 };
	size_t *room = pcb_alloc((b->npart + 1) * sizeof *room);

	for (size_t i = 0; i < nrule; i++) {
		const struct pcb_part *p = &b->part[order[i]];
		size_t np = ref_places(p, p->ref, b->refsize, o);

		room[order[i]] = 0;
		for (size_t k = 0; k < np; k++) {
			double t[4];

			place_box(&o[k], t);
			room[order[i]] += (size_t)text_clear(
				b, order[i], p->bottom, t, &none);
		}
	}
	for (size_t i = 1; i < nrule; i++) {
		for (size_t j = i; j > 0 && room[order[j]] < room[order[j - 1]];
		     j--) {
			size_t t = order[j];

			order[j] = order[j - 1];
			order[j - 1] = t;
		}
	}
	free(room);
}

// Places the designator of part q by rule: the first place clear of
// those done, or with none the first, which pcbcheck tells.
static void ref_by_rule(struct silk *sk, size_t q, struct place *o)
{
	const struct pcb_part *p = &sk->b->part[q];
	size_t np = ref_places(p, p->ref, sk->b->refsize, o);
	size_t pick = np;

	for (size_t k = 0; k < np; k++) {
		double t[4];

		place_box(&o[k], t);
		if (text_clear(sk->b, q, p->bottom, t, &sk->done)) {
			pick = k;
			break;
		}
	}
	sk->has[q] = pick == np ? 2 : 1;
	sk->at[q] = o[pick == np ? 0 : pick];
	take_place(sk, &sk->at[q], p->bottom);
}

// The strokes of the silkscreen lines of the footprint of part q.
static void fp_strokes(struct silk *sk, size_t q)
{
	const struct pcb_part *p = &sk->b->part[q];

	for (size_t i = 0; p->placed && p->fp && i < p->fp->nsilk; i++) {
		const struct fp_line *ln = &p->fp->silk[i];

		for (size_t j = 0; j + 1 < ln->n; j++) {
			const double *xy = ln->xy + (2 * j);
			struct pcb_pt a =
				fp_at(p, (struct pcb_pt){ xy[0], xy[1] });
			struct pcb_pt e =
				fp_at(p, (struct pcb_pt){ xy[2], xy[3] });
			struct pcb_stroke st = { ln->w,	     a.x + p->x,
						 a.y + p->y, e.x + p->x,
						 e.y + p->y, q,
						 0,	     p->bottom };

			stroke(&sk->out, st);
		}
	}
}

// The strokes of the text statements of the source, of no part.
static void free_texts(struct silk *sk)
{
	const struct pcb *b = sk->b;

	for (size_t i = 0; i < b->nstmt; i++) {
		struct place ta;
		int bottom = 0;
		char *t = NULL;

		if (strcmp(b->stmt[i].w[0], "text") != 0) {
			continue;
		}
		t = free_text(&b->stmt[i], &ta, &bottom);
		if (t) {
			struct pcb_stroke pen = { 0, 0,	    0,
						  0, 0,	    b->npart + i,
						  1, bottom };

			text_strokes(&sk->out, &pen, t, &ta);
			free(t);
		}
	}
}

struct pcb_strokes pcb_silk(const struct pcb *b)
{
	size_t nt = b->npart + b->nstmt + 1;
	double(*box)[4] = pcb_alloc(nt * sizeof *box);
	int *side = pcb_alloc(nt * sizeof *side);
	struct place *at = pcb_alloc((b->npart + 1) * sizeof *at);
	char *has = pcb_alloc(b->npart + 1);
	struct silk sk = {
		b, { box, side, NULL, 0 }, at, has, { NULL, 0 }, NULL, 0
	};
	struct place *o = pcb_alloc((size_t)RULE_PLACES * sizeof *o);
	size_t *order = pcb_alloc((b->npart + 1) * sizeof *order);
	size_t nrule = 0;
	struct pcb_strokes out = { NULL, 0, NULL, 0 };

	// A ref statement says where; those first take their places.
	nrule = refs_by_statement(&sk, order);
	// The rest by rule: the most cramped first, the places each has
	// clear of all but the designators counted, each taking its room.
	rank_by_room(b, order, nrule, o);
	for (size_t i = 0; i < nrule; i++) {
		ref_by_rule(&sk, order[i], o);
	}
	for (size_t q = 0; q < b->npart; q++) {
		fp_strokes(&sk, q);
		if (sk.has[q]) {
			struct pcb_stroke pen = {
				0, 0, 0, 0, 0, q, sk.has[q], b->part[q].bottom
			};

			text_strokes(&sk.out, &pen, b->part[q].ref, &sk.at[q]);
			sk.ref = pcb_grow(sk.ref, sk.nref, sizeof *sk.ref);
			sk.ref[sk.nref] = ref_text(b->part[q].ref, &sk.at[q], q,
						   b->part[q].bottom);
			sk.ref[sk.nref++].shrunk = sk.at[q].size <
							   b->refsize - EPS &&
						   !ref_of(b, b->part[q].name);
		}
	}
	free_texts(&sk);
	free((void *)box);
	free(side);
	free(at);
	free(o);
	free(order);
	free(has);
	out.s = sk.out.s;
	out.n = sk.out.n;
	out.t = sk.ref;
	out.nt = sk.nref;
	return out;
}

int pcb_ref_box(const struct pcb_strokes *ss, size_t q, double box[4])
{
	int any = 0;

	for (size_t i = 0; i < ss->n; i++) {
		const struct pcb_stroke *s = &ss->s[i];
		double h = s->w / 2;

		if (s->part != q || !s->ref) {
			continue;
		}
		if (!any) {
			box[0] = box[1] = FAR;
			box[2] = box[3] = -FAR;
		}
		any = 1;
		box[0] = fmin(box[0], fmin(s->x0, s->x1) - h);
		box[1] = fmin(box[1], fmin(s->y0, s->y1) - h);
		box[2] = fmax(box[2], fmax(s->x0, s->x1) + h);
		box[3] = fmax(box[3], fmax(s->y0, s->y1) + h);
	}
	return any;
}

static const char *const sides[] = { "above", "below", "left", "right" };

// The boxes of the designators among the strokes but part q's, to be
// freed (free_done).
static struct texts others_done(const struct pcb *b,
				const struct pcb_strokes *ss, size_t q)
{
	struct texts done = { NULL, NULL, NULL, 0 };

	done.box = pcb_alloc((b->npart + 1) * sizeof *done.box);
	done.side = pcb_alloc((b->npart + 1) * sizeof *done.side);
	done.owner = pcb_alloc((b->npart + 1) * sizeof *done.owner);
	for (size_t o = 0; o < b->npart; o++) {
		if (o != q && pcb_ref_box(ss, o, done.box[done.n])) {
			done.side[done.n] = b->part[o].bottom;
			done.owner[done.n++] = o;
		}
	}
	return done;
}

static void free_done(struct texts *done)
{
	free((void *)done->box);
	free(done->side);
	free(done->owner);
}

enum {
	WAY_NAMES = 2, // The things in the way a full-size hint names,
	WAY_LEN = 160 // and room for them.
};

// What is in the way of a box of text: how many things, and the names
// of the first WAY_NAMES.
struct way {
	int n;
	char names[WAY_LEN];
};

static void way_add(struct way *w, const char *what, const char *of,
		    const char *pad)
{
	size_t k = strlen(w->names);

	if (w->n < WAY_NAMES) {
		(void)snprintf(w->names + k, sizeof w->names - k, "%s%s%s%s%s",
			       w->n ? " and " : "", what, of, *pad ? "." : "",
			       pad);
	}
	w->n++;
}

// The things in the way of box t of text of part q (text_need): the
// board edge, the designators and courtyards of its side, the openings.
static struct way way_of(const struct pcb *b, size_t q, const double t[4],
			 const struct texts *done)
{
	int bottom = b->part[q].bottom;
	struct way w = { 0, "" };

	if (off_board(b, t)) {
		way_add(&w, "the board edge", "", "");
	}
	for (size_t i = 0; i < done->n; i++) {
		if (done->side[i] == bottom && overlap(t, done->box[i])) {
			way_add(&w, "the designator of ",
				pcb_ref(&b->part[done->owner[i]]), "");
		}
	}
	for (size_t p = 0; p < b->npart; p++) {
		const struct pcb_part *o = &b->part[p];
		double r[4];

		if (!o->placed || !o->fp) {
			continue;
		}
		if (p != q && o->bottom == bottom &&
		    pcb_court_meets_box(o, t, 0)) {
			way_add(&w, "the courtyard of ", pcb_ref(o), "");
		}
		for (size_t k = 0; k < o->fp->npad; k++) {
			struct pcb_end at = { p, k };

			if (pcb_opening(b, at, bottom, r) && overlap(t, r)) {
				way_add(&w, "the mask opening of ", pcb_ref(o),
					o->fp->pad[k].name);
			}
		}
	}
	return w;
}

// The place at full size (rule refsize) of the designator of part q by
// its courtyard c on side sd, aligned a (ref_align), turned or not, as
// a box.
static void full_box(const struct pcb *b, const struct pcb_part *p,
		     const double c[4], int sd, int a, int rot, double t[4])
{
	struct place pl = { 0, 0, 0, 0, b->refsize, rot };
	double at[2];

	place_dims(&pl, p->ref);
	ref_at(sides[sd], a, c, (struct dims){ pl.w, pl.h }, at);
	pl.x = at[0];
	pl.y = at[1];
	place_box(&pl, t);
}

// Of the places of side sd at full size (3 alignments, 2 turns), the
// one least in the way: its way, alignment and turn.
static struct way side_best(const struct pcb *b, size_t q, int sd,
			    const struct texts *done, int *ba, int *br)
{
	static const int am[] = { 1, 0, 2 };
	const struct pcb_part *p = &b->part[q];
	struct way best = { -1, "" };
	double c[4];

	pcb_court(p, c);
	for (int i = 0; i < SIDE_TRIES && best.n != 0; i++) {
		double t[4];
		struct way w = { 0, "" };

		full_box(b, p, c, sd, am[i % 3], i / 3, t);
		w = way_of(b, q, t, done);
		if (best.n < 0 || w.n < best.n) {
			best = w;
			*ba = am[i % 3];
			*br = i / 3;
		}
	}
	return best;
}

void pcb_ref_hint(const struct pcb *b, const struct pcb_strokes *ss, size_t q,
		  char *buf, size_t len)
{
	static const char *const aligns[] = { " start", "", " end" };
	const struct pcb_part *p = &b->part[q];
	struct texts done = others_done(b, ss, q);
	struct place pl = { 0, 0, 0, 0, b->refsize, 0 };
	struct way w[4];
	int ba[4] = { 1, 1, 1, 1 };
	int br[4] = { 0, 0, 0, 0 };
	int first = 0;
	int second = -1;
	int k = 0;

	for (int sd = 0; sd < 4; sd++) {
		w[sd] = side_best(b, q, sd, &done, &ba[sd], &br[sd]);
		if (w[sd].n < w[first].n) {
			first = sd;
		}
	}
	free_done(&done);
	if (w[first].n == 0) {
		(void)snprintf(buf, len, "; try: ref %s %s%s%s", p->name,
			       sides[first], aligns[ba[first]],
			       br[first] ? " rot 90" : "");
		return;
	}
	for (int sd = 0; sd < 4; sd++) {
		if (sd != first && (second < 0 || w[sd].n < w[second].n)) {
			second = sd;
		}
	}
	place_dims(&pl, p->ref);
	k = snprintf(buf, len,
		     "; %s needs %.2f x %.2f mm; %s it is taken by %s", p->ref,
		     pl.w, pl.h, sides[first], w[first].names);
	k = k < 0 || (size_t)k >= len ? (int)len - 1 : k;
	(void)snprintf(buf + k, len - (size_t)k, "; %s by %s", sides[second],
		       w[second].names);
}

// Appends t to s at *k.
static void append(char *s, size_t *k, const char *t)
{
	size_t m = strlen(t);

	memcpy(s + *k, t, m + 1);
	*k += m;
}

char *pcb_by(const struct pcb *b, size_t k, const struct pcb_stmt *st)
{
	char *w = pcb_words(st->w, st->n);
	char *s = NULL;
	size_t len = strlen(w) + BY_SPARE;
	size_t at = 0;
	const struct fp *f = b->part[k].fp;

	for (size_t p = 0; f && p < f->npad; p++) {
		int n = pcb_net_of(b, k, p);

		len += strlen(f->pad[p].name) +
		       strlen(n >= 0 ? b->net[n].name : "-") + 2;
	}
	s = pcb_alloc(len);
	append(s, &at, "nets");
	for (size_t p = 0; f && p < f->npad; p++) {
		int n = pcb_net_of(b, k, p);

		append(s, &at, " ");
		append(s, &at, f->pad[p].name);
		append(s, &at, " ");
		append(s, &at, n >= 0 ? b->net[n].name : "-");
	}
	append(s, &at, " by ");
	append(s, &at, w);
	free(w);
	return s;
}
