// SPDX-License-Identifier: GPL-3.0-only
// schsrc.c -- Read a schematic source and the symbols of its library
// Copyright (c) 2026 Jakob Kastelic

// See sch(5) for the source and schsym(5) for the symbols.  Every error
// is fatal and names the file and the line.

#include "schsrc.h"
#include "stroke.h"
#include <ctype.h>
#include <dirent.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BIG 1e9 // Beyond any page, in grid units.
#define EMPTY_BOX 1e300 // The corners of a box of nothing yet.
enum {
	LINE = 4096,
	WORDS = 256,
	WHERE_SPARE = 64, // Room in where beyond a line, for the file.
	FIELDS = 8, // The most fields of a title block.
	DECIMAL = 10,
	INT_MOST = 100000, // The most size of a whole number of a source.
	NAME_LEN = 256, // Room for the name of a file of the library.
	PIN_WORDS = 5, // The words of pin NAME X Y DIR and box X0 Y0 X1 Y1.
	DRAW_KINDS = 6, // The kinds of drawing records.
	KIND_LEN = 64, // Room for the kind of a clear record.
	CLEARS = 4, // The kinds of clear records.
	TRACE_LEN = 256, // Room for the trace of a placement.
	RIGHT_ANGLE = 90, // A turn, in degrees.
	WIRE_WORDS = 5, // The words of wire PIN to PIN WAY.
	DEPTH_NONE = 1073741824, // Deeper than any port.
	PAGE_REFS = 100, // The designators of a prefix a page,
	WIDE_REFS = 1000, // and in a file with a page of more parts of one.
	REF_NUMBER_LEN = 16 // Room for the number of a designator.
};

void *sch_alloc(size_t n)
{
	void *p = calloc(1, n ? n : 1);

	if (!p) {
		sch_die("out of memory");
	}
	return p;
}

static void *grow(void *p, size_t n, size_t size)
{
	void *q = realloc(p, (n + 1) * size);

	if (!q) {
		sch_die("out of memory");
	}
	memset((char *)q + (n * size), 0, size);
	return q;
}

char *sch_strdup(const char *s)
{
	size_t n = strlen(s) + 1;
	char *d = sch_alloc(n);

	memcpy(d, s, n);
	return d;
}

void sch_warn(const char *fmt, ...)
{
	va_list ap;

	(void)fflush(stdout);
	va_start(ap, fmt);
	(void)vfprintf(stderr, fmt, ap);
	va_end(ap);
	(void)fputc('\n', stderr);
}

// Splits the line into words at blanks; a # outside a word starts a
// comment.  Returns the number of words.
static int split(char *s, char **w)
{
	int n = 0;

	for (;;) {
		while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') {
			s++;
		}
		if (!*s || *s == '#') {
			return n;
		}
		if (n == WORDS) {
			return -1;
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

// Joins the n words w with one blank between them.
static char *join(char **w, int n)
{
	size_t len = 1;
	char *s = NULL;

	for (int i = 0; i < n; i++) {
		len += strlen(w[i]) + 1;
	}
	s = sch_alloc(len);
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

static int integer(const char *s, int *v)
{
	char *end = NULL;
	long x = strtol(s, &end, DECIMAL);

	if (end == s || *end || x < -INT_MOST || x > INT_MOST) {
		return 0;
	}
	*v = (int)x;
	return 1;
}

char *sch_default_lib(const char *argv0)
{
	const char *slash = strrchr(argv0, '/');
	const char *tail = "/../lib/symbols";
	size_t n = slash ? (size_t)(slash - argv0) : 1;
	size_t m = strlen(tail) + 1;
	char *s = sch_alloc(n + m);

	memcpy(s, slash ? argv0 : ".", n);
	memcpy(s + n, tail, m);
	return s;
}

char *sch_sheet_path(const struct sch *s)
{
	static const char sheets[] = "/../sheets";
	char name[NAME_LEN];
	char **dirs = (char **)sch_alloc((s->nlib + 1) * sizeof *dirs);
	char *p = NULL;
	int len = snprintf(name, sizeof name, "%s.sheet", s->sheet);

	if (len < 0 || (size_t)len >= sizeof name) {
		sch_die("%s: the name of the sheet is too long", s->sheet);
	}
	for (size_t i = 0; i < s->nlib; i++) {
		size_t room = strlen(s->lib[i]) + sizeof(sheets);

		dirs[i] = sch_alloc(room);
		(void)snprintf(dirs[i], room, "%s%s", s->lib[i], sheets);
	}
	p = sch_find(dirs, s->nlib, name);
	for (size_t i = 0; i < s->nlib; i++) {
		free(dirs[i]);
	}
	free((void *)dirs);
	return p;
}

char *sch_find(char **lib, size_t nlib, const char *name)
{
	for (size_t i = 0; i < nlib; i++) {
		size_t room = strlen(lib[i]) + strlen(name) + 2;
		char *p = sch_alloc(room);
		FILE *f = NULL;

		(void)snprintf(p, room, "%s/%s", lib[i], name);
		f = fopen(p, "r");
		if (f) {
			(void)fclose(f);
			return p;
		}
		free(p);
	}
	return NULL;
}

static int side_of(const char *s)
{
	static const char *const sides[] = { "right", "above", "left",
					     "below" };

	for (int i = 0; i < 4; i++) {
		if (strcmp(s, sides[i]) == 0) {
			return i;
		}
	}
	return -1;
}

static int dir_of(const char *s)
{
	static const char *const dirs[] = { "r", "u", "l", "d" };

	for (int i = 0; i < 4; i++) {
		if (strcmp(s, dirs[i]) == 0) {
			return i;
		}
	}
	return -1;
}

// A page being read: the library; the page; its pins and the first
// pin of each part; which parts are placed, which beside another, and
// which a fault keeps from being placed; the pin each part hangs from
// (or -1) and how far along that pin's lead it hangs; the place of each
// part; the aliases and the statements for later; the page and groups
// open (outputs.ch1), their depth, the line and where it is; the faults
// told so far; and the traces of -v, kept until the designators are
// known: the part and what placed it.  The parts are placed a block at
// a time (place_all): block is the unit being laid out, or -1 for all;
// laid tells the parts that have a place in their block, and seed, of
// the root of each unit, the part its block was started by, or -1.
struct reader {
	struct sch_lib *lib;
	struct sch *s;
	struct pinrec *pins;
	size_t npins;
	size_t *base;
	int *placed;
	int *besides;
	int *dead;
	long *anchor_of;
	int *along_of;
	struct place *places;
	size_t *unit; // The unit of each part (union-find), see units.
	long block;
	int *laid;
	long *seed;
	struct alias *aliases;
	size_t naliases;
	struct later *laters;
	size_t nlaters;
	char group_path[LINE];
	int depth;
	int line_no;
	char where[LINE + WHERE_SPARE];
	int faults;
	size_t *trace_part;
	size_t ntraces;
	char **trace_text;
	int *trace_at; // Whether the trace tells where the part stands.
	// The parts of each prefix of the page of the file being read
	// over, and whether some page holds more of one than two digits
	// number.
	char **count_prefix;
	int *count;
	size_t ncount;
	int wide;
};

// Reads the shape NAME.sym: its records (schsym(5)), a line each, or
// more where a line ends in a backslash.
// A line of a file of the library: its path and its number.
struct lib_line {
	const char *path;
	size_t ln;
};

// A symbol being read: its shape, its file and line, and the width of
// its lines so far.
struct sym_read {
	struct sch_shape *s;
	const char *path;
	size_t ln;
	double width;
};

// The record pin NAME X Y DIR of a symbol.
static void sym_pin(struct sym_read *sr, char **w)
{
	struct sch_shape *s = sr->s;
	struct sch_pin p;

	p.name = sch_strdup(w[1]);
	p.dir = dir_of(w[4]);
	if (!integer(w[2], &p.x) || !integer(w[3], &p.y) || p.dir < 0) {
		sch_die("%s:%zu: bad pin", sr->path, sr->ln);
	}
	s->pin = grow(s->pin, s->npin, sizeof *s->pin);
	s->pin[s->npin++] = p;
}

// The record flip PIN PIN of a symbol: the two pins that trade places.
static void sym_flip(struct sym_read *sr, char **w)
{
	struct sch_shape *s = sr->s;

	for (int m = 0; m < 2; m++) {
		for (size_t i = 0; i < s->npin; i++) {
			if (!strcmp(s->pin[i].name, w[m + 1])) {
				s->flip[m] = (int)i;
			}
		}
		if (s->flip[m] < 0) {
			sch_die("%s:%zu: flip of no pin %s", sr->path, sr->ln,
				w[m + 1]);
		}
	}
}

// A drawing record of a symbol, its kind the word k of the n words w,
// drawn when when says (0 always, 1 flipped, 2 plain).
static void sym_draw(struct sym_read *sr, char **w, int n, const int kw[2])
{
	static const char *const kinds[] = { "line",  "loop",	"fill",
					     "blank", "circle", "disk" };
	struct sch_shape *s = sr->s;
	int k = kw[0];
	struct sch_draw d = { -1, kw[1], sr->width, NULL, 0 };

	for (int i = 0; i < DRAW_KINDS; i++) {
		d.kind = !strcmp(w[k], kinds[i]) ? i : d.kind;
	}
	d.n = (size_t)(n - k - 1);
	if (d.kind < 0 || (d.kind >= SCH_CIRCLE && d.n != 3) ||
	    (d.kind >= 0 && d.kind < SCH_CIRCLE && (d.n < 4 || d.n % 2))) {
		sch_die("%s:%zu: bad record %s", sr->path, sr->ln, w[k]);
	}
	d.xy = sch_alloc(d.n * sizeof *d.xy);
	for (size_t i = 0; i < d.n; i++) {
		d.xy[i] = strtod(w[k + 1 + (int)i], NULL);
	}
	s->draw = grow(s->draw, s->ndraw, sizeof *s->draw);
	s->draw[s->ndraw++] = d;
}

// A record of a symbol of n words w.
static void sym_record(struct sym_read *sr, char **w, int n)
{
	struct sch_shape *s = sr->s;
	int kw[2] = { 0, 0 };

	if (!strcmp(w[0], "flip") && n > 3) {
		kw[0] = 1;
		kw[1] = 1;
	} else if (!strcmp(w[0], "plain") && n > 1) {
		kw[0] = 1;
		kw[1] = 2;
	}
	if (strcmp(w[0], "pin") == 0 && n == PIN_WORDS) {
		sym_pin(sr, w);
	} else if (strcmp(w[0], "box") == 0 && n == PIN_WORDS) {
		for (int i = 0; i < 4; i++) {
			s->box[i] = strtod(w[i + 1], NULL);
		}
	} else if (strcmp(w[0], "prefix") == 0 && n == 2) {
		free(s->prefix);
		s->prefix = sch_strdup(w[1]);
	} else if (strcmp(w[0], "side") == 0 && n == 2) {
		s->side = side_of(w[1]);
		if (s->side < 0) {
			sch_die("%s:%zu: bad side", sr->path, sr->ln);
		}
	} else if (strcmp(w[0], "swap") == 0 && n >= 3) {
		s->swap = join(w + 1, n - 1);
	} else if (strcmp(w[0], "flip") == 0 && n == 3) {
		sym_flip(sr, w);
	} else if (strcmp(w[0], "flag") == 0 && n == 2) {
		s->flag = sch_strdup(w[1]);
	} else if (strcmp(w[0], "numbers") == 0 && n == 1) {
		s->numbers = 1;
	} else if (strcmp(w[0], "names") == 0 && n == 1) {
		s->names = 1;
	} else if (strcmp(w[0], "board") == 0 && n == 2 &&
		   strcmp(w[1], "no") == 0) {
		s->offboard = 1;
	} else if (strcmp(w[0], "drawing") == 0 && n == 1) {
		s->drawing = 1;
	} else if (strcmp(w[0], "width") == 0 && n == 2) {
		sr->width = strtod(w[1], NULL);
	} else {
		sym_draw(sr, w, n, kw);
	}
}

// Reads a line of a symbol into buf, of room n, from f, with the lines
// that a backslash at the end goes on to; *ln counts them.  Returns 0 at
// the end.
static int sym_line(char *buf, size_t n, FILE *f, size_t *ln)
{
	size_t len = 0;

	if (!fgets(buf, (int)n, f)) {
		return 0;
	}
	len = strlen(buf);
	(*ln)++;
	// A line that ends in a backslash goes on on the next.
	while (len >= 2 && buf[len - 2] == '\\' && buf[len - 1] == '\n' &&
	       len < n - 1 && fgets(buf + len - 2, (int)(n - len + 2), f)) {
		(*ln)++;
		len = strlen(buf);
	}
	return 1;
}

static struct sch_shape *shape(struct reader *rd, char **lib, size_t nlib,
			       const char *name, const char *where)
{
	char buf[LINE];
	char *w[WORDS];
	char *path = NULL;
	char *file = NULL;
	size_t room = strlen(name) + sizeof(".sym");
	struct sym_read sr = { NULL, NULL, 0, SCH_LW };
	FILE *f = NULL;

	for (size_t i = 0; i < rd->lib->nshape; i++) {
		if (strcmp(rd->lib->shape[i]->name, name) == 0) {
			return rd->lib->shape[i];
		}
	}
	file = sch_alloc(room);
	(void)snprintf(file, room, "%s.sym", name);
	path = sch_find(lib, nlib, file);
	if (!path) {
		sch_die("%s: no symbol %s in the library", where, name);
	}
	f = fopen(path, "r");
	if (!f) {
		sch_die("%s: cannot read", path);
	}
	sr.path = path;
	sr.s = sch_alloc(sizeof *sr.s);
	sr.s->name = sch_strdup(name);
	sr.s->prefix = sch_strdup("X");
	sr.s->side = 0;
	sr.s->flip[0] = sr.s->flip[1] = -1;
	while (sym_line(buf, sizeof buf, f, &sr.ln)) {
		int n = split(buf, w);

		if (n >= 1 && w[0][0] != '#') {
			sym_record(&sr, w, n);
		}
	}
	(void)fclose(f);
	if (sr.s->flag ? sr.s->npin != 1 : sr.s->drawing && sr.s->npin != 1) {
		sch_die("%s: a flag or a drawing has one pin", path);
	}
	free(path);
	free(file);
	rd->lib->shape = (struct sch_shape **)grow((void *)rd->lib->shape,
						   rd->lib->nshape,
						   sizeof *rd->lib->shape);
	rd->lib->shape[rd->lib->nshape++] = sr.s;
	return sr.s;
}

// Reads the device NAME: a pin table if the library has a file of that
// name, else the generic shape NAME.sym.
// A record of the pin table of device d at the line ln of path.
static void table_record(struct reader *rd, struct sch_device *d,
			 const struct lib_line *at, char **w, int n)
{
	char **lib = rd->s->lib;
	size_t nlib = rd->s->nlib;

	if (strcmp(w[0], "shape") == 0 && n == 2 && !d->shape) {
		d->shape = shape(rd, lib, nlib, w[1], at->path);
		d->pnum = (char **)sch_alloc(d->shape->npin * sizeof *d->pnum);
	} else if (strcmp(w[0], "prefix") == 0 && n == 2) {
		d->prefix = sch_strdup(w[1]);
	} else if (strcmp(w[0], "pin") == 0 && n == 3 && d->shape) {
		size_t i = 0;

		while (i < d->shape->npin &&
		       strcmp(d->shape->pin[i].name, w[1]) != 0) {
			i++;
		}
		if (i == d->shape->npin) {
			sch_die("%s:%zu: shape %s has no pin %s", at->path,
				at->ln, d->shape->name, w[1]);
		}
		d->pnum[i] = sch_strdup(w[2]);
	} else if (strcmp(w[0], "nc") == 0 && n >= 2) {
		d->nc = join(w + 1, n - 1);
	} else {
		sch_die("%s:%zu: bad record", at->path, at->ln);
	}
}

// Reads the pin table of device d at path.
static void read_table(struct reader *rd, struct sch_device *d,
		       const char *path)
{
	char buf[LINE];
	char *w[WORDS];
	struct lib_line at = { path, 0 };
	FILE *f = fopen(path, "r");

	if (!f) {
		sch_die("%s: cannot read", path);
	}
	while (fgets(buf, sizeof buf, f)) {
		int n = split(buf, w);

		at.ln++;
		if (n) {
			table_record(rd, d, &at, w, n);
		}
	}
	(void)fclose(f);
	if (!d->shape) {
		sch_die("%s: no shape record", path);
	}
	for (size_t i = 0; i < d->shape->npin; i++) {
		if (!d->pnum[i]) {
			sch_die("%s: no number for pin %s", path,
				d->shape->pin[i].name);
		}
	}
	if (!d->prefix) {
		d->prefix = d->shape->prefix;
	}
}

static struct sch_device *device(struct reader *rd, char **lib, size_t nlib,
				 const char *name, const char *where)
{
	char *path = NULL;
	struct sch_device *d = NULL;

	for (size_t i = 0; i < rd->lib->ndev; i++) {
		if (strcmp(rd->lib->dev[i]->name, name) == 0) {
			return rd->lib->dev[i];
		}
	}
	d = sch_alloc(sizeof *d);
	d->name = sch_strdup(name);
	path = sch_find(lib, nlib, name);
	if (!path) {
		d->shape = shape(rd, lib, nlib, name, where);
		d->prefix = d->shape->prefix;
		d->pnum = (char **)sch_alloc(d->shape->npin * sizeof *d->pnum);
		for (size_t i = 0; i < d->shape->npin; i++) {
			d->pnum[i] = d->shape->pin[i].name;
		}
	} else {
		read_table(rd, d, path);
		free(path);
	}
	rd->lib->dev = (struct sch_device **)grow(
		(void *)rd->lib->dev, rd->lib->ndev, sizeof *rd->lib->dev);
	rd->lib->dev[rd->lib->ndev++] = d;
	return d;
}

const char *sch_pnum(const struct sch_device *d, size_t p)
{
	return d->pnum[p];
}

struct sch_at sch_pin_at(const struct sch_part *q, size_t p)
{
	struct sch_at at = { 0, 0, 0 };
	const struct sch_shape *sh = q->dev->shape;
	const struct sch_pin *pin = NULL;
	int px = 0;
	int py = 0;
	int d = 0;

	if (q->flip && sh->flip[0] >= 0) {
		if ((int)p == sh->flip[0]) {
			p = (size_t)sh->flip[1];
		} else if ((int)p == sh->flip[1]) {
			p = (size_t)sh->flip[0];
		}
	}
	pin = &sh->pin[p];
	px = pin->x;
	py = pin->y;
	d = pin->dir;
	if (q->mirror) {
		px = -px;
		if (d == SCH_R) {
			d = SCH_L;
		} else if (d == SCH_L) {
			d = SCH_R;
		}
	}
	for (int i = 0; i < q->rot; i++) {
		int t = px;

		px = -py;
		py = t;
		d = (d + 1) % 4;
	}
	at.x = q->x + px;
	at.y = q->y + py;
	at.dir = d;
	return at;
}

void sch_box(const struct sch_part *q, double b[4])
{
	const double *s = q->dev->shape->box;
	const double x[4] = { s[0], s[2], s[2], s[0] };
	const double y[4] = { s[1], s[1], s[3], s[3] };

	b[0] = b[1] = BIG;
	b[2] = b[3] = -BIG;
	for (int i = 0; i < 4; i++) {
		double px = q->mirror ? -x[i] : x[i];
		double py = y[i];

		for (int k = 0; k < q->rot; k++) {
			double t = px;

			px = -py;
			py = t;
		}
		px += q->x;
		py += q->y;
		b[0] = px < b[0] ? px : b[0];
		b[1] = py < b[1] ? py : b[1];
		b[2] = px > b[2] ? px : b[2];
		b[3] = py > b[3] ? py : b[3];
	}
}

double sch_text_width(const char *s, double size)
{
	return stroke_width(s, size);
}

struct sch_dims sch_label_size(const struct sch_part *q)
{
	int lines = 1;
	double v = 0;
	struct sch_dims d = { 0, 0 };
	double *w = &d.w;

	*w = sch_text_width(q->dev->prefix, SCH_TEXT) +
	     sch_text_width(q->ref ? q->ref + strlen(q->dev->prefix) : "400",
			    SCH_TEXT);
	if ((q->value || q->rating) && !q->novalue) {
		v = (q->value ? sch_text_width(q->value, SCH_TEXT) : 0) +
		    (q->rating ? sch_text_width(q->rating, SCH_TEXT) + 2 : 0);
		lines = 2;
	}
	*w = *w > v ? *w : v;
	d.h = SCH_DESCENT + SCH_TEXT + ((lines - 1) * SCH_LEAD);
	return d;
}

// The statements are read first and carried out after: names are
// looked up once all are known, and the parts are placed in the order
// their anchors allow, not the order they were written.
enum { ROOT, FROM, BESIDE, OF, BETWEEN, BOTTOM }; // How a part is placed.
enum { FLAT = 1, UPRIGHT }; // How a part of two pins is said to lie.

struct place {
	int kind, dir, line;
	int lie; // FLAT or UPRIGHT if its statement says so, else 0.
	char *by; // The pin of the part said to join by, or NULL,
	size_t bypin; // and its index.
	int near; // Whether it hangs right at its pin, said near.
	char *ref[2], *scope;
	size_t pid[2], part; // The pins or the part it is placed against.
	char *group; // Or the group, as its path and a dot ("ch1.").
};

// A pin: the root of its net (union-find), how far along its lead its
// branches reach, whether its line goes on (series: a part placed from
// it continues it), and its flag.  The pins a
// statement joins (a placement, a wire, a flag to its pin) are a set
// of their own within the net (set, union-find), which flags of one
// name join to others; at the root of each, the group of its pins
// without a flag, or -1, and whether a pin with a flag has joined it.
struct pinrec {
	size_t part, pin, up, set;
	int rest, rflag;
	int led; // Whether its part was placed by it: joined to another's.
	int reach, series, used, line;
	struct sch_shape *flag;
	const char *global; // The global name the pin is on, if any.
	long flagpart; // The part that draws the flag, or -1.
};

struct alias {
	char *name, *ref, *scope; // The full name, what it stands for.
	int depth, line;
	long pid; // The pin, once known, or -1.
};

// A statement to be carried out once the names are known: a wire, a
// flag.
struct later {
	int kind, side, line;
	char *ref[2], *scope, *name;
	long pid; // Of a class, its pin once known, or -1.
};

enum { WIRE, FLAG, NC, CLASS, ABOUT, BADGE };

static const int way_dx[4] = { 1, 0, -1, 0 };
static const int way_dy[4] = { 0, 1, 0, -1 };
static const char *const way_name[4] = { "right", "up", "left", "down" };

// Tells a fault of the source and goes on, counted in n.
#define FLAG_PAD 0.6 // A flag's label beyond its text, in grid units,
#define FLAG_OUT 0.4 // and how far it stands out from the pin.
#define LABEL_GAP_X 0.3 // From a body to its label beside it,
#define LABEL_GAP_Y 0.4 // and above or below it.
#define EXIT_ROOM 0.5 // Round the first step out of a pin, in grid units.
#define CLEAR_PAD 0.5 // How far apart bodies keep,
#define UNIT_ROOM 3.0 // and those of two units more, in grid units.
#define SCALE_MIN 0.1 // The least scale of a page, past it,
#define SCALE_MAX 10.0 // and the most.

#define fault(n, ...) (sch_warn(__VA_ARGS__), (n)++)

// Room: from a pin to what continues it (FIRST) or to its first branch
// (HANG), and the least from a branch to the next or to what continues
// past them (STEP); the labels widen it.  FAR is as far as a part is
// pushed to find room.
enum { FIRST = 2, HANG = 3, STEP = 2, BESIDE_OFF = 3, OF_GAP = 2, FAR = 80 };
enum { PAIR_GAP = 2 }; // Between parts in parallel, in grid units.
// The gap out from the line of two pins past which a thing is not one
// that stands between them, in grid units.
enum { BETWEEN_ROOM = 4 };
enum { ROOT_GAP = 6 }; // Right of all placed, a part against nothing.
enum { BOTTOM_GAP = 6 }; // From the drawing down to the row at the bottom.
enum { PORT_OFF = 3 }; // From its pin out to a port with no branches.
enum { FLAG_ROWS = 2 }; // The rows a flag takes past the end of a part.

// Whether buf is a record clear KIND D: its KIND into kind, D into *d.
static int clear_record(const char *buf, char kind[KIND_LEN], double *d)
{
	int n = 0;
	char *end = NULL;

	if (sscanf(buf, "clear %63s%n", kind, &n) != 1) {
		return 0;
	}
	*d = strtod(buf + n, &end);
	return end != buf + n;
}

// Reads the room the drawing keeps from the clear records of the sheet
// template: clear body, text, label and flag, each in points.
static void read_clearances(struct reader *rd, struct sch *s)
{
	static const char *const what[CLEARS] = { "body", "text", "label",
						  "flag" };
	double *v[CLEARS] = { &s->clear_body, &s->clear_text, &s->clear_label,
			      &s->clear_flag };
	char *path = sch_sheet_path(s);
	char buf[LINE];
	char kind[KIND_LEN];
	int have[CLEARS] = { 0, 0, 0, 0 };
	FILE *f = path ? fopen(path, "r") : NULL;

	if (!f) {
		fault(rd->faults, "%s: no sheet %s in the library", s->file,
		      s->sheet);
		free(path);
		return;
	}
	while (fgets(buf, sizeof buf, f)) {
		double d = NAN;

		if (!clear_record(buf, kind, &d)) {
			continue;
		}
		for (int i = 0; i < CLEARS; i++) {
			if (!strcmp(kind, what[i]) && d >= 0) {
				*v[i] = d;
				have[i] = 1;
			}
		}
	}
	(void)fclose(f);
	for (int i = 0; i < CLEARS; i++) {
		if (!have[i]) {
			fault(rd->faults, "%s: no clear %s", path, what[i]);
		}
	}
	free(path);
}

static void at_line(struct reader *rd, int line)
{
	(void)snprintf(rd->where, sizeof rd->where, "%s:%d", rd->s->file, line);
}

static size_t root(struct reader *rd, size_t i)
{
	while (rd->pins[i].up != i) {
		rd->pins[i].up = rd->pins[rd->pins[i].up].up;
		i = rd->pins[i].up;
	}
	return i;
}

// The set of pin i: the root of the pins the statements join it to.
static size_t set_of(struct reader *rd, size_t i)
{
	while (rd->pins[i].set != i) {
		rd->pins[i].set = rd->pins[rd->pins[i].set].set;
		i = rd->pins[i].set;
	}
	return i;
}

// Puts the pins a and b on one net, as flags of one name do.
static void join_nets(struct reader *rd, size_t a, size_t b)
{
	rd->pins[a].used = rd->pins[b].used = 1;
	rd->pins[root(rd, a)].up = root(rd, b);
}

// Joins the pins a and b, as a statement does: one net and one set.
static void join_pins(struct reader *rd, size_t a, size_t b)
{
	join_nets(rd, a, b);
	rd->pins[set_of(rd, a)].set = set_of(rd, b);
}

// The full name of name in the group open now.
static char *in_path(struct reader *rd, const char *name)
{
	size_t n = strlen(rd->group_path) + strlen(name) + 2;
	char *s = sch_alloc(n);

	(void)snprintf(s, n, "%s%s%s", rd->group_path,
		       *rd->group_path ? "." : "", name);
	return s;
}

static long part_named(struct reader *rd, const char *full)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (strcmp(rd->s->part[i].name, full) == 0) {
			return (long)i;
		}
	}
	return -1;
}

// A name and the group it is named in.
struct scoped {
	const char *name;
	const char *scope;
};

enum { NOT_HERE = -3 }; // A name not in the group looked in.

// The pin of the full name: an alias, or PART.PIN; -2 if the part has no
// such pin (the fault told), or NOT_HERE.
static long pin_named(struct reader *rd, const char *full)
{
	char obj[2 * LINE];
	char *dot = NULL;
	long q = 0;

	for (size_t i = 0; i < rd->naliases; i++) {
		if (strcmp(rd->aliases[i].name, full) == 0) {
			return rd->aliases[i].pid;
		}
	}
	memcpy(obj, full, strlen(full) + 1);
	dot = strrchr(obj, '.');
	if (!dot) {
		return NOT_HERE;
	}
	*dot++ = 0;
	q = part_named(rd, obj);
	if (q < 0) {
		return NOT_HERE;
	}
	{
		const struct sch_part *r = &rd->s->part[q];

		for (size_t p = 0; p < r->dev->shape->npin; p++) {
			if (!strcmp(r->dev->shape->pin[p].name, dot) ||
			    !strcmp(r->dev->pnum[p], dot)) {
				return (long)(rd->base[q] + p);
			}
		}
	}
	fault(rd->faults, "%s: %s has no pin %s", rd->where, obj, dot);
	return -2;
}

// Looks a name up in its group, then in each group round it, out to
// the page.  kind 0 finds a part, kind 1 a pin (PART.PIN or a port).
// Returns the part or the pin, -1 for a port not yet known, or -2 (the
// fault told).
static long lookup(struct reader *rd, struct scoped sn, int kind)
{
	char prefix[LINE];

	(void)snprintf(prefix, sizeof prefix, "%s", sn.scope);
	for (;;) {
		char full[2 * LINE];
		char *dot = NULL;
		long q = 0;

		(void)snprintf(full, sizeof full, "%s%s%s", prefix,
			       *prefix ? "." : "", sn.name);
		q = kind == 0 ? part_named(rd, full) : pin_named(rd, full);
		if (kind == 0 ? q >= 0 : q != NOT_HERE) {
			return q;
		}
		if (!*prefix) {
			break;
		}
		dot = strrchr(prefix, '.');
		if (dot) {
			*dot = 0;
		} else {
			*prefix = 0;
		}
	}
	fault(rd->faults, "%s: no %s %s here", rd->where, kind ? "pin" : "part",
	      sn.name);
	return -2;
}

// The pin of a name, or -1 (the fault told).
static long pin_of(struct reader *rd, struct scoped sn)
{
	long p = lookup(rd, sn, 1);

	if (p == -1) {
		fault(rd->faults, "%s: port %s leads in a circle", rd->where,
		      sn.name);
	}
	return p < 0 ? -1 : p;
}

// The path a/b, allocated.
static char *join_path(const char *a, const char *b)
{
	size_t n = strlen(a) + strlen(b) + 2;
	char *s = sch_alloc(n);

	(void)snprintf(s, n, "%s/%s", a, b);
	return s;
}

// Finds the pin table of a part number: a file of its name in lower
// case in a directory of the library (the maker's).  Returns its name
// in the library, or NULL.
static char *find_table(struct reader *rd, const char *value)
{
	char low[NAME_LEN];
	size_t i = 0;

	for (i = 0; i < sizeof low - 1 && value[i]; i++) {
		low[i] = (char)tolower((unsigned char)value[i]);
		if (low[i] == '/') {
			return NULL;
		}
	}
	low[i] = 0;
	for (size_t k = 0; k < rd->s->nlib; k++) {
		DIR *d = opendir(rd->s->lib[k]);
		const struct dirent *e = NULL;

		if (!d) {
			continue;
		}
		while ((e = readdir(d)) != NULL) {
			char *name = NULL;
			char *full = NULL;
			FILE *f = NULL;

			if (e->d_name[0] == '.') {
				continue;
			}
			name = join_path(e->d_name, low);
			full = join_path(rd->s->lib[k], name);
			f = fopen(full, "r");
			free(full);
			if (f) {
				(void)fclose(f);
				closedir(d);
				return name;
			}
			free(name);
		}
		closedir(d);
	}
	return NULL;
}

static int dir_word(const char *s)
{
	static const char *const dirs[] = { "right", "up", "left", "down" };

	for (int i = 0; i < 4; i++) {
		if (strcmp(s, dirs[i]) == 0) {
			return i;
		}
	}
	return -1;
}

// Whether s is a plain word: letters, digits, - and _ alone.
static int plain_word(const char *s)
{
	size_t n = strspn(s, "abcdefghijklmnopqrstuvwxyz"
			     "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_");

	return n && !s[n];
}

static size_t add_part(struct reader *rd, const struct sch_part *q,
		       const struct place *pl)
{
	size_t k = rd->s->npart;
	size_t n = q->dev->shape->npin;

	rd->s->part = grow(rd->s->part, k, sizeof *rd->s->part);
	rd->s->part[rd->s->npart++] = *q;
	rd->s->part[k].tie = -1;
	rd->base = grow(rd->base, k, sizeof *rd->base);
	rd->placed = grow(rd->placed, k, sizeof *rd->placed);
	rd->dead = grow(rd->dead, k, sizeof *rd->dead);
	rd->besides = grow(rd->besides, k, sizeof *rd->besides);
	rd->anchor_of = grow(rd->anchor_of, k, sizeof *rd->anchor_of);
	rd->along_of = grow(rd->along_of, k, sizeof *rd->along_of);
	rd->places = grow(rd->places, k, sizeof *rd->places);
	rd->base[k] = rd->npins;
	rd->anchor_of[k] = -1;
	rd->places[k] = *pl;
	for (size_t p = 0; p < n; p++) {
		struct pinrec r;

		memset(&r, 0, sizeof r);
		r.part = k;
		r.pin = p;
		r.up = r.set = rd->npins;
		r.rest = -1;
		r.line = q->line;
		r.flagpart = -1;
		rd->pins = grow(rd->pins, rd->npins, sizeof *rd->pins);
		rd->pins[rd->npins++] = r;
	}
	return k;
}

static int in_box(const double b[4], double x, double y)
{
	return x > b[0] && x < b[2] && y > b[1] && y < b[3];
}

static int overlap(const double a[4], const double b[4])
{
	return a[0] < b[2] && b[0] < a[2] && a[1] < b[3] && b[1] < a[3];
}

// The box the label of a placed part takes, in grid units, on its own
// side; empty for a part without one.  A flag's text counts as its
// label.
// The box of the label of flag q, its text, out from its pin, with the
// room text keeps of the page s above and below it; 0 if it has none.
static int flag_label_box(const struct sch *s, const struct sch_part *q,
			  double b[4])
{
	const char *flag = q->dev->shape->flag;
	struct sch_at at;
	double w = NAN;
	double h =
		(SCH_FLAG_TEXT + SCH_FLAG_DESCENT + s->clear_text) / SCH_GRID;
	double ox = NAN;
	double oy = NAN;
	int out = 0;

	if (!q->text ||
	    (strcmp(flag, "supply") != 0 && strcmp(flag, "port") != 0 &&
	     strcmp(flag, "global") != 0)) {
		return 0;
	}
	at = sch_pin_at(q, 0);
	out = (at.dir + 2) % 4;
	w = (sch_text_width(q->text, SCH_FLAG_TEXT) / SCH_GRID) + FLAG_PAD;
	ox = w / 2;
	if (out == SCH_L) {
		ox = w;
	} else if (out == SCH_R) {
		ox = 0;
	}
	oy = (h / 2) + (SCH_FLAG_DESCENT / 2 / SCH_GRID);
	if (out == SCH_D) {
		oy = h;
	} else if (out == SCH_U) {
		oy = 0;
	}
	b[0] = at.x + (way_dx[out] * FLAG_OUT) - ox;
	b[1] = at.y + (way_dy[out] * FLAG_OUT) - oy;
	b[2] = b[0] + w;
	b[3] = b[1] + h;
	return 1;
}

int sch_own_side(const struct sch_part *q)
{
	int side = q->dev->shape->side;

	if (q->dev->shape->npin == 2 && !q->dev->shape->flag) {
		struct sch_at a = sch_pin_at(q, 0);
		struct sch_at b = sch_pin_at(q, 1);

		return abs(a.x - b.x) >= abs(a.y - b.y) ? SCH_U : SCH_R;
	}
	if (q->mirror && (side == 0 || side == 2)) {
		side = 2 - side;
	}
	return (side + q->rot) % 4;
}

static int label_box_at(const struct sch *s, const struct sch_part *q, int want,
			double b[4])
{
	struct sch_dims d = { NAN, NAN };
	double w = NAN;
	double h = NAN;
	double bx[4];
	double g = SCH_GRID;
	int side = want;

	if (q->dev->shape->flag) {
		return flag_label_box(s, q, b);
	}
	if (q->dev->shape->drawing) {
		return 0;
	}
	d = sch_label_size(q);
	w = d.w / g;
	h = d.h / g;
	sch_box(q, bx);
	if (side < 0) {
		side = sch_own_side(q);
	}
	if (side == 0 || side == 2) {
		b[0] = side == 0 ? bx[2] + LABEL_GAP_X :
				   bx[0] - LABEL_GAP_X - w;
		b[1] = q->y - (h / 2);
	} else {
		b[0] = q->x - (w / 2);
		b[1] = side == 1 ? bx[3] + LABEL_GAP_Y :
				   bx[1] - LABEL_GAP_Y - h;
	}
	b[2] = b[0] + w;
	b[3] = b[1] + h;
	return 1;
}

static int label_box(const struct sch *s, const struct sch_part *q, double b[4])
{
	return label_box_at(s, q, q->side, b);
}

// A label tried: on the side, among the parts placed but skip.
struct label_try {
	int side;
	long skip;
};

// Whether the label of q, as lt tries it, keeps clear of the parts
// placed (but skip) and their labels.
static int label_clear(struct reader *rd, const struct sch_part *q,
		       const struct label_try *lt)
{
	double la[4];
	long skip = lt->skip;

	if (!label_box_at(rd->s, q, lt->side, la)) {
		return 1;
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		const struct sch_part *o = &rd->s->part[i];
		double b[4];
		double lb[4];

		if (!rd->placed[i] || (long)i == skip || o == q) {
			continue;
		}
		sch_box(o, b);
		if (overlap(la, b) ||
		    (label_box(rd->s, o, lb) && overlap(la, lb))) {
			return 0;
		}
		for (size_t p = 0; p < o->dev->shape->npin; p++) {
			int x = 0;
			int y = 0;

			{
				struct sch_at pin_at = sch_pin_at(o, p);
				x = pin_at.x;
				y = pin_at.y;
			}
			if (in_box(la, x, y)) {
				return 0;
			}
		}
	}
	return 1;
}

// The side the label of q takes: its own if it is clear, else the
// first clear of the other three, or -1 if none is.
static int label_side(struct reader *rd, const struct sch_part *q, long skip)
{
	int own = 0;

	if (q->side >= 0 || q->dev->shape->flag || q->dev->shape->drawing) {
		return q->side;
	}
	own = sch_own_side(q);
	for (int i = 0; i < 4; i++) {
		struct label_try lt = { (own + i - 1) % 4, skip };

		if (i == 0) {
			lt.side = own;
		} else if (i == 1) {
			lt.side = (own + 2) % 4;
		}
		if (label_clear(rd, q, &lt)) {
			return lt.side;
		}
	}
	return -2;
}

// The boxes that part q keeps clear of a part placed: its own a, the
// part's b, and the part's label lb if it has one.
struct clear_boxes {
	double a[4];
	double b[4];
	double lb[4];
	int has_lb;
};

// Whether the pins of part q keep clear of the pin at of a part placed:
// none on it, in its body or label, or on the point just out from it,
// nor it on theirs; and its own point out of the box of q.
static int pins_clear(const struct sch_part *q, struct sch_at at,
		      const struct clear_boxes *cb)
{
	int x = at.x;
	int y = at.y;
	int d = at.dir;

	if (in_box(cb->a, x, y)) {
		return 0;
	}
	for (size_t r = 0; r < q->dev->shape->npin; r++) {
		struct sch_at pin_at = sch_pin_at(q, r);
		int x2 = pin_at.x;
		int y2 = pin_at.y;
		int d2 = pin_at.dir;

		// A pin keeps the point out from it free, for its wire or
		// its flag.
		if ((x2 == x && y2 == y) || in_box(cb->b, x2, y2) ||
		    (cb->has_lb && in_box(cb->lb, x2, y2)) ||
		    (x2 + way_dx[d2] == x && y2 + way_dy[d2] == y) ||
		    (x + way_dx[d] == x2 && y + way_dy[d] == y2) ||
		    (x + way_dx[d] == x2 + way_dx[d2] &&
		     y + way_dy[d] == y2 + way_dy[d2]) ||
		    in_box(cb->b, x2 + way_dx[d2], y2 + way_dy[d2]) ||
		    in_box(cb->a, x + way_dx[d], y + way_dy[d])) {
			return 0;
		}
	}
	return 1;
}

// The box of part q, pad out, into b.
static void padded_box(const struct sch_part *q, double pad, double b[4])
{
	sch_box(q, b);
	b[0] -= pad;
	b[1] -= pad;
	b[2] += pad;
	b[3] += pad;
}

// Whether part q, where it stands, keeps clear of the parts placed, and
// of skip: no body or label on a body, a pin or a label, and no pin on a
// pin or on the point just out from one.  A body keeps CLEAR_PAD round
// it, a flag none, so the flags of two pins side by side stand so.
static int clear(struct reader *rd, const struct sch_part *q, long skip)
{
	struct clear_boxes cb;

	if (label_side(rd, q, skip) == -2) {
		return 0;
	}
	padded_box(q, q->dev->shape->flag ? 0 : CLEAR_PAD, cb.a);
	for (size_t i = 0; i < rd->s->npart; i++) {
		const struct sch_part *o = &rd->s->part[i];

		if (!rd->placed[i] || (long)i == skip) {
			continue;
		}
		padded_box(o, CLEAR_PAD, cb.b);
		cb.has_lb = label_box(rd->s, o, cb.lb);
		if (overlap(cb.a, cb.b) ||
		    (cb.has_lb && overlap(cb.a, cb.lb))) {
			return 0;
		}
		for (size_t p = 0; p < o->dev->shape->npin; p++) {
			if (!pins_clear(q, sch_pin_at(o, p), &cb)) {
				return 0;
			}
		}
	}
	return 1;
}

// Whether a wire leaves pin i, which has a flag, for another pin: it is
// the first pin with a flag of its set, which the pins without one are
// wired to (make_nets), and there is one.
static int leads(struct reader *rd, size_t i)
{
	int others = 0;

	if (rd->pins[i].flagpart < 0) {
		return 0;
	}
	for (size_t j = 0; j < rd->npins; j++) {
		if (set_of(rd, j) != set_of(rd, i)) {
			continue;
		}
		if (rd->pins[j].flagpart >= 0 && j < i) {
			return 0;
		}
		others = others ||
			 (rd->pins[j].flagpart < 0 &&
			  !rd->s->part[rd->pins[j].part].dev->shape->flag);
	}
	return others;
}

// Whether a wire said in the source ends at pin p of part k, or the
// bar of a row will: a part stands beside part k, or it beside one, and
// a wire leaves the pin; so a flag on the pin leaves room for the
// junction.
static int wired_pin(struct reader *rd, size_t k, size_t p)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (!rd->dead[i] && !rd->dead[k] &&
		    ((rd->places[i].kind == BESIDE && rd->places[i].part == k) ||
		     (i == k && rd->places[k].kind == BESIDE)) &&
		    leads(rd, rd->base[k] + p)) {
			return 1;
		}
	}
	for (size_t i = 0; i < rd->s->nhint; i++) {
		const struct sch_hint *h = &rd->s->hint[i];

		if ((h->part[0] == k && h->pin[0] == p) ||
		    (h->part[1] == k && h->pin[1] == p)) {
			return 1;
		}
	}
	return 0;
}

// Where the ground (or chassis) flag of a pin stands: one unit under a
// pin that points down (two if a wire is said to it), one out and one
// down from a pin that points aside.
static void ground_spot(struct reader *rd, size_t pid, int *fx, int *fy)
{
	int x = 0;
	int y = 0;
	int d = 0;

	{
		struct sch_at pin_at = sch_pin_at(
			&rd->s->part[rd->pins[pid].part], rd->pins[pid].pin);
		x = pin_at.x;
		y = pin_at.y;
		d = pin_at.dir;
	}
	if (d == SCH_U) {
		at_line(rd, rd->pins[pid].line);
		fault(rd->faults, "%s: a %s on a pin that points up", rd->where,
		      rd->pins[pid].flag->flag);
	}
	*fx = x + (d == SCH_D ? 0 : way_dx[d]);
	// Under a pin that points down, past the junction of a wire said.
	*fy = y - 1 -
	      (d == SCH_D &&
	       wired_pin(rd, rd->pins[pid].part, rd->pins[pid].pin));
}

// Whether the flag of pin i is a ground or a chassis that hangs under
// its pin.  One on a pin that points aside, with a pin in use of its
// part one unit under it that points the same way, does not: where it
// would hang is that pin's way out, so it stands at the end of its own
// line as a supply does, turned on its side to face the pin.
static int grounds(struct reader *rd, size_t i)
{
	const struct pinrec *r = &rd->pins[i];
	const struct sch_part *q = &rd->s->part[r->part];
	struct sch_at at = sch_pin_at(q, r->pin);

	if (r->flagpart < 0 || (strcmp(r->flag->flag, "ground") != 0 &&
				strcmp(r->flag->flag, "chassis") != 0)) {
		return 0;
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at o = sch_pin_at(q, p);

		if (at.dir != SCH_D && rd->pins[rd->base[r->part] + p].used &&
		    o.dir == at.dir && o.x == at.x && o.y == at.y - 1) {
			return 0;
		}
	}
	return 1;
}

// Whether the way out of pin i is taken, so that its supply, global or
// port stands aside, on a stub off its wire: a part placed from it goes
// on in line, or its own part was placed by it, and a wire leaves it
// for another pin.
static int taken(struct reader *rd, size_t i)
{
	const struct pinrec *r = &rd->pins[i];

	return (r->series || r->led) && leads(rd, i);
}

// Stands the flag of pin i off units out from the pin, facing it.
static void put_flag(struct reader *rd, size_t i, int off)
{
	const struct pinrec *r = &rd->pins[i];
	struct sch_part *f = &rd->s->part[r->flagpart];
	struct sch_at at = sch_pin_at(&rd->s->part[r->part], r->pin);

	f->rot = ((at.dir + 2) % 4 - f->dev->shape->pin[0].dir + 4) % 4;
	f->x = at.x + (way_dx[at.dir] * off);
	f->y = at.y + (way_dy[at.dir] * off);
}

// How far out from their pins the flags of part k that point the way d
// stand, grounds aside: as far as the farthest needs, past the branches
// of its pin, and past the junction of a wire said to the pin, so they
// stand in one column.
static int column(struct reader *rd, size_t k, int d)
{
	const struct sch_part *q = &rd->s->part[k];
	int col = 1;

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		const struct pinrec *r = &rd->pins[rd->base[k] + p];
		int need = 1;

		if (r->flagpart < 0 || grounds(rd, rd->base[k] + p) ||
		    sch_pin_at(q, r->pin).dir != d ||
		    taken(rd, rd->base[k] + p)) {
			continue;
		}
		if (r->reach) {
			need = r->reach + STEP;
		} else if (strcmp(r->flag->flag, "port") == 0) {
			need = PORT_OFF;
		} else if (wired_pin(rd, k, p)) {
			need = FIRST;
		}
		col = need > col ? need : col;
	}
	return col;
}

// Whether part k stands clear where it is, with the flags of its pins
// where they would go, their text too.
static int clear_unit(struct reader *rd, size_t k)
{
	const struct sch_part *q = &rd->s->part[k];

	if (!clear(rd, q, -1)) {
		return 0;
	}
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		size_t i = rd->base[k] + p;
		const struct pinrec *r = &rd->pins[i];
		struct label_try lt = { -1, (long)k };
		struct sch_part *f = NULL;

		if (r->flagpart < 0) {
			continue;
		}
		f = &rd->s->part[r->flagpart];
		if (grounds(rd, i)) {
			ground_spot(rd, i, &f->x, &f->y);
		} else if (taken(rd, i)) {
			continue; // It finds its place aside, once all stand.
		} else if (!f->placed) {
			put_flag(rd, i, column(rd, k, sch_pin_at(q, p).dir));
		}
		if (!clear(rd, f, (long)k) || !label_clear(rd, f, &lt)) {
			return 0;
		}
	}
	return 1;
}

// Marks part k placed, or not (on), and its ground flags with it.
static void mark(struct reader *rd, size_t k, int on)
{
	const struct sch_part *q = &rd->s->part[k];

	rd->placed[k] = on;
	rd->s->part[k].placed = on;
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		const struct pinrec *r = &rd->pins[rd->base[k] + p];
		struct sch_part *f = NULL;

		if (!grounds(rd, rd->base[k] + p)) {
			continue;
		}
		f = &rd->s->part[r->flagpart];
		ground_spot(rd, rd->base[k] + p, &f->x, &f->y);
		rd->placed[r->flagpart] = on;
		f->placed = on;
	}
}

// Keeps a trace of part k for -v: the text, after where the part
// stands in the end if at is set.
static void trace(struct reader *rd, size_t k, const char *text, int at)
{
	rd->trace_part =
		grow(rd->trace_part, rd->ntraces, sizeof *rd->trace_part);
	rd->trace_text = (char **)grow((void *)rd->trace_text, rd->ntraces,
				       sizeof *rd->trace_text);
	rd->trace_at = grow(rd->trace_at, rd->ntraces, sizeof *rd->trace_at);
	rd->trace_part[rd->ntraces] = k;
	rd->trace_at[rd->ntraces] = at;
	rd->trace_text[rd->ntraces++] = sch_strdup(text);
}

// Tells each placement, by the part's name and designator, and where
// the part stands now that its block has its place.
static void tell_traces(struct reader *rd)
{
	for (size_t i = 0; i < rd->ntraces; i++) {
		const struct sch_part *q = &rd->s->part[rd->trace_part[i]];

		(void)fprintf(stderr, "%s:%d: %s (%s) ", rd->s->file, q->line,
			      q->name, q->ref ? q->ref : "-");
		if (rd->trace_at[i]) {
			(void)fprintf(stderr, "at %d %d, turned %d: ", q->x,
				      q->y, q->rot * RIGHT_ANGLE);
		}
		(void)fprintf(stderr, "%s\n", rd->trace_text[i]);
		free(rd->trace_text[i]);
	}
	free((void *)rd->trace_text);
	free(rd->trace_part);
	free(rd->trace_at);
	rd->ntraces = 0;
}

static void commit(struct reader *rd, size_t k)
{
	int side = label_side(rd, &rd->s->part[k], -1);
	static const char *const how[] = { "first clear place to the right",
					   "first clear place along the pin",
					   "beside its twin",
					   "next to its anchor",
					   "past what stands between the pins",
					   "in the row at the bottom" };

	if (rd->lib->verbose) {
		trace(rd, k, how[rd->places[k].kind], 1);
	}
	rd->s->part[k].side = side >= 0 ? side : rd->s->part[k].side;
	mark(rd, k, 1);
}

// The way a pin faces to take a lead going dir.
static const char *facing_name(int dir)
{
	switch (dir) {
	case SCH_R:
		return "left";
	case SCH_L:
		return "right";
	case SCH_U:
		return "down";
	default:
		return "up";
	}
}

// The pin of part q that joins the pin its placement pl places it
// against, for the nets and for the drawing alike: the pin said with by
// PIN; else of a part of two pins its first, and of one of one pin
// that pin, but of a drawing; else the pin that faces the way back as
// the part stands, or -1 for none.
static size_t joining_pin(const struct sch_part *q, const struct place *pl,
			  int back)
{
	const struct sch_shape *sh = q->dev->shape;

	if (pl->by) {
		return pl->bypin;
	}
	if (sh->npin == 2 || (sh->npin == 1 && !sh->drawing && !sh->flag)) {
		return 0;
	}
	for (size_t p = 0; p < sh->npin; p++) {
		if (sch_pin_at(q, p).dir == back) {
			return p;
		}
	}
	return (size_t)-1;
}

// Turns part q so that its pin e points the way said.
static void turn_pin(struct sch_part *q, size_t e, int way)
{
	for (q->rot = 0; sch_pin_at(q, e).dir != way; q->rot++) {
	}
}

// Makes the one pin of part q point the way said: as the part stands if
// it does so, else mirrored if that does it, which keeps the side of
// its text, else turned.
static void face_pin(struct sch_part *q, int way)
{
	q->rot = 0;
	if (sch_pin_at(q, 0).dir == way) {
		return;
	}
	q->mirror = !q->mirror;
	if (sch_pin_at(q, 0).dir != way) {
		q->mirror = !q->mirror;
		turn_pin(q, 0, way);
	}
}

// How part q of two pins lies as it stands: FLAT with its pins in a
// row, UPRIGHT with one over the other.
static int lies(const struct sch_part *q)
{
	struct sch_at a = sch_pin_at(q, 0);
	struct sch_at b = sch_pin_at(q, 1);

	return abs(a.x - b.x) >= abs(a.y - b.y) ? FLAT : UPRIGHT;
}

// Whether part k lies as its statement says, flat or upright, if it
// says either; if not, a fault that says how it lies.
static int lie_ok(struct reader *rd, size_t k)
{
	const struct sch_part *q = &rd->s->part[k];
	int lie = rd->places[k].lie;

	if (!lie || lies(q) == lie) {
		return 1;
	}
	fault(rd->faults, "%s: %s placed so %s, not %s", rd->where, q->name,
	      lie == FLAT ? "stands upright" : "lies flat",
	      lie == FLAT ? "flat" : "upright");
	return 0;
}

// Lays part k as its statement says, if it says flat or upright: as
// its shape stands if that is so, else turned with its first pin to
// the left, flat, or on top, upright.
static void lay(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	int lie = rd->places[k].lie;

	if (lie && lies(q) != lie) {
		turn_pin(q, 0, lie == FLAT ? SCH_L : SCH_U);
	}
}

// The pin of part q that faces back along dir, its joining pin: one
// said with by PIN, or the first of two, has the part turned to suit,
// and the one pin of a part has it mirrored or turned.
static size_t entry_pin(struct reader *rd, struct sch_part *q, int dir,
			const struct place *pl)
{
	int back = (dir + 2) % 4;
	size_t e = joining_pin(q, pl, back);

	if (e == (size_t)-1) {
		fault(rd->faults, "%s: %s%s has no pin facing %s", rd->where,
		      q->name,
		      q->dev->shape->drawing ? ", a drawing and not turned," :
					       "",
		      facing_name(dir));
		return e;
	}
	if (q->dev->shape->npin == 1) {
		face_pin(q, back);
	} else if (sch_pin_at(q, e).dir != back) {
		turn_pin(q, e, back);
	}
	return e;
}

// The pins on the net of pin pid past the two a line joins, up to 3:
// room for their junctions.
static int extra_pins(struct reader *rd, size_t pid)
{
	int n = 0;

	for (size_t i = 0; i < rd->npins; i++) {
		n += rd->pins[i].used && !rd->pins[i].flag &&
		     !rd->s->part[rd->pins[i].part].dev->shape->flag &&
		     root(rd, i) == root(rd, pid);
	}
	if (n - 2 < 0) {
		return 0;
	}
	return n - 2 > 3 ? 3 : n - 2;
}

// Places part k, dir from pin pid: past the branches of the pin if dir
// is the pin's own way, else as the next branch on its lead.
static void grow_box(double b[4], const double c[4])
{
	b[0] = fmin(b[0], c[0]);
	b[1] = fmin(b[1], c[1]);
	b[2] = fmax(b[2], c[2]);
	b[3] = fmax(b[3], c[3]);
}

// The lead of a part placed: the point it comes from, whether the part
// hangs as a branch from it, and the way the lead runs out to the point.
struct lead {
	int x, y;
	int branch;
	int way;
};

// The room a part keeps from the loops: that of a body, and for a
// branch, as thick as the thickest of two pins too.
static double loop_margin(const struct reader *rd, int branch)
{
	double m = rd->s->clear_body / SCH_GRID;

	for (size_t i = 0; branch && i < rd->s->npart; i++) {
		const struct sch_shape *s = rd->s->part[i].dev->shape;

		if (s->npin == 2 && !s->flag) {
			m = fmax(m, (rd->s->clear_body / SCH_GRID) +
					    (fmin(s->box[2] - s->box[0],
						  s->box[3] - s->box[1]) /
					     2));
		}
	}
	return m;
}

// Whether a pin of part k is on net.
static int part_on_net(struct reader *rd, size_t k, size_t net)
{
	const struct sch_part *q = &rd->s->part[k];

	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		if (root(rd, rd->base[k] + p) == net) {
			return 1;
		}
	}
	return 0;
}

// The box of the loop of hint h, of net, into b: round its two pins, one
// unit out from each, and round the parts placed of its net and their
// labels.
static void loop_box(struct reader *rd, const struct sch_hint *h, size_t net,
		     double b[4])
{
	b[0] = b[1] = EMPTY_BOX;
	b[2] = b[3] = -EMPTY_BOX;
	for (int e = 0; e < 2; e++) {
		struct sch_at pin_at =
			sch_pin_at(&rd->s->part[h->part[e]], h->pin[e]);
		int x = pin_at.x;
		int y = pin_at.y;
		int d = pin_at.dir;

		b[0] = fmin(b[0], fmin(x, x + way_dx[d]));
		b[1] = fmin(b[1], fmin(y, y + way_dy[d]));
		b[2] = fmax(b[2], fmax(x, x + way_dx[d]));
		b[3] = fmax(b[3], fmax(y, y + way_dy[d]));
	}
	// The loop takes in the parts of its net, and their labels.
	for (size_t j = 0; j < rd->s->npart; j++) {
		const struct sch_part *o = &rd->s->part[j];
		double c[4];

		if (!rd->placed[j] || !part_on_net(rd, j, net) ||
		    o->dev->shape->flag) {
			continue;
		}
		sch_box(o, c);
		grow_box(b, c);
		if (label_box(rd->s, o, c)) {
			grow_box(b, c);
		}
	}
}

static size_t group_len(const char *name);

// Whether hint h closes a loop: it joins two pins of parts of one group,
// a feedback wire; a wire from group to group closes none.
static int closes_loop(const struct reader *rd, const struct sch_hint *h)
{
	const char *a = rd->s->part[h->part[0]].name;
	const char *b = rd->s->part[h->part[1]].name;
	size_t n = group_len(a);

	return n == group_len(b) && !strncmp(a, b, n);
}

// Whether the lead ld, run on its way, meets the body of part o: then no
// longer lead takes what hangs from it past o.
static int faces_part(const struct sch_part *o, struct lead ld)
{
	double b[4];

	sch_box(o, b);
	if (ld.way % 2) {
		return ld.x >= b[0] && ld.x <= b[2] &&
		       (ld.way == SCH_U ? b[3] >= ld.y : b[1] <= ld.y);
	}
	return ld.y >= b[1] && ld.y <= b[3] &&
	       (ld.way == SCH_R ? b[2] >= ld.x : b[0] <= ld.x);
}

// Whether part k, standing with its lead ld, keeps out of the loops by
// the room of a body (a branch, by more): each wire said in the source
// between two parts of one group closes a loop through the parts it
// joins, and the box round its two pins, one unit out from each, and
// round the parts of its net and their labels, is kept for that net.  A
// part joined to the net of the wire may stand in it; a wire of another
// net may cross it.  So may a part whose lead points at one of the two
// parts the wire joins: it stands between the two, where a longer lead
// would only run into that part, never out of the loop.
static int out_of_loops(struct reader *rd, size_t k, struct lead ld)
{
	const struct sch_part *q = &rd->s->part[k];
	double a[4];
	double m = loop_margin(rd, ld.branch);

	sch_box(q, a);
	a[0] = fmin(a[0], ld.x) - m;
	a[1] = fmin(a[1], ld.y) - m;
	a[2] = fmax(a[2], ld.x) + m;
	a[3] = fmax(a[3], ld.y) + m;
	for (size_t i = 0; i < rd->s->nhint; i++) {
		const struct sch_hint *h = &rd->s->hint[i];
		size_t net = root(rd, rd->base[h->part[0]] + h->pin[0]);
		double b[4];

		if (!rd->placed[h->part[0]] || !rd->placed[h->part[1]] ||
		    !closes_loop(rd, h) || part_on_net(rd, k, net) ||
		    faces_part(&rd->s->part[h->part[0]], ld) ||
		    faces_part(&rd->s->part[h->part[1]], ld)) {
			continue;
		}
		loop_box(rd, h, net, b);
		if (overlap(a, b)) {
			return 0;
		}
	}
	return 1;
}

static int up_int(double v);
static int down_int(double v);

// Whether pin q of the part of pin p points the way p does and stands
// past it the way dir.
static int ahead(const struct reader *rd, size_t p, size_t q, int dir)
{
	const struct sch_part *o = &rd->s->part[rd->pins[p].part];
	struct sch_at a = { 0, 0, 0 };
	struct sch_at b = { 0, 0, 0 };

	if (rd->pins[q].part != rd->pins[p].part) {
		return 0;
	}
	a = sch_pin_at(o, rd->pins[p].pin);
	b = sch_pin_at(o, rd->pins[q].pin);
	return b.dir == a.dir &&
	       (way_dx[dir] * (b.x - a.x)) + (way_dy[dir] * (b.y - a.y)) > 0;
}

// Whether some pin of the part of pin pid stands past it the way dir,
// pointing its way.
static int any_ahead(const struct reader *rd, size_t pid, int dir)
{
	for (size_t i = 0; i < rd->npins; i++) {
		if (ahead(rd, pid, i, dir)) {
			return 1;
		}
	}
	return 0;
}

// How far the box b reaches out past the point at, the way it points.
static double out_past(struct sch_at at, const double b[4])
{
	switch (at.dir) {
	case SCH_R:
		return b[2] - at.x;
	case SCH_U:
		return b[3] - at.y;
	case SCH_L:
		return at.x - b[0];
	default:
		return at.y - b[1];
	}
}

// Whether pin i goes on to another part's pin by a wire or a port, not
// by a flag alone.
static int goes_on(struct reader *rd, size_t i)
{
	if (rd->pins[i].flagpart >= 0) {
		return 0;
	}
	for (size_t j = 0; j < rd->npins; j++) {
		if (j != i && rd->pins[j].part != rd->pins[i].part &&
		    rd->pins[j].used && !rd->pins[j].flag &&
		    !rd->s->part[rd->pins[j].part].dev->shape->flag &&
		    root(rd, j) == root(rd, i)) {
			return 1;
		}
	}
	return 0;
}

// How far out along the lead of pin pid a part hung across it the way
// dir stands: past the branches of the pin, and past the branches and
// the text of the flags of the pins of its part that point its way and
// stand on that side, so the part's lead crosses none of theirs; and a
// free column nearer the part for each such pin that goes on, so their
// wires turn before it, nested in the pins' order.
static int beyond(struct reader *rd, size_t pid, int dir)
{
	size_t k = rd->pins[pid].part;
	const struct sch_part *q = &rd->s->part[k];
	struct sch_at at = sch_pin_at(q, rd->pins[pid].pin);
	int col = column(rd, k, at.dir);
	int off = rd->pins[pid].reach ? rd->pins[pid].reach + STEP : HANG;
	int on = 0;

	for (size_t i = rd->base[k]; i < rd->base[k] + q->dev->shape->npin;
	     i++) {
		double b[4];

		if (!ahead(rd, pid, i, dir)) {
			continue;
		}
		on += goes_on(rd, i);
		off = rd->pins[i].reach + STEP > off ?
			      rd->pins[i].reach + STEP :
			      off;
		if (rd->pins[i].flagpart < 0 || taken(rd, i)) {
			continue;
		}
		put_flag(rd, i, col);
		if (label_box(rd->s, &rd->s->part[rd->pins[i].flagpart], b)) {
			double far = out_past(at, b) + 1;

			off = far > off ? up_int(far) : off;
		}
	}
	return off + on;
}

// How far out the way dir from the lead of pin pid a part hung near the
// pin stands, its lead across the wires of the other pins: the least
// from FIRST on that leaves the rows of the pins in use of the pin's
// part that point its way free, from the part's own pin on through its
// length len and FLAG_ROWS more, for a flag at its far end.  Past the
// last such pin every row is free.
static int near_out(const struct reader *rd, size_t pid, int dir, int len)
{
	size_t k = rd->pins[pid].part;
	const struct sch_part *q = &rd->s->part[k];
	struct sch_at at = sch_pin_at(q, rd->pins[pid].pin);
	int out = FIRST;

	for (int more = 1; more;) {
		more = 0;
		for (size_t i = rd->base[k];
		     i < rd->base[k] + q->dev->shape->npin; i++) {
			struct sch_at b = sch_pin_at(q, rd->pins[i].pin);
			int d = (way_dx[dir] * (b.x - at.x)) +
				(way_dy[dir] * (b.y - at.y));

			if (rd->pins[i].used && ahead(rd, pid, i, dir) &&
			    d >= out && d <= out + len + FLAG_ROWS) {
				out = d + 1;
				more = 1;
			}
		}
	}
	return out;
}

// How far part q, at the origin, reaches the way dir past its pin e.
static int reach_past(const struct sch_part *q, size_t e, int dir)
{
	struct sch_at at = sch_pin_at(q, e);
	double b[4];
	double far = 0;

	sch_box(q, b);
	far = dir == SCH_R ? b[2] - at.x :
	      dir == SCH_U ? b[3] - at.y :
	      dir == SCH_L ? at.x - b[0] :
			     at.y - b[1];
	for (size_t p = 0; p < q->dev->shape->npin; p++) {
		struct sch_at o = sch_pin_at(q, p);

		far = fmax(far, (way_dx[dir] * (o.x - at.x)) +
					(way_dy[dir] * (o.y - at.y)));
	}
	return up_int(far);
}

// The first place along the lead of pin pid, pointing pd, that a part
// placed from it the way dir tries; a part hung near its pin takes no
// room for the other pins of the pin's part.
static int from_start(struct reader *rd, size_t pid, int dir, int pd,
		      int near)
{
	if (dir != pd && !near) {
		return beyond(rd, pid, dir);
	}
	if (dir != pd) {
		return rd->pins[pid].reach ? rd->pins[pid].reach + STEP : HANG;
	}
	if (rd->pins[pid].reach) {
		return rd->pins[pid].reach + STEP;
	}
	return FIRST + extra_pins(rd, pid);
}

static int place_from(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	struct pinrec *a = &rd->pins[pl->pid[0]];
	int px = 0;
	int py = 0;
	int pd = 0;
	int ex = 0;
	int ey = 0;
	int dir = pl->dir;
	int start = 0;
	int past = 0;
	int out = FIRST; // From the lead out to a part hung across it.
	size_t entry = entry_pin(rd, q, dir, pl);

	if (entry == (size_t)-1) {
		return 0;
	}
	{
		struct sch_at pin_at =
			sch_pin_at(&rd->s->part[a->part], a->pin);
		px = pin_at.x;
		py = pin_at.y;
		pd = pin_at.dir;
	}
	// Past the leads of other pins, it keeps out of their loops so.
	past = dir != pd && any_ahead(rd, pl->pid[0], dir);
	if (dir == (pd + 2) % 4) {
		fault(rd->faults,
		      "%s: a pin can lead only its own way or across",
		      rd->where);
		return 0;
	}
	if (dir == pd && a->series) {
		fault(rd->faults, "%s: the line past %s goes on already",
		      rd->where, rd->s->part[a->part].name);
		return 0;
	}
	q->x = q->y = 0;
	{
		struct sch_at pin_at = sch_pin_at(q, entry);
		ex = pin_at.x;
		ey = pin_at.y;
	}
	start = from_start(rd, pl->pid[0], dir, pd, pl->near);
	if (pl->near && dir != pd) {
		out = near_out(rd, pl->pid[0], dir, reach_past(q, entry, dir));
	}
	for (int off = start;; off++) {
		int tx = 0;
		int ty = 0;
		struct lead ld = { px + (way_dx[pd] * off),
				   py + (way_dy[pd] * off), dir != pd, pd };

		if (off > a->reach + FAR) {
			fault(rd->faults, "%s: no room for %s", rd->where,
			      q->name);
			return 0;
		}
		if (dir == pd) {
			tx = px + way_dx[dir] * off;
			ty = py + way_dy[dir] * off;
		} else {
			tx = px + way_dx[pd] * off + way_dx[dir] * out;
			ty = py + way_dy[pd] * off + way_dy[dir] * out;
		}
		q->x = tx - ex;
		q->y = ty - ey;
		if ((past || out_of_loops(rd, k, ld)) && clear_unit(rd, k)) {
			a->reach = off;
			a->series = dir == pd;
			break;
		}
	}
	rd->anchor_of[k] = (long)pl->pid[0];
	rd->along_of[k] = a->reach;
	return 1;
}

// The first part placed whose body the straight line from a to b,
// along an axis of the grid, runs through, but the parts skip and the
// flag part flag; or -1.
static long line_meets(const struct reader *rd, const int a[2], const int b[2],
		       size_t skip, long flag)
{
	const double lo[2] = { fmin(a[0], b[0]), fmin(a[1], b[1]) };
	const double hi[2] = { fmax(a[0], b[0]), fmax(a[1], b[1]) };

	for (size_t i = 0; i < rd->s->npart; i++) {
		double c[4];
		int in[2];

		if (!rd->placed[i] || i == skip || (long)i == flag) {
			continue;
		}
		sch_box(&rd->s->part[i], c);
		for (int x = 0; x < 2; x++) {
			in[x] = lo[x] == hi[x] ?
					c[x] < lo[x] && c[x + 2] > lo[x] :
					c[x] < hi[x] && c[x + 2] > lo[x];
		}
		if (in[0] && in[1]) {
			return (long)i;
		}
	}
	return -1;
}

// Tells it, a fault that names both, if the lead of part k, placed from
// a pin, is not free: the straight line from the pin to the part's own,
// in line, or out along the pin's way and then across to it, runs
// through the body of a part placed.  The part stands as placed: its
// wire will go round the other, or find no way.
static void tell_lead(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	const struct pinrec *r = &rd->pins[pl->pid[0]];
	const struct sch_part *q = &rd->s->part[k];
	struct sch_at at = sch_pin_at(&rd->s->part[r->part], r->pin);
	struct sch_at to = sch_pin_at(q, joining_pin(q, pl, (pl->dir + 2) % 4));
	const int a[2] = { at.x, at.y };
	const int b[2] = { to.x, to.y };
	const int c[2] = { at.dir % 2 ? at.x : to.x, at.dir % 2 ? to.y : at.y };
	long m = line_meets(rd, a, c, r->part, r->flagpart);

	m = m < 0 ? line_meets(rd, c, b, r->part, r->flagpart) : m;
	if (m >= 0) {
		fault(rd->faults,
		      "%s: the lead of %s from %s runs through %s (line %d), "
		      "which stands in its way; place one of them clear of "
		      "the other",
		      rd->where, q->name, rd->s->part[r->part].name,
		      rd->s->part[m].name, rd->s->part[m].line);
	}
}

// Places part k in parallel with another of its shape, turned as it is,
// each pin joined to the pin of the same name.
static int place_beside(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	size_t b = rd->places[k].part;
	const struct sch_part *o = &rd->s->part[b];
	int y0 = 0;
	int y1 = 0;
	int dir = rd->places[k].dir;
	int off = 0;

	int any = 0;

	{
		struct sch_at pin_at = sch_pin_at(o, 0);
		y0 = pin_at.y;
	}
	{
		struct sch_at pin_at = sch_pin_at(o, o->dev->shape->npin - 1);
		y1 = pin_at.y;
	}
	any = dir < 0;
	if (any) {
		dir = y0 == y1 ? SCH_D : SCH_R;
	}
	q->rot = o->rot;
	q->mirror = o->mirror;
	q->flip = o->flip;
	if (!lie_ok(rd, k)) {
		return 0;
	}
	// The first clear place out the way said, or either way across.
	for (off = BESIDE_OFF * (rd->besides[b] + 1);; off++) {
		int found = 0;

		if (off > FAR) {
			fault(rd->faults, "%s: no room for %s", rd->where,
			      q->name);
			return 0;
		}
		// Its own side up to three units on, then either.
		for (int t = 0;
		     t < 1 + (any &&
			      off > BESIDE_OFF * (rd->besides[b] + 1) + 3) &&
		     !found;
		     t++) {
			int w = t ? (dir + 2) % 4 : dir;

			q->x = o->x + way_dx[w] * off;
			q->y = o->y + way_dy[w] * off;
			if (clear_unit(rd, k)) {
				dir = w;
				found = 1;
			}
		}
		if (found) {
			rd->besides[b] = off / BESIDE_OFF;
			break;
		}
	}
	// A branch beside a branch takes room on the lead it hangs from.
	if (rd->anchor_of[b] >= 0) {
		struct pinrec *a = &rd->pins[rd->anchor_of[b]];
		int ad = 0;

		{
			struct sch_at pin_at =
				sch_pin_at(&rd->s->part[a->part], a->pin);
			ad = pin_at.dir;
		}
		if (dir == ad && rd->along_of[b] + off > a->reach) {
			a->reach = rd->along_of[b] + off;
		}
		rd->anchor_of[k] = rd->anchor_of[b];
		rd->along_of[k] = rd->along_of[b] + (dir == ad ? off : 0);
	}
	return 1;
}

// Places part k next to another without joining them: past its box the
// way said.

// The group of the name, from the scope out, as its path and a dot, if
// some part is in it.
static char *group_of(struct reader *rd, const char *name, const char *scope)
{
	size_t n = strlen(scope);
	size_t size = n + strlen(name) + 3;
	char *g = sch_alloc(size);

	for (;;) {
		(void)snprintf(g, size, "%.*s%s%s.", (int)n, scope,
			       n ? "." : "", name);
		for (size_t i = 0; i < rd->s->npart; i++) {
			if (!strncmp(rd->s->part[i].name, g, strlen(g))) {
				return g;
			}
		}
		if (!n) {
			free(g);
			return NULL;
		}
		while (n && scope[n - 1] != '.') {
			n--;
		}
		n = n ? n - 1 : 0;
	}
}

// Places part k next to a part, or next to a group: past the box of all
// the group has placed (its labels too), as the part of the same name in
// that group stands in it, so a group copied from another stands as a
// whole beside it.
// The box of all that the group of pl has placed (its labels too), into
// b, empty if none; returns the part of the group of the same name as
// part q in its group, or NULL.
static const struct sch_part *group_box(struct reader *rd,
					const struct place *pl,
					const struct sch_part *q, double b[4])
{
	// The name past as many groups as the group's path holds.
	const char *rest = q->name;
	size_t n = strlen(pl->group) + strlen(q->name) + 1;
	char *same = sch_alloc(n);
	const struct sch_part *o = NULL;
	double c[4];

	b[0] = b[1] = EMPTY_BOX;
	b[2] = b[3] = -EMPTY_BOX;
	for (const char *g = pl->group; *g && rest; g++) {
		if (*g == '.') {
			rest = strchr(rest, '.');
			rest = rest ? rest + 1 : NULL;
		}
	}
	(void)snprintf(same, n, "%s%s", pl->group, rest ? rest : q->name);
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (rd->placed[i] && !strncmp(rd->s->part[i].name, pl->group,
					      strlen(pl->group))) {
			sch_box(&rd->s->part[i], c);
			grow_box(b, c);
			if (label_box(rd->s, &rd->s->part[i], c)) {
				grow_box(b, c);
			}
			if (strcmp(rd->s->part[i].name, same) == 0) {
				o = &rd->s->part[i];
			}
		}
	}
	free(same);
	return o;
}

// Where a part placed next to the box b stands, off past it the way
// dir: for a group, by how far the group reaches beyond its part at o.
struct of_place {
	int dir;
	int group;
	int ox, oy;
};

static void place_past(struct sch_part *q, const struct of_place *op,
		       const double b[4], int off)
{
	int dx = 0;
	int dy = 0;

	q->x = op->ox;
	q->y = op->oy;
	switch (op->dir) {
	case SCH_R:
		dx = op->group ? op->ox - down_int(b[0]) : 0;
		q->x = up_int(b[2]) + off + dx;
		break;
	case SCH_L:
		dx = op->group ? up_int(b[2]) - op->ox : 0;
		q->x = down_int(b[0]) - off - dx;
		break;
	case SCH_U:
		dy = op->group ? op->oy - down_int(b[1]) : 0;
		q->y = up_int(b[3]) + off + dy;
		break;
	case SCH_D:
		dy = op->group ? up_int(b[3]) - op->oy : 0;
		q->y = down_int(b[1]) - off - dy;
		break;
	default:
		break;
	}
}

static int ready(struct reader *rd, size_t k);
static void place_flags(struct reader *rd);

// Whether part m, not placed yet, is placed from a pin of part k, across
// the pin's way, and is ready.
static int hung_across(struct reader *rd, size_t k, size_t m)
{
	const struct place *pl = &rd->places[m];
	const struct pinrec *a = &rd->pins[pl->pid[0]];

	return !rd->placed[m] && !rd->dead[m] && pl->kind == FROM &&
	       a->part == k && ready(rd, m) &&
	       pl->dir != sch_pin_at(&rd->s->part[k], a->pin).dir;
}

// Whether the lead out from part k to part m, hung across one of its
// pins, keeps a unit clear of every body placed but theirs.
static int lead_clear(const struct reader *rd, size_t k, size_t m)
{
	const struct pinrec *a = &rd->pins[rd->places[m].pid[0]];
	struct sch_at at = sch_pin_at(&rd->s->part[k], a->pin);
	int d = at.dir;
	double ld[4];

	ld[0] = ld[2] = at.x + (way_dx[d] * a->reach);
	ld[1] = ld[3] = at.y + (way_dy[d] * a->reach);
	ld[d] = d % 2 ? at.y : at.x;
	ld[(d + 2) % 4] += d < 2 ? 1 : -1; // And a unit past.
	ld[1 - (d % 2)] -= 1; // A unit across it, for leads.
	ld[3 - (d % 2)] += 1;
	for (size_t i = 0; i < rd->s->npart; i++) {
		double b[4];

		sch_box(&rd->s->part[i], b);
		if (rd->placed[i] && i != k && i != m &&
		    !rd->s->part[i].dev->shape->flag && overlap(ld, b)) {
			return 0;
		}
	}
	return 1;
}

// Whether the parts hung across from the pins of part k, where it
// stands, find room with their leads straight out from the pins, a unit
// clear of every body: each is placed as it will be, in its order, and
// all are taken back after.
static int branches_fit(struct reader *rd, size_t k)
{
	size_t np = rd->s->part[k].dev->shape->npin;
	int *was = sch_alloc((np + 1) * sizeof *was);
	int ok = 1;
	int more = 1;

	for (size_t p = 0; p < np; p++) {
		was[p] = rd->pins[rd->base[k] + p].reach;
	}
	rd->placed[k] = 1;
	while (ok && more) {
		more = 0;
		for (size_t m = 0; ok && m < rd->s->npart; m++) {
			if (!hung_across(rd, k, m)) {
				continue;
			}
			ok = place_from(rd, m);
			mark(rd, m, 1);
			more = 1;
			ok = ok && lead_clear(rd, k, m);
		}
	}
	for (size_t m = 0; m < rd->s->npart; m++) {
		if (rd->placed[m] && rd->places[m].kind == FROM &&
		    rd->pins[rd->places[m].pid[0]].part == k) {
			mark(rd, m, 0);
		}
	}
	for (size_t p = 0; p < np; p++) {
		rd->pins[rd->base[k] + p].reach = was[p];
	}
	rd->placed[k] = 0;
	free(was);
	return ok;
}

// Whether the flag of pin r, if it has one, is of a supply or a ground:
// its net is of class power without a word.
static int power_flag(const struct pinrec *r)
{
	return r->flag && r->flag->flag &&
	       (!strcmp(r->flag->flag, "supply") ||
		!strcmp(r->flag->flag, "ground"));
}

// Whether the net of pin i is of class power: a supply or ground flag
// is on it, or a class statement says so.
static int power_net(struct reader *rd, size_t i)
{
	size_t r = root(rd, i);

	for (size_t j = 0; j < rd->npins; j++) {
		if (power_flag(&rd->pins[j]) && root(rd, j) == r) {
			return 1;
		}
	}
	for (size_t j = 0; j < rd->nlaters; j++) {
		const struct later *l = &rd->laters[j];

		if (l->kind == CLASS && l->pid >= 0 &&
		    !strcmp(l->name, "power") &&
		    root(rd, (size_t)l->pid) == r) {
			return 1;
		}
	}
	return 0;
}

// The first pin of part k on a net of part o, and o's pin on it, into
// pr: on a net not of class power if they share one, so a signal and
// not a supply or the ground that the two happen to share; else on one
// of class power.  Of the pins of k only the pin only, unless it is -1.
// Returns whether there is one.
static int shared_pins(struct reader *rd, size_t k, size_t o, size_t only,
		       size_t pr[2])
{
	size_t nk = rd->s->part[k].dev->shape->npin;
	size_t no = rd->s->part[o].dev->shape->npin;

	for (size_t n = 0; n < 2 * nk * no; n++) {
		size_t p = (n / no) % nk;
		size_t r = n % no;

		if ((only != (size_t)-1 && p != only) ||
		    root(rd, rd->base[k] + p) != root(rd, rd->base[o] + r) ||
		    (n < nk * no && power_net(rd, rd->base[k] + p))) {
			continue;
		}
		pr[0] = p;
		pr[1] = r;
		return 1;
	}
	return 0;
}

// Moves where part k stands on part o, op, so that its pin pr[0] lines
// up with o's pin pr[1] across the way, and the wire between them runs
// straight.
static void line_up(struct reader *rd, size_t k, size_t o, const size_t pr[2],
		    struct of_place *op)
{
	struct sch_part *q = &rd->s->part[k];
	struct sch_at a = { 0, 0, 0 };
	struct sch_at b = { 0, 0, 0 };

	q->x = q->y = 0;
	a = sch_pin_at(q, pr[0]);
	b = sch_pin_at(&rd->s->part[o], pr[1]);
	op->ox = b.x - a.x;
	op->oy = b.y - a.y;
}

// Whether a part said to lie lie, placed the way dir of another, lies
// along that way: flat left or right of it, upright up or down.
static int lies_along(int lie, int dir)
{
	return lie && (lie == FLAT) == (dir == SCH_L || dir == SCH_R);
}

// The pins that line part k up with the part o it is placed of (or of
// a group, o -1), into pr: see turn_of.  Returns whether there are such.
static int of_pins(struct reader *rd, size_t k, long o, size_t pr[2])
{
	const struct place *pl = &rd->places[k];
	size_t e = pl->by ? pl->bypin : (size_t)-1;

	return o >= 0 &&
	       shared_pins(rd, k, (size_t)o,
			   lies_along(pl->lie, pl->dir) ? e : (size_t)-1, pr);
}

// Turns part k, placed of the part o (or of a group, o -1), as its
// statement says, flat or upright, and gives the pins that line the
// two up, into pr; returns whether there are such.  A part that lies
// along the way has a pin face back at o: the pin said with by PIN,
// else its first on a net of o, and that pin is the one lined up; with
// neither, and across the way, it is laid with its first pin to the
// left or on top, and lined up as a part that says no word.
static int turn_of(struct reader *rd, size_t k, long o, size_t pr[2])
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	size_t e = pl->by ? pl->bypin : (size_t)-1;
	int along = lies_along(pl->lie, pl->dir);
	int got = of_pins(rd, k, o, pr);

	if (along && got) {
		e = pr[0];
	}
	if (along && e != (size_t)-1) {
		turn_pin(q, e, (pl->dir + 2) % 4);
	} else {
		lay(rd, k);
	}
	return got;
}

// Whether part k, placed the way dir of part o, keeps its body, its
// flags and their text off the first step out of each pin of o that
// points its way, and half a unit round it, where o's wire turns.
static int exits_clear(struct reader *rd, size_t k, size_t o, int dir)
{
	const struct sch_part *a = &rd->s->part[o];
	const struct sch_part *q = &rd->s->part[k];

	for (size_t p = 0; p < a->dev->shape->npin; p++) {
		struct sch_at at = sch_pin_at(a, p);
		double ex = at.x + way_dx[dir];
		double ey = at.y + way_dy[dir];
		double e[4] = { fmin(at.x, ex) - EXIT_ROOM,
				fmin(at.y, ey) - EXIT_ROOM,
				fmax(at.x, ex) + EXIT_ROOM,
				fmax(at.y, ey) + EXIT_ROOM };
		double b[4];

		if (at.dir != dir) {
			continue;
		}
		padded_box(q, CLEAR_PAD, b);
		if (overlap(e, b)) {
			return 0;
		}
		for (size_t r = 0; r < q->dev->shape->npin; r++) {
			long f = rd->pins[rd->base[k] + r].flagpart;

			if (f >= 0 && label_box(rd->s, &rd->s->part[f], b) &&
			    overlap(e, b)) {
				return 0;
			}
		}
	}
	return 1;
}

static int place_of(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	double b[4];
	const struct sch_part *o = NULL;
	struct of_place op = { pl->dir, pl->group != NULL, 0, 0 };
	size_t pr[2] = { 0, 0 };
	int lined = turn_of(rd, k, pl->group ? -1 : (long)pl->part, pr);

	if (!lie_ok(rd, k)) {
		return 0;
	}
	if (pl->group) {
		o = group_box(rd, pl, q, b);
		if (b[2] < b[0]) {
			fault(rd->faults, "%s: no part of %s is placed",
			      rd->where, pl->ref[0]);
			return 0;
		}
	} else {
		o = &rd->s->part[pl->part];
		sch_box(o, b);
	}
	op.ox = o ? o->x : (int)((b[0] + b[2]) / 2);
	op.oy = o ? o->y : (int)((b[1] + b[3]) / 2);
	if (lined) {
		line_up(rd, k, pl->part, pr, &op);
	}
	for (int off = OF_GAP;; off++) {
		if (off > FAR) {
			fault(rd->faults, "%s: no room for %s", rd->where,
			      q->name);
			return 0;
		}
		// Past the box, by how far the group reaches beyond its part.
		place_past(q, &op, b, off);
		if (clear_unit(rd, k) && branches_fit(rd, k) &&
		    (pl->group || exits_clear(rd, k, pl->part, pl->dir))) {
			return 1;
		}
	}
}

// The whole number at or over, and at or under, v.
static int up_int(double v)
{
	double c = ceil(v);

	return (int)c;
}

static int down_int(double v)
{
	double f = floor(v);

	return (int)f;
}

// Places a two-pin part k between two pins placed, lying along the line
// from one to the other and out the way said past all that stands
// between them; its joining pin faces the first, and joins it.
// The span of a part placed between two pins: the way out from the
// line, the way along it, and the reach of the pins along it; and the
// pins.
struct between {
	int dir;
	int along;
	double lo, hi;
	int x[2], y[2];
};

// The span of the part placed by pl between two pins.
static struct between between_span(const struct reader *rd,
				   const struct place *pl)
{
	struct between bt = { pl->dir, SCH_U, NAN, NAN, { 0, 0 }, { 0, 0 } };
	const int *x = bt.x;
	const int *y = bt.y;

	for (int i = 0; i < 2; i++) {
		struct sch_at pin_at =
			sch_pin_at(&rd->s->part[rd->pins[pl->pid[i]].part],
				   rd->pins[pl->pid[i]].pin);

		bt.x[i] = pin_at.x;
		bt.y[i] = pin_at.y;
	}
	if (pl->dir == SCH_U || pl->dir == SCH_D) {
		bt.along = SCH_R;
		bt.lo = x[0] < x[1] ? x[0] : x[1];
		bt.hi = x[0] > x[1] ? x[0] : x[1];
	} else {
		bt.lo = y[0] < y[1] ? y[0] : y[1];
		bt.hi = y[0] > y[1] ? y[0] : y[1];
	}
	return bt;
}

// Moves *edge out the way dir to t, if t is further out.
static void further(int dir, double *edge, double t)
{
	if (dir == SCH_U || dir == SCH_R) {
		*edge = t > *edge ? t : *edge;
	} else {
		*edge = t < *edge ? t : *edge;
	}
}

// The side of the box e that faces the way dir.
static double box_side(int dir, const double e[4])
{
	switch (dir) {
	case SCH_U:
		return e[3];
	case SCH_D:
		return e[1];
	case SCH_R:
		return e[2];
	default:
		return e[0];
	}
}

// The farthest out of part o of the page pg, and its label, that lies
// across the span bt, past edge.
static double part_edge(const struct sch *pg, const struct sch_part *o,
			const struct between *bt, double edge)
{
	double b[4];
	double l[4];
	int has = 0;

	sch_box(o, b);
	has = label_box(pg, o, l);
	for (int pass = 0; pass < 1 + has; pass++) {
		const double *e = pass ? l : b;
		double s0 = bt->along == SCH_R ? e[0] : e[1];
		double s1 = bt->along == SCH_R ? e[2] : e[3];

		if (s1 >= bt->lo - 1 && s0 <= bt->hi + 1) {
			further(bt->dir, &edge, box_side(bt->dir, e));
		}
	}
	for (size_t p = 0; p < o->dev->shape->npin; p++) {
		struct sch_at pin_at = sch_pin_at(o, p);
		double s = bt->along == SCH_R ? pin_at.x : pin_at.y;
		double t = bt->along == SCH_R ? pin_at.y : pin_at.x;

		if (s >= bt->lo - 1 && s <= bt->hi + 1) {
			further(bt->dir, &edge, t);
		}
	}
	return edge;
}

// The farthest out of what lies across the span bt, its labels too, as
// far as it stands in a row out from the line of the two pins: what
// stands out past a gap of BETWEEN_ROOM is another thing, which the part
// stays this side of, not one that stands between the pins.
static double span_edge(struct reader *rd, const struct between *bt)
{
	int out = bt->dir == SCH_U || bt->dir == SCH_R;
	int flat = bt->dir == SCH_R || bt->dir == SCH_L;
	struct between back = *bt;
	double edge = flat ? bt->x[0] : bt->y[0];

	back.dir = (bt->dir + 2) % 4;
	further(bt->dir, &edge, flat ? bt->x[1] : bt->y[1]);
	for (int more = 1; more;) {
		more = 0;
		for (size_t i = 0; i < rd->s->npart; i++) {
			const struct sch_part *o = &rd->s->part[i];
			double far = edge;
			double near = out ? BIG : -BIG;

			if (!rd->placed[i]) {
				continue;
			}
			far = part_edge(rd->s, o, bt, edge);
			near = part_edge(rd->s, o, &back, near);
			if (far != edge &&
			    (out ? near <= edge + BETWEEN_ROOM :
				   near >= edge - BETWEEN_ROOM)) {
				edge = far;
				more = 1;
			}
		}
	}
	return edge;
}

static int place_between(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	struct between bt = { 0, 0, NAN, NAN, { 0, 0 }, { 0, 0 } };
	int dir = pl->dir;
	double edge = dir == SCH_U || dir == SCH_R ? -BIG : BIG;
	int toward = 0;

	if (q->dev->shape->npin != 2) {
		fault(rd->faults, "%s: only a part of two pins goes between",
		      rd->where);
		return 0;
	}
	bt = between_span(rd, pl);
	edge = span_edge(rd, &bt);
	// The pin that joins the first pin faces the end the first is at.
	if (bt.along == SCH_R) {
		toward = bt.x[0] <= bt.x[1] ? SCH_L : SCH_R;
	} else {
		toward = bt.y[0] >= bt.y[1] ? SCH_U : SCH_D;
	}
	turn_pin(q, joining_pin(q, pl, -1), toward);
	if (!lie_ok(rd, k)) {
		return 0;
	}
	for (int off = 2;; off++) {
		int c = (int)((bt.lo + bt.hi) / 2);
		int e = 0;

		if (off > FAR) {
			fault(rd->faults, "%s: no room for %s", rd->where,
			      q->name);
			return 0;
		}
		e = dir == SCH_U || dir == SCH_R ? up_int(edge) + off :
						   down_int(edge) - off;
		q->x = bt.along == SCH_R ? c : e;
		q->y = bt.along == SCH_R ? e : c;
		if (clear_unit(rd, k)) {
			break;
		}
	}
	return 1;
}

// The right edge of what is placed, for a part placed against nothing.
static int right_edge(struct reader *rd)
{
	double x1 = -BIG;

	for (size_t i = 0; i < rd->s->npart; i++) {
		double b[4];

		if (rd->placed[i]) {
			sch_box(&rd->s->part[i], b);
			x1 = b[2] > x1 ? b[2] : x1;
		}
	}
	return up_int(x1);
}

// The unit of part i: the root of its tree.
static size_t unit_of(const struct reader *rd, size_t i)
{
	while (rd->unit[i] != i) {
		i = rd->unit[i];
	}
	return i;
}

// Joins the units of parts i and k.
static void join_units(struct reader *rd, size_t i, size_t k)
{
	rd->unit[unit_of(rd, i)] = unit_of(rd, k);
}

// The length of the group path of a part's name: up to its last dot.
static size_t group_len(const char *name)
{
	const char *dot = strrchr(name, '.');

	return dot ? (size_t)(dot - name) : 0;
}

// Whether the group of path g, n long, holds a part of its own.
static int holds_part(const struct reader *rd, const char *g, size_t n)
{
	for (size_t m = 0; m < rd->s->npart; m++) {
		const char *o = rd->s->part[m].name;

		if (!rd->dead[m] && !rd->s->part[m].dev->shape->flag &&
		    group_len(o) == n && !strncmp(o, g, n)) {
			return 1;
		}
	}
	return 0;
}

// The length of the path of the outermost group round the part named
// a that holds a part of its own (a group of groups alone is passed
// over, as if it were not there), or 0 for a part outside any group.
static size_t outer_group(const struct reader *rd, const char *a)
{
	size_t n = strcspn(a, ".");

	while (a[n] == '.') {
		n = n + 1 + strcspn(a + n + 1, ".");
		if (a[n] == '.' && holds_part(rd, a, n)) {
			return n;
		}
	}
	return 0;
}

// Whether the parts named a and b are in one group of the page: past
// the page's name and the groups that hold no part of their own, their
// paths start with the same group.
static int share_group(const struct reader *rd, const char *a, const char *b)
{
	size_t n = outer_group(rd, a);

	return n && n == outer_group(rd, b) && !strncmp(a, b, n);
}

// Whether the group of the part named outer is round that of the part
// named name: its path starts the other's.
static int group_round(const char *outer, const char *name)
{
	size_t n = group_len(outer);

	return n < group_len(name) && !strncmp(outer, name, n) &&
	       name[n] == '.';
}

// Joins part k to the unit of the part it is placed against, if it is
// placed from a pin, beside a part or between two pins, or of a part of
// a group round its own; any other of, and bottom, join nothing.
static void join_placed(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];

	if (pl->kind == OF && !pl->group &&
	    group_round(rd->s->part[pl->part].name, rd->s->part[k].name)) {
		join_units(rd, k, pl->part);
	}

	if (pl->kind == FROM || pl->kind == BETWEEN) {
		join_units(rd, k, rd->pins[pl->pid[0]].part);
	}
	if (pl->kind == BETWEEN) {
		join_units(rd, k, rd->pins[pl->pid[1]].part);
	}
	if (pl->kind == BESIDE) {
		join_units(rd, k, pl->part);
	}
}

// Whether a pin of part k is on a net not of class power that a pin of
// a part of unit u is on.
static int signal_in_unit(struct reader *rd, size_t k, size_t u)
{
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		size_t a = rd->base[k] + p;
		size_t r = root(rd, a);

		if (power_net(rd, a)) {
			continue;
		}
		for (size_t j = 0; j < rd->npins; j++) {
			size_t o = rd->pins[j].part;

			if (o != k && !rd->dead[o] &&
			    !rd->s->part[o].dev->shape->flag &&
			    unit_of(rd, o) == u && root(rd, j) == r) {
				return 1;
			}
		}
	}
	return 0;
}

// Joins each part placed of a part of another group, the two within
// one group of the page (share_group), to that part's unit if it shares
// a net not of class power with a part of that unit: groups nested in a
// group of parts that carry one another's signals are one block, as if
// their parts were its own.
// Returns whether it joined any.
static int join_signals(struct reader *rd)
{
	int any = 0;

	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];
		size_t u = 0;

		if (rd->dead[k] || pl->kind != OF || pl->group ||
		    rd->places[pl->part].kind == BOTTOM) {
			continue;
		}
		u = unit_of(rd, pl->part);
		if (u != unit_of(rd, k) &&
		    share_group(rd, rd->s->part[pl->part].name,
				rd->s->part[k].name) &&
		    signal_in_unit(rd, k, u)) {
			join_units(rd, k, pl->part);
			any = 1;
		}
	}
	return any;
}

// Sorts the parts into units: the parts of one group, those placed
// against one another and the flags of their pins are one unit.
static void units(struct reader *rd)
{
	size_t n = rd->s->npart;

	rd->unit = sch_alloc((n + 1) * sizeof *rd->unit);
	for (size_t i = 0; i < n; i++) {
		rd->unit[i] = i;
	}
	for (size_t k = 0; k < n; k++) {
		const char *name = rd->s->part[k].name;
		size_t len = group_len(name);

		if (rd->dead[k] || rd->s->part[k].dev->shape->flag) {
			continue;
		}
		join_placed(rd, k);
		for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
			long f = rd->pins[rd->base[k] + p].flagpart;

			if (f >= 0) {
				join_units(rd, (size_t)f, k);
			}
		}
		for (size_t m = 0; len && m < k; m++) {
			const char *other = rd->s->part[m].name;

			if (!rd->s->part[m].dev->shape->flag &&
			    group_len(other) == len &&
			    !strncmp(name, other, len)) {
				join_units(rd, k, m);
				break;
			}
		}
	}
	while (join_signals(rd)) {
		// Each join may bring the signals for another.
	}
}

// Whether part i stands in a unit of the drawing: placed, and not in
// the row at the bottom.
static int in_units(const struct reader *rd, size_t i)
{
	return rd->placed[i] && !rd->dead[i] && !rd->s->part[i].bottom;
}

// The unit part k, placed of a part or of a group, is placed of: its
// part's, or that of the first part of its group.
static size_t target_unit(const struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];

	if (!pl->group) {
		return unit_of(rd, pl->part);
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (!rd->dead[i] && rd->places[i].kind != BOTTOM &&
		    !rd->s->part[i].dev->shape->flag &&
		    !strncmp(rd->s->part[i].name, pl->group,
			     strlen(pl->group))) {
			return unit_of(rd, i);
		}
	}
	return unit_of(rd, k);
}

// Whether part k is placed of a part or a group of another unit: such
// a part starts the block of its unit, and the block is placed whole
// (place_block).
static int placed_out(const struct reader *rd, size_t k)
{
	return rd->places[k].kind == OF && target_unit(rd, k) != unit_of(rd, k);
}

// The order the placements wait in: branches and parallels first, then
// what continues a line, then parts placed next to others, parts placed
// between, and last parts placed against nothing.
static int rank(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];

	if (pl->kind == FROM) {
		int d = 0;
		const struct pinrec *a = &rd->pins[pl->pid[0]];

		{
			struct sch_at pin_at =
				sch_pin_at(&rd->s->part[a->part], a->pin);
			d = pin_at.dir;
		}
		return pl->dir == d ? 1 : 0;
	}
	switch (pl->kind) {
	case BESIDE:
		return 0;
	case OF:
		return 2;
	case BETWEEN:
		return 3;
	default:
		return 4;
	}
}

// Whether a part waits to be hung the way dir from a pin past pin pid,
// on its part.
static int waits_ahead(struct reader *rd, size_t pid, int dir)
{
	for (size_t m = 0; m < rd->s->npart; m++) {
		const struct place *pl = &rd->places[m];

		if (!rd->placed[m] && !rd->dead[m] && pl->kind == FROM &&
		    pl->dir == dir && ahead(rd, pid, pl->pid[0], dir)) {
			return 1;
		}
	}
	return 0;
}

static int ready(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];

	switch (pl->kind) {
	case FROM:
		// A branch waits for those hung its way from the pins past it.
		return !waits_ahead(rd, pl->pid[0], pl->dir) &&
		       rd->placed[rd->pins[pl->pid[0]].part];
	case OF:
		// One that starts its block waits on nothing; of a group of
		// its own block, on the parts the group has in the block.
		if (placed_out(rd, k)) {
			return 1;
		}
		for (size_t i = 0; pl->group && i < rd->s->npart; i++) {
			if (i != k && !rd->placed[i] && !rd->dead[i] &&
			    unit_of(rd, i) == unit_of(rd, k) &&
			    !strncmp(rd->s->part[i].name, pl->group,
				     strlen(pl->group))) {
				return 0;
			}
		}
		return pl->group || rd->placed[pl->part];
	case BESIDE:
		return rd->placed[pl->part];
	case BETWEEN:
		return rd->placed[rd->pins[pl->pid[0]].part] &&
		       rd->placed[rd->pins[pl->pid[1]].part];
	default:
		return 1;
	}
}

// The best ranked part of the block being laid out that is ready to
// place, of those placed between pins if between is set, else of the
// others; or -1.
static long best_ready(struct reader *rd, int between)
{
	long best = -1;

	for (size_t k = 0; k < rd->s->npart; k++) {
		if (rd->placed[k] || rd->dead[k] || rd->laid[k] ||
		    (rd->block >= 0 && unit_of(rd, k) != (size_t)rd->block) ||
		    rd->s->part[k].dev->shape->flag || !ready(rd, k) ||
		    rd->places[k].kind == BOTTOM ||
		    (rd->places[k].kind == BETWEEN) != between) {
			continue;
		}
		if (best < 0 || rank(rd, k) < rank(rd, (size_t)best)) {
			best = (long)k;
		}
	}
	return best;
}

// Places part k against nothing: at the first clear place right of all
// that is placed, flat or upright if it says so.  Returns 0 on a fault.
static int place_root(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	int any = 0;

	lay(rd, k);
	if (!lie_ok(rd, k)) {
		return 0;
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		any = any || rd->placed[i];
	}
	q->x = any ? right_edge(rd) + ROOT_GAP : 0;
	q->y = 0;
	while (!clear_unit(rd, k)) {
		q->x++;
	}
	return 1;
}

// Places part k, placed of a part or a group of another unit, as the
// first part of its block: turned as place_of turns it, where the
// block's own places are counted from.  The block is moved to the part
// or the group once it is laid out (place_block).  A block has one
// such part: a second is a fault that names the first.
static int place_seed(struct reader *rd, size_t k)
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	long first = rd->seed[unit_of(rd, k)];
	size_t pr[2] = { 0, 0 };

	if (first >= 0) {
		fault(rd->faults,
		      "%s: the block of %s is placed already, by %s (line %d); "
		      "place %s of a part of its own block",
		      rd->where, q->name, rd->s->part[first].name,
		      rd->s->part[first].line, q->name);
		return 0;
	}
	(void)turn_of(rd, k, pl->group ? -1 : (long)pl->part, pr);
	q->x = q->y = 0;
	return lie_ok(rd, k);
}

// Places the parts that are ready, the best ranked first, but not
// those placed between pins unless between is set.
static void place_ready(struct reader *rd, int between)
{
	for (;;) {
		long best = best_ready(rd, between);
		int ok = 1;

		if (best < 0) {
			return;
		}
		// A part placed next to others keeps off their flags: those
		// stand first, all their branches being hung by now.
		if (rd->places[best].kind == OF ||
		    rd->places[best].kind == ROOT) {
			place_flags(rd);
		}
		at_line(rd, rd->places[best].line);
		switch (rd->places[best].kind) {
		case FROM:
			ok = place_from(rd, (size_t)best);
			if (ok) {
				tell_lead(rd, (size_t)best);
			}
			break;
		case BESIDE:
			ok = place_beside(rd, (size_t)best);
			break;
		case OF:
			ok = placed_out(rd, (size_t)best) ?
				     place_seed(rd, (size_t)best) :
				     place_of(rd, (size_t)best);
			break;
		case BETWEEN:
			ok = place_between(rd, (size_t)best);
			break;
		default:
			ok = place_root(rd, (size_t)best);
			break;
		}
		if (ok) {
			size_t u = unit_of(rd, (size_t)best);

			commit(rd, (size_t)best);
			rd->seed[u] = rd->seed[u] < 0 ? best : rd->seed[u];
		} else {
			rd->dead[best] =
				1; // Told, and left out of the drawing.
		}
	}
}

// Stands the flag of pin i, whose way out is taken, aside: a unit out
// along the wire of the pin a stub leaves it across, and the flag
// stands at its end, facing the wire.  The stub goes up from a wire
// that runs flat, right from one that stands, or the other way, and is
// as short as stands clear, a unit at the least.
static void stand_aside(struct reader *rd, size_t i)
{
	const struct pinrec *r = &rd->pins[i];
	struct sch_part *f = &rd->s->part[r->flagpart];
	struct sch_at at = sch_pin_at(&rd->s->part[r->part], r->pin);
	int flat = at.dir == SCH_R || at.dir == SCH_L;
	const struct label_try lt = { -1, (long)r->part };

	for (int off = 1; off <= FAR; off++) {
		for (int t = 0; t < 2; t++) {
			int side = (flat ? SCH_U : SCH_R) + (2 * t);

			f->rot = ((side + 2) % 4 - f->dev->shape->pin[0].dir +
				  4) % 4;
			f->x = at.x + way_dx[at.dir] + (way_dx[side] * off);
			f->y = at.y + way_dy[at.dir] + (way_dy[side] * off);
			if (clear(rd, f, (long)r->part) &&
			    label_clear(rd, f, &lt)) {
				return;
			}
		}
	}
}

// Places the supplies and the ports of the sheet, past the branches of
// their pins, on the parts placed so far; aside, of a pin whose way out
// is taken.
static void place_flags(struct reader *rd)
{
	for (size_t i = 0; i < rd->npins; i++) {
		const struct pinrec *r = &rd->pins[i];
		struct sch_part *f = NULL;
		int d = 0;

		if (r->flagpart < 0 || rd->placed[r->flagpart] ||
		    !rd->placed[r->part]) {
			continue;
		}
		f = &rd->s->part[r->flagpart];
		d = sch_pin_at(&rd->s->part[r->part], r->pin).dir;
		if (taken(rd, i)) {
			stand_aside(rd, i);
		}
		for (int off = column(rd, r->part, d); !taken(rd, i); off++) {
			put_flag(rd, i, off);
			if (clear(rd, f, (long)r->part) ||
			    off > r->reach + FAR) {
				break;
			}
		}
		rd->placed[r->flagpart] = 1;
		f->placed = 1;
	}
}

// Moves part k, and the flags of its pins, by (dx, dy).
static void move_unit(struct reader *rd, size_t k, int dx, int dy)
{
	rd->s->part[k].x += dx;
	rd->s->part[k].y += dy;
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		long f = rd->pins[rd->base[k] + p].flagpart;

		if (f >= 0) {
			rd->s->part[f].x += dx;
			rd->s->part[f].y += dy;
		}
	}
}

// Whether part k, placed and then moved, stands clear of the others,
// its flags too: as clear_unit, the part and its flags out of the
// placed while they are tried.
static int clear_moved(struct reader *rd, size_t k)
{
	int ok = 0;

	rd->placed[k] = 0;
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		long f = rd->pins[rd->base[k] + p].flagpart;

		if (f >= 0) {
			rd->placed[f] = 0;
		}
	}
	ok = clear_unit(rd, k);
	rd->placed[k] = 1;
	for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
		long f = rd->pins[rd->base[k] + p].flagpart;

		if (f >= 0) {
			rd->placed[f] = 1;
		}
	}
	return ok;
}

// Lays each part and the parts beside it as an even row in parallel
// about the line the part was placed on: PAIR_GAP apart, the row's
// middle on the line, so no one of two stands on it; and joins their
// pins of a kind by wires, the bars, which the line meets in their
// middle.  If the row is not clear, it stays as it was placed.
// A row of parts in parallel: the parts, their number, and whether the
// row runs along x.
struct row {
	size_t *k;
	size_t n;
	int across;
};

// Sorts the row in the order its parts stand, from low to high across
// the line.
static void sort_row(const struct reader *rd, struct row *rw)
{
	size_t *row = rw->k;

	for (size_t i = 1; i < rw->n; i++) {
		for (size_t j = i; j > 0; j--) {
			const struct sch_part *p = &rd->s->part[row[j - 1]];
			const struct sch_part *q = &rd->s->part[row[j]];
			size_t t = row[j - 1];

			if ((rw->across ? q->x - p->x : q->y - p->y) >= 0) {
				break;
			}
			row[j - 1] = row[j];
			row[j] = t;
		}
	}
}

// Moves the parts of the row to stand PAIR_GAP apart about line, and
// back if they are not clear there; returns whether they are.
static int lay_row(struct reader *rd, const struct row *rw, int line)
{
	size_t n = rw->n;
	int *was = sch_alloc(2 * n * sizeof *was);
	int ok = 1;

	for (size_t i = 0; i < n; i++) {
		const struct sch_part *q = &rd->s->part[rw->k[i]];
		int to = line + ((2 * (int)i - (int)(n - 1)) * PAIR_GAP / 2);
		int d = to - (rw->across ? q->x : q->y);

		was[2 * i] = q->x;
		was[(2 * i) + 1] = q->y;
		move_unit(rd, rw->k[i], rw->across ? d : 0, rw->across ? 0 : d);
	}
	for (size_t i = 0; i < n && ok; i++) {
		ok = clear_moved(rd, rw->k[i]);
	}
	for (size_t i = 0; i < n && !ok; i++) {
		const struct sch_part *q = &rd->s->part[rw->k[i]];

		move_unit(rd, rw->k[i], was[2 * i] - q->x,
			  was[(2 * i) + 1] - q->y);
	}
	free(was);
	return ok;
}

// Joins the pins of a kind of the parts of the row, of the pins of part
// b, by the bars.
static void bar_hints(struct reader *rd, size_t b, const struct row *rw)
{
	for (size_t i = 0; i + 1 < rw->n; i++) {
		for (size_t p = 0; p < rd->s->part[b].dev->shape->npin; p++) {
			struct sch_hint h = { { rw->k[i], rw->k[i + 1] },
					      { p, p },
					      -1,
					      0 };

			rd->s->hint = grow(rd->s->hint, rd->s->nhint,
					   sizeof *rd->s->hint);
			rd->s->hint[rd->s->nhint++] = h;
		}
	}
}

static void center_besides(struct reader *rd)
{
	size_t *row = sch_alloc((rd->s->npart + 1) * sizeof *row);

	for (size_t b = 0; b < rd->s->npart; b++) {
		struct row rw = { row, 1, 0 };
		int line = 0;

		row[0] = b;
		for (size_t k = 0; rd->placed[b] && k < rd->s->npart; k++) {
			if (rd->placed[k] && rd->places[k].kind == BESIDE &&
			    rd->places[k].part == b) {
				row[rw.n++] = k;
			}
		}
		if (rw.n < 2) {
			continue;
		}
		// Across the line: along x if the twin stands beside it so.
		rw.across = rd->s->part[row[1]].x != rd->s->part[b].x;
		sort_row(rd, &rw);
		line = rw.across ? rd->s->part[b].x : rd->s->part[b].y;
		if (lay_row(rd, &rw, line)) {
			bar_hints(rd, b, &rw);
			if (rd->lib->verbose) {
				trace(rd, b,
				      "its parts in parallel about its line",
				      0);
			}
		}
	}
	free(row);
}

// The lower left corner of all that is placed, labels too, and of the
// origin, into c.
static void lower_left(struct reader *rd, double c[2])
{
	c[0] = 0;
	c[1] = 0;
	for (size_t i = 0; i < rd->s->npart; i++) {
		double b[4];

		if (!rd->placed[i]) {
			continue;
		}
		sch_box(&rd->s->part[i], b);
		c[0] = fmin(c[0], b[0]);
		c[1] = fmin(c[1], b[1]);
		if (label_box(rd->s, &rd->s->part[i], b)) {
			c[0] = fmin(c[0], b[0]);
			c[1] = fmin(c[1], b[1]);
		}
	}
}

// Whether part k is joined by its flags alone: each pin of it in use
// has a flag.
static int only_flags(const struct reader *rd, size_t k)
{
	const struct sch_part *q = &rd->s->part[k];

	for (size_t p = rd->base[k]; p < rd->base[k] + q->dev->shape->npin;
	     p++) {
		if (rd->pins[p].used && rd->pins[p].flagpart < 0) {
			return 0;
		}
	}
	return 1;
}

// Whether part i is of the row at the bottom by its statement: placed
// there, or from, beside or between pins of a part that is.
static int row_part(const struct reader *rd, size_t i)
{
	for (size_t n = 0; n <= rd->s->npart; n++) {
		const struct place *pl = &rd->places[i];

		if (pl->kind == BOTTOM) {
			return 1;
		}
		if (pl->kind == FROM || pl->kind == BETWEEN) {
			i = rd->pins[pl->pid[0]].part;
		} else if (pl->kind == BESIDE) {
			i = pl->part;
		} else {
			return 0;
		}
	}
	return 0;
}

// Whether part k of the row at the bottom is joined to the drawing by
// its flags alone: no statement joins a pin of it to a pin of a part
// out of the row.  If not, it is told and left out.
static int flags_alone(struct reader *rd, size_t k)
{
	size_t np = rd->s->part[k].dev->shape->npin;

	for (size_t n = 0; n < np * rd->npins; n++) {
		size_t p = rd->base[k] + (n / rd->npins);
		size_t j = n % rd->npins;
		size_t o = rd->pins[j].part;

		if (set_of(rd, j) != set_of(rd, p) ||
		    rd->s->part[o].dev->shape->flag || row_part(rd, o)) {
			continue;
		}
		at_line(rd, rd->places[k].line);
		fault(rd->faults,
		      "%s: the row at the bottom is joined to the drawing by "
		      "its flags alone, and %s is wired to %s",
		      rd->where, rd->s->part[k].name, rd->s->part[o].name);
		rd->dead[k] = 1;
		return 0;
	}
	return 1;
}

// Ties each part joined by its flags alone and placed of a part to that
// part, for the drawing: no wire holds it to the part's block, and the
// spread of the blocks would leave it behind.
static void tie_flag_parts(struct reader *rd)
{
	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];

		if (rd->laid[k] && pl->kind == OF && !pl->group &&
		    !rd->s->part[k].dev->shape->flag && only_flags(rd, k)) {
			rd->s->part[k].tie = (long)pl->part;
		}
	}
}

// Places the parts said to be at the bottom in one row, in the order of
// the source, from the left of all there is and BOTTOM_GAP under it; the
// drawer moves the row to the foot of the sheet.  The parts placed from,
// beside or between the pins of one are placed right after it, as they
// are in a block, and are of the row with their flags: the next part of
// the row keeps clear of them.  The row is joined to the drawing by its
// flags alone.
static void place_bottom(struct reader *rd)
{
	size_t n = rd->s->npart;
	int *was = sch_alloc((n + 1) * sizeof *was);
	double c[2];

	memcpy(was, rd->placed, n * sizeof *was);
	lower_left(rd, c);
	for (size_t k = 0; k < n; k++) {
		if (!rd->s->part[k].dev->shape->flag && !rd->dead[k] &&
		    row_part(rd, k)) {
			(void)flags_alone(rd, k);
		}
	}
	for (size_t k = 0; k < n; k++) {
		struct sch_part *q = &rd->s->part[k];

		if (rd->places[k].kind != BOTTOM || rd->dead[k]) {
			continue;
		}
		at_line(rd, rd->places[k].line);
		lay(rd, k);
		if (!lie_ok(rd, k)) {
			rd->dead[k] = 1;
			continue;
		}
		q->x = down_int(c[0]);
		q->y = down_int(c[1]) - BOTTOM_GAP;
		while (!clear_unit(rd, k)) {
			q->x++;
		}
		commit(rd, k);
		c[0] = q->x;
		place_ready(rd, 0);
		place_flags(rd);
		place_ready(rd, 1);
	}
	place_flags(rd);
	for (size_t i = 0; i < n; i++) {
		rd->s->part[i].bottom = rd->placed[i] && !was[i];
	}
	free(was);
}

// Whether the box a, room out, meets the box of part o or its label
// (the text of a flag).
static int meets_room(const struct reader *rd, const double a[4],
		      const struct sch_part *o, double room)
{
	const double r[4] = { a[0] - room, a[1] - room, a[2] + room,
			      a[3] + room };
	double b[4];
	double lb[4];

	padded_box(o, CLEAR_PAD, b);
	return overlap(r, b) || (label_box(rd->s, o, lb) && overlap(r, lb));
}

// Whether parts i and k keep the room: the box of i and its label (or
// its flag's text), room out, meet neither the box of k nor its label.
static int parts_apart(const struct reader *rd, size_t i, size_t k, double room)
{
	const struct sch_part *q = &rd->s->part[i];
	const struct sch_part *o = &rd->s->part[k];
	double a[4];

	padded_box(q, q->dev->shape->flag ? 0 : CLEAR_PAD, a);
	if (meets_room(rd, a, o, room)) {
		return 0;
	}
	return !label_box(rd->s, q, a) || !meets_room(rd, a, o, room);
}

// Whether the leads of part i keep clear of part k: no pin of the one
// on a pin of the other, in its body or its label, or on the point just
// out from a pin, as clear has it of a part being placed.
static int leads_apart(const struct reader *rd, size_t i, size_t k)
{
	const struct sch_part *q = &rd->s->part[i];
	const struct sch_part *o = &rd->s->part[k];
	struct clear_boxes cb;

	padded_box(q, q->dev->shape->flag ? 0 : CLEAR_PAD, cb.a);
	padded_box(o, CLEAR_PAD, cb.b);
	cb.has_lb = label_box(rd->s, o, cb.lb);
	for (size_t p = 0; p < o->dev->shape->npin; p++) {
		if (!pins_clear(q, sch_pin_at(o, p), &cb)) {
			return 0;
		}
	}
	return 1;
}

// Whether the block of unit u stands clear of the blocks placed before
// it, the parts of other units that stand: its bodies, labels and leads
// off theirs, and by the room of units from unit t, the one it was
// placed of, or -1.  If not, the part it meets comes back in *met.
static int block_clear(const struct reader *rd, size_t u, long t, size_t *met)
{
	size_t n = rd->s->npart;

	for (size_t i = 0; i < n; i++) {
		if (!in_units(rd, i) || unit_of(rd, i) != u) {
			continue;
		}
		for (size_t k = 0; k < n; k++) {
			size_t o = unit_of(rd, k);

			if (in_units(rd, k) && o != u &&
			    (!parts_apart(rd, i, k,
					  (long)o == t ? UNIT_ROOM : 0) ||
			     !leads_apart(rd, i, k))) {
				*met = k;
				return 0;
			}
		}
	}
	return 1;
}

// Moves the parts of unit u, their flags with them, by dx, dy.
static void shift_unit(struct reader *rd, size_t u, int dx, int dy)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (in_units(rd, i) && unit_of(rd, i) == u) {
			rd->s->part[i].x += dx;
			rd->s->part[i].y += dy;
		}
	}
}

// Shows the parts laid out of unit u, or hides them (on 0): a hidden
// part is as one not placed, in the way of nothing.
static void show_unit(struct reader *rd, size_t u, int on)
{
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (rd->laid[i] && unit_of(rd, i) == u) {
			rd->placed[i] = on;
			rd->s->part[i].placed = on;
		}
	}
}

// Whether part k is placed of a group, or of a part of a group, that k
// is not in: its block keeps the room of units from that one.
static int placed_apart(const struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	const char *name = rd->s->part[k].name;
	const char *other = NULL;
	size_t len = 0;

	if (pl->kind != OF || !in_units(rd, k)) {
		return 0;
	}
	if (pl->group) {
		return strncmp(name, pl->group, strlen(pl->group)) != 0;
	}
	other = rd->s->part[pl->part].name;
	len = group_len(other);
	return unit_of(rd, k) != unit_of(rd, pl->part) &&
	       (group_len(name) != len || strncmp(name, other, len) != 0);
}

// The box of the bodies of the parts of unit u, into b.
static void unit_box(const struct reader *rd, size_t u, double b[4])
{
	b[0] = b[1] = EMPTY_BOX;
	b[2] = b[3] = -EMPTY_BOX;
	for (size_t i = 0; i < rd->s->npart; i++) {
		double c[4];

		if (!in_units(rd, i) || rd->s->part[i].dev->shape->flag ||
		    unit_of(rd, i) != u) {
			continue;
		}
		sch_box(&rd->s->part[i], c);
		grow_box(b, c);
	}
}

// Ties the parts of the unit of part k, placed of a part, to that part
// for the drawing, which keeps them together; and, if k shares no net
// with the part, so that no pin of the one is lined up with a pin of
// the other, moves the unit so the box of its bodies stands centered
// on the part across the way.
static void center_on(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	int a = pl->dir % 2 ? 0 : 1; // The axis across: x for up or down.
	size_t pr[2] = { 0, 0 };
	double b[4];
	double o[4];
	int sh = 0;

	unit_box(rd, unit_of(rd, k), b);
	sch_box(&rd->s->part[pl->part], o);
	if (b[2] < b[0]) {
		return;
	}
	if (!of_pins(rd, k, (long)pl->part, pr)) {
		sh = (int)lround(((o[a] + o[a + 2]) - (b[a] + b[a + 2])) /
				 2);
		shift_unit(rd, unit_of(rd, k), a ? 0 : sh, a ? sh : 0);
	}
	for (size_t i = 0; i < rd->s->npart; i++) {
		if (in_units(rd, i) && unit_of(rd, i) == unit_of(rd, k)) {
			rd->s->part[i].tie = (long)pl->part;
		}
	}
}

// Where part k, which starts its block, stands by its statement next
// to the part or the group it is placed of, into at: as place_of has
// it, OF_GAP past the box.  Returns 0, with a fault, if the group has
// no part placed.
static int seed_place(struct reader *rd, size_t k, int at[2])
{
	struct sch_part *q = &rd->s->part[k];
	const struct place *pl = &rd->places[k];
	const struct sch_part *o = NULL;
	struct of_place op = { pl->dir, pl->group != NULL, 0, 0 };
	const int was[2] = { q->x, q->y };
	size_t pr[2] = { 0, 0 };
	double b[4];

	if (pl->group) {
		o = group_box(rd, pl, q, b);
		if (b[2] < b[0]) {
			fault(rd->faults, "%s: no part of %s is placed",
			      rd->where, pl->ref[0]);
			return 0;
		}
	} else {
		o = &rd->s->part[pl->part];
		sch_box(o, b);
	}
	op.ox = o ? o->x : (int)((b[0] + b[2]) / 2);
	op.oy = o ? o->y : (int)((b[1] + b[3]) / 2);
	if (!pl->group && of_pins(rd, k, (long)pl->part, pr)) {
		line_up(rd, k, pl->part, pr, &op);
	}
	place_past(q, &op, b, OF_GAP);
	at[0] = q->x;
	at[1] = q->y;
	q->x = was[0];
	q->y = was[1];
	return 1;
}

// Places the block that part k started, laid out already, against the
// blocks placed before it, whole: its first part where its statement
// says (next to the part or the group it is placed of, by the pins of
// a net it shares with the part lined up across the way; against
// nothing, ROOT_GAP right of all that stands), a block placed of a part
// of another group that shares no net with it centered on that part
// across the way; then the block moves on the way said, a unit at a
// time, to the first place where it is clear of all that stands, by
// the room of units from the block it was placed of.  Nothing that
// stands is moved.  A block that finds no such place within FAR is a
// fault that names the part in its way at the last place tried, and
// stays where it began.
static void place_block(struct reader *rd, size_t k)
{
	const struct place *pl = &rd->places[k];
	const struct sch_part *q = &rd->s->part[k];
	size_t u = unit_of(rd, k);
	int of = pl->kind == OF;
	int d = of ? pl->dir : SCH_R;
	int at[2] = { q->x, q->y };
	int any = 0;
	int steps = 0;
	long t = -1;
	size_t met = 0;

	at_line(rd, pl->line);
	for (size_t i = 0; i < rd->s->npart; i++) {
		any = any || rd->placed[i];
	}
	if (of && !seed_place(rd, k, at)) {
		rd->dead[k] = 1;
		return;
	}
	if (!of && any) {
		at[0] = right_edge(rd) + ROOT_GAP;
	}
	show_unit(rd, u, 1);
	shift_unit(rd, u, at[0] - q->x, at[1] - q->y);
	if (placed_apart(rd, k)) {
		t = (long)target_unit(rd, k);
		if (!pl->group) {
			center_on(rd, k);
		}
	}
	met = of && !pl->group ? pl->part : 0;
	while (!block_clear(rd, u, t, &met) ||
	       (of && !pl->group && !exits_clear(rd, k, pl->part, d))) {
		if (of && steps == FAR) {
			fault(rd->faults,
			      "%s: no room for the block of %s within %d "
			      "units %s of where it is placed: %s (line %d) "
			      "is in its way at the last",
			      rd->where, q->name, FAR, way_name[d],
			      rd->s->part[met].name, rd->s->part[met].line);
			shift_unit(rd, u, -way_dx[d] * steps,
				   -way_dy[d] * steps);
			break;
		}
		shift_unit(rd, u, way_dx[d], way_dy[d]);
		steps++;
	}
	if (rd->lib->verbose) {
		char text[TRACE_LEN];

		(void)snprintf(text, sizeof text,
			       "its block placed whole, %d units %s of "
			       "where it says to be clear",
			       steps, way_name[d]);
		trace(rd, k, text, 0);
	}
}

// The part that started the next block to place: the first in the
// source, placed of a part or a group, whose part stands, or all the
// parts of whose group stand; if there is none, the first placed
// against nothing; or -1.  done tells the blocks placed, by unit.
static long next_block(const struct reader *rd, const int *done)
{
	long root = -1;

	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];
		size_t u = unit_of(rd, k);
		int stands = 1;

		if (rd->seed[u] != (long)k || done[u] || rd->dead[k]) {
			continue;
		}
		if (pl->kind != OF) {
			root = root < 0 ? (long)k : root;
			continue;
		}
		for (size_t i = 0; pl->group && i < rd->s->npart; i++) {
			if (i != k && !rd->placed[i] && !rd->dead[i] &&
			    !strncmp(rd->s->part[i].name, pl->group,
				     strlen(pl->group))) {
				stands = 0;
			}
		}
		if (pl->group ? stands : rd->placed[pl->part]) {
			return (long)k;
		}
	}
	return root;
}

// Places the blocks against each other, each whole, one at a time.
static void place_blocks(struct reader *rd)
{
	int *done = sch_alloc((rd->s->npart + 1) * sizeof *done);

	for (;;) {
		long k = next_block(rd, done);

		if (k < 0) {
			break;
		}
		done[unit_of(rd, (size_t)k)] = 1;
		place_block(rd, (size_t)k);
	}
	free(done);
}

// Lays out each block alone: the parts of one unit are placed against
// one another, their flags and those between pins too, with nothing of
// any other unit in their way, and then hidden until the blocks are
// placed (place_blocks).
static void lay_blocks(struct reader *rd)
{
	for (size_t u = 0; u < rd->s->npart; u++) {
		if (unit_of(rd, u) != u) {
			continue;
		}
		rd->block = (long)u;
		place_ready(rd, 0);
		place_flags(rd);
		place_ready(rd, 1);
		place_flags(rd);
		center_besides(rd);
		for (size_t i = 0; i < rd->s->npart; i++) {
			rd->laid[i] = rd->laid[i] || rd->placed[i];
		}
		show_unit(rd, u, 0);
	}
	rd->block = -1;
}

// Says the lead of each part hung near its pin, across the pin's way,
// as a wire from the pin to the part's: the drawing lays it first, and
// lets it cross the wires of the other pins.
static void near_leads(struct reader *rd)
{
	for (size_t k = 0; k < rd->s->npart; k++) {
		const struct place *pl = &rd->places[k];
		const struct pinrec *a = NULL;
		struct sch_hint h = { { 0, k }, { 0, 0 }, -1, 1 };

		if (!rd->placed[k] || pl->kind != FROM || !pl->near) {
			continue;
		}
		a = &rd->pins[pl->pid[0]];
		if (pl->dir == sch_pin_at(&rd->s->part[a->part], a->pin).dir) {
			continue;
		}
		h.part[0] = a->part;
		h.pin[0] = a->pin;
		h.pin[1] = joining_pin(&rd->s->part[k], pl, (pl->dir + 2) % 4);
		rd->s->hint =
			grow(rd->s->hint, rd->s->nhint, sizeof *rd->s->hint);
		rd->s->hint[rd->s->nhint++] = h;
	}
}

// Places all, in this order.  The parts are sorted into units, the
// blocks.  Each block is laid out alone: its parts against others, the
// flags at the ends of lines, then the parts between pins, which keep
// out past them, and the flags of those, and its rows in parallel are
// centered.  Then the blocks are placed against each other, each whole.
// Last comes the row at the bottom.
static void place_all(struct reader *rd)
{
	size_t n = rd->s->npart;

	units(rd);
	rd->laid = sch_alloc((n + 1) * sizeof *rd->laid);
	rd->seed = sch_alloc((n + 1) * sizeof *rd->seed);
	for (size_t i = 0; i < n; i++) {
		rd->seed[i] = -1;
	}
	lay_blocks(rd);
	tie_flag_parts(rd);
	place_blocks(rd);
	place_bottom(rd);
	near_leads(rd);
	for (size_t k = 0; k < rd->s->npart; k++) {
		if (!rd->placed[k] && !rd->dead[k] &&
		    !rd->s->part[k].dev->shape->flag) {
			at_line(rd, rd->places[k].line);
			fault(rd->faults,
			      "%s: %s waits on parts that are never placed",
			      rd->where, rd->s->part[k].name);
		}
	}
}

// Reads a part statement: KIND NAME [VALUE] [rating R] [mpn M]
// [side WAY] [flip] [flat | upright] [WAY from PIN | beside PART [WAY]
// | WAY of PART | between PIN and PIN WAY | bottom] [near] [by PIN].
// Whether a value is as sch(5) has it for the kind: a resistor's, a
// capacitor's or an inductor's a number with its capital unit letter
// right after it (100R, 10.0K, 120P, 1.5U); any other kind's anything.
static int value_ok(const struct sch_shape *sh, const char *v)
{
	const char *units = NULL;
	size_t n = strspn(v, "0123456789.");

	if (!strcmp(sh->name, "resistor")) {
		units = "RKM";
	} else if (!strcmp(sh->name, "capacitor")) {
		units = "PNU";
	} else if (!strcmp(sh->name, "inductor")) {
		units = "NU";
	}

	return !units ||
	       (n && strspn(v, "0123456789") && v[n] && strchr(units, v[n]) &&
		!v[n + 1] && strchr(v, '.') == strrchr(v, '.'));
}

// The unit letters of a value of the kind of shape sh, and an example.
static const char *units_told(const struct sch_shape *sh)
{
	if (!strcmp(sh->name, "resistor")) {
		return "R, K or M: 100R";
	}
	if (!strcmp(sh->name, "capacitor")) {
		return "P, N or U: 120P";
	}
	return "N or U: 1.5U";
}

// Frees what a part statement read so far has made.
static void free_draft(struct sch_part *q, struct place *pl)
{
	free(q->name);
	free(q->value);
	free(q->rating);
	free(q->mpn);
	free(pl->scope);
	free(pl->by);
	free(pl->ref[0]);
	free(pl->ref[1]);
}

// Whether word i of w[0] .. w[n-1] needs a word after it that it lacks.
static int lacks_word(char **w, int n, int i)
{
	return i + 1 >= n &&
	       (dir_word(w[i]) >= 0 || !strcmp(w[i], "rating") ||
		!strcmp(w[i], "by") ||
		!strcmp(w[i], "mpn") || !strcmp(w[i], "side") ||
		!strcmp(w[i], "beside") || !strcmp(w[i], "between"));
}

// Reads the words of a placement of a part statement from w[*i] on,
// into pl: WAY from PIN, WAY of PART, beside PART [WAY], between PIN
// and PIN WAY or bottom; *i is set to its last word.  Returns 1 if it is one,
// 0 if not, -1 on a fault.
static int read_placement(struct reader *rd, char **w, int n, int *i,
			  struct place *pl)
{
	int k = *i;
	int d = dir_word(w[k]);

	if (d >= 0 && k + 2 < n &&
	    (!strcmp(w[k + 1], "from") || !strcmp(w[k + 1], "of"))) {
		pl->kind = w[k + 1][0] == 'f' ? FROM : OF;
		pl->dir = d;
		free(pl->ref[0]);
		pl->ref[0] = sch_strdup(w[k + 2]);
		k += 2;
		if (pl->kind == OF && k + 1 < n &&
		    strspn(w[k + 1], "0123456789") == strlen(w[k + 1])) {
			fault(rd->faults, "%s: WAY of PART takes no number",
			      rd->where);
			return -1;
		}
	} else if (!strcmp(w[k], "bottom")) {
		pl->kind = BOTTOM;
	} else if (!strcmp(w[k], "beside")) {
		pl->kind = BESIDE;
		free(pl->ref[0]);
		pl->ref[0] = sch_strdup(w[++k]);
		if (k + 1 < n && dir_word(w[k + 1]) >= 0) {
			pl->dir = dir_word(w[++k]);
		}
	} else if (!strcmp(w[k], "between")) {
		if (k + 4 >= n || strcmp(w[k + 2], "and") != 0 ||
		    dir_word(w[k + 4]) < 0) {
			fault(rd->faults, "%s: between PIN and PIN WAY",
			      rd->where);
			return -1;
		}
		pl->kind = BETWEEN;
		free(pl->ref[0]);
		free(pl->ref[1]);
		pl->ref[0] = sch_strdup(w[k + 1]);
		pl->ref[1] = sch_strdup(w[k + 3]);
		pl->dir = dir_word(w[k + 4]);
		k += 4;
	} else {
		return 0;
	}
	*i = k;
	return 1;
}

// Reads the words of a part statement past its name, w[2] .. w[n-1],
// into q and pl, its value into *value; returns 0 on a fault.
static int read_part_words(struct reader *rd, char **w, int n,
			   struct sch_part *q, struct place *pl,
			   const char **value)
{
	for (int i = 2; i < n; i++) {
		int got = 0;

		if (!strcmp(w[i], "flip")) {
			q->flip = 1;
			continue;
		}
		if (!strcmp(w[i], "near")) {
			pl->near = 1;
			continue;
		}
		if (!strcmp(w[i], "flat") || !strcmp(w[i], "upright")) {
			int lie = w[i][0] == 'f' ? FLAT : UPRIGHT;

			if (pl->lie && pl->lie != lie) {
				fault(rd->faults,
				      "%s: flat or upright, not both",
				      rd->where);
				return 0;
			}
			pl->lie = lie;
			continue;
		}
		if (lacks_word(w, n, i)) {
			fault(rd->faults, "%s: %s needs a word after it",
			      rd->where, w[i]);
			return 0;
		}
		got = read_placement(rd, w, n, &i, pl);
		if (got < 0) {
			return 0;
		}
		if (got) {
			continue;
		}
		if (!strcmp(w[i], "rating")) {
			free(q->rating);
			q->rating = sch_strdup(w[++i]);
		} else if (!strcmp(w[i], "mpn")) {
			free(q->mpn);
			q->mpn = sch_strdup(w[++i]);
		} else if (!strcmp(w[i], "by")) {
			free(pl->by);
			pl->by = sch_strdup(w[++i]);
		} else if (!strcmp(w[i], "side")) {
			q->side = side_of(w[++i]);
			if (q->side < 0) {
				fault(rd->faults,
				      "%s: side is right, above, left or below",
				      rd->where);
				return 0;
			}
		} else if (!*value && dir_word(w[i]) < 0) {
			*value = w[i];
		} else {
			fault(rd->faults, "%s: what is %s?", rd->where, w[i]);
			return 0;
		}
	}
	return 1;
}

// The device of part q, of shape sh and value value (or NULL): of its
// pin table, if it has one; returns NULL on a fault.
static struct sch_device *
part_device(struct reader *rd, const struct sch_shape *sh, const char *value)
{
	char *table = value ? find_table(rd, value) : NULL;
	struct sch_device *dev = NULL;

	if (table) {
		dev = device(rd, rd->s->lib, rd->s->nlib, table, rd->where);
		free(table);
		if (dev->shape != sh) {
			fault(rd->faults, "%s: %s is drawn as %s, not %s",
			      rd->where, value, dev->shape->name, sh->name);
			return NULL;
		}
		return dev;
	}
	dev = device(rd, rd->s->lib, rd->s->nlib, sh->name, rd->where);
	for (size_t p = 0; p < sh->npin; p++) {
		if (!isdigit((unsigned char)sh->pin[p].name[0])) {
			fault(rd->faults,
			      "%s: a %s needs a part number with a pin "
			      "table",
			      rd->where, sh->name);
			return NULL;
		}
	}
	return dev;
}

// Looks up the pin a part statement says to join by, by PIN, a pin of
// the part q itself by its name or number, into pl; returns 0 on a
// fault.
static int by_pin(struct reader *rd, const struct sch_part *q, struct place *pl)
{
	const struct sch_shape *sh = q->dev->shape;

	if (pl->kind == OF && !lies_along(pl->lie, pl->dir)) {
		fault(rd->faults,
		      "%s: by PIN with of goes with flat left or right, "
		      "upright up or down",
		      rd->where);
		return 0;
	}
	if (pl->kind != FROM && pl->kind != BETWEEN && pl->kind != OF) {
		fault(rd->faults,
		      "%s: by PIN goes with from, between or of", rd->where);
		return 0;
	}
	for (pl->bypin = 0; pl->bypin < sh->npin; pl->bypin++) {
		if (!strcmp(sh->pin[pl->bypin].name, pl->by) ||
		    !strcmp(q->dev->pnum[pl->bypin], pl->by)) {
			return 1;
		}
	}
	fault(rd->faults, "%s: %s has no pin %s", rd->where, q->name, pl->by);
	return 0;
}

static void read_part(struct reader *rd, struct sch_shape *sh, char **w, int n)
{
	struct sch_part q;
	struct place pl;
	const char *value = NULL;

	memset(&q, 0, sizeof q);
	memset(&pl, 0, sizeof pl);
	q.side = -1;
	q.line = rd->line_no;
	pl.kind = ROOT;
	pl.dir = -1;
	pl.line = rd->line_no;
	if (n < 2) {
		fault(rd->faults, "%s: %s NAME ...", rd->where, w[0]);
		return;
	}
	pl.scope = sch_strdup(rd->group_path);
	q.name = in_path(rd, w[1]);
	if (part_named(rd, q.name) >= 0) {
		fault(rd->faults, "%s: part %s again", rd->where, q.name);
		free_draft(&q, &pl);
		return;
	}
	if (!read_part_words(rd, w, n, &q, &pl, &value)) {
		free_draft(&q, &pl);
		return;
	}
	if (value && !value_ok(sh, value)) {
		fault(rd->faults,
		      "%s: a %s's value is a number and its unit letter, %s",
		      rd->where, sh->name, units_told(sh));
		free_draft(&q, &pl);
		return;
	}
	if (value) {
		q.value = sch_strdup(value);
	}
	q.dev = part_device(rd, sh, value);
	if (!q.dev) {
		free_draft(&q, &pl);
		return;
	}
	if (q.flip && sh->flip[0] < 0) {
		q.mirror = 1; // A shape without a flip pair is mirrored.
		q.flip = 0;
	}
	if (pl.by && !by_pin(rd, &q, &pl)) {
		free_draft(&q, &pl);
		return;
	}
	if (pl.lie && sh->npin != 2) {
		fault(rd->faults,
		      "%s: flat and upright go with a part of two pins",
		      rd->where);
		free_draft(&q, &pl);
		return;
	}
	if (pl.near && pl.kind != FROM) {
		fault(rd->faults, "%s: near goes with from", rd->where);
		free_draft(&q, &pl);
		return;
	}
	add_part(rd, &q, &pl);
}

// Whether the library has a symbol of the name.
static int is_symbol(struct reader *rd, const char *name)
{
	size_t n = strlen(name) + sizeof ".sym";
	char *file = sch_alloc(n);
	char *path = NULL;
	int found = 0;

	(void)snprintf(file, n, "%s.sym", name);

	path = sch_find(rd->s->lib, rd->s->nlib, file);
	found = path != NULL;
	free(file);
	free(path);
	return found;
}

// A statement of the kind to be carried out later, of the line and the
// group open now.
static struct later new_later(const struct reader *rd, int kind)
{
	struct later l = {
		kind, -1, rd->line_no, { NULL, NULL }, NULL, NULL, -1
	};

	l.scope = sch_strdup(rd->group_path);
	return l;
}

static void push_later(struct reader *rd, const struct later *l)
{
	rd->laters = grow(rd->laters, rd->nlaters, sizeof *rd->laters);
	rd->laters[rd->nlaters++] = *l;
}

// group NAME: opens a group in the one open now.
static void read_group(struct reader *rd, const char *name)
{
	size_t len = strlen(rd->group_path);

	if (strchr(name, '.')) {
		fault(rd->faults, "%s: a name has no dot", rd->where);
		return;
	}
	if (len + strlen(name) + 2 > sizeof rd->group_path) {
		fault(rd->faults, "%s: the groups nest too deep", rd->where);
		return;
	}
	if (len) {
		rd->group_path[len++] = '.';
	}
	memcpy(rd->group_path + len, name, strlen(name) + 1);
	rd->depth++;
}

// end: closes the group open now.
static void read_end(struct reader *rd)
{
	char *dot = strrchr(rd->group_path, '.');

	if (!rd->depth) {
		fault(rd->faults, "%s: end of no group", rd->where);
		return;
	}
	if (dot) {
		*dot = 0;
	} else {
		*rd->group_path = 0;
	}
	rd->depth--;
}

// note TEXT: for the people and the agents that read the source, and
// for the viewer, which shows it by its group.
static void read_note(struct reader *rd, char **w, int n)
{
	struct sch_note nt;

	nt.group = rd->depth ? sch_strdup(rd->group_path) : NULL;
	nt.text = join(w + 1, n - 1);
	nt.line = rd->line_no;
	rd->s->note = grow(rd->s->note, rd->s->nnote, sizeof *rd->s->note);
	rd->s->note[rd->s->nnote++] = nt;
}

// port NAME PIN.  A port of the sheet is named alike on every page, and
// may stand at several pins: each is drawn, and they are one net; a port
// of a group stands for one pin.
static void read_port(struct reader *rd, char **w)
{
	struct alias al;

	al.name = rd->depth ? in_path(rd, w[1]) : sch_strdup(w[1]);
	for (size_t i = 0; rd->depth && i < rd->naliases; i++) {
		if (!strcmp(rd->aliases[i].name, al.name)) {
			fault(rd->faults, "%s: port %s again", rd->where,
			      al.name);
			free(al.name);
			return;
		}
	}
	al.ref = sch_strdup(w[2]);
	al.scope = sch_strdup(rd->group_path);
	al.depth = rd->depth;
	al.line = rd->line_no;
	al.pid = -1;
	rd->aliases = grow(rd->aliases, rd->naliases, sizeof *rd->aliases);
	rd->aliases[rd->naliases++] = al;
}

// class NAME PIN...: the net of each pin is of the class.
static void read_class(struct reader *rd, char **w, int n)
{
	if (!plain_word(w[1])) {
		fault(rd->faults, "%s: a class is a plain word, not %s",
		      rd->where, w[1]);
		return;
	}
	for (int i = 2; i < n; i++) {
		struct later l = new_later(rd, CLASS);

		l.ref[0] = sch_strdup(w[i]);
		l.name = sch_strdup(w[1]);
		push_later(rd, &l);
	}
}

// wire PIN to PIN [WAY].
static void read_wire(struct reader *rd, char **w, int n)
{
	struct later l;
	int side = n == WIRE_WORDS ? dir_word(w[WIRE_WORDS - 1]) : -1;

	if (n == WIRE_WORDS && side < 0) {
		fault(rd->faults,
		      "%s: a wire keeps to the left, right, up or down",
		      rd->where);
		return;
	}
	l = new_later(rd, WIRE);
	l.side = side;
	l.ref[0] = sch_strdup(w[1]);
	l.ref[1] = sch_strdup(w[3]);
	push_later(rd, &l);
}

// Whether w[0] .. w[n-1] is a flag statement: ground at PIN, chassis at
// PIN, supply NAME at PIN or global NAME at PIN.
static int is_flag(char **w, int n)
{
	if (!strcmp(w[0], "ground") || !strcmp(w[0], "chassis")) {
		return n == 3 && !strcmp(w[1], "at");
	}
	if (!strcmp(w[0], "supply") || !strcmp(w[0], "global")) {
		return n == 4 && !strcmp(w[2], "at");
	}
	return 0;
}

static void read_flag(struct reader *rd, char **w, int n)
{
	struct later l = new_later(rd, FLAG);
	const char *name = w[1];

	if (n != 4) {
		name = !strcmp(w[0], "ground") ? "GND" : "CHASSIS";
	}
	l.ref[0] = sch_strdup(w[n - 1]);
	l.ref[1] = sch_strdup(w[0]);
	l.name = sch_strdup(name);
	push_later(rd, &l);
}

// A part statement, of a symbol of the library not a flag.
static void read_symbol(struct reader *rd, char **w, int n)
{
	struct sch_shape *sh = NULL;

	if (is_symbol(rd, w[0])) {
		sh = shape(rd, rd->s->lib, rd->s->nlib, w[0], rd->where);
	}
	if (sh && !sh->flag) {
		read_part(rd, sh, w, n);
	} else {
		fault(rd->faults, "%s: what is %s?", rd->where, w[0]);
	}
}

// A badge statement: badge WAY [of PART...], the side of its box where
// the note badges of the group open stand, and the parts whose box
// that is, each looked up once all are read.  One to a group.
static void read_badge(struct reader *rd, char **w, int n)
{
	struct sch_badge bd = { NULL, n > 1 ? side_of(w[1]) : -1, rd->line_no,
				NULL, 0 };

	if (!rd->depth) {
		fault(rd->faults, "%s: badge is said in a group", rd->where);
		return;
	}
	if (bd.way < 0 || (n > 2 && (n == 3 || strcmp(w[2], "of") != 0))) {
		fault(rd->faults,
		      "%s: badge takes left, right, above or below, and "
		      "then of and parts",
		      rd->where);
		return;
	}
	for (size_t i = 0; i < rd->s->nbadge; i++) {
		if (!strcmp(rd->s->badge[i].group, rd->group_path)) {
			fault(rd->faults,
			      "%s: group %s has a badge statement already "
			      "(line %d)",
			      rd->where, rd->group_path, rd->s->badge[i].line);
			return;
		}
	}
	bd.group = sch_strdup(rd->group_path);
	rd->s->badge = grow(rd->s->badge, rd->s->nbadge, sizeof *rd->s->badge);
	rd->s->badge[rd->s->nbadge++] = bd;
	for (int i = 3; i < n; i++) {
		struct later l = new_later(rd, BADGE);

		l.ref[0] = sch_strdup(w[i]);
		push_later(rd, &l);
	}
}

// An about statement: about PART..., the parts outside the group open
// that its notes speak of, each looked up once all are read.
static void read_about(struct reader *rd, char **w, int n)
{
	if (!rd->depth) {
		fault(rd->faults, "%s: about is said in a group", rd->where);
		return;
	}
	for (int i = 1; i < n; i++) {
		struct later l = new_later(rd, ABOUT);

		l.ref[0] = sch_strdup(w[i]);
		push_later(rd, &l);
	}
}

static void read_statement(struct reader *rd, char **w, int n)
{
	if (!strcmp(w[0], "group") && n == 2) {
		read_group(rd, w[1]);
	} else if (!strcmp(w[0], "end") && n == 1) {
		read_end(rd);
	} else if (!strcmp(w[0], "note")) {
		read_note(rd, w, n);
	} else if (!strcmp(w[0], "port") && n == 3) {
		read_port(rd, w);
	} else if (!strcmp(w[0], "nc") && n == 2) {
		// A pin left unconnected on purpose.
		struct later l = new_later(rd, NC);

		l.ref[0] = sch_strdup(w[1]);
		push_later(rd, &l);
	} else if (!strcmp(w[0], "class") && n >= 3) {
		read_class(rd, w, n);
	} else if (!strcmp(w[0], "about") && n >= 2) {
		read_about(rd, w, n);
	} else if (!strcmp(w[0], "badge")) {
		read_badge(rd, w, n);
	} else if (!strcmp(w[0], "wire") && (n == 4 || n == WIRE_WORDS) &&
		   !strcmp(w[2], "to")) {
		read_wire(rd, w, n);
	} else if (is_flag(w, n)) {
		read_flag(rd, w, n);
	} else {
		read_symbol(rd, w, n);
	}
}

// A flag: the name of its shape, and the global name it gives.
struct flag_of {
	const char *flag;
	const char *name;
};

// Puts a flag on a pin: a part of the flag's shape, and a global name.
static void flag_pin(struct reader *rd, size_t pid, struct flag_of fo)
{
	const char *flag = fo.flag;
	const char *name = fo.name;
	struct pinrec *r = &rd->pins[pid];
	struct sch_part f;
	struct place pl;
	size_t k = 0;

	if (r->flag) {
		fault(rd->faults, "%s: the pin has a flag already", rd->where);
		return;
	}
	memset(&f, 0, sizeof f);
	memset(&pl, 0, sizeof pl);
	r->flag = shape(rd, rd->s->lib, rd->s->nlib, flag, rd->where);
	f.dev = device(rd, rd->s->lib, rd->s->nlib, flag, rd->where);
	f.name = sch_strdup(name);
	f.text = f.name;
	f.side = -1;
	f.line = rd->line_no;
	pl.kind = ROOT;
	k = add_part(rd, &f, &pl);
	r = &rd->pins[pid];
	r->flagpart = (long)k;
	r->global = f.name;
	r->used = 1;
	rd->pins[rd->base[k]].used = 1;
	join_pins(rd, rd->base[k], pid);
	for (size_t i = 0; i < rd->npins; i++) {
		if (i != pid && rd->pins[i].global &&
		    !strcmp(rd->pins[i].global, name) &&
		    rd->pins[i].flagpart >= 0) {
			join_nets(rd, pid, i);
			break;
		}
	}
}

// Looks up the ports, which may stand for one another: -2 marks one
// whose name is not found (told once).
static void resolve_ports(struct reader *rd)
{
	for (int more = 1; more;) {
		more = 0;
		for (size_t i = 0; i < rd->naliases; i++) {
			long p = 0;

			if (rd->aliases[i].pid != -1) {
				continue;
			}
			at_line(rd, rd->aliases[i].line);
			p = lookup(rd,
				   (struct scoped){ rd->aliases[i].ref,
						    rd->aliases[i].scope },
				   1);
			if (p != -1) {
				rd->aliases[i].pid = p;
				if (p >= 0) {
					rd->pins[p].used = 1;
				}
				more = 1;
			}
		}
	}
	for (size_t i = 0; i < rd->naliases; i++) {
		if (rd->aliases[i].pid == -1) {
			at_line(rd, rd->aliases[i].line);
			fault(rd->faults, "%s: port %s leads in a circle",
			      rd->where, rd->aliases[i].name);
		}
	}
}

// Looks up the anchor of part k, and makes the joins it makes; a part
// whose anchor is not found is left out.
static void resolve_anchor(struct reader *rd, size_t k)
{
	struct place *pl = &rd->places[k];
	long a = 0;
	long b = 0;
	size_t e = 0;

	at_line(rd, pl->line);
	if (pl->kind == FROM || pl->kind == BETWEEN) {
		a = pin_of(rd, (struct scoped){ pl->ref[0], pl->scope });
	}
	if (pl->kind == BETWEEN) {
		b = pin_of(rd, (struct scoped){ pl->ref[1], pl->scope });
	}
	if (pl->kind == OF) {
		pl->group = group_of(rd, pl->ref[0], pl->scope);
		if (pl->group) {
			return;
		}
	}
	if (pl->kind == BESIDE || pl->kind == OF) {
		a = lookup(rd, (struct scoped){ pl->ref[0], pl->scope }, 0);
	}
	if (a < 0 || b < 0) {
		rd->dead[k] = 1;
		return;
	}
	if (pl->kind == FROM) {
		e = entry_pin(rd, &rd->s->part[k], pl->dir, pl);
		pl->pid[0] = (size_t)a;
		if (e == (size_t)-1 || !lie_ok(rd, k)) {
			rd->dead[k] = 1;
			return;
		}
		join_pins(rd, rd->base[k] + e, pl->pid[0]);
		rd->pins[rd->base[k] + e].led = 1;
	} else if (pl->kind == BESIDE || pl->kind == OF) {
		pl->part = (size_t)a;
		if (pl->kind == OF) {
			return;
		}
		if (rd->s->part[pl->part].dev->shape !=
		    rd->s->part[k].dev->shape) {
			fault(rd->faults,
			      "%s: a part beside another is of its shape",
			      rd->where);
			rd->dead[k] = 1;
			return;
		}
		for (size_t p = 0; p < rd->s->part[k].dev->shape->npin; p++) {
			join_pins(rd, rd->base[k] + p, rd->base[pl->part] + p);
			rd->pins[rd->base[k] + p].led = 1;
		}
	} else if (pl->kind == BETWEEN) {
		pl->pid[0] = (size_t)a;
		pl->pid[1] = (size_t)b;
		if (rd->s->part[k].dev->shape->npin != 2) {
			fault(rd->faults,
			      "%s: only a part of two pins goes between",
			      rd->where);
			rd->dead[k] = 1;
			return;
		}
		// Its joining pin joins the first, its other the second.
		e = joining_pin(&rd->s->part[k], pl, -1);
		join_pins(rd, rd->base[k] + e, pl->pid[0]);
		join_pins(rd, rd->base[k] + 1 - e, pl->pid[1]);
		rd->pins[rd->base[k]].led = rd->pins[rd->base[k] + 1].led = 1;
	}
}

// Carries out the wire or flag i; one whose pins are not found is left
// out.
// The part named sn, as seen from its scope, or the part of the pin so
// named; -1 (told) if there is neither.
static long part_or_pin(struct reader *rd, struct scoped sn)
{
	char prefix[LINE];
	long p = 0;

	(void)snprintf(prefix, sizeof prefix, "%s", sn.scope);
	for (;;) {
		char full[2 * LINE];
		char *dot = NULL;
		long q = 0;

		(void)snprintf(full, sizeof full, "%s%s%s", prefix,
			       *prefix ? "." : "", sn.name);
		q = part_named(rd, full);
		if (q >= 0) {
			return q;
		}
		if (!*prefix) {
			break;
		}
		dot = strrchr(prefix, '.');
		if (dot) {
			*dot = 0;
		} else {
			*prefix = 0;
		}
	}
	p = pin_of(rd, sn);
	return p < 0 ? -1 : (long)rd->pins[p].part;
}

// Records the part of the about statement l, of the group it is said
// in.
static void resolve_about(struct reader *rd, const struct later *l)
{
	long q = part_or_pin(rd, (struct scoped){ l->ref[0], l->scope });
	struct sch_about ab = { NULL, NULL };

	if (q < 0) {
		return;
	}
	ab.group = sch_strdup(l->scope);
	ab.part = sch_strdup(rd->s->part[q].name);
	rd->s->about = grow(rd->s->about, rd->s->nabout, sizeof *rd->s->about);
	rd->s->about[rd->s->nabout++] = ab;
}

// Records the part of a badge statement, l, with the badge of the
// group it is said in: a part of the group or one its about statements
// name, else a fault.
static void resolve_badge(struct reader *rd, const struct later *l)
{
	long q = part_or_pin(rd, (struct scoped){ l->ref[0], l->scope });
	size_t n = strlen(l->scope);
	struct sch_badge *bd = NULL;
	const char *name = NULL;
	int ok = 0;

	at_line(rd, l->line);
	for (size_t i = 0; i < rd->s->nbadge; i++) {
		if (!strcmp(rd->s->badge[i].group, l->scope)) {
			bd = &rd->s->badge[i];
		}
	}
	if (q < 0 || !bd) {
		return;
	}
	name = rd->s->part[q].name;
	ok = !strncmp(name, l->scope, n) && name[n] == '.';
	for (size_t i = 0; i < rd->s->nabout; i++) {
		ok = ok || (!strcmp(rd->s->about[i].group, l->scope) &&
			    !strcmp(rd->s->about[i].part, name));
	}
	if (!ok) {
		fault(rd->faults,
		      "%s: %s is no part of group %s and none its about "
		      "statements name",
		      rd->where, name, l->scope);
		return;
	}
	bd->part = (char **)grow((void *)bd->part, bd->npart, sizeof *bd->part);
	bd->part[bd->npart++] = sch_strdup(name);
}

static void resolve_later(struct reader *rd, size_t i)
{
	const struct later *l = &rd->laters[i];
	long a = 0;
	long b = 0;

	at_line(rd, l->line);
	rd->line_no = l->line;
	if (l->kind == ABOUT) {
		resolve_about(rd, l);
		return;
	}
	if (l->kind == BADGE) {
		return; // After every about statement: resolve_all.
	}
	a = pin_of(rd, (struct scoped){ l->ref[0], l->scope });
	if (l->kind == WIRE) {
		b = pin_of(rd, (struct scoped){ l->ref[1], l->scope });
	}
	if (a < 0 || b < 0) {
		return;
	}
	if (l->kind == WIRE) {
		struct sch_hint h;

		join_pins(rd, (size_t)a, (size_t)b);
		h.part[0] = rd->pins[a].part;
		h.pin[0] = rd->pins[a].pin;
		h.part[1] = rd->pins[b].part;
		h.pin[1] = rd->pins[b].pin;
		h.side = l->side;
		h.near = 0;
		rd->s->hint =
			grow(rd->s->hint, rd->s->nhint, sizeof *rd->s->hint);
		rd->s->hint[rd->s->nhint++] = h;
	} else if (l->kind == CLASS) {
		rd->laters[i].pid = a;
	} else if (l->kind == NC) {
		struct sch_part *q = &rd->s->part[rd->pins[a].part];

		if (!q->nc) {
			q->nc = sch_alloc(q->dev->shape->npin + 1);
		}
		q->nc[rd->pins[a].pin] = 1;
	} else {
		flag_pin(rd, (size_t)a, (struct flag_of){ l->ref[1], l->name });
	}
}

// Looks up every name, now that all are known: the ports (which may
// stand for one another), the anchors of the parts, the wires and the
// flags.
static void resolve_all(struct reader *rd)
{
	resolve_ports(rd);
	for (size_t k = 0; k < rd->s->npart; k++) {
		resolve_anchor(rd, k);
	}
	for (size_t i = 0; i < rd->nlaters; i++) {
		resolve_later(rd, i);
	}
	for (size_t i = 0; i < rd->nlaters; i++) {
		if (rd->laters[i].kind == BADGE) {
			resolve_badge(rd, &rd->laters[i]);
		}
	}
	// The ports of the sheet are drawn, as flags.
	for (size_t i = 0; i < rd->naliases; i++) {
		if (!rd->aliases[i].depth && rd->aliases[i].pid >= 0) {
			at_line(rd, rd->aliases[i].line);
			rd->line_no = rd->aliases[i].line;
			flag_pin(rd, (size_t)rd->aliases[i].pid,
				 (struct flag_of){ "port",
						   rd->aliases[i].name });
		}
	}
}

// Leaves the value off each ferrite of the kind the page uses most; its
// designator stays.
// Whether part o is a ferrite of the value and part number of q.
static int same_ferrite(const struct sch_part *o, const struct sch_part *q)
{
	return !strcmp(o->dev->shape->name, "ferrite") &&
	       !strcmp(o->value ? o->value : "", q->value ? q->value : "") &&
	       !strcmp(o->mpn ? o->mpn : "", q->mpn ? q->mpn : "");
}

static void common_ferrite(struct reader *rd)
{
	size_t best = 0;
	size_t most = 0;

	for (size_t i = 0; i < rd->s->npart; i++) {
		size_t n = 0;
		const struct sch_part *q = &rd->s->part[i];

		if (strcmp(q->dev->shape->name, "ferrite") != 0) {
			continue;
		}
		for (size_t j = 0; j < rd->s->npart; j++) {
			if (same_ferrite(&rd->s->part[j], q)) {
				n++;
			}
		}
		if (n > most) {
			most = n;
			best = i;
		}
	}
	for (size_t j = 0; most && j < rd->s->npart; j++) {
		const struct sch_part *q = &rd->s->part[best];
		struct sch_part *o = &rd->s->part[j];

		if (same_ferrite(o, q)) {
			o->novalue = 1;
		}
	}
}

// Gives net t, of the pins of root r, its class: of its class
// statements, or power if a supply or ground flag is on it.  A second
// class is a fault, told once.
static void net_class(struct reader *rd, struct sch_net *t, size_t r,
		      const char *power)
{
	const char *c = power;
	int told = 0;

	for (size_t i = 0; i < rd->nlaters; i++) {
		const struct later *l = &rd->laters[i];

		if (l->kind != CLASS || l->pid < 0 ||
		    root(rd, (size_t)l->pid) != r) {
			continue;
		}
		if (c && strcmp(c, l->name) != 0) {
			if (!told) {
				fault(rd->faults,
				      "%s:%d: net %s is of class %s and of "
				      "class %s",
				      rd->s->file, l->line, t->name, c,
				      l->name);
			}
			told = t->clash = 1;
			continue;
		}
		c = l->name;
		if (!t->class_line) {
			t->class_line = l->line;
		}
	}
	t->klass = c ? sch_strdup(c) : NULL;
}

// Makes the nets: the pins joined, each set that has two pins or a flag.
// A net takes its global name, or the name of its outermost port, or the
// name of its first pin.  Its pins are wired by the sets the statements
// join them in: where flags of one name join several sets, each is
// wired by itself, to its own flag.  In a set, each pin with a flag and
// the flag make a group of their own; the other pins make one group
// with the first of them, wherever it stands among them.
// A net being made: the net, its name so far, the depth of the port it
// is named after, its pins, and whether a flag is on it and one of
// supply or ground.
struct net_draft {
	struct sch_net t;
	const char *name;
	int best;
	size_t n;
	int flagged, power;
};

// Adds an end to the net t.
static void add_end(struct sch_net *t, struct sch_end e)
{
	t->end = grow(t->end, t->nend, sizeof *t->end);
	t->end[t->nend++] = e;
}

// The name pin pj of the net nd gives: its global name, or the name of
// its outermost port.
static void name_by_pin(struct reader *rd, struct net_draft *nd, size_t j)
{
	const struct pinrec *pj = &rd->pins[j];

	if (pj->global) {
		if (nd->t.global && strcmp(nd->name, pj->global) != 0) {
			fault(rd->faults, "%s: nets %s and %s are joined",
			      rd->s->file, nd->name, pj->global);
		}
		nd->name = pj->global;
		nd->t.global = 1;
	}
	for (size_t k = 0; !nd->t.global && k < rd->naliases; k++) {
		if (rd->aliases[k].pid == (long)j &&
		    rd->aliases[k].depth < nd->best) {
			nd->best = rd->aliases[k].depth;
			nd->name = rd->aliases[k].name;
		}
	}
}

// Adds pin j to the net nd; *group is the next group free.
static void add_net_pin(struct reader *rd, struct net_draft *nd, size_t j,
			int *group)
{
	const struct pinrec *pj = &rd->pins[j];
	struct pinrec *set = &rd->pins[set_of(rd, j)];
	int g = 0;

	nd->n++;
	nd->flagged = nd->flagged || pj->flag != NULL;
	nd->power = nd->power || power_flag(pj);
	name_by_pin(rd, nd, j);
	if (rd->s->part[pj->part].dev->shape->flag) {
		return; // With the pin it flags, below.
	}
	if (pj->flag && set->rflag) {
		g = (*group)++;
	} else {
		// The first pin with a flag joins the other pins of its
		// set, those before it too.
		if (set->rest < 0) {
			set->rest = (*group)++;
		}
		g = set->rest;
		set->rflag = set->rflag || pj->flag;
	}
	add_end(&nd->t, (struct sch_end){ pj->part, pj->pin, pj->flag, g });
	if (pj->flagpart >= 0) {
		add_end(&nd->t,
			(struct sch_end){ (size_t)pj->flagpart, 0, NULL, g });
	}
}

// The name of a net of no global name or port: that of pin i.
static char *pin_net_name(const struct reader *rd, size_t i)
{
	const struct sch_part *q = &rd->s->part[rd->pins[i].part];
	const char *pin = q->dev->shape->pin[rd->pins[i].pin].name;
	size_t n = strlen(q->name) + strlen(pin) + 2;
	char *s = sch_alloc(n);

	(void)snprintf(s, n, "%s.%s", q->name, pin);
	return s;
}

static void make_nets(struct reader *rd)
{
	size_t *done = sch_alloc((rd->npins + 1) * sizeof *done);
	int group = 0;

	for (size_t i = 0; i < rd->npins; i++) {
		size_t r = root(rd, i);
		struct net_draft nd;

		if (!rd->pins[i].used || done[r]) {
			continue;
		}
		done[r] = 1;
		memset(&nd, 0, sizeof nd);
		nd.best = DEPTH_NONE;
		nd.t.line = rd->pins[i].line;
		for (size_t j = 0; j < rd->npins; j++) {
			if (rd->pins[j].used && root(rd, j) == r) {
				add_net_pin(rd, &nd, j, &group);
			}
		}
		if (nd.n < 2 && !nd.flagged) {
			free(nd.t.end);
			continue;
		}
		nd.t.name = nd.name ? sch_strdup(nd.name) : pin_net_name(rd, i);
		net_class(rd, &nd.t, r, nd.power ? "power" : NULL);
		rd->s->net = grow(rd->s->net, rd->s->nnet, sizeof *rd->s->net);
		rd->s->net[rd->s->nnet++] = nd.t;
	}
	free(done);
}

// Gives each part its designator: its prefix and the page number times
// 100 plus its count among the parts of that prefix; times 1000 on
// every page of a file with a page that holds over 99 parts of one
// prefix.
static void designate(struct reader *rd, struct sch *s)
{
	int refs = rd->wide ? WIDE_REFS : PAGE_REFS;

	for (size_t i = 0; i < s->npart; i++) {
		struct sch_part *q = &s->part[i];
		int k = 1;
		size_t n = 0;

		if (q->dev->shape->flag || q->dev->shape->drawing) {
			continue; // No part: no designator.
		}
		for (size_t j = 0; j < i; j++) {
			const struct sch_shape *o = s->part[j].dev->shape;

			k += !o->flag && !o->drawing &&
			     !strcmp(s->part[j].dev->prefix, q->dev->prefix);
		}
		if (k > refs - 1) {
			fault(rd->faults, "%s: more than %d parts of prefix %s",
			      s->file, refs - 1, q->dev->prefix);
		}
		n = strlen(q->dev->prefix) + REF_NUMBER_LEN;
		q->ref = sch_alloc(n);
		(void)snprintf(q->ref, n, "%s%d", q->dev->prefix,
			       (s->page * refs) + k);
	}
}

// Frees what the reading of a page keeps only for itself.
static void forget(struct reader *rd)
{
	for (size_t k = 0; k < rd->s->npart; k++) {
		free(rd->places[k].ref[0]);
		free(rd->places[k].ref[1]);
		free(rd->places[k].by);
		free(rd->places[k].scope);
		free(rd->places[k].group);
	}
	for (size_t i = 0; i < rd->naliases; i++) {
		free(rd->aliases[i].name);
		free(rd->aliases[i].ref);
		free(rd->aliases[i].scope);
	}
	for (size_t i = 0; i < rd->nlaters; i++) {
		free(rd->laters[i].ref[0]);
		free(rd->laters[i].ref[1]);
		free(rd->laters[i].scope);
		free(rd->laters[i].name);
	}
	for (size_t i = 0; i < rd->ncount; i++) {
		free(rd->count_prefix[i]);
	}
	free((void *)rd->count_prefix);
	free(rd->count);
	rd->count_prefix = NULL;
	rd->count = NULL;
	rd->ncount = 0;
	free(rd->pins);
	free(rd->base);
	free(rd->placed);
	free(rd->besides);
	free(rd->dead);
	free(rd->anchor_of);
	free(rd->along_of);
	free(rd->places);
	free(rd->unit);
	free(rd->laid);
	free(rd->seed);
	free(rd->aliases);
	free(rd->laters);
	rd->pins = NULL;
	rd->base = NULL;
	rd->placed = rd->besides = rd->dead = rd->along_of = NULL;
	rd->anchor_of = NULL;
	rd->places = NULL;
	rd->unit = NULL;
	rd->aliases = NULL;
	rd->laters = NULL;
	rd->npins = rd->naliases = rd->nlaters = 0;
}

// The value of a part statement w[0] .. w[n-1], its first word past
// the name that is no other word of the statement, or NULL.
static const char *value_word(char **w, int n)
{
	for (int i = 2; i < n; i++) {
		if (!strcmp(w[i], "rating") || !strcmp(w[i], "mpn") ||
		    !strcmp(w[i], "side") || !strcmp(w[i], "beside") ||
		    !strcmp(w[i], "by")) {
			i++;
		} else if (!strcmp(w[i], "between")) {
			i += 4;
		} else if (dir_word(w[i]) >= 0) {
			i += 2;
		} else if (strcmp(w[i], "flip") != 0 &&
			   strcmp(w[i], "near") != 0 &&
			   strcmp(w[i], "flat") != 0 &&
			   strcmp(w[i], "upright") != 0 &&
			   strcmp(w[i], "bottom") != 0) {
			return w[i];
		}
	}
	return NULL;
}

// Counts the statement w[0] .. w[n-1] of any page of the file, if it is
// a part statement, among the parts of its prefix on its page: a page
// with over 99 of one makes the designators of the whole file wide.
// Every page read counts the whole file alike, so all number alike.
static void count_part(struct reader *rd, char **w, int n)
{
	static const char *const said[] = { "group", "end",   "note",
					    "port",  "nc",    "class",
					    "about", "wire",  "field",
					    "title", "sheet", "scale",
					    "badge" };
	const struct sch_shape *sh = NULL;
	const char *value = NULL;
	const char *prefix = NULL;
	char *table = NULL;
	size_t i = 0;

	for (i = 0; i < sizeof said / sizeof *said; i++) {
		if (!strcmp(w[0], said[i])) {
			return;
		}
	}
	if (n < 2 || !is_symbol(rd, w[0])) {
		return;
	}
	sh = shape(rd, rd->s->lib, rd->s->nlib, w[0], rd->where);
	if (sh->flag || sh->drawing) {
		return;
	}
	value = value_word(w, n);
	table = value ? find_table(rd, value) : NULL;
	prefix = sh->prefix;
	if (table) {
		prefix = device(rd, rd->s->lib, rd->s->nlib, table, rd->where)
				 ->prefix;
		free(table);
	}
	for (i = 0; i < rd->ncount && strcmp(rd->count_prefix[i], prefix) != 0;
	     i++) {
	}
	if (i == rd->ncount) {
		rd->count_prefix = (char **)grow((void *)rd->count_prefix, i,
						 sizeof *rd->count_prefix);
		rd->count = grow(rd->count, i, sizeof *rd->count);
		rd->count_prefix[i] = sch_strdup(prefix);
		rd->count[i] = 0;
		rd->ncount++;
	}
	rd->wide = rd->wide || ++rd->count[i] > PAGE_REFS - 1;
}

// A page being read: its index k, whether a port statement is open, and
// the statements before the first page.
struct page_read {
	size_t k;
	int open;
	int before;
};

// Notes a page statement, page NAME, among the pages of the file,
// numbered by its place among them; the page read checks its words.
// The page read checks its words: the one that ps reads.
static void add_page(struct reader *rd, char **w, int n,
		     const struct page_read *ps)
{
	struct sch *s = rd->s;
	int read = s->npages == ps->k;
	struct sch_page pg;
	int num = 0;

	memset(&pg, 0, sizeof pg);
	pg.line = rd->line_no;
	pg.name = sch_strdup(n == 2 ? w[1] : "");
	pg.num = (int)s->npages + 1;
	if (n != 2 || integer(w[1], &num)) {
		if (read) {
			fault(rd->faults, "%s: page NAME, a name and no number",
			      rd->where);
		}
	} else if (strchr(w[1], '.') && read) {
		fault(rd->faults, "%s: a name has no dot", rd->where);
	} else if (pg.num > PAGE_REFS - 1 && read) {
		fault(rd->faults, "%s: more than 99 pages", rd->where);
	}
	s->pages = grow(s->pages, s->npages, sizeof *s->pages);
	s->pages[s->npages++] = pg;
}

// Notes a sheet port of the page pg, a port outside any group, by the
// words of a statement; open counts the groups open.
static void note_port(struct reader *rd, struct sch_page *pg, char **w, int n,
		      int *open)
{
	if (!strcmp(w[0], "group") && n == 2) {
		(*open)++;
	} else if (!strcmp(w[0], "end") && n == 1 && *open) {
		(*open)--;
	} else if (!strcmp(w[0], "port") && n == 3 && !*open) {
		for (size_t i = 0; i < pg->nport; i++) {
			if (!strcmp(pg->port[i], w[1])) {
				return;
			}
		}
		pg->port = (char **)grow((void *)pg->port, pg->nport,
					 sizeof *pg->port);
		pg->port_line =
			grow(pg->port_line, pg->nport, sizeof *pg->port_line);
		pg->port[pg->nport] = sch_strdup(w[1]);
		pg->port_line[pg->nport++] = rd->line_no;
	}
}

// Tells the faults of the pages of the file: a name of a page twice, and, as a warning, a sheet port on one page alone.
static void check_pages(struct reader *rd, const struct sch *s)
{
	if (!s->npages) {
		fault(rd->faults, "%s: no page statement", s->file);
	}
	for (size_t j = 0; j < s->npages; j++) {
		const struct sch_page *b = &s->pages[j];

		for (size_t i = 0; i < j; i++) {
			const struct sch_page *a = &s->pages[i];

			if (*b->name && !strcmp(a->name, b->name)) {
				fault(rd->faults, "%s:%d: page %s again",
				      s->file, b->line, b->name);
			}
		}
	}
	for (size_t j = 0; s->npages > 1 && j < s->npages; j++) {
		const struct sch_page *b = &s->pages[j];

		for (size_t p = 0; p < b->nport; p++) {
			int other = 0;

			for (size_t i = 0; i < s->npages; i++) {
				for (size_t q = 0;
				     i != j && q < s->pages[i].nport; q++) {
					other = other ||
						!strcmp(s->pages[i].port[q],
							b->port[p]);
				}
			}
			if (!other) {
				sch_warn(
					"%s:%d: warning: port %s is on page %d "
					"alone",
					s->file, b->port_line[p], b->port[p],
					b->num);
			}
		}
	}
}

// field NAME TEXT or title TEXT: a field of the title block.
static void read_field(struct reader *rd, char **w, int n)
{
	struct sch *s = rd->s;
	int t = w[0][0] == 't';

	if (s->nfield == FIELDS) {
		fault(rd->faults, "%s: too many fields", rd->where);
		return;
	}
	s->field[s->nfield][0] = sch_strdup(t ? "Title" : w[1]);
	s->field[s->nfield][1] = join(w + (t ? 1 : 2), n - (t ? 1 : 2));
	s->nfield++;
}

// Takes the statement w of n words on its page, of ps: a page, a field
// or title, a sheet, a scale, or one read_statement reads.
static void page_record(struct reader *rd, char **w, int n,
			struct page_read *ps)
{
	struct sch *s = rd->s;
	size_t k = ps->k;

	if (!strcmp(w[0], "page")) {
		add_page(rd, w, n, ps);
		ps->open = 0;
		for (size_t i = 0; i < rd->ncount; i++) {
			rd->count[i] = 0; // Each page counts its own.
		}
		if (s->npages == k + 1) {
			s->page = s->pages[k].num;
			free(s->name);
			s->name = sch_strdup(s->pages[k].name);
			(void)snprintf(rd->group_path, sizeof rd->group_path,
				       "%s", s->name);
		}
		return;
	}
	if (!s->npages) {
		if (!k && !ps->before++) {
			fault(rd->faults,
			      "%s: a statement before the first page",
			      rd->where);
		}
		return;
	}
	note_port(rd, &s->pages[s->npages - 1], w, n, &ps->open);
	count_part(rd, w, n);
	if (s->npages != k + 1) {
		return;
	}
	if ((!strcmp(w[0], "field") && n >= 3) ||
	    (!strcmp(w[0], "title") && n >= 2)) {
		read_field(rd, w, n);
	} else if (!strcmp(w[0], "sheet") && n == 2) {
		s->sheet = sch_strdup(w[1]);
	} else if (!strcmp(w[0], "scale") && n == 2) {
		s->scale = strtod(w[1], NULL);
		if (!(s->scale > SCALE_MIN && s->scale < SCALE_MAX)) {
			fault(rd->faults, "%s: bad scale", rd->where);
			s->scale = 1;
		}
	} else {
		read_statement(rd, w, n);
	}
}

// Reads the lines of the source f for its page ps->k.
static void read_lines(struct reader *rd, FILE *f, struct page_read *ps)
{
	struct sch *s = rd->s;
	char buf[LINE];
	char *w[WORDS];

	while (fgets(buf, sizeof buf, f)) {
		int n = 0;
		int here = 0;

		rd->line_no++;
		at_line(rd, rd->line_no);
		if (!strchr(buf, '\n') && !feof(f)) {
			int c = 0;

			if (s->npages == ps->k + 1 || (!s->npages && !ps->k)) {
				fault(rd->faults, "%s: line too long",
				      rd->where);
			}
			while ((c = getc(f)) != EOF && c != '\n') {
			}
			if (c == EOF) {
				break;
			}
			continue;
		}
		n = split(buf, w);
		here = s->npages == ps->k + 1;
		if (n < 0) {
			if (here) {
				fault(rd->faults, "%s: too many words",
				      rd->where);
			}
			continue;
		}
		if (n > 0) {
			page_record(rd, w, n, ps);
		}
	}
}

// Makes the lists of the parts, of room for one each.
static void start_parts(struct reader *rd)
{
	rd->s->part = grow(NULL, 0, sizeof *rd->s->part);
	rd->base = grow(NULL, 0, sizeof *rd->base);
	rd->placed = grow(NULL, 0, sizeof *rd->placed);
	rd->dead = grow(NULL, 0, sizeof *rd->dead);
	rd->besides = grow(NULL, 0, sizeof *rd->besides);
	rd->anchor_of = grow(NULL, 0, sizeof *rd->anchor_of);
	rd->along_of = grow(NULL, 0, sizeof *rd->along_of);
	rd->places = grow(NULL, 0, sizeof *rd->places);
}

int sch_read(struct sch *s, const char *file, size_t k, struct sch_lib *lib)
{
	static const char own[] = "/symbols";
	struct reader *rd = sch_alloc(sizeof *rd);
	struct page_read ps = { k, 0, 0 };
	char **libs = NULL;
	const char *slash = strrchr(file, '/');
	size_t dn = slash ? (size_t)(slash - file) : 1;
	FILE *f = fopen(file, "r");
	int faults = 0;

	memset(s, 0, sizeof *s);
	rd->lib = lib;
	rd->s = s;
	start_parts(rd);
	s->file = file;
	s->page = 1;
	s->name = sch_strdup("");
	// The project's own symbols come first: those next to the source.
	libs = (char **)sch_alloc((lib->ndir + 1) * sizeof *libs);
	libs[0] = sch_alloc(dn + sizeof(own));
	memcpy(libs[0], slash ? file : ".", dn);
	memcpy(libs[0] + dn, own, sizeof(own));
	memcpy((void *)(libs + 1), (const void *)lib->dir,
	       lib->ndir * sizeof *lib->dir);
	s->lib = libs;
	s->nlib = lib->ndir + 1;
	s->scale = 1;
	s->sheet = sch_strdup("sch_a");
	if (!f) {
		sch_die("%s: cannot read", file);
	}
	read_lines(rd, f, &ps);
	(void)fclose(f);
	read_clearances(rd, s);
	if (rd->depth) {
		fault(rd->faults, "%s: group %s has no end", file,
		      rd->group_path);
	}
	if (!k) {
		check_pages(rd, s);
	}
	resolve_all(rd);
	common_ferrite(rd);
	designate(rd, s);
	place_all(rd);
	make_nets(rd);
	tell_traces(rd);
	forget(rd);
	faults = rd->faults;
	free(rd);
	return faults;
}
