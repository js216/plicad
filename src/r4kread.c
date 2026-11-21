// SPDX-License-Identifier: GPL-3.0-only
// r4kread.c -- The reader and writer of router4k
// Copyright (c) 2026 Jakob Kastelic

// See r4k.h.  The lock is kept as text, a section at a time, and a
// section is loaded into the board when a round needs it.

#include "r4k.h"
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

enum { LINE = 65536, LWORDS = 4096, N_PEND = 65536, N_LIB = 16 };

struct board bd;
int faults;

static char pool[N_POOL];
static size_t npool;
static char lockbuf[N_LOCK];
static size_t nlock;
static char *words[N_WORD];
static int nwords;
static int nets[N_FPPAD * 4], nnets; // The nets of the parts' pads.
static int endpart[N_END], endpad[N_END], nends;
static struct fp fps[N_FP];
static int nfps;
static struct pad fppad[N_FPPAD];
static int nfppad;
static struct court court[N_COURT];
static int ncourt;
static double pts[N_PT];
static int npts;
static char *libdir[N_LIB];
static int nlib;
static struct {
	int net, part;
	char *num;
} pend[N_PEND];
static int npend;
static char line[LINE];

void die(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	(void)vfprintf(stderr, fmt, ap);
	(void)fputc('\n', stderr);
	va_end(ap);
	exit(EXIT_FAILURE);
}

void fault(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	(void)fprintf(stderr, "%s: ", bd.file);
	(void)vfprintf(stderr, fmt, ap);
	(void)fputc('\n', stderr);
	va_end(ap);
	faults++;
}

static void full(const char *what)
{
	die("router4k: more %s than it holds", what);
}

char *str(const char *s, long n)
{
	size_t len = n < 0 ? strlen(s) : (size_t)n;
	char *p = pool + npool;

	if (npool + len + 1 > sizeof pool) {
		full("text");
	}
	memcpy(p, s, len);
	p[len] = 0;
	npool += len + 1;
	return p;
}

// Splits s into words into the pool, # starting a comment; returns how
// many, their pointers at *w.
static int split(char *s, char ***w)
{
	int n = 0;
	char *save = NULL;

	*w = words + nwords;
	if (strchr(s, '#')) {
		*strchr(s, '#') = 0;
	}
	for (char *t = strtok_r(s, " \t\r\n", &save); t;
	     t = strtok_r(NULL, " \t\r\n", &save)) {
		if (nwords >= N_WORD) {
			full("words");
		}
		words[nwords++] = str(t, -1);
		n++;
	}
	return n;
}

static double num(const char *s)
{
	return strtod(s, NULL);
}

int in_group(const char *name, const char *g)
{
	size_t n = strlen(g);

	return !strcmp(g, "board") ||
	       (!strncmp(name, g, n) && (!name[n] || name[n] == '.'));
}

long find_sec(const char *g)
{
	for (int i = 0; i < bd.nsec; i++) {
		if (!strcmp(bd.sec[i].name, g)) {
			return i;
		}
	}
	return -1;
}

long find_part(const char *name)
{
	for (int i = 0; i < bd.npart; i++) {
		if (!strcmp(bd.part[i].name, name)) {
			return i;
		}
	}
	return -1;
}

long find_net(const char *name)
{
	for (int i = 0; i < bd.nnet; i++) {
		if (!strcmp(bd.net[i].name, name)) {
			return i;
		}
	}
	return -1;
}

int find_layer(const char *name)
{
	for (int i = 0; i < bd.nlayer; i++) {
		if (!strcmp(bd.layer[i], name)) {
			return i;
		}
	}
	return -1;
}

int find_pin(const char *s, int *q, int *k)
{
	char name[1024];
	char *dot = NULL;
	char *pin = NULL;
	char *slash = NULL;
	int nth = 1;
	long p = 0;
	const struct part *t = NULL;

	if (strlen(s) >= sizeof name || !strrchr(s, '.')) {
		return 0;
	}
	strcpy(name, s);
	dot = strrchr(name, '.');
	*dot = 0;
	pin = dot + 1;
	slash = strchr(pin, '/');
	if (slash) {
		*slash = 0;
		nth = atoi(slash + 1);
	}
	p = find_part(name);
	if (p < 0 || !bd.part[p].fp) {
		return 0;
	}
	t = &bd.part[p];
	// A pin by name, of the pins of the netlist (in-:2,out:6).
	for (const char *c = t->pins; c && *c;) {
		size_t len = strcspn(c, ":");
		const char *v = c + len + (c[len] == ':');
		size_t vl = strcspn(v, ",");

		if (len == strlen(pin) && !strncmp(c, pin, len) && vl < 64) {
			static char buf[64];

			memcpy(buf, v, vl);
			buf[vl] = 0;
			pin = buf;
			break;
		}
		c = v + vl + (v[vl] == ',');
	}
	for (int i = 0; i < t->fp->npad; i++) {
		if (!strcmp(t->fp->pad[i].name, pin) && --nth == 0) {
			*q = (int)p;
			*k = i;
			return 1;
		}
	}
	return 0;
}

const char *pad_key(int q, int k, char *buf, size_t n)
{
	const struct part *p = &bd.part[q];
	int same = 0;
	int nth = 0;

	for (int i = 0; i < p->fp->npad; i++) {
		if (!strcmp(p->fp->pad[i].name, p->fp->pad[k].name)) {
			same++;
			nth += i <= k;
		}
	}
	if (same > 1) {
		(void)snprintf(buf, n, "%s.%s/%d", p->name, p->fp->pad[k].name,
			       nth);
	} else {
		(void)snprintf(buf, n, "%s.%s", p->name, p->fp->pad[k].name);
	}
	return buf;
}

// The footprint point (x, y) of part q from its origin: mirrored on the
// bottom, then turned (pcb(5)).
static void turn(const struct part *p, double x, double y, double *ox,
		 double *oy)
{
	double c = 0;
	double s = 0;

	y = p->bottom ? -y : y;
	c = p->rot == 90 || p->rot == 270 ? 0 : p->rot == 180 ? -1 : 1;
	s = p->rot == 90 ? 1 : p->rot == 270 ? -1 : 0;
	*ox = x * c - y * s;
	*oy = x * s + y * c;
}

void part_pt(int q, double x, double y, double *px, double *py)
{
	turn(&bd.part[q], x, y, px, py);
	*px += bd.part[q].x;
	*py += bd.part[q].y;
}

void spot(int q, int k, struct spot *s)
{
	const struct part *p = &bd.part[q];
	const struct pad *d = &p->fp->pad[k];
	int quarter = p->rot == 90 || p->rot == 270;

	part_pt(q, d->x, d->y, &s->x, &s->y);
	s->w = quarter ? d->h : d->w;
	s->h = quarter ? d->w : d->h;
	s->shape = d->shape;
	s->layer = d->hole ? -1 : p->bottom ? bd.nlayer - 1 : 0;
}

struct court court_piece(int q, int i)
{
	struct court c = bd.part[q].fp->court[i];
	double a[2];
	double b[2];

	part_pt(q, c.v[0], c.v[1], &a[0], &a[1]);
	if (c.round) {
		c.v[0] = a[0];
		c.v[1] = a[1];
		return c;
	}
	part_pt(q, c.v[2], c.v[3], &b[0], &b[1]);
	c.v[0] = fmin(a[0], b[0]);
	c.v[1] = fmin(a[1], b[1]);
	c.v[2] = fmax(a[0], b[0]);
	c.v[3] = fmax(a[1], b[1]);
	return c;
}

void court_box(int q, double c[4])
{
	const struct fp *f = bd.part[q].fp;

	c[0] = c[1] = c[2] = c[3] = 0;
	for (int i = 0; i < f->ncourt; i++) {
		struct court p = court_piece(q, i);
		double b[4] = { p.v[0], p.v[1], p.v[2], p.v[3] };

		if (p.round) {
			b[0] = p.v[0] - p.v[2];
			b[1] = p.v[1] - p.v[2];
			b[2] = p.v[0] + p.v[2];
			b[3] = p.v[1] + p.v[2];
		}
		for (int j = 0; j < 4; j++) {
			c[j] = !i    ? b[j] :
			       j < 2 ? fmin(c[j], b[j]) :
				       fmax(c[j], b[j]);
		}
	}
	if (!f->ncourt) {
		c[0] = c[2] = bd.part[q].x;
		c[1] = c[3] = bd.part[q].y;
	}
}

// Reads the footprint file of f in dir; 0 if there is none.
static int read_fp(struct fp *f, const char *dir)
{
	char path[4096];
	FILE *in = NULL;

	(void)snprintf(path, sizeof path, "%s/%s", dir, f->name);
	in = fopen(path, "r");
	if (!in) {
		return 0;
	}
	f->pad = fppad + nfppad;
	f->court = court + ncourt;
	while (fgets(line, sizeof line, in)) {
		char **w = NULL;
		int n = split(line, &w);
		struct pad *p = fppad + nfppad;
		int hole = n >= 6 && !strcmp(w[0], "hole");

		if ((n >= 7 && !strcmp(w[0], "pad")) || hole) {
			if (nfppad >= N_FPPAD) {
				full("pads of footprints");
			}
			memset(p, 0, sizeof *p);
			p->name = w[1];
			p->hole = hole;
			p->shape = hole || !strcmp(w[2], "circle") ? SH_CIRCLE :
				   !strcmp(w[2], "rrect")	   ? SH_RRECT :
								     SH_RECT;
			p->x = num(w[3 - hole]);
			p->y = num(w[4 - hole]);
			p->w = num(w[5 - hole]);
			p->h = hole ? p->w : num(w[6]);
			p->drill = hole ? num(w[5]) : 0;
			p->keep = hole && n == 8 ? num(w[7]) : 0;
			p->nopaste = !hole && n == 8;
			nfppad++;
			f->npad++;
		} else if (n >= 4 && !strcmp(w[0], "court")) {
			struct court *c = court + ncourt;

			if (ncourt >= N_COURT) {
				full("courtyards");
			}
			c->round = !strcmp(w[1], "circle");
			for (int i = 0; i < 4 - c->round; i++) {
				c->v[i] = num(w[1 + c->round + i]);
			}
			ncourt++;
			f->ncourt++;
		}
	}
	(void)fclose(in);
	return 1;
}

static struct fp *footprint(const char *name, int ln)
{
	struct fp *f = fps + nfps;

	for (int i = 0; i < nfps; i++) {
		if (!strcmp(fps[i].name, name)) {
			return &fps[i];
		}
	}
	if (nfps >= N_FP) {
		full("footprints");
	}
	memset(f, 0, sizeof *f);
	f->name = str(name, -1);
	for (int i = 0; i < nlib; i++) {
		if (read_fp(f, libdir[i])) {
			nfps++;
			return f;
		}
	}
	fault("line %d: no footprint %s", ln, name);
	return NULL;
}

static void read_netlist(const char *path)
{
	FILE *in = fopen(path, "r");

	if (!in) {
		die("%s: cannot read", path);
	}
	while (fgets(line, sizeof line, in)) {
		char **w = NULL;
		int n = split(line, &w);

		if (n >= 3 && !strcmp(w[0], "part")) {
			struct part *q = &bd.part[bd.npart];
			int off = 0;

			if (bd.npart >= N_PART) {
				full("parts");
			}
			memset(q, 0, sizeof *q);
			q->ref = q->name = w[1];
			q->type = w[2];
			for (int i = 3; i + 1 < n; i += 2) {
				char **f = !strcmp(w[i], "name") ? &q->name :
					   !strcmp(w[i], "mpn")	 ? &q->mpn :
					   !strcmp(w[i], "pins") ? &q->pins :
								   NULL;

				if (f) {
					*f = w[i + 1];
				}
				off |= !strcmp(w[i], "board") &&
				       !strcmp(w[i + 1], "no");
			}
			bd.npart += !off;
		} else if (n >= 2 && !strcmp(w[0], "net")) {
			struct net *t = &bd.net[bd.nnet];
			int i = 2;

			if (bd.nnet >= N_NET) {
				full("nets");
			}
			memset(t, 0, sizeof *t);
			t->name = w[1];
			t->plane = -1;
			i += i < n && !strcmp(w[i], "global");
			if (i + 1 < n && !strcmp(w[i], "class")) {
				t->cls = w[i + 1];
				i += 2;
			}
			for (; i < n; i++) {
				char *dot = strrchr(w[i], '.');
				long q = -1;

				if (dot) {
					*dot = 0;
					for (int j = 0; q < 0 && j < bd.npart;
					     j++) {
						q = strcmp(bd.part[j].ref,
							   w[i]) ?
							    -1 :
							    j;
					}
				}
				if (q < 0) {
					continue;
				}
				if (npend >= N_PEND) {
					full("pins");
				}
				pend[npend].net = bd.nnet;
				pend[npend].part = (int)q;
				pend[npend++].num = dot + 1;
			}
			bd.nnet++;
		}
	}
	(void)fclose(in);
}

static void rule(char **w, int n)
{
	static const char *const name[] = { "clearance",  "track",  "via",
					    "edge",	  "viagap", "drillgap",
					    "planemargin" };
	double *at[] = { &bd.clearance, &bd.trackw,   &bd.viadia, &bd.edge,
			 &bd.viagap,	&bd.drillgap, &bd.margin };

	for (int i = 0; n >= 3 && i < 7; i++) {
		if (!strcmp(w[1], name[i])) {
			*at[i] = num(w[2]);
		}
	}
	if (n >= 4 && !strcmp(w[1], "via")) {
		bd.drill = num(w[3]);
	}
	for (int i = 3; !strcmp(w[1], "edge") && i < n; i++) {
		if (strcmp(w[i], "except") != 0 && bd.nexcept < N_EXCEPT) {
			bd.except[bd.nexcept++] = w[i];
		}
	}
}

static void layer_stmt(char **w, int n)
{
	int l = find_layer(w[1]);

	if (l < 0 && bd.nlayer < N_LAYER) {
		l = bd.nlayer++;
		bd.layer[l] = w[1];
		bd.plane[l] = n >= 3 && !strcmp(w[2], "plane");
	}
	if (l >= 0 && n >= 4 && !strcmp(w[2], "plane")) {
		struct region *r = &bd.region[bd.nregion];

		if (bd.nregion >= N_REGION) {
			full("regions");
		}
		r->st = bd.nst - 1;
		r->layer = l;
		r->net = -1;
		r->known = n == 4; // A whole layer.
		bd.nregion++;
	}
}

static void read_source(const char *file)
{
	FILE *in = fopen(file, "r");
	int ln = 0;

	if (!in) {
		die("%s: cannot read", file);
	}
	while (fgets(line, sizeof line, in)) {
		struct stmt *st = &bd.st[bd.nst];
		char **w = NULL;
		int n = split(line, &w);

		ln++;
		if (!n) {
			continue;
		}
		if (bd.nst >= N_STMT) {
			full("statements");
		}
		st->w = w;
		st->n = n;
		st->line = ln;
		bd.nst++;
		if (!strcmp(w[0], "netlist") && n == 2) {
			char path[4096];
			const char *sl = strrchr(file, '/');
			int dir = w[1][0] == '/' || !sl ? 0 :
							  (int)(sl - file + 1);

			(void)snprintf(path, sizeof path, "%.*s%s", dir, file,
				       w[1]);
			read_netlist(path);
		} else if (!strcmp(w[0], "board") && n == 6) {
			for (int i = 0; i < 4; i++) {
				bd.box[i] = num(w[2 + i]);
			}
		} else if (!strcmp(w[0], "cutout") && n >= 6 &&
			   bd.ncut < N_CUT) {
			for (int i = 0; i < 4; i++) {
				bd.cut[bd.ncut][i] = num(w[2 + i]);
			}
			bd.ncut++;
		} else if (!strcmp(w[0], "layer") && n >= 3) {
			layer_stmt(w, n);
		} else if (!strcmp(w[0], "rule")) {
			rule(w, n);
		} else if (!strcmp(w[0], "footprint") && n == 3) {
			struct fp *f = footprint(w[2], ln);

			for (int i = 0; i < bd.npart; i++) {
				struct part *q = &bd.part[i];

				if (!strcmp(q->mpn ? q->mpn : q->type, w[1])) {
					q->fp = f;
				}
			}
		} else if (!strcmp(w[0], "fork") || !strcmp(w[0], "pair") ||
			   !strcmp(w[0], "hop")) {
			fault("line %d: router4k lays no %s", ln, w[0]);
		}
	}
	(void)fclose(in);
}

// Gives the pads their nets, the nets their widths and planes, and the
// parts their fix statements; a group unplaced has no footprints.
static void resolve(void)
{
	for (int i = 0; i < bd.nst; i++) {
		const struct stmt *st = &bd.st[i];

		for (int q = 0; !strcmp(st->w[0], "unplaced") && st->n == 2 &&
				q < bd.npart;
		     q++) {
			if (in_group(bd.part[q].name, st->w[1])) {
				bd.part[q].unplaced = 1;
				bd.part[q].fp = NULL;
			}
		}
	}
	for (int q = 0; q < bd.npart; q++) {
		struct part *p = &bd.part[q];

		p->net = nets + nnets;
		nnets += p->fp ? p->fp->npad : 0;
		if (nnets > (int)(sizeof nets / sizeof *nets)) {
			full("pads");
		}
		for (int k = 0; p->fp && k < p->fp->npad; k++) {
			p->net[k] = -1;
		}
		p->fix = -1;
		for (int i = 0; i < bd.nst; i++) {
			if (!strcmp(bd.st[i].w[0], "fix") && bd.st[i].n >= 5 &&
			    !strcmp(bd.st[i].w[1], p->name)) {
				p->fix = i;
			}
		}
	}
	for (int k = 0; k < bd.nnet; k++) {
		struct net *t = &bd.net[k];

		t->part = endpart + nends;
		t->pad = endpad + nends;
		for (int i = 0; i < npend; i++) {
			const struct part *p = &bd.part[pend[i].part];

			for (int j = 0;
			     pend[i].net == k && p->fp && j < p->fp->npad;
			     j++) {
				if (strcmp(p->fp->pad[j].name, pend[i].num) !=
				    0) {
					continue;
				}
				if (nends >= N_END) {
					full("pads of nets");
				}
				endpart[nends] = pend[i].part;
				endpad[nends++] = j;
				p->net[j] = k;
				t->nend++;
			}
		}
		t->width = bd.trackw;
		for (int i = 0; i < bd.nst; i++) {
			const struct stmt *st = &bd.st[i];

			if (!strcmp(st->w[0], "class") && st->n == 4 &&
			    t->cls && !strcmp(st->w[1], t->cls)) {
				t->width = num(st->w[3]);
			}
		}
		for (int i = 0; i < bd.nst; i++) {
			const struct stmt *st = &bd.st[i];

			if (!strcmp(st->w[0], "width") && st->n == 3 &&
			    !strcmp(st->w[1], t->name)) {
				t->width = num(st->w[2]);
			}
		}
	}
	for (int i = 0; i < bd.nregion; i++) {
		struct region *r = &bd.region[i];

		r->net = (int)find_net(bd.st[r->st].w[3]);
		if (r->net >= 0 && (r->known || bd.net[r->net].plane < 0)) {
			bd.net[r->net].plane = r->layer;
		}
	}
}

// Reads the lock into its sections, the board's put last.
static void read_lock(FILE *f)
{
	struct sec board = { "board", "-", lockbuf, 0, 0 };
	struct sec *cur = &board;

	while (f && fgets(line, sizeof line, f)) {
		char name[1024];
		char fr[16];
		size_t len = strlen(line);

		if (line[0] == '#') {
			continue;
		}
		if (nlock + len + 2 > sizeof lockbuf) {
			full("lock");
		}
		if (sscanf(line, "group %1023s", name) == 1) {
			if (bd.nsec >= N_SEC - 1) {
				full("sections");
			}
			lockbuf[nlock++] = 0;
			cur = &bd.sec[bd.nsec++];
			cur->name = str(name, -1);
			cur->text = lockbuf + nlock;
			cur->root = "-";
			continue;
		}
		if (sscanf(line, "hash %llx %15s %1023s", &cur->hash, fr,
			   name) == 3) {
			cur->onboard = !strcmp(fr, "board");
			cur->root = str(name, -1);
		}
		memcpy(lockbuf + nlock, line, len);
		nlock += len;
	}
	lockbuf[nlock++] = 0;
	if (*board.text) {
		bd.sec[bd.nsec++] = board;
	}
}

void read_board(const char *file, char **lib, int nl, FILE *f)
{
	const char *sl = strrchr(file, '/');
	char dir[4096];

	// Every array is touched once, so the memory is the same each run.
	memset(&bd, 0, sizeof bd);
	memset(pool, 0, sizeof pool);
	memset(lockbuf, 0, sizeof lockbuf);
	memset((void *)words, 0, sizeof words);
	memset(pts, 0, sizeof pts);
	memset(pend, 0, sizeof pend);
	memset(nets, 0, sizeof nets);
	memset(fps, 0, sizeof fps);
	memset(fppad, 0, sizeof fppad);
	memset(court, 0, sizeof court);
	memset(endpart, 0, sizeof endpart);
	memset(endpad, 0, sizeof endpad);
	bd.file = file;
	bd.clearance = 0.2;
	bd.trackw = 0.2;
	bd.viadia = 0.6;
	bd.drill = 0.3;
	bd.edge = 0.5;
	bd.viagap = 0.3;
	bd.drillgap = 0.25;
	bd.margin = 0.5;
	(void)snprintf(dir, sizeof dir, "%.*sfootprints",
		       sl ? (int)(sl - file + 1) : 0, file);
	libdir[nlib++] = str(dir, -1);
	for (int i = 0; i < nl && nlib < N_LIB; i++) {
		(void)snprintf(dir, sizeof dir, "%s/footprints", lib[i]);
		libdir[nlib++] = str(dir, -1);
	}
	read_source(file);
	resolve();
	read_lock(f);
}

// FNV-1a, 64 bits, a word at a time.
static unsigned long long fnv(unsigned long long h, const char *s)
{
	for (; *s; s++) {
		h = (h ^ (unsigned char)*s) * 0x100000001b3ULL;
	}
	return (h ^ 0xff) * 0x100000001b3ULL;
}

static int net_in(int k, const char *g)
{
	for (int j = 0; j < bd.net[k].nend; j++) {
		if (in_group(bd.part[bd.net[k].part[j]].name, g)) {
			return 1;
		}
	}
	return 0;
}

// Whether statement st is of the mechanics, or names group g, a thing
// in it, or a net with a pad in it.  A region of a plane or an area is
// of each group holding all its things (a poly's PART): the smallest,
// its owner, and those round it (of the board alone if no group does);
// its numbers and words of no dot are no things.
static int stmt_of(const struct stmt *st, const char *g)
{
	static const char *const mech[] = { "netlist", "board", "cutout",
					    "layer",   "rule",	"footprint",
					    "class",   "fix",	"unplaced" };
	int over = st->n > 5 &&
		   (!strcmp(st->w[0], "layer") || !strcmp(st->w[0], "area"));

	for (size_t i = 0; i < sizeof mech / sizeof *mech; i++) {
		if (!strcmp(st->w[0], mech[i]) && !over) {
			return 1;
		}
	}
	for (int i = over ? 5 : 1; i < st->n; i++) {
		const char *w = st->w[i];
		long k = over ? -1 : find_net(w);

		if ((in_group(w, g) || (k >= 0 && net_in((int)k, g)) ||
		     (over && (!strchr(w, '.') ||
			       !w[strspn(w, "-.0123456789")]))) != over) {
			return !over;
		}
	}
	return over;
}

unsigned long long hash_group(const char *g, int nprev)
{
	unsigned long long h = fnv(0xcbf29ce484222325ULL, g);
	char t[256];

	for (int i = 0; i < bd.nst; i++) {
		const struct stmt *st = &bd.st[i];

		for (int j = 0;
		     strcmp(st->w[0], "note") && stmt_of(st, g) && j < st->n;
		     j++) {
			h = fnv(h, st->w[j]);
		}
	}
	for (int q = 0; q < bd.npart; q++) {
		const struct part *p = &bd.part[q];
		const struct fp *f = p->fp;

		if (!in_group(p->name, g) || !f) {
			continue;
		}
		h = fnv(fnv(h, p->name), f->name);
		for (int k = 0; k < f->npad; k++) {
			const struct pad *d = &f->pad[k];

			(void)snprintf(t, sizeof t,
				       "%d %g %g %g %g %g %g %d %d", d->shape,
				       d->x, d->y, d->w, d->h, d->drill,
				       d->keep, d->hole, d->nopaste);
			h = fnv(fnv(fnv(h, d->name), t),
				p->net[k] >= 0 ? bd.net[p->net[k]].name : "-");
		}
		for (int c = 0; c < f->ncourt; c++) {
			(void)snprintf(t, sizeof t, "%d %g %g %g %g",
				       f->court[c].round, f->court[c].v[0],
				       f->court[c].v[1], f->court[c].v[2],
				       f->court[c].v[3]);
			h = fnv(h, t);
		}
	}
	for (int i = 0; i < nprev; i++) {
		h = fnv(fnv(h, bd.sec[i].name), bd.sec[i].text);
	}
	return h;
}

int add_link(int n, const char *a, const char *b, double w)
{
	struct link *l = &bd.link[bd.nlink];

	if (bd.nlink >= N_LINK) {
		full("connections");
	}
	memset(l, 0, sizeof *l);
	l->net = n;
	l->a = str(a, -1);
	l->b = str(b, -1);
	l->w = w;
	l->written = 1;
	l->sec = -1;
	return bd.nlink++;
}

void add_track(int l, int ly, double w, const double *xy, int n)
{
	struct track *t = &bd.track[bd.ntrack];

	if (bd.ntrack >= N_TRACK || npts + 2 * n > N_PT) {
		full("tracks");
	}
	t->link = l;
	t->layer = ly;
	t->w = w;
	t->n = n;
	t->xy = pts + npts;
	memcpy(t->xy, xy, 2 * (size_t)n * sizeof *xy);
	npts += 2 * n;
	bd.ntrack++;
}

void add_via(int l, double x, double y)
{
	struct via *v = &bd.via[bd.nvia];

	if (bd.nvia >= N_VIA) {
		full("vias");
	}
	v->link = l;
	v->x = x;
	v->y = y;
	v->dia = bd.viadia;
	v->drill = bd.drill;
	bd.nvia++;
}

void drop_links(int l)
{
	while (bd.ntrack && bd.track[bd.ntrack - 1].link >= l) {
		npts = (int)(bd.track[--bd.ntrack].xy - pts);
	}
	while (bd.nvia && bd.via[bd.nvia - 1].link >= l) {
		bd.nvia--;
	}
	bd.nlink = l < bd.nlink ? l : bd.nlink;
}

// The words w, n of them, joined by blanks, in the pool.
static char *join(char **w, int n)
{
	char *s = pool + npool;

	for (int i = 0; i < n; i++) {
		(void)str(w[i], -1);
		pool[npool - 1] = ' ';
	}
	if (n) {
		pool[npool - 1] = 0;
	} else {
		(void)str("", 0);
	}
	return s;
}

void load_sec(int s, double dx, double dy, int role, int kid, int copper,
	      int written)
{
	static char buf[LINE];
	static char *w[LWORDS];
	static double xy[2 * LWORDS];
	int l = -1;

	for (const char *p = bd.sec[s].text; *p;) {
		size_t len = strcspn(p, "\n");
		int n = 0;
		char *save = NULL;
		long k = -1;

		if (len < sizeof buf) {
			memcpy(buf, p, len);
			buf[len] = 0;
			for (char *t = strtok_r(buf, " \t", &save);
			     t && n < LWORDS;
			     t = strtok_r(NULL, " \t", &save)) {
				w[n++] = t;
			}
		}
		p += len + (p[len] == '\n');
		k = n >= 2 ? find_net(w[1]) : -1;
		if (n >= 7 && !strcmp(w[0], "part")) {
			long q = find_part(w[1]);
			struct part *t = q >= 0 ? &bd.part[q] : NULL;

			if (!t || !t->fp || t->role) {
				continue;
			}
			t->x = num(w[3]) + dx;
			t->y = num(w[4]) + dy;
			t->rot = atoi(w[5]);
			t->bottom = !strcmp(w[6], "bottom");
			t->placed = 1;
			t->by = join(w + 7, n - 7);
			t->role = role;
			t->kid = kid;
		} else if (!copper || k < 0) {
			continue;
		} else if (!strcmp(w[0], "link") && n >= 5) {
			l = add_link((int)k, w[2], w[3], num(w[4]));
			bd.link[l].written = written;
			bd.link[l].sec = s;
			if (n == 8) {
				bd.link[l].tee = 1;
				bd.link[l].tx = num(w[6]) + dx;
				bd.link[l].ty = num(w[7]) + dy;
			}
		} else if (!strcmp(w[0], "track") && n >= 6 && l >= 0) {
			int m = (n - 4) / 2;

			for (int i = 0; i < m; i++) {
				xy[2 * i] = num(w[4 + 2 * i]) + dx;
				xy[2 * i + 1] = num(w[5 + 2 * i]) + dy;
			}
			add_track(l, find_layer(w[2]), num(w[3]), xy, m);
		} else if (!strcmp(w[0], "via") && n >= 6 && l >= 0) {
			add_via(l, num(w[2]) + dx, num(w[3]) + dy);
			bd.via[bd.nvia - 1].dia = num(w[4]);
			bd.via[bd.nvia - 1].drill = num(w[5]);
		}
	}
}

static void write_own(FILE *f, const char *g, unsigned long long hash,
		      int onboard, const char *root)
{
	if (strcmp(g, "board") != 0) {
		(void)fprintf(f, "group %s\n", g);
	}
	(void)fprintf(f, "hash %016llx %s %s\n", hash,
		      onboard ? "board" : "frame", root);
	for (int q = 0; q < bd.npart; q++) {
		const struct part *p = &bd.part[q];

		if (p->placed && (p->role == R_LOOSE || p->role == R_CHILD)) {
			(void)fprintf(f, "part %s %s %.4f %.4f %d %s %s\n",
				      p->name, p->ref, p->x, p->y, p->rot,
				      p->bottom ? "bottom" : "top",
				      p->by ? p->by : "by");
		}
	}
	for (int k = 0; k < bd.nnet; k++) {
		for (int l = 0; l < bd.nlink; l++) {
			const struct link *c = &bd.link[l];

			if (c->net != k || !c->written) {
				continue;
			}
			(void)fprintf(f, "link %s %s %s %.4f", bd.net[k].name,
				      c->a, c->b, c->w);
			if (c->tee) {
				(void)fprintf(f, " at %.4f %.4f", c->tx, c->ty);
			}
			(void)fputc('\n', f);
			for (int t = 0; t < bd.ntrack; t++) {
				if (bd.track[t].link != l) {
					continue;
				}
				(void)fprintf(f, "track %s %s %.4f",
					      bd.net[k].name,
					      bd.layer[bd.track[t].layer],
					      bd.track[t].w);
				for (int j = 0; j < 2 * bd.track[t].n; j++) {
					(void)fprintf(f, " %.4f",
						      bd.track[t].xy[j]);
				}
				(void)fputc('\n', f);
			}
			for (int v = 0; v < bd.nvia; v++) {
				if (bd.via[v].link == l) {
					(void)fprintf(
						f,
						"via %s %.4f %.4f %.4f %.4f\n",
						bd.net[k].name, bd.via[v].x,
						bd.via[v].y, bd.via[v].dia,
						bd.via[v].drill);
				}
			}
		}
	}
}

void write_lock(FILE *f, const char *g, unsigned long long hash, int onboard,
		const char *root)
{
	long b = find_sec("board");
	int done = 0;
	const char *sl = strrchr(bd.file, '/');

	(void)fprintf(f, "# lock of %s: made by router4k; edit the source\n",
		      sl ? sl + 1 : bd.file);
	if (!strcmp(g, "board")) {
		write_own(f, g, hash, onboard, root);
		done = 1;
	} else if (b >= 0) {
		(void)fputs(bd.sec[b].text, f);
	}
	for (int i = 0; i < bd.nsec; i++) {
		if (i == b) {
			continue;
		}
		if (!strcmp(bd.sec[i].name, g)) {
			write_own(f, g, hash, onboard, root);
			done = 1;
		} else {
			(void)fprintf(f, "group %s\n%s", bd.sec[i].name,
				      bd.sec[i].text);
		}
	}
	if (!done) {
		write_own(f, g, hash, onboard, root);
	}
}

char *part_by(int q, int st)
{
	const struct part *p = &bd.part[q];
	char *s = pool + npool;

	(void)str("nets", -1);
	for (int k = 0; p->fp && k < p->fp->npad; k++) {
		pool[npool - 1] = ' ';
		(void)str(p->fp->pad[k].name, -1);
		pool[npool - 1] = ' ';
		(void)str(p->net[k] >= 0 ? bd.net[p->net[k]].name : "-", -1);
	}
	pool[npool - 1] = ' ';
	(void)str("by", -1);
	for (int i = 0; st >= 0 && i < bd.st[st].n; i++) {
		pool[npool - 1] = ' ';
		(void)str(bd.st[st].w[i], -1);
	}
	return s;
}
