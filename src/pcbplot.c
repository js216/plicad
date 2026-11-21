// SPDX-License-Identifier: GPL-3.0-only
// pcbplot.c -- What each layer of a board draws, for pcbgerber and pcbvec
// Copyright (c) 2026 Jakob Kastelic

// See pcbplot.h.

#include "pcbplot.h"
#include "pcbsrc.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define MASK_GROW 0.05 // How far the mask opens round a pad, in mm.
enum {
	RECT_PTS = 5, // The points of the outline of a rectangle, closed.
	FN_LEN = 300, // Room for the function of a copper layer.
	PIN_LEN = 1200 // Room for a pin, REF.PIN.
};

// A plot under way: of the board b, by the primitives p with ctx.
struct plotter {
	const struct pcb *b;
	const struct pcb_plot *p;
	void *ctx;
	struct pcb_area *pour; // The areas and regions as laid, pcb_areas.
};

// A layer of the pads of one side: its file, how far each pad grows on
// each side, whether it takes only pads of its side and only those that
// take paste, and whether its side is the bottom.
struct pad_layer {
	struct plot_file f;
	double grow;
	int smd_only;
	int bottom;
};

static const struct pad_layer top_mask = { { "topmask", "Soldermask,Top" },
					   MASK_GROW,
					   0,
					   0 };
static const struct pad_layer top_paste = { { "toppaste", "Paste,Top" },
					    0,
					    1,
					    0 };
static const struct pad_layer bottom_mask = { { "bottommask",
						"Soldermask,Bot" },
					      MASK_GROW,
					      0,
					      1 };
static const struct pad_layer bottom_paste = { { "bottompaste", "Paste,Bot" },
					       0,
					       1,
					       1 };

// Flashes pad s, grown by g on each side.
static void pad(const struct plotter *pl, const struct pcb_spot *s, double g)
{
	struct plot_flash f = { s->shape != PAD_CIRCLE, s->x, s->y,
				s->w + (2 * g), s->h + (2 * g) };

	pl->p->flash(pl->ctx, f);
}

// Flashes a circle of diameter d at the via v.
static void via_disk(const struct plotter *pl, const struct pcb_via *v,
		     double d)
{
	struct plot_flash f = { 0, v->x, v->y, d, 0 };

	pl->p->flash(pl->ctx, f);
}

static void track(const struct plotter *pl, const struct pcb_track *t, double w)
{
	pl->p->line(pl->ctx, w, t->xy, t->n);
}

// The outline of a rectangle with its corners rounded to radius r, the
// arcs as short chords (within 0.005 mm for 1 mm).
static void round_rect(const struct plotter *pl, double w, const double c[4],
		       double r)
{
	enum { ARC = 16 };
	double xy[2 * ((4 * (ARC + 1)) + 1)];
	const double cx[4] = { c[2] - r, c[2] - r, c[0] + r, c[0] + r };
	const double cy[4] = { c[1] + r, c[3] - r, c[3] - r, c[1] + r };
	size_t n = 0;

	for (int k = 0; k < 4; k++) {
		for (int i = 0; i <= ARC; i++) {
			double a = (k - 1 + ((double)i / ARC)) * PI / 2;

			xy[n++] = cx[k] + (r * cos(a));
			xy[n++] = cy[k] + (r * sin(a));
		}
	}
	xy[n++] = xy[0];
	xy[n++] = xy[1];
	pl->p->line(pl->ctx, w, xy, n / 2);
}

// The outline of the box c, x0 y0 x1 y1, as a closed polygon into xy.
static void box_outline(const double c[4], double xy[2 * RECT_PTS])
{
	const double pts[2 * RECT_PTS] = { c[0], c[1], c[2], c[1], c[2],
					   c[3], c[0], c[3], c[0], c[1] };

	memcpy(xy, pts, sizeof(pts));
}

static void rect(const struct plotter *pl, double w, const double c[4])
{
	double xy[2 * RECT_PTS];

	box_outline(c, xy);
	pl->p->line(pl->ctx, w, xy, RECT_PTS);
}

// The outline of the circle c, x y r, as CIRCLE_CHORDS chords (off it
// by 0.0011 mm at a radius of 8.25 mm).
static void circle(const struct plotter *pl, double w, const double c[3])
{
	enum { CIRCLE_CHORDS = 192 };
	double xy[2 * (CIRCLE_CHORDS + 1)];

	for (int i = 0; i <= CIRCLE_CHORDS; i++) {
		double a = 2 * PI * (i % CIRCLE_CHORDS) / CIRCLE_CHORDS;

		xy[2 * i] = c[0] + (c[2] * cos(a));
		xy[(2 * i) + 1] = c[1] + (c[2] * sin(a));
	}
	pl->p->line(pl->ctx, w, xy, CIRCLE_CHORDS + 1);
}

// The position of copper layer l in the terms of Gerber X2.
static const char *copper_pos(const struct pcb *b, int l)
{
	if (l == 0) {
		return "Top";
	}
	return l == (int)b->nlayer - 1 ? "Bot" : "Inr";
}

// The copper of a whole plane: its box, cut to the outline.
struct reg {
	const struct pcb_region *r;
	double (*rect)[4];
	size_t n;
};

// Whether the box c of a piece of copper, grown by g, comes into the
// copper of region g: only such a piece is cleared from it, so no
// clearance of one region is cut from the next.
static int in_region(const struct reg *rg, const double c[4], double g)
{
	for (size_t i = 0; i < rg->n; i++) {
		const double *t = rg->rect[i];

		if (c[0] - g < t[2] && c[2] + g > t[0] && c[1] - g < t[3] &&
		    c[3] + g > t[1]) {
			return 1;
		}
	}
	return 0;
}

// Clears the region round the pads of other nets, and round its own
// pads that join it by a neck (a thermal relief).
static void plane_pads(const struct plotter *pl, const struct reg *rg)
{
	const struct pcb *b = pl->b;
	const struct pcb_region *r = rg->r;

	for (size_t q = 0; q < b->npart; q++) {
		for (size_t k = 0; b->part[q].placed && k < b->part[q].fp->npad;
		     k++) {
			struct pcb_spot s;
			int n = pcb_net_of(b, q, k);
			double c[4];

			pcb_spot(b, &b->part[q], k, &s);
			c[0] = s.x - (s.w / 2);
			c[1] = s.y - (s.h / 2);
			c[2] = s.x + (s.w / 2);
			c[3] = s.y + (s.h / 2);
			if ((s.layer == r->layer || s.layer < 0) &&
			    (n < 0 || strcmp(b->net[n].name, r->name) != 0 ||
			     pcb_relieved(b, q, k)) &&
			    in_region(rg, c, b->clearance)) {
				pad(pl, &s, b->clearance);
			}
		}
	}
}

// Clears the region round the tracks of its layer not of its net.
static void plane_tracks(const struct plotter *pl, const struct reg *rg)
{
	const struct pcb *b = pl->b;

	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];
		double g = b->clearance + (t->w / 2);
		int in = 0;

		if (t->layer != rg->r->layer ||
		    !strcmp(b->net[t->net].name, rg->r->name)) {
			continue;
		}
		for (size_t j = 1; !in && j < t->n; j++) {
			const double *e = &t->xy[(2 * j) - 2];
			const double c[4] = { fmin(e[0], e[2]),
					      fmin(e[1], e[3]),
					      fmax(e[0], e[2]),
					      fmax(e[1], e[3]) };

			in = in_region(rg, c, g);
		}
		if (in) {
			track(pl, t, t->w + (2 * b->clearance));
		}
	}
}

// A piece of copper of a pour of a layer: its net's name, the set of the
// net's pieces it is of, its first ring (its outline) and how many
// outlines of other pieces it lies inside.
struct pour_piece {
	const char *net;
	const struct pg_set *set;
	size_t ring;
	size_t depth;
};

static int by_depth(const void *a, const void *c)
{
	const struct pour_piece *x = a;
	const struct pour_piece *y = c;

	if (x->depth != y->depth) {
		return (x->depth > y->depth) - (x->depth < y->depth);
	}
	if (x->set != y->set) {
		return (x->set > y->set) - (x->set < y->set);
	}
	return (x->ring > y->ring) - (x->ring < y->ring);
}

// Draws ring g, closed, as a region.
static void ring(const struct plotter *pl, const struct pg_ring *g)
{
	double *xy = pg_ring_xy(g);

	pl->p->region(pl->ctx, xy, g->n + 1);
	free(xy);
}

// The areas and the regions of planes over things on layer l, as laid
// (pcb_areas): of each net the pieces kept of all of them, one copper,
// each piece its outline dark and its holes clear, under its net; the
// pieces that lie in the holes of others after them, so no hole clears
// copper of another piece.
static void pours(const struct plotter *pl, int l)
{
	const struct pcb *b = pl->b;
	struct pg_set *net = pcb_alloc((b->nregion + 1) * sizeof *net);
	const char **name = pcb_alloc((b->nregion + 1) * sizeof *name);
	struct pour_piece *pc = NULL;
	size_t nnet = 0;
	size_t npc = 0;

	for (size_t i = 0; i < b->nregion; i++) {
		const struct pcb_region *r = &b->region[i];
		struct pg_set all = { NULL, 0, 0 };
		struct pg_set none = { NULL, 0, 0 };
		int seen = r->layer != l || !pl->pour[i].cut.n;

		// Each net once, at its first region of the layer.
		for (size_t j = 0; !seen && j < i; j++) {
			seen = b->region[j].layer == l && pl->pour[j].cut.n &&
			       !strcmp(b->region[j].name, r->name);
		}
		if (seen) {
			continue;
		}
		for (size_t j = i; j < b->nregion; j++) {
			const struct pcb_area *a = &pl->pour[j];

			for (size_t k = 0; b->region[j].layer == l &&
					   !strcmp(b->region[j].name, r->name) &&
					   k < a->cut.n;
			     k++) {
				struct pg_set one = { &a->cut.r[k], 1, 0 };

				if (a->kept[a->cut.r[k].piece]) {
					pg_add(&all, &one);
				}
			}
		}
		name[nnet] = r->name;
		net[nnet++] = pg_op(&all, &none, PG_UNION);
		pg_free(&all);
	}
	for (size_t k = 0; k < nnet; k++) {
		pc = pcb_grow(pc, npc + net[k].npiece, sizeof *pc);
		for (size_t i = 0; i < net[k].n; i++) {
			if (!net[k].r[i].hole) {
				pc[npc++] = (struct pour_piece){ name[k],
								 &net[k], i,
								 0 };
			}
		}
	}
	for (size_t i = 0; i < npc; i++) {
		const struct pg_pt *at = &pc[i].set->r[pc[i].ring].p[0];

		for (size_t j = 0; j < npc; j++) {
			pc[i].depth += j != i &&
				       pg_in_ring(&pc[j].set->r[pc[j].ring],
						  (double)at->x * PG_UNIT,
						  (double)at->y * PG_UNIT);
		}
	}
	if (npc) {
		qsort(pc, npc, sizeof *pc, by_depth);
	}
	for (size_t i = 0; i < npc; i++) {
		const struct pg_set *s = pc[i].set;
		size_t h = pc[i].ring + 1;

		pl->p->net(pl->ctx, pc[i].net);
		ring(pl, &s->r[pc[i].ring]);
		if (h < s->n && s->r[h].hole) {
			pl->p->dark(pl->ctx, 0);
			for (; h < s->n && s->r[h].hole; h++) {
				ring(pl, &s->r[h]);
			}
		}
		pl->p->net(pl->ctx, NULL);
		pl->p->dark(pl->ctx, 1);
	}
	for (size_t k = 0; k < nnet; k++) {
		pg_free(&net[k]);
	}
	free(net);
	free((void *)name);
	free(pc);
}

// The whole plane r, of its net: the layer cut to the outline
// PCB_PLANE_INSET in, cleared round the cutouts by as much and round
// what is not of its net.
static void plane(const struct plotter *pl, const struct pcb_region *r)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;
	const double in = PCB_PLANE_INSET;
	struct reg rg = { r, NULL, 0 };
	size_t n = 1;

	rg.rect = pcb_alloc(sizeof *rg.rect);
	memcpy(rg.rect[0], r->box, sizeof rg.rect[0]);
	for (size_t i = 0; i < n; i++) {
		double *t = rg.rect[rg.n];

		t[0] = fmax(b->board[0] + in, rg.rect[i][0]);
		t[1] = fmax(b->board[1] + in, rg.rect[i][1]);
		t[2] = fmin(b->board[2] - in, rg.rect[i][2]);
		t[3] = fmin(b->board[3] - in, rg.rect[i][3]);
		rg.n += t[2] > t[0] && t[3] > t[1];
	}
	if (!rg.n) {
		free(rg.rect);
		return;
	}
	p->net(pl->ctx, r->name);
	for (size_t i = 0; i < rg.n; i++) {
		double xy[2 * RECT_PTS];

		box_outline(rg.rect[i], xy);
		p->region(pl->ctx, xy, RECT_PTS);
	}
	p->dark(pl->ctx, 0);
	// The cutouts cleared, the gap round them as round the board.
	for (size_t i = 0; i < b->ncut; i++) {
		const double *c = b->cut[i];
		const double grown[4] = { c[0] - in, c[1] - in, c[2] + in,
					  c[3] + in };
		double cx[2 * RECT_PTS];

		if (in_region(&rg, grown, 0)) {
			box_outline(grown, cx);
			p->region(pl->ctx, cx, RECT_PTS);
		}
	}
	plane_pads(pl, &rg);
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];
		const double c[4] = { v->x, v->y, v->x, v->y };

		if (strcmp(b->net[v->net].name, r->name) != 0 &&
		    in_region(&rg, c, (v->dia / 2) + b->clearance)) {
			via_disk(pl, v, v->dia + (2 * b->clearance));
		}
	}
	plane_tracks(pl, &rg);
	p->net(pl->ctx, NULL);
	p->dark(pl->ctx, 1);
	free(rg.rect);
}

// Names pad k of part p at s, for a writer that names pins.
static void pad_pin(const struct plotter *pl, const struct pcb_part *p,
		    size_t k, const struct pcb_spot *s)
{
	char pin[PIN_LEN];
	int len = snprintf(pin, sizeof pin, "%s.%s", pcb_ref(p),
			   p->fp->pad[k].name);
	struct plot_pin at = { pin, s->x, s->y };

	if (len < 0 || (size_t)len >= sizeof pin) {
		pcb_die("%s: the name of a pin is too long", pcb_ref(p));
	}
	pl->p->pin(pl->ctx, at);
}

// The pads of layer l, each with its part and net.
static void layer_pads(const struct plotter *pl, int l)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;

	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_spot s;
			int n = pcb_net_of(b, q, k);

			pcb_spot(b, pt, k, &s);
			if (s.layer != l && s.layer >= 0) {
				continue;
			}
			p->part(pl->ctx, pt->name);
			p->net(pl->ctx, n >= 0 ? b->net[n].name : NULL);
			pad(pl, &s, 0);
			if (p->pin) {
				pad_pin(pl, pt, k, &s);
			}
			p->net(pl->ctx, NULL);
			p->part(pl->ctx, NULL);
		}
	}
}

// The copper of layer l: of a plane, each region cleared round what is
// not of its net, and round its own pads that join it by a neck; then
// the pads, tracks and vias.
static void copper(const struct plotter *pl, int l)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;
	char fn[FN_LEN];

	(void)snprintf(fn, sizeof fn, "Copper,L%d,%s", l + 1, copper_pos(b, l));
	p->begin(pl->ctx, (struct plot_file){ b->layer[l].name, fn });
	for (size_t i = 0; i < b->nregion; i++) {
		if (b->region[i].layer == l && b->region[i].whole) {
			plane(pl, &b->region[i]);
		}
	}
	pours(pl, l);
	layer_pads(pl, l);
	for (size_t i = 0; i < b->ntrack; i++) {
		const struct pcb_track *t = &b->track_[i];

		if (t->layer == l) {
			p->net(pl->ctx, b->net[t->net].name);
			track(pl, t, t->w);
			p->net(pl->ctx, NULL);
		}
	}
	for (size_t i = 0; i < b->nvia; i++) {
		const struct pcb_via *v = &b->via[i];

		p->net(pl->ctx, b->net[v->net].name);
		via_disk(pl, v, v->dia);
		p->net(pl->ctx, NULL);
	}
	p->end(pl->ctx);
}

// The solder mask or paste of one side, of layer t: the pads of its
// side, where they stand on the board seen from the top (a part on the
// bottom is mirrored by its place, pcb_spot), and for the mask the
// holes.
static void side_pads(const struct plotter *pl, const struct pad_layer *t)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;

	p->begin(pl->ctx, t->f);
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		for (size_t k = 0; pt->placed && pt->fp && k < pt->fp->npad;
		     k++) {
			struct pcb_spot s;

			pcb_spot(b, pt, k, &s);
			if (((s.layer >= 0 && pt->bottom == t->bottom) ||
			     (s.layer < 0 && !t->smd_only)) &&
			    !(t->smd_only && pt->fp->pad[k].nopaste)) {
				p->part(pl->ctx, pt->name);
				pad(pl, &s, t->grow);
				p->part(pl->ctx, NULL);
			}
		}
	}
	p->end(pl->ctx);
}

// The outlines of the courtyards of one side, a drawing only: no maker
// needs them, but a viewer shows what keeps the parts apart.
static void courtyards(const struct plotter *pl, int bottom)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;
	struct plot_file f = { bottom ? "bottomcourt" : "topcourt",
			       bottom ? "Other,Courtyard,Bot" :
					"Other,Courtyard,Top" };

	p->begin(pl->ctx, f);
	for (size_t q = 0; q < b->npart; q++) {
		const struct pcb_part *pt = &b->part[q];

		if (pt->placed && pt->bottom == bottom) {
			p->part(pl->ctx, pt->name);
			for (size_t i = 0; i < pcb_ncourt(pt); i++) {
				struct fp_court c = pcb_court_piece(pt, i);

				if (c.round) {
					circle(pl, 0, c.v);
				} else {
					rect(pl, 0, c.v);
				}
			}
			p->part(pl->ctx, NULL);
		}
	}
	p->end(pl->ctx);
}

// The designator of part q as a text, where its first stroke stands,
// once (said), for a writer of texts.
static void ref_text(const struct plotter *pl, const struct pcb_strokes *ss,
		     size_t q, char *said)
{
	double box[4];

	if (said[q] || !pcb_ref_box(ss, q, box)) {
		return;
	}
	said[q] = 1;
	for (size_t i = 0; i < ss->nt; i++) {
		if (ss->t[i].part == q) {
			pl->p->text(pl->ctx, &ss->t[i], box);
		}
	}
}

// The silkscreen of one side, cut where the mask opens.
static void silk(const struct plotter *pl, int bottom)
{
	const struct pcb *b = pl->b;
	const struct pcb_plot *p = pl->p;
	struct pcb_strokes ss = pcb_silk(b);
	const struct pcb_stroke *s = ss.s;
	size_t n = ss.n;
	struct plot_file f = { bottom ? "bottomsilk" : "topsilk",
			       bottom ? "Legend,Bot" : "Legend,Top" };
	char *said = pcb_alloc(b->npart + 1); // The designators written.

	p->begin(pl->ctx, f);
	for (size_t i = 0; i < n; i++) {
		if (s[i].bottom != bottom) {
			continue;
		}
		p->part(pl->ctx,
			s[i].part < b->npart ? b->part[s[i].part].name : NULL);
		if (p->text && s[i].ref && s[i].part < b->npart) {
			ref_text(pl, &ss, s[i].part, said);
		} else {
			const double xy[4] = { s[i].x0, s[i].y0, s[i].x1,
					       s[i].y1 };

			p->line(pl->ctx, s[i].w, xy, 2);
		}
		p->part(pl->ctx, NULL);
	}
	p->dark(pl->ctx, 0);
	for (size_t q = 0; q < b->npart; q++) {
		for (size_t k = 0; b->part[q].placed && k < b->part[q].fp->npad;
		     k++) {
			double o[4];

			struct pcb_end at = { q, k };

			if (pcb_opening(b, at, bottom, o)) {
				struct plot_flash fl = { 1, (o[0] + o[2]) / 2,
							 (o[1] + o[3]) / 2,
							 o[2] - o[0],
							 o[3] - o[1] };

				p->flash(pl->ctx, fl);
			}
		}
	}
	p->dark(pl->ctx, 1);
	free(said);
	free(ss.s);
	free(ss.t);
	p->end(pl->ctx);
}

void pcb_plot(const struct pcb *b, const struct pcb_plot *p, void *ctx)
{
	struct plotter pl = { b, p, ctx, pcb_areas(b, 1) };

	for (size_t l = 0; l < b->nlayer; l++) {
		copper(&pl, (int)l);
	}
	pcb_free_areas(b, pl.pour);
	side_pads(&pl, &top_mask);
	side_pads(&pl, &top_paste);
	side_pads(&pl, &bottom_mask);
	side_pads(&pl, &bottom_paste);
	p->begin(ctx, (struct plot_file){ "edge", "Profile,NP" });
	rect(&pl, 0, b->board);
	for (size_t i = 0; i < b->ncut; i++) {
		round_rect(&pl, 0, b->cut[i], b->cutr[i]);
	}
	p->end(ctx);
	courtyards(&pl, 0);
	courtyards(&pl, 1);
	silk(&pl, 0);
	silk(&pl, 1);
}
