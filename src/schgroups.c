// SPDX-License-Identifier: GPL-3.0-only
// schgroups.c -- Print the groups of a schematic in the order of layout
// Copyright (c) 2026 Jakob Kastelic

// Usage: schgroups [-L LIB]... sheet.sch
//
// Reads the source (sch(5)), every page of it, and its symbols, as
// schnet does, and prints its groups one name a line, as pcbplace(1)
// and pcbroute(1) take them: the deepest first, those of one depth in
// the order of the source (of the pages, then of their first parts),
// and last the board's round, board.  A group is known by its parts on
// the board (not of the bill of materials alone): its name is that of
// a part, past the page, short of the part's own.

#include "schsrc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define USAGE "usage: schgroups [-L LIB]... sheet.sch"

// A group: its name and depth (the dots in it), and its place in the
// source.
struct group {
	char *name;
	size_t depth, at;
};

static struct sch_lib read_options(int argc, char **argv, int *argi)
{
	struct sch_lib sl = { NULL, 0, NULL, 0, NULL, 0, 0 };
	int i = 1;

	for (; i < argc && argv[i][0] == '-'; i++) {
		if (strcmp(argv[i], "-L") == 0 && i + 1 < argc) {
			size_t n = strlen(argv[i + 1]) + sizeof "/symbols";
			char **more = (char **)realloc(
				(void *)sl.dir, (sl.ndir + 1) * sizeof *sl.dir);

			if (!more) {
				sch_die("out of memory");
			}
			sl.dir = more;
			sl.dir[sl.ndir] = sch_alloc(n);
			(void)snprintf(sl.dir[sl.ndir++], n, "%s/symbols",
				       argv[++i]);
		} else {
			sch_die(USAGE);
		}
	}
	if (i != argc - 1) {
		sch_die(USAGE);
	}
	if (!sl.ndir) {
		sl.dir = (char **)sch_alloc(sizeof *sl.dir);
		sl.dir[0] = sch_default_lib(argv[0]);
		sl.ndir = 1;
	}
	*argi = i;
	return sl;
}

// Adds the group of the first len characters of name, of depth d, if
// it is not there yet.
static void add(struct group **g, size_t *ng, const char *name, size_t len,
		size_t d)
{
	struct group *more = NULL;

	for (size_t k = 0; k < *ng; k++) {
		if (strlen((*g)[k].name) == len &&
		    !strncmp((*g)[k].name, name, len)) {
			return;
		}
	}
	more = realloc(*g, (*ng + 1) * sizeof **g);
	if (!more) {
		sch_die("out of memory");
	}
	*g = more;
	(*g)[*ng].name = sch_alloc(len + 1);
	memcpy((*g)[*ng].name, name, len);
	(*g)[*ng].name[len] = 0;
	(*g)[*ng].depth = d;
	(*g)[*ng].at = *ng;
	(*ng)++;
}

// The groups of a part's name: each name past the page, short of the
// part's own (ref10m.fctl and ref10m.fctl.sel of ref10m.fctl.sel.sw).
static void add_groups(struct group **g, size_t *ng, const char *name)
{
	const char *dot = strchr(name, '.');
	size_t d = 1;

	for (dot = dot ? strchr(dot + 1, '.') : NULL; dot;
	     dot = strchr(dot + 1, '.')) {
		add(g, ng, name, (size_t)(dot - name), d++);
	}
}

// The deepest first, then by the place in the source.
static int by_depth(const void *lhs, const void *rhs)
{
	const struct group *a = lhs;
	const struct group *b = rhs;

	if (a->depth != b->depth) {
		return a->depth > b->depth ? -1 : 1;
	}
	return a->at < b->at ? -1 : a->at > b->at;
}

int main(int argc, char **argv)
{
	int i = 0;
	struct sch_lib sl = read_options(argc, argv, &i);
	struct sch first;
	struct group *g = NULL;
	size_t ng = 0;
	int faults = sch_read(&first, argv[i], 0, &sl);
	size_t npage = first.npages ? first.npages : 1;

	for (size_t k = 0; k < npage; k++) {
		struct sch s;

		if (k) {
			faults += sch_read(&s, argv[i], k, &sl);
		} else {
			s = first;
		}
		for (size_t j = 0; j < s.npart; j++) {
			const struct sch_part *q = &s.part[j];

			if (!q->dev->shape->flag && !q->dev->shape->drawing &&
			    !q->dev->shape->offboard) {
				add_groups(&g, &ng, q->name);
			}
		}
	}
	qsort(g, ng, sizeof *g, by_depth);
	for (size_t k = 0; k < ng; k++) {
		printf("%s\n", g[k].name);
		free(g[k].name);
	}
	printf("board\n");
	free(g);
	for (size_t k = 0; k < sl.ndir; k++) {
		free(sl.dir[k]);
	}
	free((void *)sl.dir);
	return faults > 0;
}
