/*
 *  What hides the seams between the patches: the smoothing of the positions and
 *  of the colours, and the synthesis of the occupancy (ISO/IEC 23090-5, as
 *  MPEG's test model TMC2 does them; notice in LICENCE).
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "vpcc_internal.h"

/* ---- cells of a grid, only those near a border ---- */

typedef struct
{
	int64_t *key; /* -1 when free */
	uint32_t *cell;
	uint32_t slots, cells;
} Cells;

static uint32_t slot_of(const Cells *c, int64_t key)
{
	uint64_t h = (uint64_t)key * 0x9E3779B97F4A7C15ull;
	uint32_t s = (uint32_t)(h >> 32) & (c->slots - 1);
	while ((c->key[s] != -1) && (c->key[s] != key))
		s = (s + 1) & (c->slots - 1);
	return s;
}

static int cells_grow(Cells *c)
{
	Cells more;
	uint32_t i;
	more.slots = c->slots ? c->slots * 2 : 1 << 12;
	more.cells = c->cells;
	more.key = (int64_t *)malloc((size_t)more.slots * sizeof(int64_t));
	more.cell = (uint32_t *)malloc((size_t)more.slots * sizeof(uint32_t));
	if (!more.key || !more.cell)
	{
		free(more.key);
		free(more.cell);
		return 0;
	}
	memset(more.key, 0xff, (size_t)more.slots * sizeof(int64_t));
	for (i = 0; i < c->slots; i++)
	{
		if (c->key[i] != -1)
		{
			const uint32_t s = slot_of(&more, c->key[i]);
			more.key[s] = c->key[i];
			more.cell[s] = c->cell[i];
		}
	}
	free(c->key);
	free(c->cell);
	*c = more;
	return 1;
}

static int cells_add(Cells *c, int64_t key)
{
	uint32_t s;
	if ((c->cells * 2 >= c->slots) && !cells_grow(c))
		return 0;
	s = slot_of(c, key);
	if (c->key[s] == -1)
	{
		c->key[s] = key;
		c->cell[s] = c->cells++;
	}
	return 1;
}

/* the cell, ~0 when it is not near a border */
static uint32_t cells_find(const Cells *c, int64_t key)
{
	uint32_t s;
	if (!c->slots)
		return ~0u;
	s = slot_of(c, key);
	return (c->key[s] == -1) ? ~0u : c->cell[s];
}

static void cells_free(Cells *c)
{
	free(c->key);
	free(c->cell);
}

static int32_t largest(const VpccPoints *p)
{
	int32_t most = p->count ? p->pos[0] : 0;
	size_t i;
	for (i = 0; i < 3 * (size_t)p->count; i++)
		if (p->pos[i] > most)
			most = p->pos[i];
	return most;
}

/* the eight cells around a point start at this one */
static void corner(const int32_t *pos, int grid, int32_t *out)
{
	int k;
	for (k = 0; k < 3; k++)
		out[k] = pos[k] / grid - ((pos[k] % grid) < grid / 2);
}

static int inside(const int32_t *pos, int margin, int64_t end)
{
	int k;
	for (k = 0; k < 3; k++)
		if ((pos[k] < margin) || (end <= (int64_t)pos[k] + margin))
			return 0;
	return 1;
}

static int64_t key_of(int32_t x, int32_t y, int32_t z, int64_t w)
{
	return x + y * w + z * w * w;
}

static int find_cells(const VpccPoints *p, int grid, int margin, int64_t end, int64_t w, Cells *cells)
{
	uint32_t i;
	int n;
	memset(cells, 0, sizeof(*cells));
	for (i = 0; i < p->count; i++)
	{
		const int32_t *pos = p->pos + 3 * (size_t)i;
		int32_t q[3];
		if ((p->edge[i] != 1) || !inside(pos, margin, end))
			continue;
		corner(pos, grid, q);
		for (n = 0; n < 8; n++)
		{
			if (!cells_add(cells, key_of(q[0] + (n >> 2), q[1] + ((n >> 1) & 1), q[2] + (n & 1), w)))
			{
				cells_free(cells);
				return VPCC_ERR_MEMORY;
			}
		}
	}
	return VPCC_OK;
}

typedef struct
{
	float sum[3];
	uint32_t patch, tile;
	uint16_t count;
	uint8_t mixed;
} Mean;

static void mean_add(Mean *m, float a, float b, float c, uint32_t patch, uint32_t tile)
{
	if (!m->count)
	{
		m->patch = patch;
		m->tile = tile;
		m->sum[0] = m->sum[1] = m->sum[2] = 0;
		m->mixed = 0;
	}
	else if ((m->patch != patch) || (m->tile != tile))
		m->mixed = 1;
	m->sum[0] += a;
	m->sum[1] += b;
	m->sum[2] += c;
	m->count++;
}

int vpcc_smooth_geometry(VpccPoints *p, const VpccPost *post)
{
	const int grid = post->grid, margin = (grid / 2 > 1) ? grid / 2 : 1;
	const int64_t w = (largest(p) + (int64_t)grid - 1) / grid, end = grid * w;
	Cells cells;
	Mean *mean;
	uint32_t i;
	int n, k, err;
	if (!p->count || (w < 1))
		return VPCC_OK;
	err = find_cells(p, grid, margin, end, w, &cells);
	if (err)
		return err;
	mean = (Mean *)calloc((size_t)cells.cells + 1, sizeof(Mean));
	if (!mean)
	{
		cells_free(&cells);
		return VPCC_ERR_MEMORY;
	}
	for (i = 0; i < p->count; i++)
	{
		const int32_t *pos = p->pos + 3 * (size_t)i;
		uint32_t c;
		if (!inside(pos, margin, end))
			continue;
		c = cells_find(&cells, key_of(pos[0] / grid, pos[1] / grid, pos[2] / grid, w));
		if (c != ~0u)
			mean_add(&mean[c], (float)pos[0], (float)pos[1], (float)pos[2], p->patch[i], 0);
	}
	for (i = 0; i < cells.cells; i++)
		if (mean[i].count)
			for (k = 0; k < 3; k++)
				mean[i].sum[k] /= (float)mean[i].count;
	for (i = 0; i < p->count; i++)
	{
		int32_t *pos = p->pos + 3 * (size_t)i, q[3], far[3];
		uint32_t c[8];
		double centre[3] = {0, 0, 0}, dist = 0;
		const int whole = 8 * grid * grid * grid;
		int mixed = 0, count = 0;
		if ((p->edge[i] != 1) || !inside(pos, margin, end))
			continue;
		corner(pos, grid, q);
		for (n = 0; n < 8; n++)
		{
			c[n] = cells_find(&cells, key_of(q[0] + (n & 1), q[1] + ((n >> 1) & 1), q[2] + (n >> 2), w));
			mixed |= (c[n] != ~0u) && mean[c[n]].count && mean[c[n]].mixed;
		}
		if (!mixed)
			continue;
		for (k = 0; k < 3; k++)
			far[k] = (pos[k] - q[k] * grid - grid / 2) * 2 + 1;
		for (n = 0; n < 8; n++)
		{
			const int weight = ((n & 1) ? far[0] : 2 * grid - far[0]) * ((n & 2) ? far[1] : 2 * grid - far[1]) * ((n & 4) ? far[2] : 2 * grid - far[2]);
			const Mean *m = ((c[n] != ~0u) && mean[c[n]].count && (!n || (key_of(q[0] + (n & 1), q[1] + ((n >> 1) & 1), q[2] + (n >> 2), w) < w * w * w))) ? &mean[c[n]] : NULL;
			for (k = 0; k < 3; k++)
				centre[k] += (m ? (double)m->sum[k] : (double)pos[k]) * weight;
			if (c[n] != ~0u)
				count += weight * mean[c[n]].count;
		}
		count /= whole;
		if (!count)
			continue;
		for (k = 0; k < 3; k++)
		{
			const double d = (double)pos[k] * count - (centre[k] = centre[k] / whole * count);
			dist += d * d;
		}
		dist = dist / count + 0.5;
		if (dist >= ((post->threshold > count) ? post->threshold : count) * 2)
		{
			for (k = 0; k < 3; k++)
				pos[k] = (int32_t)(centre[k] / count + 0.5);
			p->edge[i] = 3;
		}
	}
	free(mean);
	cells_free(&cells);
	return VPCC_OK;
}

static int by_value(const void *a, const void *b)
{
	return (int)*(const uint16_t *)a - (int)*(const uint16_t *)b;
}

int vpcc_smooth_colour(VpccPoints *p, const VpccPost *post, int depth3d)
{
	const int grid = post->colour_grid, margin = (grid / 2 > 1) ? grid / 2 : 1;
	const int64_t high = largest(p), w = (high + grid - 1) / grid, all = w * w * w;
	const double spread = post->colour_variation * 256.0, step = post->colour_difference * 256.0;
	Cells cells;
	Mean *mean = NULL;
	uint32_t *cell = NULL, *start = NULL, i, j;
	uint16_t *luma = NULL;
	double *uneven = NULL;
	int n, k, err;
	if (!p->count || (w < 1))
		return VPCC_OK;
	err = find_cells(p, grid, margin, high, w, &cells);
	if (err)
		return err;
	mean = (Mean *)calloc((size_t)cells.cells + 1, sizeof(Mean));
	start = (uint32_t *)calloc((size_t)cells.cells + 2, sizeof(uint32_t));
	uneven = (double *)calloc((size_t)cells.cells + 1, sizeof(double));
	cell = (uint32_t *)malloc((size_t)p->count * sizeof(uint32_t));
	luma = (uint16_t *)malloc((size_t)p->count * sizeof(uint16_t));
	if (!mean || !start || !uneven || !cell || !luma)
	{
		err = VPCC_ERR_MEMORY;
		goto end;
	}
	for (i = 0; i < p->count; i++)
	{
		const int32_t *pos = p->pos + 3 * (size_t)i;
		const uint16_t *c = p->colour + 3 * (size_t)i;
		const int64_t key = key_of(pos[0] / grid, pos[1] / grid, pos[2] / grid, w);
		cell[i] = ((key < all) && (key >= 0)) ? cells_find(&cells, key) : ~0u;
		if (cell[i] == ~0u)
			continue;
		mean_add(&mean[cell[i]], (float)c[0], (float)c[1], (float)c[2], p->patch[i], p->tile[i]);
		start[cell[i] + 1]++;
	}
	/* how far the mean of the luma is from its median, in each cell */
	for (i = 0; i < cells.cells; i++)
		start[i + 1] += start[i];
	for (i = 0; i < p->count; i++)
		if (cell[i] != ~0u)
			luma[start[cell[i]]++] = p->colour[3 * (size_t)i];
	for (i = 0, j = 0; i < cells.cells; j = start[i], i++)
	{
		const uint32_t count = start[i] - j;
		uint16_t *l = luma + j;
		double sum = 0;
		uint32_t m;
		if (count < 2)
			continue;
		for (m = 0; m < count; m++)
			sum += l[m];
		qsort(l, count, sizeof(*l), by_value);
		uneven[i] = fabs(sum / count - ((count & 1) ? (double)l[count / 2] : ((double)l[count / 2] + (double)l[count / 2 - 1]) / 2.0));
	}
	for (i = 0; i < p->count; i++)
	{
		const int32_t *pos = p->pos + 3 * (size_t)i;
		uint16_t *own = p->colour + 3 * (size_t)i;
		int32_t q[3], far[3];
		uint32_t c[8];
		double sum[3] = {0, 0, 0}, first = 0;
		const double whole = 8.0 * grid * grid * grid;
		int mixed = 0;
		if ((p->edge[i] != 1) || !inside(pos, margin, (int64_t)1 << depth3d))
			continue;
		corner(pos, grid, q);
		for (n = 0; n < 8; n++)
		{
			c[n] = cells_find(&cells, key_of(q[0] + (n & 1), q[1] + ((n >> 1) & 1), q[2] + (n >> 2), w));
			mixed |= (c[n] != ~0u) && mean[c[n]].count && mean[c[n]].mixed;
		}
		/* a point among colours that differ too much keeps its own */
		if (!mixed || ((c[0] != ~0u) && (uneven[c[0]] > spread)))
			continue;
		for (k = 0; k < 3; k++)
			far[k] = (pos[k] - q[k] * grid - grid / 2) * 2 + 1;
		for (n = 0; n < 8; n++)
		{
			const int weight = ((n & 1) ? far[0] : 2 * grid - far[0]) * ((n & 2) ? far[1] : 2 * grid - far[1]) * ((n & 4) ? far[2] : 2 * grid - far[2]);
			const Mean *m = ((c[n] != ~0u) && mean[c[n]].count) ? &mean[c[n]] : NULL;
			const double y = m ? (double)m->sum[0] / (double)m->count : (double)own[0];
			if (!n)
				first = y;
			else if (m && ((fabs(first - y) > step) || (uneven[c[n]] > spread)))
				m = NULL;
			for (k = 0; k < 3; k++)
				sum[k] += (m ? (double)m->sum[k] / (double)m->count : (double)own[k]) * weight;
		}
		for (k = 0; k < 3; k++)
			sum[k] = (double)(int64_t)(sum[k] / whole + 0.5);
		if (fabs(sum[0] - own[0]) * 10. / 256. >= post->colour_threshold)
			for (k = 0; k < 3; k++)
				own[k] = (uint16_t)sum[k];
	}
end:
	free(mean);
	free(start);
	free(uneven);
	free(cell);
	free(luma);
	cells_free(&cells);
	return err;
}

/* ---- colours of the points the smoothing has moved ---- */

typedef struct
{
	double dist;
	uint32_t target, source, order;
} Link;

static int by_target(const void *a, const void *b)
{
	const Link *x = (const Link *)a, *y = (const Link *)b;
	if (x->target != y->target)
		return (x->target < y->target) ? -1 : 1;
	if (x->dist != y->dist)
		return (x->dist < y->dist) ? -1 : 1;
	return (x->order < y->order) ? -1 : (x->order > y->order);
}

int vpcc_recolour(const VpccPoints *source, VpccPoints *target, int lossless)
{
	VpccTree *from, *to;
	Link *link = NULL;
	uint32_t i, j, links = 0, moved = 0;
	int k, err = VPCC_OK;
	for (i = 0; i < target->count; i++)
		moved += (target->edge[i] == 3);
	if (!moved)
		return VPCC_OK;
	from = vpcc_tree_new(source->pos, source->count);
	to = vpcc_tree_new(target->pos, target->count);
	link = (Link *)malloc((size_t)moved * 8 * sizeof(Link));
	if (!from || !to || !link)
	{
		err = VPCC_ERR_MEMORY;
		goto end;
	}
	for (i = 0; i < target->count; i++)
	{
		uint32_t near[8], got;
		double dist[8];
		if (target->edge[i] != 3)
			continue;
		got = vpcc_tree_search(from, target->pos + 3 * (size_t)i, 8, near, dist);
		for (j = 0; j < got; j++)
		{
			const uint16_t *c = source->colour + 3 * (size_t)near[j], *o;
			uint32_t back;
			double d;
			vpcc_tree_search(to, source->pos + 3 * (size_t)near[j], 1, &back, &d);
			/* the colours of the target are still those of before */
			o = source->colour + 3 * (size_t)back;
			if ((target->edge[back] != 3) || (abs(c[0] - o[0]) >= 40) || (abs(c[1] - o[1]) >= 40) || (abs(c[2] - o[2]) >= 40))
				continue;
			link[links].dist = d;
			link[links].target = back;
			link[links].source = near[j];
			link[links].order = links;
			links++;
		}
		if (dist[0] < 0.0001)
			memcpy(target->colour + 3 * (size_t)i, source->colour + 3 * (size_t)near[0], 6);
		else
		{
			double sum[3] = {0, 0, 0}, weights = 0;
			for (j = 0; j < got; j++)
			{
				const double weight = 1 / (dist[j] + 4);
				for (k = 0; k < 3; k++)
					sum[k] += source->colour[3 * (size_t)near[j] + k] * weight;
				weights += weight;
			}
			for (k = 0; k < 3; k++)
				target->colour[3 * (size_t)i + k] = (uint16_t)round(sum[k] / weights);
		}
	}
	if (lossless)
		goto end;
	qsort(link, links, sizeof(Link), by_target);
	for (i = 0; i < links; i = j)
	{
		double sum[3] = {0, 0, 0}, weights = 0;
		uint16_t *out = target->colour + 3 * (size_t)link[i].target;
		for (j = i; (j < links) && (link[j].target == link[i].target); j++)
		{
			const double weight = 1 / (sqrt(link[j].dist) + 4);
			for (k = 0; k < 3; k++)
				sum[k] += source->colour[3 * (size_t)link[j].source + k] * weight;
			weights += weight;
		}
		if (j == i + 1)
			memcpy(out, source->colour + 3 * (size_t)link[i].source, 6);
		else
			for (k = 0; k < 3; k++)
				out[k] = (uint16_t)round(sum[k] / weights);
	}
end:
	vpcc_tree_free(from);
	vpcc_tree_free(to);
	free(link);
	return err;
}

/* ---- occupancy synthesis ---- */

/* which way the border of a patch faces, from the occupancy of the eight pixels
   around one */
static const uint8_t faces[256] = {
	0, 0, 6, 0, 0, 0, 0, 6, 4, 0, 0, 5, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, 7, 7, 0, 0, 0, 0, 0, 0, 0, 6, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 4, 0, 5, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 5, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3, 0, 4, 3, 0, 0,
	5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 7, 7, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0, 0, 7, 0, 0, 0, 0, 0, 0,
	0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 3, 3, 0, 3, 0, 0, 0, 4, 1, 0, 0, 0, 1, 0, 1, 0, 2, 3, 0, 0, 1, 2, 0, 0};
static const int8_t ways[8][2] = {{1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}};

void vpcc_synthesis_free(VpccLocal *local, uint32_t count)
{
	uint32_t i;
	for (i = 0; i < count; i++)
	{
		free(local[i].occupied);
		free(local[i].depth);
		free(local[i].edge);
	}
	free(local);
}

static int edge_add(VpccLocal *l, const int32_t *pos)
{
	int k;
	if (l->edges == l->edge_room)
	{
		const uint32_t room = l->edge_room ? l->edge_room * 2 : 256;
		int32_t *more = (int32_t *)realloc(l->edge, (size_t)room * 12);
		if (!more)
			return 0;
		l->edge = more;
		l->edge_room = room;
	}
	memcpy(l->edge + 3 * (size_t)l->edges, pos, 12);
	l->edges++;
	for (k = 0; k < 3; k++)
	{
		if (pos[k] < l->low[k])
			l->low[k] = pos[k];
		if (pos[k] > l->high[k])
			l->high[k] = pos[k];
	}
	return 1;
}

/* the occupancy and the depths of a patch, and the points of its border */
static int open_local(const VpccStream *s, const VpccTile *t, uint32_t index, const uint32_t *block, const uint8_t *occupied, const VpccPicture *geometry, int border, VpccLocal *l)
{
	static const int8_t around[12][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}, {-2, 0}, {2, 0}, {0, -2}, {0, 2}, {-1, 1}, {1, 1}, {-1, -1}, {1, -1}};
	const VpccPatch *p = &t->patch[index];
	const int threshold = s->eom ? 0 : s->seq.occ_threshold, b = s->block;
	const uint32_t wide = t->w >> b, w = p->su << b, h = p->sv << b;
	uint32_t u, v, x, y;
	int k;
	l->border = border;
	l->width = (int32_t)w + 2 * border;
	l->height = (int32_t)h + 2 * border;
	l->occupied = (uint8_t *)calloc((size_t)l->width * l->height, 1);
	l->depth = (int32_t *)calloc((size_t)l->width * l->height, sizeof(int32_t));
	if (!l->occupied || !l->depth)
		return 0;
	for (k = 0; k < 3; k++)
	{
		l->low[k] = SHRT_MAX;
		l->high[k] = SHRT_MIN;
	}
	for (v = 0; v < h; v++)
	{
		for (u = 0; u < w; u++)
		{
			const size_t at = (size_t)(v + border) * l->width + u + border;
			if (!vpcc_canvas(p, b, t->w, t->h, u, v, &x, &y) || (block[(size_t)(y >> b) * wide + (x >> b)] != index + 1) || (occupied[(size_t)y * t->w + x] <= threshold))
				continue;
			l->occupied[at] = 1;
			l->depth[at] = geometry->plane[0][(size_t)(y + t->y) * geometry->width + x + t->x];
		}
	}
	for (v = 0; v < h; v++)
	{
		for (u = 0; u < w; u++)
		{
			const size_t at = (size_t)(v + border) * l->width + u + border;
			int edge = 0;
			if (!l->occupied[at])
				continue;
			for (k = 0; (k < 12) && !edge; k++)
				edge = !l->occupied[(ptrdiff_t)at + around[k][0] + around[k][1] * (ptrdiff_t)l->width];
			if (edge)
			{
				int32_t pos[3];
				vpcc_place(p, u, v, l->depth[at], pos);
				if (!edge_add(l, pos))
					return 0;
			}
		}
	}
	return 1;
}

static int filter_local(const VpccStream *s, const VpccTile *t, uint32_t index, VpccLocal *local)
{
	const VpccPatch *p = &t->patch[index];
	VpccLocal *l = &local[index];
	const VpccPost *post = &s->post;
	const int32_t w = l->width, border = l->border, threshold = post->log2_threshold * post->log2_threshold;
	const int long_side = post->filter, short_side = post->filter >> 1;
	const size_t size = (size_t)w * l->height;
	int32_t *near = (int32_t *)malloc(size * sizeof(int32_t));
	uint8_t *other = (uint8_t *)calloc(size, 1);
	uint32_t i, j;
	size_t c;
	int pass, k;
	if (!near || !other)
	{
		free(near);
		free(other);
		return 0;
	}
	for (c = 0; c < size; c++)
		near[c] = SHRT_MAX;
	/* what the borders of the other patches look like from this one */
	for (i = 0; i < t->patches; i++)
	{
		const VpccLocal *o = &local[i];
		int apart = (i == index);
		for (k = 0; k < 3; k++)
			apart |= (l->high[k] < o->low[k]) || (l->low[k] > o->high[k]);
		if (apart)
			continue;
		for (j = 0; j < o->edges; j++)
		{
			const int32_t *pos = o->edge + 3 * (size_t)j;
			int32_t depth, x, y, off;
			int out = 0;
			for (k = 0; k < 3; k++)
				out |= (pos[k] < l->low[k] - 8) || (pos[k] > l->high[k] + 8);
			if (out)
				continue;
			x = pos[p->tangent] - p->u1 + border;
			y = pos[p->bitangent] - p->v1 + border;
			if ((x < 0) || (y < 0) || (x >= w) || (y >= l->height))
				continue;
			c = (size_t)y * w + x;
			depth = p->mode ? p->d1 - pos[p->normal] : pos[p->normal] - p->d1;
			off = abs(depth - l->depth[c]);
			if ((off <= threshold) && (off < abs(near[c] - l->depth[c])))
				near[c] = depth;
		}
	}
	for (pass = 0; pass < post->passes; pass++)
	{
		const uint8_t *src = (pass & 1) ? other : l->occupied;
		uint8_t *dst = (pass & 1) ? l->occupied : other;
		int32_t u, v;
		for (v = border; v < l->height - border; v++)
		{
			for (u = border; u < w - border; u++)
			{
				const uint8_t *o = src + (size_t)v * w + u;
				const int beside = o[-1] + o[1] + o[-w] + o[w];
				int32_t behind, here;
				float away = 0, on = 0;
				int count = 0, a, b, face;
				const int8_t *dx, *dy;
				c = (size_t)v * w + u;
				if (!*o || !beside)
				{
					dst[c] = 0;
					continue;
				}
				if (beside == 4)
				{
					dst[c] = 1;
					continue;
				}
				face = faces[(o[-w - 1] << 7) | (o[-w] << 6) | (o[-w + 1] << 5) | (o[-1] << 4) | (o[1] << 3) | (o[w - 1] << 2) | (o[w] << 1) | o[w + 1]];
				dx = ways[face];
				dy = ways[(face + 2) & 7];
				behind = l->depth[(ptrdiff_t)c - dx[0] - dx[1] * (ptrdiff_t)w];
				here = l->depth[c];
				for (a = -long_side; a <= long_side; a++)
				{
					for (b = -short_side; b <= short_side; b++)
					{
						const int32_t du = a * dx[0] + b * dy[0], dv = a * dx[1] + b * dy[1];
						int32_t n;
						if ((u + du < 0) || (u + du >= w) || (v + dv < 0) || (v + dv >= l->height))
							continue;
						n = near[(size_t)(v + dv) * w + u + du];
						if (n == SHRT_MAX)
							continue;
						on = (float)(on + sqrt((double)(du * du + dv * dv + (n - here) * (n - here))));
						away = (float)(away + sqrt((double)((du + dx[0]) * (du + dx[0]) + (dv + dx[1]) * (dv + dx[1]) + (n - behind) * (n - behind))));
						count++;
					}
				}
				dst[c] = !count || (away >= on);
			}
		}
	}
	if (post->passes & 1)
		memcpy(l->occupied, other, size);
	free(near);
	free(other);
	return 1;
}

int vpcc_synthesis(const VpccStream *s, const VpccTile *t, const uint32_t *block, const uint8_t *occupied, const VpccPicture *geometry, int precision, VpccLocal *local)
{
	uint32_t i;
	for (i = 0; i < t->patches; i++)
		if (!open_local(s, t, i, block, occupied, geometry, (precision >= 8) ? 16 : 8, &local[i]))
			return VPCC_ERR_MEMORY;
	for (i = 0; i < t->patches; i++)
		if (!filter_local(s, t, i, local))
			return VPCC_ERR_MEMORY;
	return VPCC_OK;
}
