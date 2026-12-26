/*
 *  From the decoded pictures to the points: what each occupied pixel of the
 *  patches stands for (ISO/IEC 23090-5, as MPEG's test model TMC2 does it;
 *  notice in LICENCE).
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vpcc_internal.h"

/* the maps a point is coloured from; the others take the colour of their
   neighbours */
#define LAYER_BETWEEN 100

int vpcc_point_add(VpccPoints *p, const int32_t *pos)
{
	if (p->count == p->room)
	{
		const uint32_t room = p->room ? p->room * 2 : 1 << 16;
		int32_t *a;
		uint16_t *b, *e;
		uint8_t *c;
		uint32_t *d;
		if (p->count >= VPCC_MAX_POINTS)
			return 0;
		if ((a = (int32_t *)realloc(p->pos, (size_t)room * 12)) != NULL)
			p->pos = a;
		if ((b = (uint16_t *)realloc(p->colour, (size_t)room * 6)) != NULL)
			p->colour = b;
		if ((c = (uint8_t *)realloc(p->edge, room)) != NULL)
			p->edge = c;
		if ((d = (uint32_t *)realloc(p->patch, (size_t)room * 4)) != NULL)
			p->patch = d;
		if ((e = (uint16_t *)realloc(p->tile, (size_t)room * 2)) != NULL)
			p->tile = e;
		if (!a || !b || !c || !d || !e)
			return 0;
		p->room = room;
	}
	memcpy(p->pos + 3 * (size_t)p->count, pos, 12);
	memset(p->colour + 3 * (size_t)p->count, 0, 6);
	p->edge[p->count] = 0;
	p->patch[p->count] = 0;
	p->tile[p->count] = 0;
	p->count++;
	return 1;
}

void vpcc_points_free(VpccPoints *p)
{
	free(p->pos);
	free(p->colour);
	free(p->edge);
	free(p->patch);
	free(p->tile);
	memset(p, 0, sizeof(*p));
}

int vpcc_canvas(const VpccPatch *p, int block, uint32_t w, uint32_t h, uint32_t u, uint32_t v, uint32_t *x, uint32_t *y)
{
	const uint32_t lu = (p->su << block) - 1, lv = (p->sv << block) - 1;
	switch (p->orientation)
	{
	case 1:
		*x = v;
		*y = u;
		break;
	case 2:
		*x = lv - v;
		*y = u;
		break;
	case 3:
		*x = lu - u;
		*y = lv - v;
		break;
	case 4:
		*x = v;
		*y = lu - u;
		break;
	case 5:
		*x = lu - u;
		*y = v;
		break;
	case 6:
		*x = lv - v;
		*y = lu - u;
		break;
	case 7:
		*x = u;
		*y = lv - v;
		break;
	default:
		*x = u;
		*y = v;
		break;
	}
	*x += p->u0 << block;
	*y += p->v0 << block;
	return (*x < w) && (*y < h);
}

static int32_t normal_of(const VpccPatch *p, int32_t depth)
{
	if (!p->mode)
		return p->d1 + depth;
	return (p->d1 > depth) ? p->d1 - depth : 0;
}

void vpcc_place(const VpccPatch *p, uint32_t u, uint32_t v, int32_t depth, int32_t *pos)
{
	pos[p->normal] = normal_of(p, depth);
	pos[p->tangent] = (int32_t)(u * p->lod_x) + p->u1;
	pos[p->bitangent] = (int32_t)(v * p->lod_y) + p->v1;
}

/* ---- colours ---- */

/* Chroma of a 4:2:0 picture at a pixel of luma, between -0.5 and 0.5: the filter
   the test model upsamples with, down the columns then along the line */
static float chroma_down(const uint16_t *c, int w, int h, int x, int y, int low, float half, double weight)
{
	static const float taps[2][4] = {{-8, 64, 216, -16}, {-16, 216, 64, -8}};
	const float *t = taps[y & 1];
	const int first = (y >> 1) + (y & 1) - 2;
	float sum = 0;
	int i;
	for (i = 0; i < 4; i++)
	{
		int line = first + i;
		float v;
		line = (line < 0) ? 0 : (line >= h) ? h - 1 : line;
		v = (float)(weight * (double)(c[(size_t)line * w + x] - low));
		v = (v < -half) ? -half : (v > half) ? half : v;
		sum += t[i] * v;
	}
	return sum * (1.0f / 256.0f);
}

static float chroma_at(const uint16_t *c, int w, int h, int x, int y, int low, double weight)
{
	static const float taps[4] = {-16, 144, 144, -16};
	const int first = (x >> 1) + 1 - 2;
	float sum = 0;
	int i;
	if (!(x & 1))
		return chroma_down(c, w, h, x >> 1, y, low, 0.5f, weight);
	for (i = 0; i < 4; i++)
	{
		int column = first + i;
		column = (column < 0) ? 0 : (column >= w) ? w - 1 : column;
		sum += taps[i] * chroma_down(c, w, h, column, y, low, 0.5f, weight);
	}
	return sum * (1.0f / 256.0f);
}

static uint16_t to_16(double scaled)
{
	const float v = roundf((float)scaled);
	return (uint16_t)((v < 0) ? 0 : (v > 65535.0f) ? 65535.0f : v);
}

/* YCbCr on 16 bits from a 4:2:0 picture, red green blue on 8 bits from a 4:4:4 one */
static void colour_at(const VpccPicture *p, int depth, uint32_t x, uint32_t y, uint16_t *out)
{
	const size_t at = (size_t)y * p->width + x;
	if (p->full)
	{
		const int shift = (depth > 8) ? depth - 8 : 0;
		out[0] = (uint16_t)(p->plane[2][at] >> shift);
		out[1] = (uint16_t)(p->plane[0][at] >> shift);
		out[2] = (uint16_t)(p->plane[1][at] >> shift);
	}
	else
	{
		const int w = (int)(p->width / 2), h = (int)(p->height / 2), bits = (depth <= 8) ? 8 : (depth <= 10) ? 10 : depth;
		const double weight = 1.0 / (double)((1 << bits) - 1);
		float v = (float)(weight * (double)p->plane[0][at]);
		int c;
		out[0] = to_16(65535.0 * (double)(v > 1 ? 1 : v));
		for (c = 1; c < 3; c++)
			out[c] = to_16(65535.0 * (double)chroma_at(p->plane[c], w, h, (int)x, (int)y, 1 << (bits - 1), weight) + 32768.0);
	}
}

/* ---- points ---- */

typedef struct
{
	const VpccStream *s;
	const VpccTile *t;
	int tile;
	const VpccPicture *geometry; /* one per map */
	uint8_t *occupied;			 /* of the pixels of the tile */
	uint32_t *block;			 /* the patch of each block, plus one */
	VpccLocal *local;
	VpccPoints *points;
	VpccPoints between; /* those told by the occupancy between two maps */
	/* where each point of the tile comes from */
	uint32_t first, *pixel, pixel_room;
	uint8_t *layer;
	int raw, eom, plr, interleaved, unique, absolute;
} Tile;

static int add(Tile *c, const VpccPatch *p, uint32_t patch, const int32_t *pos, uint32_t x, uint32_t y, int layer, int edge)
{
	int32_t at[3] = {pos[0], pos[1], pos[2]};
	uint32_t n;
	if (p && p->plane45)
	{
		/* back from the axes turned by 45 degrees */
		const int64_t s = ((int64_t)1 << (c->s->seq.geo_depth3d - 1)) - 1;
		const int a = (p->plane45 == 1) ? 0 : (p->plane45 == 2) ? 2 : 1, b = (p->plane45 == 1) ? 2 : (p->plane45 == 2) ? 1 : 0;
		at[a] = (int32_t)(((int64_t)pos[a] - pos[b] + s) / 2);
		at[b] = (int32_t)(((int64_t)pos[a] + pos[b] - s) / 2);
	}
	if (!vpcc_point_add(c->points, at))
		return 0;
	n = c->points->count - 1;
	c->points->patch[n] = patch;
	c->points->tile[n] = (uint16_t)c->tile;
	c->points->edge[n] = (uint8_t)edge;
	n -= c->first;
	if (n >= c->pixel_room)
	{
		const uint32_t room = c->pixel_room ? c->pixel_room * 2 : 1 << 16;
		uint32_t *a = (uint32_t *)realloc(c->pixel, (size_t)room * 4);
		uint8_t *b;
		if (a)
			c->pixel = a;
		b = (uint8_t *)realloc(c->layer, room);
		if (b)
			c->layer = b;
		if (!a || !b)
			return 0;
		c->pixel_room = room;
	}
	c->pixel[n] = x | (y << 16);
	c->layer[n] = (uint8_t)layer;
	return 1;
}

static uint32_t sample(const Tile *c, int map, uint32_t x, uint32_t y)
{
	const VpccPicture *p = &c->geometry[map];
	return p->plane[0][(size_t)(y + c->t->y) * p->width + x + c->t->x];
}

/* how far the surface goes behind a pixel, from the depths around it */
static int reach(const Tile *c, const VpccPatch *p, uint32_t x, uint32_t y, int around)
{
	const VpccPicture *g = &c->geometry[0];
	const int px = (int)(x + c->t->x), py = (int)(y + c->t->y);
	const int x0 = (px > around) ? px - around : 0, x1 = (px + around < (int)g->width) ? px + around : (int)g->width - 1;
	const int y0 = (py > around) ? py - around : 0, y1 = (py + around < (int)g->height) ? py + around : (int)g->height - 1;
	const int32_t here = normal_of(p, g->plane[0][(size_t)py * g->width + px]);
	int i, j, most = 0;
	for (j = y0; j <= y1; j++)
	{
		for (i = x0; i <= x1; i++)
		{
			const int d = normal_of(p, g->plane[0][(size_t)j * g->width + i]) - here;
			if (!p->mode ? ((d <= 4) && (d > most)) : ((d >= -4) && (d < most)))
				most = d;
		}
	}
	return most ? (p->mode ? most + 1 : most - 1) : 0;
}

/* the points of one map that holds two, one pixel out of two each */
static int add_interleaved(Tile *c, const VpccPatch *p, uint32_t index, const int32_t *first, uint32_t x, uint32_t y, int edge)
{
	static const int side[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
	const uint32_t w = c->t->w, wide = w >> c->s->block;
	const int32_t here = first[p->normal], thick = c->s->thickness;
	const int odd = (int)((x + y) & 1);
	int32_t low = here, high = here, pos[3] = {first[0], first[1], first[2]};
	double sum = 0, other;
	int i, count = 0;
	int32_t v, from, to;
	if (!add(c, p, index, first, x, y, odd, edge))
		return 0;
	for (i = 0; i < 4; i++)
	{
		const uint32_t nx = x + (uint32_t)side[i][0], ny = y + (uint32_t)side[i][1];
		int32_t d;
		if ((nx >= w) || (ny >= c->t->h) || !c->occupied[(size_t)ny * w + nx] || (c->block[(size_t)(ny >> c->s->block) * wide + (nx >> c->s->block)] != index + 1))
			continue;
		d = (int32_t)sample(c, 0, nx, ny);
		d = p->mode ? p->d1 - d : p->d1 + d;
		sum += d;
		count++;
		if (d < low)
			low = d;
		if (d > high)
			high = d;
	}
	if (!count)
		return 1;
	if (odd)
	{
		if (!p->mode)
			other = (low > here - thick) ? low : here - thick;
		else
			other = (high < here + thick) ? high : here + thick;
	}
	else
	{
		other = sum / count;
		if (!p->mode)
		{
			other = (other < here + thick) ? other : here + thick;
			other = (other > here) ? other : here;
		}
		else
		{
			other = (other > here - thick) ? other : here - thick;
			other = (other < here) ? other : here;
		}
	}
	v = (int32_t)round(other);
	pos[p->normal] = v;
	if ((!c->unique || (v != here)) && !add(c, p, index, pos, x, y, !odd, edge))
		return 0;
	from = (v < here) ? v : here;
	to = (v < here) ? here : v;
	for (i = from + 1; i < to; i++)
	{
		pos[p->normal] = i;
		if (!add(c, p, index, pos, x, y, LAYER_BETWEEN, edge))
			return 0;
	}
	return 1;
}

static int add_pixel(Tile *c, const VpccPatch *p, uint32_t index, uint32_t u, uint32_t v, uint32_t x, uint32_t y, int edge)
{
	const VpccStream *s = c->s;
	int32_t first[3], pos[3];
	const int32_t depth = c->local ? c->local[index].depth[(size_t)(v + (uint32_t)c->local[index].border) * (size_t)c->local[index].width + u + (uint32_t)c->local[index].border] : (int32_t)sample(c, 0, x, y);
	vpcc_place(p, u, v, depth, first);
	if (c->interleaved)
		return add_interleaved(c, p, index, first, x, y, edge);
	memcpy(pos, first, sizeof(pos));
	if (c->plr)
	{
		const uint32_t at = (v >> s->block) * p->su + (u >> s->block);
		const VpccPlrMode *m = &s->plr_mode[p->plr_map ? p->plr_map[at] : p->plr];
		int far = m->interpolate ? reach(c, p, x, y, m->neighbour) : 0;
		if (!add(c, p, index, first, x, y, 0, edge))
			return 0;
		if (!p->mode)
			far = (far > m->min_depth) ? far : m->min_depth;
		else
			far = (far < -(int)m->min_depth) ? far : -(int)m->min_depth;
		if (far)
		{
			const int32_t end = first[p->normal] + far;
			int32_t i;
			pos[p->normal] = end;
			if (!add(c, p, index, pos, x, y, LAYER_BETWEEN, edge))
				return 0;
			if (m->filling)
			{
				for (i = ((far < 0) ? end : first[p->normal]) + 1; i < ((far < 0) ? first[p->normal] : end); i++)
				{
					pos[p->normal] = i;
					if (!add(c, p, index, pos, x, y, LAYER_BETWEEN + 1, edge))
						return 0;
				}
			}
		}
		return 1;
	}
	if (!add(c, p, index, first, x, y, 0, edge))
		return 0;
	if (s->seq.maps > 1)
	{
		const int32_t d = (int32_t)sample(c, 1, x, y);
		if (c->absolute)
			pos[p->normal] = normal_of(p, d);
		else
			pos[p->normal] += p->mode ? -d : d;
		if ((!c->unique || (pos[p->normal] != first[p->normal])) && !add(c, p, index, pos, x, y, 1, edge))
			return 0;
	}
	return 1;
}

/* a pixel whose occupancy tells which points lie between the two maps */
static int add_coded_pixel(Tile *c, const VpccPatch *p, uint32_t index, uint32_t u, uint32_t v, uint32_t x, uint32_t y, int edge)
{
	const VpccStream *s = c->s;
	const uint32_t near = sample(c, 0, x, y), occupied = c->occupied[(size_t)y * c->t->w + x];
	uint32_t code = 0;
	int32_t first[3], pos[3];
	int i, last = -1;
	vpcc_place(p, u, v, (int32_t)near, first);
	memcpy(pos, first, sizeof(pos));
	if (!add(c, p, index, first, x, y, 0, edge))
		return 0;
	if (s->seq.maps > 1)
	{
		const int32_t diff = (int32_t)sample(c, 1, x, y) - (c->absolute ? (int32_t)near : 0);
		if (diff == 1)
			code = 1;
		else if (diff > 1)
		{
			const uint32_t end = (diff - 1 < 16) ? 1u << (diff - 1) : 0;
			code = ((end - occupied) | end) & 0xffff;
		}
	}
	else
		code = ((1u << s->eom_bits) - occupied) & 0xffff;
	if (!code)
		return c->unique || add(c, p, index, first, x, y, 1, edge);
	for (i = 0; i < 10; i++)
		if (code & (1u << i))
			last = i;
	for (i = 0; i < 10; i++)
	{
		if (!(code & (1u << i)))
			continue;
		pos[p->normal] = first[p->normal] + (p->mode ? -(i + 1) : i + 1);
		if ((i == last) && (s->seq.maps > 1))
		{
			if (!add(c, p, index, pos, x, y, 1, edge))
				return 0;
		}
		else if (!vpcc_point_add(&c->between, pos))
			return 0;
	}
	return 1;
}

/* the points told between two maps leave after the others: their colours are in
   a patch of their own */
static int add_between(Tile *c, const uint32_t *start, uint32_t aux_width)
{
	const VpccStream *s = c->s;
	const VpccTile *t = c->t;
	const uint32_t wide = ((s->aux && aux_width) ? aux_width : t->w) >> s->block, mask = (1u << s->block) - 1;
	uint32_t i, j, k;
	if (!wide)
		return VPCC_ERR_DAMAGED;
	for (i = 0; i < t->eoms; i++)
	{
		const VpccEomPatch *e = &t->eom[i];
		uint32_t n = 0;
		for (j = 0; j < e->patches; j++)
		{
			uint32_t index = e->index[j];
			if (index >= t->patches)
				return VPCC_ERR_DAMAGED;
			if (s->precedence)
				index = t->patches - 1 - index;
			for (k = start[2 * index]; k < start[2 * index] + start[2 * index + 1]; k++, n++)
			{
				const uint32_t at = n >> (2 * s->block), in = n & ((1u << (2 * s->block)) - 1);
				const uint32_t x = ((at % wide + e->u0) << s->block) + (in & mask), y = ((at / wide + e->v0) << s->block) + (in >> s->block);
				if ((x > 65535) || (y > 65535))
					return VPCC_ERR_DAMAGED;
				if (!s->aux)
				{
					if ((x >= t->w) || (y >= t->h))
						return VPCC_ERR_DAMAGED;
					c->occupied[(size_t)y * t->w + x] = 1;
				}
				if (!add(c, &t->patch[index], t->patches, c->between.pos + 3 * (size_t)k, x, y, 0, 0))
					return VPCC_ERR_MEMORY;
			}
		}
	}
	return VPCC_OK;
}

/* the points no patch holds: x, y and z are written one after the other */
static int add_raw(Tile *c, const VpccPicture *aux)
{
	const VpccStream *s = c->s;
	const VpccTile *t = c->t;
	const VpccPicture *from = aux ? aux : &c->geometry[0];
	const uint32_t left = aux ? 0 : t->x, top = aux ? t->aux_y : t->y;
	uint32_t i, n;
	for (i = 0; i < t->raws; i++)
	{
		const VpccRawPatch *r = &t->raw[i];
		const uint32_t w = r->su << s->block, h = r->sv << s->block, u0 = r->u0 << s->block, v0 = r->v0 << s->block;
		if ((3 * (uint64_t)r->points > (uint64_t)w * h) || ((uint64_t)left + u0 + w > from->width) || ((uint64_t)top + v0 + (3 * (uint64_t)r->points + w - 1) / w > from->height) || (u0 + w > 65535) || (v0 + h > 65535))
			return VPCC_ERR_DAMAGED;
		for (n = 0; n < r->points; n++)
		{
			int32_t pos[3];
			int k;
			for (k = 0; k < 3; k++)
			{
				const uint32_t at = n + (uint32_t)k * r->points;
				pos[k] = from->plane[0][(size_t)(top + v0 + at / w) * from->width + left + u0 + at % w] + r->offset[k];
			}
			if (!add(c, NULL, t->patches, pos, u0 + n % w, v0 + n / w, 0, 0))
				return VPCC_ERR_MEMORY;
		}
	}
	return VPCC_OK;
}

/* on the border of what is occupied, two pixels wide */
static int on_edge(const Tile *c, uint32_t x, uint32_t y)
{
	const int w = (int)c->t->w, h = (int)c->t->h;
	int i, j;
	if ((x < 2) || (y < 2) || ((int)x >= w - 2) || ((int)y >= h - 2))
		return 1;
	for (j = -2; j <= 2; j++)
		for (i = -2; i <= 2; i++)
			if (!c->occupied[(size_t)((int)y + j) * w + (int)x + i])
				return 1;
	return 0;
}

static int colour_points(Tile *c, const VpccPicture *pictures, const VpccPicture *aux, uint32_t regular)
{
	const VpccStream *s = c->s;
	const VpccTile *t = c->t;
	VpccPoints *p = c->points;
	const uint32_t count = p->count - c->first;
	uint32_t i, missing = 0;
	for (i = 0; i < count; i++)
	{
		const uint32_t n = c->first + i, x = c->pixel[i] & 0xffff, y = c->pixel[i] >> 16;
		const int layer = c->layer[i];
		uint16_t *out = p->colour + 3 * (size_t)n;
		if ((i >= regular) && aux)
		{
			if ((x >= aux->width) || (y + t->aux_y >= aux->height))
				return VPCC_ERR_DAMAGED;
			colour_at(aux, s->seq.attr_depth, x, y + t->aux_y, out);
		}
		else if (c->interleaved ? (layer != (int)((x + t->x + y + t->y) & 1)) : (layer >= s->seq.maps))
			missing++;
		else if (c->interleaved)
			colour_at(&pictures[0], s->seq.attr_depth, x + t->x, y + t->y, out);
		else
		{
			colour_at(&pictures[layer], s->seq.attr_depth, x + t->x, y + t->y, out);
			if (layer && s->seq.streams && !s->seq.attr_absolute)
			{
				/* a difference with the first map */
				const int32_t half = pictures[0].full ? 128 : 32768;
				uint16_t base[3];
				int k;
				colour_at(&pictures[0], s->seq.attr_depth, x + t->x, y + t->y, base);
				for (k = 0; k < 3; k++)
				{
					const int32_t v = (int32_t)out[k] - half + base[k];
					out[k] = (uint16_t)((v < 0) ? 0 : (v > 2 * half - 1) ? 2 * half - 1 : v);
				}
			}
		}
	}
	if (missing && (missing < count))
	{
		/* from the five nearest points that have one */
		const uint32_t known = count - missing;
		int32_t *pos = (int32_t *)malloc((size_t)known * 12);
		uint32_t *which = (uint32_t *)malloc((size_t)known * 4), k = 0;
		VpccTree *tree = NULL;
		if (pos && which)
		{
			for (i = 0; i < count; i++)
			{
				const int x = (int)(c->pixel[i] & 0xffff), y = (int)(c->pixel[i] >> 16);
				if (((i < regular) || !aux) && (c->interleaved ? (c->layer[i] != ((x + t->x + y + t->y) & 1)) : (c->layer[i] >= s->seq.maps)))
					c->layer[i] = 255;
				else
				{
					memcpy(pos + 3 * (size_t)k, p->pos + 3 * (size_t)(c->first + i), 12);
					which[k++] = c->first + i;
				}
			}
			tree = vpcc_tree_new(pos, k);
		}
		if (!tree)
		{
			free(pos);
			free(which);
			return VPCC_ERR_MEMORY;
		}
		for (i = 0; i < count; i++)
		{
			const uint32_t n = c->first + i;
			uint32_t near[5], m, got;
			double dist[5], sum[3] = {0, 0, 0}, total = 0;
			int j;
			if (c->layer[i] != 255)
				continue;
			got = vpcc_tree_search(tree, p->pos + 3 * (size_t)n, 5, near, dist);
			if ((got < 2) || (dist[0] <= 0.0001))
			{
				memcpy(p->colour + 3 * (size_t)n, p->colour + 3 * (size_t)which[near[0]], 6);
				continue;
			}
			for (m = 0; m < got; m++)
			{
				const double w = 1.0 / (dist[m] * dist[m]);
				for (j = 0; j < 3; j++)
					sum[j] += p->colour[3 * (size_t)which[near[m]] + j] * w;
				total += w;
			}
			for (j = 0; j < 3; j++)
				p->colour[3 * (size_t)n + j] = (uint16_t)(sum[j] / total);
		}
		vpcc_tree_free(tree);
		free(pos);
		free(which);
	}
	return VPCC_OK;
}

static int build_tile(Tile *c, const VpccPicture *occupancy, const VpccPicture *raw_aux, const VpccPicture *colours, const VpccPicture *colour_aux)
{
	const VpccStream *s = c->s;
	const VpccTile *t = c->t;
	const int b = s->block;
	const uint32_t w = t->w, h = t->h, wide = w >> b, tall = h >> b, size = 1u << b;
	const uint32_t scale_x = s->seq.width / occupancy->width, scale_y = s->seq.height / occupancy->height;
	const int synthesis = s->post.synthesis && (s->seq.reconstruction == 2);
	uint32_t i, u0, v0, u1, v1, x, y, regular, *start = NULL;
	int err = VPCC_OK;
	c->occupied = (uint8_t *)malloc((size_t)w * h);
	c->block = (uint32_t *)calloc((size_t)wide * tall + 1, sizeof(uint32_t));
	start = (uint32_t *)calloc((size_t)t->patches * 2 + 1, sizeof(uint32_t));
	if (!c->occupied || !c->block || !start)
	{
		free(start);
		return VPCC_ERR_MEMORY;
	}
	/* as decoded first: this is what tells the patch of a block */
	for (y = 0; y < h; y++)
	{
		const uint16_t *line = occupancy->plane[0] + (size_t)((y + t->y) / scale_y) * occupancy->width;
		for (x = 0; x < w; x++)
			c->occupied[(size_t)y * w + x] = (uint8_t)line[(x + t->x) / scale_x];
	}
	for (i = 0; i < t->patches; i++)
	{
		const VpccPatch *p = &t->patch[i];
		for (v0 = 0; v0 < p->sv; v0++)
		{
			for (u0 = 0; u0 < p->su; u0++)
			{
				int any = 0;
				vpcc_canvas(p, 0, wide, tall, u0, v0, &x, &y);
				for (v1 = 0; (v1 < size) && !any; v1++)
					for (u1 = 0; (u1 < size) && !any; u1++)
						any = c->occupied[(size_t)((y << b) + v1) * w + (x << b) + u1];
				if (any)
					c->block[(size_t)y * wide + x] = i + 1;
			}
		}
	}
	if (synthesis)
	{
		c->local = (VpccLocal *)calloc((size_t)t->patches + 1, sizeof(VpccLocal));
		err = c->local ? vpcc_synthesis(s, t, c->block, c->occupied, c->geometry, (int)scale_x, c->local) : VPCC_ERR_MEMORY;
	}
	if (!s->eom)
		for (i = 0; i < w * h; i++)
			c->occupied[i] = c->occupied[i] > s->seq.occ_threshold;
	if (s->size_quantized && !err)
	{
		/* nothing past the size of the patch */
		for (i = 0; i < t->patches; i++)
		{
			const VpccPatch *p = &t->patch[i];
			uint32_t u, v;
			for (v = 0; v < p->sv << b; v++)
				for (u = (v < p->pixels_v) ? p->pixels_u : 0; u < p->su << b; u++)
					if (vpcc_canvas(p, b, w, h, u, v, &x, &y) && (c->block[(size_t)(y >> b) * wide + (x >> b)] == i + 1))
						c->occupied[(size_t)y * w + x] = 0;
		}
	}
	for (i = 0; (i < t->patches) && !err; i++)
	{
		const uint32_t index = s->precedence ? t->patches - 1 - i : i;
		const VpccPatch *p = &t->patch[index];
		start[2 * index] = c->between.count;
		for (v0 = 0; (v0 < p->sv) && !err; v0++)
		{
			for (u0 = 0; (u0 < p->su) && !err; u0++)
			{
				vpcc_canvas(p, 0, wide, tall, u0, v0, &x, &y);
				if (c->block[(size_t)y * wide + x] != index + 1)
					continue;
				for (v1 = 0; (v1 < size) && !err; v1++)
				{
					for (u1 = 0; u1 < size; u1++)
					{
						const uint32_t u = (u0 << b) + u1, v = (v0 << b) + v1;
						int edge = 0;
						vpcc_canvas(p, b, w, h, u, v, &x, &y);
						if (c->local)
						{
							const VpccLocal *l = &c->local[index];
							const uint8_t *o = l->occupied + (size_t)(v + (uint32_t)l->border) * (size_t)l->width + u + (uint32_t)l->border;
							int j, k;
							if (!*o)
								continue;
							for (j = -2; j <= 2; j++)
								for (k = -2; k <= 2; k++)
									edge |= !o[j * l->width + k];
						}
						else if (!c->occupied[(size_t)y * w + x])
							continue;
						if (!(c->eom ? add_coded_pixel(c, p, index, u, v, x, y, edge) : add_pixel(c, p, index, u, v, x, y, edge)))
						{
							err = VPCC_ERR_MEMORY;
							break;
						}
					}
				}
			}
		}
		start[2 * index + 1] = c->between.count - start[2 * index];
	}
	regular = c->points->count - c->first;
	if (!err && c->eom)
		err = add_between(c, start, colour_aux ? colour_aux->width : raw_aux ? raw_aux->width : 0);
	if (!err && s->post.smooth && (s->seq.reconstruction == 1))
	{
		for (i = c->first; i < c->points->count; i++)
		{
			x = c->pixel[i - c->first] & 0xffff;
			y = c->pixel[i - c->first] >> 16;
			if ((x < w) && (y < h) && c->occupied[(size_t)y * w + x])
				c->points->edge[i] = (uint8_t)on_edge(c, x, y);
		}
	}
	if (!err && c->raw)
		err = add_raw(c, raw_aux);
	if (!err && colours)
		err = colour_points(c, colours, colour_aux, regular);
	if (err == VPCC_ERR_DAMAGED && !s->message[0])
		snprintf(s->message, 200, "Damaged file: points outside the pictures");
	free(start);
	return err;
}

int vpcc_reconstruct(const VpccStream *s, VpccPoints *points, int *has_colours, int *rgb)
{
	const VpccSequence *q = &s->seq;
	const int maps = (q->maps > 1) ? 2 : 1, aux = s->aux && q->aux;
	VpccPicture occupancy, geometry[2], colours[2], raw, raw_colours;
	int err, i;
	uint32_t n;
	memset(&occupancy, 0, sizeof(occupancy));
	memset(geometry, 0, sizeof(geometry));
	memset(colours, 0, sizeof(colours));
	memset(&raw, 0, sizeof(raw));
	memset(&raw_colours, 0, sizeof(raw_colours));
	*has_colours = (q->attr >= 0);
	*rgb = 0;
	if (q->maps > 2)
	{
		snprintf(s->message, 200, "%d maps: two at most are read", q->maps);
		return VPCC_ERR_UNSUPPORTED;
	}
	err = vpcc_video(s, VPCC_OCCUPANCY, 0, 0, &occupancy, 1);
	if (q->streams)
	{
		for (i = 0; (i < maps) && !err; i++)
			err = vpcc_video(s, VPCC_GEOMETRY, i, 0, &geometry[i], 1);
		for (i = 0; (i < maps) && !err && *has_colours; i++)
			err = vpcc_video(s, VPCC_ATTRIBUTE, i, 0, &colours[i], 1);
	}
	else if (!err)
	{
		err = vpcc_video(s, VPCC_GEOMETRY, 0, 0, geometry, maps);
		if (!err && *has_colours)
			err = vpcc_video(s, VPCC_ATTRIBUTE, 0, 0, colours, maps);
	}
	if (!err && aux)
	{
		int raws = 0, eoms = 0;
		for (n = 0; n < s->tiles; n++)
		{
			raws += s->tile[n].raws != 0;
			eoms += s->tile[n].eoms != 0;
		}
		if (raws)
			err = vpcc_video(s, VPCC_GEOMETRY, 0, 1, &raw, 1);
		if ((raws || eoms) && !err && *has_colours)
			err = vpcc_video(s, VPCC_ATTRIBUTE, 0, 1, &raw_colours, 1);
	}
	for (i = 0; (i < maps) && !err; i++)
	{
		if ((geometry[i].width != q->width) || (geometry[i].height != q->height) || (*has_colours && ((colours[i].width != q->width) || (colours[i].height != q->height))))
		{
			snprintf(s->message, 200, "The videos are smaller than the atlas: this is not read");
			err = VPCC_ERR_UNSUPPORTED;
		}
		else if (*has_colours)
			*rgb = colours[0].full;
	}
	if (!err && ((q->width % occupancy.width) || (q->height % occupancy.height)))
		err = VPCC_ERR_DAMAGED;
	for (n = 0; (n < s->tiles) && !err; n++)
	{
		Tile c;
		if (!s->tile[n].coded)
			continue;
		memset(&c, 0, sizeof(c));
		c.s = s;
		c.t = &s->tile[n];
		c.tile = (int)n;
		c.geometry = geometry;
		c.points = points;
		c.first = points->count;
		c.absolute = (q->maps < 2) || q->absolute[1];
		if (q->reconstruction)
		{
			/* the first profile of reconstruction leaves all of this out */
			c.raw = s->raw;
			c.eom = s->eom;
			c.plr = s->plr;
			c.interleaved = s->interleaved;
			c.unique = s->remove_duplicates;
		}
		err = build_tile(&c, &occupancy, raw.plane[0] ? &raw : NULL, *has_colours ? colours : NULL, raw_colours.plane[0] ? &raw_colours : NULL);
		free(c.occupied);
		free(c.block);
		free(c.pixel);
		free(c.layer);
		if (c.local)
			vpcc_synthesis_free(c.local, s->tile[n].patches);
		vpcc_points_free(&c.between);
	}
	vpcc_picture_free(&occupancy);
	vpcc_picture_free(&raw);
	vpcc_picture_free(&raw_colours);
	for (i = 0; i < 2; i++)
	{
		vpcc_picture_free(&geometry[i]);
		vpcc_picture_free(&colours[i]);
	}
	return err;
}
