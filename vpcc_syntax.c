/*
 *  The syntax of a V3C sample stream (ISO/IEC 23090-5): the units, the
 *  parameter sets and the patches of the first atlas frame.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vpcc_internal.h"

typedef struct
{
	const uint8_t *data;
	size_t bits, pos;
	int over;
} Bits;

static void bits_open(Bits *b, const uint8_t *data, size_t size)
{
	b->data = data;
	b->bits = size * 8;
	b->pos = 0;
	b->over = 0;
}

static uint32_t get(Bits *b, int n)
{
	uint32_t v = 0;
	if (n <= 0)
		return 0;
	if ((n > 32) || (b->bits - b->pos < (size_t)n))
	{
		b->over = 1;
		b->pos = b->bits;
		return 0;
	}
	while (n)
	{
		const int in = (int)(b->pos & 7), left = 8 - in, take = (n < left) ? n : left;
		const uint32_t byte = b->data[b->pos >> 3];
		v = (uint32_t)(((uint64_t)v << take) | ((byte >> (left - take)) & ((1u << take) - 1)));
		b->pos += (size_t)take;
		n -= take;
	}
	return v;
}

static uint32_t get_ue(Bits *b)
{
	int zeros = 0;
	while (!get(b, 1))
	{
		if (b->over || (++zeros > 31))
		{
			b->over = 1;
			return 0;
		}
	}
	return ((uint32_t)1 << zeros) - 1 + get(b, zeros);
}

static int floor_log2(uint32_t v)
{
	int n = -1;
	while (v)
	{
		v >>= 1;
		n++;
	}
	return n;
}

static int ceil_log2(uint32_t v)
{
	return v ? floor_log2(v - 1) + 1 : 0;
}

/* ---- parameter sets ---- */

#define MAX_ASPS 16
#define MAX_AFPS 64
#define MAX_PARTITIONS 1024
#define MAX_LISTS 64
#define MAX_REFS 16

typedef struct
{
	uint8_t count, longs;
} RefList;

typedef struct
{
	int valid;
	uint32_t width, height;
	int depth3d, depth2d, afoc_bits, longterm;
	uint32_t lists;
	RefList list[MAX_LISTS];
	int eight, projections;
	int quantized, max_delta, precedence, block, size_quantized;
	int maps, interleaved, raw, eom, eom_bits, aux, plr;
	int plr_maps[VPCC_MAX_MAPS], plr_threshold[VPCC_MAX_MAPS], plr_count[VPCC_MAX_MAPS];
	VpccPlrMode mode[16];
	int remove_duplicates, thickness;
} Asps;

typedef struct
{
	int valid, asps;
	uint32_t tiles;
	struct
	{
		uint32_t x, y, w, h, aux_y, aux_h, id;
	} tile[VPCC_MAX_TILES];
	int id_bits, output_flag, lt_bits, lod, raw_explicit;
} Afps;

typedef struct
{
	Asps asps[MAX_ASPS];
	Afps afps[MAX_AFPS];
	VpccPost post;
	int started, done;
	uint32_t afoc;
	int active; /* the ASPS of the first frame */
	uint64_t blocks;
} Atlas;

static int fail(VpccStream *s, int err, const char *why)
{
	if (!s->message[0])
		snprintf(s->message, 200, "%s", why);
	return err;
}

static void read_ref_list(Bits *b, const Asps *a, RefList *list)
{
	const uint32_t n = get_ue(b);
	uint32_t i;
	list->count = list->longs = 0;
	if (n > MAX_REFS)
	{
		b->over = 1;
		return;
	}
	for (i = 0; i < n; i++)
	{
		if (!a->longterm || get(b, 1))
		{
			if (get_ue(b))
				get(b, 1);
		}
		else
		{
			get(b, a->afoc_bits);
			list->longs++;
		}
	}
	list->count = (uint8_t)n;
}

static void skip_hrd_layer(Bits *b, uint32_t count)
{
	uint32_t i;
	for (i = 0; (i <= count) && !b->over; i++)
	{
		get_ue(b);
		get_ue(b);
		get(b, 1);
	}
}

static void skip_vui(Bits *b, const Asps *a)
{
	int i;
	if (get(b, 1))
	{
		get(b, 32);
		get(b, 32);
		if (get(b, 1))
			get_ue(b);
		if (get(b, 1))
		{
			const int nal = (int)get(b, 1), acl = (int)get(b, 1);
			int layers;
			if (nal || acl)
				get(b, 8);
			layers = 1;
			for (i = 0; i < layers; i++)
			{
				int within = 1, low = 0;
				uint32_t count = 0;
				if (!get(b, 1))
					within = (int)get(b, 1);
				if (within)
					get_ue(b);
				else
					low = (int)get(b, 1);
				if (!low)
					count = get_ue(b);
				if (nal)
					skip_hrd_layer(b, count);
				if (acl)
					skip_hrd_layer(b, count);
			}
		}
	}
	if (get(b, 1))
	{
		get(b, 2);
		get_ue(b);
		get_ue(b);
	}
	if (get(b, 1))
		get(b, 6);
	get(b, 1);
	if (get(b, 1))
	{
		for (i = 0; i < 6; i++)
			get(b, a->depth3d);
		if (get(b, 1))
			for (i = 0; i < 3; i++)
				get(b, a->depth3d);
	}
}

static int read_asps(VpccStream *s, Atlas *at, Bits *b)
{
	const uint32_t id = get_ue(b);
	Asps *a;
	uint32_t i;
	int j, m;
	if (id >= MAX_ASPS)
		return fail(s, VPCC_ERR_DAMAGED, "Damaged file: sequence parameters of the atlas");
	/* those of the frame under way stay as they are */
	if (at->started && (at->active == (int)id))
		return VPCC_OK;
	a = &at->asps[id];
	memset(a, 0, sizeof(*a));
	a->width = get_ue(b);
	a->height = get_ue(b);
	a->depth3d = (int)get(b, 5) + 1;
	a->depth2d = (int)get(b, 5) + 1;
	i = get_ue(b);
	if (i > 12)
		return fail(s, VPCC_ERR_DAMAGED, "Damaged file: sequence parameters of the atlas");
	a->afoc_bits = (int)i + 4;
	get_ue(b);
	a->longterm = (int)get(b, 1);
	a->lists = get_ue(b);
	if (a->lists > MAX_LISTS)
		return fail(s, VPCC_ERR_DAMAGED, "Damaged file: sequence parameters of the atlas");
	for (i = 0; i < a->lists; i++)
		read_ref_list(b, a, &a->list[i]);
	a->eight = (int)get(b, 1);
	a->projections = 6;
	if (get(b, 1))
	{
		i = get_ue(b);
		if (i > 17)
			return fail(s, VPCC_ERR_UNSUPPORTED, "Unknown projection planes");
		a->projections = (int)i + 1;
	}
	a->quantized = (int)get(b, 1);
	a->max_delta = (int)get(b, 1);
	a->precedence = (int)get(b, 1);
	a->block = (int)get(b, 3);
	a->size_quantized = (int)get(b, 1);
	a->maps = (int)get(b, 4) + 1;
	a->interleaved = (int)get(b, 1);
	if (a->interleaved)
		get(b, a->maps);
	a->raw = (int)get(b, 1);
	a->eom = (int)get(b, 1);
	a->eom_bits = 1;
	if (a->eom && (a->maps == 1))
		a->eom_bits = (int)get(b, 4) + 1;
	if (a->raw || a->eom)
		a->aux = (int)get(b, 1);
	a->plr = (int)get(b, 1);
	if (a->plr)
	{
		for (m = 0; m < a->maps; m++)
		{
			a->plr_maps[m] = (int)get(b, 1);
			if (!a->plr_maps[m])
				continue;
			a->plr_count[m] = (int)get(b, 4) + 1;
			for (j = 0; j < a->plr_count[m]; j++)
			{
				VpccPlrMode mode;
				mode.interpolate = (uint8_t)get(b, 1);
				mode.filling = (uint8_t)get(b, 1);
				mode.min_depth = (uint8_t)get(b, 2);
				mode.neighbour = (uint8_t)(get(b, 2) + 1);
				if (!m)
					a->mode[j] = mode;
			}
			a->plr_threshold[m] = (int)get(b, 6) + 1;
		}
	}
	if (get(b, 1))
		skip_vui(b, a);
	a->thickness = 1;
	if (get(b, 1) && (get(b, 8) & 0x80))
	{
		a->remove_duplicates = (int)get(b, 1);
		if (a->interleaved || a->plr)
		{
			i = get_ue(b);
			if (i > 255)
				return fail(s, VPCC_ERR_DAMAGED, "Damaged file: sequence parameters of the atlas");
			a->thickness = (int)i + 1;
		}
	}
	if (b->over || !a->width || !a->height || ((uint64_t)a->width * a->height > VPCC_MAX_PIXELS) || (a->width > 32768) || (a->height > 32768) || (a->depth3d > 20) || (a->depth2d > 16))
		return fail(s, VPCC_ERR_DAMAGED, "Damaged file: sequence parameters of the atlas");
	a->valid = 1;
	return VPCC_OK;
}

/* where the columns or the rows start; how many, 0 when damaged. uniform: their
   size in units of 64 pixels, 0 when each is written */
static int read_partitions(Bits *b, uint32_t size, int uniform, uint32_t count, uint32_t *start)
{
	uint32_t i, at = 0;
	if (uniform)
	{
		const uint64_t step = 64 * ((uint64_t)uniform);
		count = (uint32_t)((size + step - 1) / step);
		if (count > MAX_PARTITIONS)
			return 0;
		for (i = 0; i < count; i++)
			start[i] = (uint32_t)(i * step);
	}
	else
	{
		for (i = 0; i < count; i++)
		{
			start[i] = at;
			if (i + 1 < count)
			{
				const uint32_t w = get_ue(b);
				if (w > 1024)
					return 0;
				at += 64 * (w + 1);
				if (at >= size)
					return 0;
			}
		}
	}
	start[count] = size;
	return (int)count;
}

static int read_afps(VpccStream *s, Atlas *at, Bits *b)
{
	const char *bad = "Damaged file: frame parameters of the atlas";
	const uint32_t id = get_ue(b), asps = get_ue(b);
	const Asps *a;
	Afps *f;
	uint32_t i, aux_y = 0;
	/* those of a later frame */
	if (at->started)
		return VPCC_OK;
	if ((id >= MAX_AFPS) || (asps >= MAX_ASPS) || !at->asps[asps].valid)
		return fail(s, VPCC_ERR_DAMAGED, bad);
	a = &at->asps[asps];
	f = &at->afps[id];
	memset(f, 0, sizeof(*f));
	f->asps = (int)asps;
	if (get(b, 1))
	{
		f->tiles = 1;
		f->tile[0].w = a->width;
		f->tile[0].h = a->height;
	}
	else
	{
		uint32_t col[MAX_PARTITIONS + 1], row[MAX_PARTITIONS + 1], cols, rows;
		int single;
		if (get(b, 1))
		{
			const uint32_t w = get_ue(b), h = get_ue(b);
			if ((w > 1023) || (h > 1023))
				return fail(s, VPCC_ERR_DAMAGED, bad);
			cols = (uint32_t)read_partitions(b, a->width, (int)w + 1, 0, col);
			rows = (uint32_t)read_partitions(b, a->height, (int)h + 1, 0, row);
		}
		else
		{
			cols = get_ue(b);
			rows = get_ue(b);
			if ((cols >= MAX_PARTITIONS) || (rows >= MAX_PARTITIONS))
				return fail(s, VPCC_ERR_DAMAGED, bad);
			cols = (uint32_t)read_partitions(b, a->width, 0, cols + 1, col);
			rows = (uint32_t)read_partitions(b, a->height, 0, rows + 1, row);
		}
		if (b->over || !cols || !rows)
			return fail(s, VPCC_ERR_DAMAGED, bad);
		single = (int)get(b, 1);
		f->tiles = cols * rows;
		if (!single)
		{
			f->tiles = get_ue(b);
			f->tiles = (f->tiles < VPCC_MAX_TILES) ? f->tiles + 1 : VPCC_MAX_TILES + 1;
		}
		if (b->over || (f->tiles > VPCC_MAX_TILES))
			return fail(s, VPCC_ERR_UNSUPPORTED, "Too many tiles");
		for (i = 0; i < f->tiles; i++)
		{
			uint32_t first = i, dx = 0, dy = 0, x, y;
			if (!single)
			{
				first = get(b, ceil_log2(cols * rows));
				dx = get_ue(b);
				dy = get_ue(b);
			}
			x = first % cols;
			y = first / cols;
			if (b->over || (first >= cols * rows) || (dx >= cols - x) || (dy >= rows - y))
				return fail(s, VPCC_ERR_DAMAGED, bad);
			f->tile[i].x = col[x];
			f->tile[i].y = row[y];
			f->tile[i].w = col[x + dx + 1] - col[x];
			f->tile[i].h = row[y + dy + 1] - row[y];
		}
	}
	if (a->aux)
	{
		get_ue(b);
		for (i = 0; i < f->tiles; i++)
		{
			const uint32_t h = get_ue(b);
			if (h > 1024)
				return fail(s, VPCC_ERR_DAMAGED, bad);
			f->tile[i].aux_y = aux_y;
			f->tile[i].aux_h = h * 64;
			aux_y += h * 64;
		}
	}
	if (get(b, 1))
	{
		const uint32_t n = get_ue(b);
		if (n > 15)
			return fail(s, VPCC_ERR_DAMAGED, bad);
		f->id_bits = (int)n + 1;
		for (i = 0; i < f->tiles; i++)
			f->tile[i].id = get(b, f->id_bits);
	}
	else
	{
		f->id_bits = ceil_log2(f->tiles);
		for (i = 0; i < f->tiles; i++)
			f->tile[i].id = i;
	}
	f->output_flag = (int)get(b, 1);
	get_ue(b);
	i = get_ue(b);
	if (i > 32)
		return fail(s, VPCC_ERR_DAMAGED, bad);
	f->lt_bits = (int)i;
	f->lod = (int)get(b, 1);
	f->raw_explicit = (int)get(b, 1);
	if (b->over)
		return fail(s, VPCC_ERR_DAMAGED, bad);
	f->valid = 1;
	return VPCC_OK;
}

/* ---- supplemental information: how to smooth ---- */

static void read_smoothing(Bits *b, int type, VpccPost *post)
{
	uint32_t i, j, n;
	get(b, 2);
	if (type == 67)
	{
		n = get_ue(b);
		for (i = 0; (i < n) && !b->over; i++)
		{
			uint32_t k;
			const int cancel = (get(b, 7), (int)get(b, 1));
			k = get(b, 8);
			for (j = 0; (j < k) && !b->over; j++)
			{
				int off;
				get(b, 8);
				off = (int)get(b, 1);
				if (!off && get_ue(b))
				{
					int grid, threshold, variation, difference;
					get(b, 1);
					grid = (int)get(b, 5) + 2;
					threshold = (int)get(b, 8);
					variation = (int)get(b, 8);
					difference = (int)get(b, 8);
					if (b->over || cancel)
						continue;
					post->colour = 1;
					post->colour_grid = grid;
					post->colour_threshold = threshold;
					post->colour_variation = variation;
					post->colour_difference = difference;
				}
				else if (off)
					post->colour = 0;
			}
		}
		return;
	}
	n = get(b, 8);
	for (i = 0; (i < n) && !b->over; i++)
	{
		int off;
		uint32_t method;
		get(b, 8);
		off = (int)get(b, 1);
		if (off)
		{
			if (type == 65)
				post->synthesis = 0;
			else
				post->smooth = 0;
			continue;
		}
		method = get_ue(b);
		if (method != 1)
			continue;
		if (type == 65)
		{
			const int threshold = (int)get(b, 2) + 1, passes = (int)get(b, 2) + 1, filter = (int)get(b, 3) + 1;
			if (b->over)
				return;
			post->synthesis = 1;
			post->log2_threshold = threshold;
			post->passes = passes;
			post->filter = filter;
		}
		else
		{
			int grid, threshold;
			get(b, 1);
			grid = (int)get(b, 5) + 2;
			threshold = (int)get(b, 8);
			if (b->over)
				return;
			post->smooth = 1;
			post->grid = grid;
			post->threshold = threshold;
		}
	}
}

static void read_sei(Bits *b, VpccPost *post)
{
	/* what is left after the last message is one bit and zeros */
	while (!b->over && (b->bits - b->pos > 16))
	{
		uint32_t type = 0, size = 0, byte;
		Bits in;
		do
			type += byte = get(b, 8);
		while ((byte == 255) && !b->over);
		do
			size += byte = get(b, 8);
		while ((byte == 255) && !b->over);
		if (b->over || (size > (b->bits - b->pos) / 8))
			return;
		bits_open(&in, b->data + b->pos / 8, size);
		if ((type >= 65) && (type <= 67))
			read_smoothing(&in, (int)type, post);
		b->pos += (size_t)size * 8;
	}
}

/* ---- patches ---- */

/* normal, tangent and bitangent axes, side it is seen from, plane at 45 degrees */
static const uint8_t views[18][5] = {
	{0, 2, 1, 0, 0}, {1, 2, 0, 0, 0}, {2, 0, 1, 0, 0}, {0, 2, 1, 1, 0}, {1, 2, 0, 1, 0}, {2, 0, 1, 1, 0},
	{0, 2, 1, 0, 1}, {2, 0, 1, 0, 1}, {0, 2, 1, 1, 1}, {2, 0, 1, 1, 1},
	{2, 0, 1, 0, 2}, {1, 2, 0, 0, 2}, {2, 0, 1, 1, 2}, {1, 2, 0, 1, 2},
	{1, 2, 0, 0, 3}, {0, 2, 1, 0, 3}, {1, 2, 0, 1, 3}, {0, 2, 1, 1, 3}};

static void *room_for(void *list, uint32_t count, uint32_t *room, size_t size)
{
	void *more;
	if (count < *room)
		return list;
	more = realloc(list, (size_t)(*room ? *room * 2 : 64) * size);
	if (more)
		*room = *room ? *room * 2 : 64;
	return more;
}

static int read_plr(VpccStream *s, const Asps *a, Bits *b, VpccPatch *p)
{
	const uint64_t blocks = (uint64_t)p->su * p->sv;
	uint64_t i;
	int m;
	for (m = 0; m < a->maps; m++)
	{
		int bits, level = 1;
		if (!a->plr_maps[m])
			continue;
		bits = ceil_log2((uint32_t)a->plr_count[m] - 1);
		if (blocks > (uint64_t)a->plr_threshold[m])
			level = (int)get(b, 1);
		if (level)
		{
			const uint32_t mode = get(b, 1) ? get(b, bits) + 1 : 0;
			if (mode && (mode >= (uint32_t)a->plr_count[0]))
				return fail(s, VPCC_ERR_DAMAGED, "Damaged file: local reconstruction");
			free(p->plr_map);
			p->plr_map = NULL;
			p->plr = (uint8_t)mode;
			continue;
		}
		if (blocks > b->bits - b->pos)
			return fail(s, VPCC_ERR_DAMAGED, "Damaged file: local reconstruction");
		if (!p->plr_map)
			p->plr_map = (uint8_t *)malloc((size_t)blocks);
		if (!p->plr_map)
			return VPCC_ERR_MEMORY;
		for (i = 0; i < blocks; i++)
		{
			const uint32_t mode = get(b, 1) ? get(b, bits) + 1 : 0;
			if (mode && (mode >= (uint32_t)a->plr_count[0]))
				return fail(s, VPCC_ERR_DAMAGED, "Damaged file: local reconstruction");
			p->plr_map[i] = (uint8_t)mode;
		}
	}
	return VPCC_OK;
}

typedef struct
{
	int min_shift, delta_shift, raw_bits, raw_shift;
} TileHeader;

static int read_patch(VpccStream *s, Atlas *at, const Asps *a, const Afps *f, const TileHeader *h, VpccTile *t, Bits *b)
{
	const char *bad = "Damaged file: patch";
	const uint32_t w = t->w >> a->block, tall = t->h >> a->block;
	VpccPatch *list = (VpccPatch *)room_for(t->patch, t->patches, &t->patch_room, sizeof(VpccPatch)), *p;
	uint32_t view, swap, sx, sy, along, down;
	if (!list)
		return VPCC_ERR_MEMORY;
	t->patch = list;
	p = &list[t->patches];
	memset(p, 0, sizeof(*p));
	p->u0 = get_ue(b);
	p->v0 = get_ue(b);
	sx = get_ue(b);
	sy = get_ue(b);
	if (b->over || (sx > 65535) || (sy > 65535))
		return fail(s, VPCC_ERR_DAMAGED, bad);
	sx++;
	sy++;
	p->u1 = (int32_t)get(b, a->depth3d);
	p->v1 = (int32_t)get(b, a->depth3d);
	if (h->min_shift > a->depth3d)
		return fail(s, VPCC_ERR_DAMAGED, bad);
	p->d1 = (int32_t)(get(b, a->depth3d - h->min_shift) << h->min_shift);
	if (a->max_delta)
	{
		const int bits = ((a->depth2d < a->depth3d) ? a->depth2d : a->depth3d) - h->delta_shift;
		get(b, bits);
	}
	view = get(b, ceil_log2((uint32_t)a->projections));
	if (view >= 18)
		return fail(s, VPCC_ERR_DAMAGED, bad);
	p->normal = views[view][0];
	p->tangent = views[view][1];
	p->bitangent = views[view][2];
	p->mode = views[view][3];
	p->plane45 = views[view][4];
	p->orientation = (uint8_t)get(b, a->eight ? 3 : 1);
	p->lod_x = p->lod_y = 1;
	if (f->lod && get(b, 1))
	{
		const uint32_t x = get_ue(b), y = get_ue(b);
		if ((x > 255) || (y > 255))
			return fail(s, VPCC_ERR_DAMAGED, bad);
		p->lod_x = x + 1;
		p->lod_y = y + (x ? 1 : 2);
	}
	if (a->size_quantized)
	{
		p->pixels_u = sx << t->size_quantizer_x;
		p->pixels_v = sy << t->size_quantizer_y;
		p->su = (p->pixels_u + (1u << a->block) - 1) >> a->block;
		p->sv = (p->pixels_v + (1u << a->block) - 1) >> a->block;
	}
	else
	{
		p->su = sx;
		p->sv = sy;
	}
	if (b->over)
		return fail(s, VPCC_ERR_DAMAGED, bad);
	/* the patch has to lie in its tile */
	swap = (p->orientation == 1) || (p->orientation == 2) || (p->orientation == 4) || (p->orientation == 6);
	along = swap ? p->sv : p->su;
	down = swap ? p->su : p->sv;
	if ((p->u0 >= w) || (along > w - p->u0) || (p->v0 >= tall) || (down > tall - p->v0))
		return fail(s, VPCC_ERR_DAMAGED, "Damaged file: a patch lies outside its tile");
	at->blocks += (uint64_t)p->su * p->sv;
	if ((at->blocks << (2 * a->block)) > 64 * (uint64_t)a->width * a->height)
		return fail(s, VPCC_ERR_DAMAGED, "Damaged file: too many patches");
	t->patches++;
	return a->plr ? read_plr(s, a, b, p) : VPCC_OK;
}

static int read_raw(VpccStream *s, const TileHeader *h, uint32_t aux_h, VpccTile *t, Bits *b)
{
	VpccRawPatch *list = (VpccRawPatch *)room_for(t->raw, t->raws, &t->raw_room, sizeof(VpccRawPatch)), *p;
	uint32_t sx, sy, n;
	int i;
	if (!list)
		return VPCC_ERR_MEMORY;
	t->raw = list;
	p = &list[t->raws];
	if (aux_h)
		get(b, 1);
	p->u0 = get_ue(b);
	p->v0 = get_ue(b);
	sx = get_ue(b);
	sy = get_ue(b);
	for (i = 0; i < 3; i++)
		p->offset[i] = (int32_t)(get(b, h->raw_bits) << h->raw_shift);
	n = get_ue(b);
	if (b->over || (p->u0 > 32768) || (p->v0 > 32768) || (sx > 32768) || (sy > 32768) || (n >= VPCC_MAX_POINTS))
		return fail(s, VPCC_ERR_DAMAGED, "Damaged file: patch of single points");
	p->su = sx + 1;
	p->sv = sy + 1;
	p->points = n + 1;
	t->raws++;
	return VPCC_OK;
}

static int read_eom(VpccStream *s, uint32_t aux_h, VpccTile *t, Bits *b)
{
	const char *bad = "Damaged file: patch of points in between";
	VpccEomPatch *list = (VpccEomPatch *)room_for(t->eom, t->eoms, &t->eom_room, sizeof(VpccEomPatch)), *p;
	uint32_t i, n;
	if (!list)
		return VPCC_ERR_MEMORY;
	t->eom = list;
	p = &list[t->eoms];
	memset(p, 0, sizeof(*p));
	if (aux_h)
		get(b, 1);
	p->u0 = get_ue(b);
	p->v0 = get_ue(b);
	get_ue(b);
	get_ue(b);
	n = get_ue(b);
	if (b->over || (p->u0 > 32768) || (p->v0 > 32768) || (n >= (b->bits - b->pos) / 2))
		return fail(s, VPCC_ERR_DAMAGED, bad);
	p->index = (uint32_t *)malloc(((size_t)n + 1) * sizeof(uint32_t));
	if (!p->index)
		return VPCC_ERR_MEMORY;
	p->patches = n + 1;
	t->eoms++;
	for (i = 0; i <= n; i++)
	{
		uint32_t points;
		p->index[i] = get_ue(b);
		points = get_ue(b);
		if (b->over || (points > VPCC_MAX_POINTS) || (p->count + points > VPCC_MAX_POINTS))
			return fail(s, VPCC_ERR_DAMAGED, bad);
		p->count += points;
	}
	return VPCC_OK;
}

static int read_tile(VpccStream *s, Atlas *at, int nal, Bits *b)
{
	const char *bad = "Damaged file: tile of the atlas";
	uint32_t id, i, type, afoc, mode;
	const Asps *a;
	const Afps *f;
	VpccTile *t;
	TileHeader h;
	RefList list;
	int j;
	if ((nal >= 16) && (nal <= 29))
		get(b, 1);
	id = get_ue(b);
	get_ue(b);
	if (b->over || (id >= MAX_AFPS) || !at->afps[id].valid)
	{
		/* a frame after the first may use parameters that were not read */
		if (at->started)
		{
			at->done = 1;
			return VPCC_OK;
		}
		return fail(s, VPCC_ERR_DAMAGED, bad);
	}
	f = &at->afps[id];
	a = &at->asps[f->asps];
	if (!a->valid)
		return fail(s, VPCC_ERR_DAMAGED, bad);
	id = get(b, f->id_bits);
	for (i = 0; (i < f->tiles) && (f->tile[i].id != id); i++)
		;
	type = get_ue(b);
	if (f->output_flag)
		get(b, 1);
	afoc = get(b, a->afoc_bits);
	if (b->over || (i == f->tiles) || (type > 2))
		return fail(s, VPCC_ERR_DAMAGED, bad);
	if (!at->started)
	{
		uint32_t k;
		at->started = 1;
		at->afoc = afoc;
		at->active = f->asps;
		s->tile = (VpccTile *)calloc(f->tiles, sizeof(VpccTile));
		if (!s->tile)
			return VPCC_ERR_MEMORY;
		s->tiles = f->tiles;
		for (k = 0; k < f->tiles; k++)
		{
			s->tile[k].x = f->tile[k].x;
			s->tile[k].y = f->tile[k].y;
			s->tile[k].w = f->tile[k].w;
			s->tile[k].h = f->tile[k].h;
			s->tile[k].aux_y = f->tile[k].aux_y;
		}
		s->block = a->block;
		s->size_quantized = a->size_quantized;
		s->interleaved = a->interleaved;
		s->raw = a->raw;
		s->eom = a->eom;
		s->eom_bits = a->eom_bits;
		s->aux = a->aux;
		s->plr = a->plr;
		s->plr_modes = a->plr_count[0];
		memcpy(s->plr_mode, a->mode, sizeof(s->plr_mode));
		s->precedence = a->precedence;
		s->remove_duplicates = a->remove_duplicates;
		s->thickness = a->thickness;
		if ((a->width != s->seq.width) || (a->height != s->seq.height))
			return fail(s, VPCC_ERR_DAMAGED, "Damaged file: two sizes for one atlas");
		if (a->plr && !a->plr_maps[0])
			return fail(s, VPCC_ERR_UNSUPPORTED, "Local reconstruction of the second map only");
	}
	else if ((afoc != at->afoc) || (f->asps != at->active) || (i >= s->tiles) || s->tile[i].coded)
	{
		/* the next frame */
		at->done = 1;
		return VPCC_OK;
	}
	t = &s->tile[i];
	t->coded = 1;
	if (type != 1)
		return fail(s, VPCC_ERR_UNSUPPORTED, "The first cloud is predicted from one that is missing");
	if (a->lists && get(b, 1))
	{
		const uint32_t k = (a->lists > 1) ? get(b, ceil_log2(a->lists)) : 0;
		if (k >= a->lists)
			return fail(s, VPCC_ERR_DAMAGED, bad);
		list = a->list[k];
	}
	else
		read_ref_list(b, a, &list);
	for (j = 0; j < list.longs; j++)
		if (get(b, 1))
			get(b, f->lt_bits);
	memset(&h, 0, sizeof(h));
	if (a->quantized)
	{
		h.min_shift = (int)get(b, 5);
		if (a->max_delta)
			h.delta_shift = (int)get(b, 5);
	}
	if (a->size_quantized)
	{
		t->size_quantizer_x = (int)get(b, 3);
		t->size_quantizer_y = (int)get(b, 3);
	}
	if (f->raw_explicit)
	{
		h.raw_bits = (int)get(b, floor_log2((uint32_t)a->depth3d)) + 1;
		h.raw_shift = a->depth3d - h.raw_bits;
		if (h.raw_shift < 0)
			return fail(s, VPCC_ERR_DAMAGED, bad);
	}
	else
	{
		h.raw_bits = (a->depth3d > a->depth2d) ? a->depth3d - a->depth2d : 0;
		h.raw_shift = a->depth2d;
	}
	get(b, 1);
	b->pos = (b->pos + 7) & ~(size_t)7;
	while (((mode = get_ue(b)) != 14) && !b->over)
	{
		int err;
		if (mode == 0)
			err = read_patch(s, at, a, f, &h, t, b);
		else if (mode == 1)
			err = read_raw(s, &h, f->tile[i].aux_h, t, b);
		else if (mode == 2)
			err = read_eom(s, f->tile[i].aux_h, t, b);
		else
			err = fail(s, VPCC_ERR_DAMAGED, "Damaged file: unknown patch");
		if (err)
			return err;
	}
	if (b->over)
		return fail(s, VPCC_ERR_DAMAGED, bad);
	s->post = at->post;
	return VPCC_OK;
}

/* ---- units ---- */

static size_t read_size(const uint8_t *data, size_t size, int bytes, size_t *pos)
{
	uint64_t v = 0;
	int i;
	if (size - *pos < (size_t)bytes)
		return 0;
	for (i = 0; i < bytes; i++)
		v = (v << 8) | data[(*pos)++];
	return ((v > size - *pos) || !v) ? 0 : (size_t)v;
}

static int read_atlas(VpccStream *s, Atlas *at, const uint8_t *data, size_t size)
{
	size_t pos = 1;
	int bytes;
	if (!size)
		return VPCC_OK;
	bytes = (data[0] >> 5) + 1;
	while ((pos < size) && !at->done)
	{
		const size_t n = read_size(data, size, bytes, &pos);
		int type, err = VPCC_OK;
		Bits b;
		if (n < 2)
			return fail(s, VPCC_ERR_DAMAGED, "Damaged file: atlas");
		type = (data[pos] >> 1) & 63;
		bits_open(&b, data + pos + 2, n - 2);
		if (type == 36)
			err = read_asps(s, at, &b);
		else if (type == 37)
			err = read_afps(s, at, &b);
		else if ((type == 43) || (type == 45))
			read_sei(&b, &at->post);
		else if ((type <= 11) || ((type >= 16) && (type <= 29)))
			err = read_tile(s, at, type, &b);
		if (err)
			return err;
		pos += n;
	}
	return VPCC_OK;
}

static int read_vps(VpccStream *s, const uint8_t *data, size_t size)
{
	const char *bad = "Damaged file: sequence parameters";
	VpccSequence *q = &s->seq;
	uint32_t atlases, i, k, n;
	int aux, occupancy, geometry, attribute;
	Bits b;
	bits_open(&b, data, size);
	get(&b, 1);
	q->codec_group = (int)get(&b, 7);
	get(&b, 8);
	q->reconstruction = (int)get(&b, 8);
	get(&b, 9);
	get(&b, 6);
	get(&b, 5);
	get(&b, 12);
	get(&b, 8);
	n = get(&b, 6);
	k = get(&b, 1);
	for (i = 0; i < n; i++)
	{
		get(&b, 32);
		if (k)
			get(&b, 32);
	}
	if (get(&b, 1))
	{
		get(&b, 2 + 4 + 4 + 2);
		get(&b, 12);
		get(&b, 8);
		n = get(&b, 8);
		for (i = 0; i < n; i++)
			get(&b, 8);
	}
	get(&b, 4);
	get(&b, 8);
	atlases = get(&b, 6) + 1;
	q->id = (int)get(&b, 6);
	q->width = get_ue(&b);
	q->height = get_ue(&b);
	q->maps = (int)get(&b, 4) + 1;
	q->streams = (q->maps > 1) ? (int)get(&b, 1) : 0;
	q->absolute[0] = 1;
	for (i = 1; i < (uint32_t)q->maps; i++)
	{
		q->absolute[i] = 1;
		if (q->streams)
			q->absolute[i] = (uint8_t)get(&b, 1);
		if (!q->absolute[i])
			get_ue(&b);
	}
	aux = q->aux = (int)get(&b, 1);
	occupancy = (int)get(&b, 1);
	geometry = (int)get(&b, 1);
	attribute = (int)get(&b, 1);
	if (occupancy)
	{
		q->occ_codec = (int)get(&b, 8);
		q->occ_threshold = (int)get(&b, 8);
		q->occ_depth = (int)get(&b, 5) + 1;
		q->occ_msb = (int)get(&b, 1);
	}
	if (geometry)
	{
		q->geo_codec = (int)get(&b, 8);
		q->geo_depth = (int)get(&b, 5) + 1;
		q->geo_msb = (int)get(&b, 1);
		q->geo_depth3d = (int)get(&b, 5) + 1;
		if (aux)
			q->geo_aux_codec = (int)get(&b, 8);
	}
	q->attr = -1;
	if (attribute)
	{
		n = get(&b, 7);
		for (i = 0; (i < n) && !b.over; i++)
		{
			const uint32_t type = get(&b, 4);
			const int codec = (int)get(&b, 8), aux_codec = aux ? (int)get(&b, 8) : 0;
			const int persistent = (q->maps > 1) ? (int)get(&b, 1) : 1;
			const uint32_t dims = get(&b, 6);
			int depth, msb;
			if (dims)
			{
				const uint32_t parts = get(&b, 6);
				int left = (int)dims, j;
				for (j = 0; (j < (int)parts) && !b.over; j++)
				{
					uint32_t c = 0;
					if ((int)parts - j != left)
						c = get_ue(&b);
					if (c > 63)
						return fail(s, VPCC_ERR_DAMAGED, bad);
					left -= (int)c + 1;
				}
			}
			depth = (int)get(&b, 5) + 1;
			msb = (int)get(&b, 1);
			if (type || (dims != 2) || (q->attr >= 0))
				continue;
			q->attr = (int)i;
			q->attr_codec = codec;
			q->attr_aux_codec = aux_codec;
			q->attr_absolute = persistent || (q->maps < 2) || q->absolute[1];
			q->attr_depth = depth;
			q->attr_msb = msb;
		}
	}
	if (b.over)
		return fail(s, VPCC_ERR_DAMAGED, bad);
	if (!occupancy || !geometry)
		return fail(s, VPCC_ERR_UNSUPPORTED, "Packed video is not read: occupancy, geometry and colours have to be videos of their own");
	if ((q->geo_depth > 16) || (q->occ_depth > 8) || (q->geo_depth3d > 20) || (q->attr_depth > 16))
		return fail(s, VPCC_ERR_DAMAGED, bad);
	if (atlases > 1)
		snprintf(s->message, 200, "%u atlases, the first one is shown", atlases);
	return VPCC_OK;
}

int vpcc_probe(const uint8_t *data, size_t size)
{
	size_t pos = 1, n;
	uint32_t header;
	if ((size < 24) || (data[0] & 31))
		return 0;
	n = read_size(data, size, (data[0] >> 5) + 1, &pos);
	if ((n < 20) || (n > 4096))
		return 0;
	header = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) | ((uint32_t)data[pos + 2] << 8) | data[pos + 3];
	/* a set of parameters, its reserved bits at zero, one of the known codecs */
	return !header && ((data[pos + 4] & 127) <= 3 || (data[pos + 4] & 127) == 127) && (data[pos + 6] <= 3);
}

int vpcc_parse(const uint8_t *data, size_t size, VpccStream *s)
{
	Atlas *at;
	size_t pos = 1;
	int bytes, started = 0, err = VPCC_OK;
	if (size < 2)
		return fail(s, VPCC_ERR_DAMAGED, "Not a V-PCC file");
	bytes = (data[0] >> 5) + 1;
	at = (Atlas *)calloc(1, sizeof(Atlas));
	if (!at)
		return VPCC_ERR_MEMORY;
	while (!err && (pos < size))
	{
		const size_t n = read_size(data, size, bytes, &pos);
		uint32_t header;
		int type;
		VpccUnit u;
		if (n < 4)
		{
			/* a file cut short may still hold its first cloud */
			if (!started)
				err = fail(s, VPCC_ERR_DAMAGED, "Not a V-PCC file");
			break;
		}
		header = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) | ((uint32_t)data[pos + 2] << 8) | data[pos + 3];
		type = (int)(header >> 27);
		if (type == 0)
		{
			/* a second set of parameters starts another group of clouds */
			if (started)
				break;
			started = 1;
			err = read_vps(s, data + pos + 4, n - 4);
		}
		else if (!started)
			err = fail(s, VPCC_ERR_DAMAGED, "Not a V-PCC file");
		else if ((int)((header >> 17) & 63) != s->seq.id)
			;
		else if (type == 1)
			err = read_atlas(s, at, data + pos + 4, n - 4);
		else if (type == 5)
			err = fail(s, VPCC_ERR_UNSUPPORTED, "Packed video is not read");
		else if ((type >= 2) && (type <= 4))
		{
			VpccUnit *list;
			memset(&u, 0, sizeof(u));
			u.type = (uint8_t)type;
			u.data = data + pos + 4;
			u.size = n - 4;
			if (type == VPCC_ATTRIBUTE)
			{
				u.attr = (uint8_t)((header >> 10) & 127);
				u.part = (uint8_t)((header >> 5) & 31);
				u.map = (uint8_t)((header >> 1) & 15);
				u.aux = (uint8_t)(header & 1);
			}
			else if (type == VPCC_GEOMETRY)
			{
				u.map = (uint8_t)((header >> 13) & 15);
				u.aux = (uint8_t)((header >> 12) & 1);
			}
			list = (VpccUnit *)room_for(s->unit, s->units, &s->unit_room, sizeof(VpccUnit));
			if (!list)
				err = VPCC_ERR_MEMORY;
			else
			{
				s->unit = list;
				s->unit[s->units++] = u;
			}
		}
		pos += n;
	}
	if (!err && !at->started)
		err = fail(s, VPCC_ERR_DAMAGED, "No atlas in this file");
	free(at);
	return err;
}

void vpcc_close(VpccStream *s)
{
	uint32_t i, j;
	for (i = 0; i < s->tiles; i++)
	{
		VpccTile *t = &s->tile[i];
		for (j = 0; j < t->patches; j++)
			free(t->patch[j].plr_map);
		for (j = 0; j < t->eoms; j++)
			free(t->eom[j].index);
		free(t->patch);
		free(t->raw);
		free(t->eom);
	}
	free(s->tile);
	free(s->unit);
	s->tile = NULL;
	s->unit = NULL;
	s->tiles = s->units = 0;
}
