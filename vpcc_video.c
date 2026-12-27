/*
 *  The videos of a V-PCC stream: which ones the first cloud needs, their access
 *  units for the decoder, and what is made of their pictures.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vpcc_internal.h"

static const char *name_of(int type)
{
	return (type == VPCC_OCCUPANCY) ? "occupancy" : (type == VPCC_GEOMETRY) ? "geometry" : "colours";
}

void vpcc_picture_free(VpccPicture *picture)
{
	int i;
	for (i = 0; i < 3; i++)
	{
		free(picture->plane[i]);
		picture->plane[i] = NULL;
	}
}

/* ------------------------------------------------- the headers of the videos */

typedef struct
{
	uint8_t d[512]; /* without the emulation prevention */
	uint32_t bits, pos;
	int bad;
} Bits;

static uint32_t get(Bits *b, int n)
{
	uint32_t v = 0;
	while (n--)
	{
		if (b->pos >= b->bits)
		{
			b->bad = 1;
			return 0;
		}
		v = (v << 1) | ((b->d[b->pos >> 3] >> (7 - (b->pos & 7))) & 1);
		b->pos++;
	}
	return v;
}

static void skip(Bits *b, uint32_t n)
{
	b->pos += n;
}

static uint32_t get_ue(Bits *b)
{
	int zeros = 0;
	while (!b->bad && !get(b, 1))
	{
		if (++zeros > 31)
		{
			b->bad = 1;
			return 0;
		}
	}
	return b->bad ? 0 : ((1u << zeros) - 1) + (zeros ? get(b, zeros) : 0);
}

static void load(Bits *b, const uint8_t *data, size_t size)
{
	uint32_t n = 0;
	size_t i;
	int zeros = 0;
	memset(b, 0, sizeof(*b));
	for (i = 0; (i < size) && (n < sizeof(b->d)); i++)
	{
		if ((zeros >= 2) && (data[i] == 3))
		{
			zeros = 0;
			continue;
		}
		zeros = data[i] ? 0 : zeros + 1;
		b->d[n++] = data[i];
	}
	b->bits = 8 * n;
}

/* sequence parameter set of HEVC (ISO/IEC 23008-2, 7.3.2.2), up to the depths */
static int read_sps(const uint8_t *nal, size_t size, VpccVideo *v, uint8_t *profile)
{
	Bits b;
	uint32_t layers, i, depth[2];
	uint8_t has[8];
	load(&b, nal + 2, size - 2);
	skip(&b, 4);
	layers = get(&b, 3);
	skip(&b, 1);
	memcpy(profile, b.d + 1, 12);
	skip(&b, 96);
	for (i = 0; i < layers; i++)
		has[i] = (uint8_t)get(&b, 2);
	if (layers)
		skip(&b, 2 * (8 - layers));
	for (i = 0; i < layers; i++)
		skip(&b, ((has[i] & 2) ? 88 : 0) + ((has[i] & 1) ? 8 : 0));
	get_ue(&b);
	v->chroma = (int)get_ue(&b);
	if (v->chroma == 3)
		skip(&b, 1);
	v->width = get_ue(&b);
	v->height = get_ue(&b);
	if (get(&b, 1))
	{
		const uint32_t cx = ((v->chroma == 1) || (v->chroma == 2)) ? 2 : 1, cy = (v->chroma == 1) ? 2 : 1;
		uint32_t cut[4];
		for (i = 0; i < 4; i++)
		{
			cut[i] = get_ue(&b);
			if (cut[i] > 65535)
				return 0;
		}
		if ((cx * (cut[0] + cut[1]) >= v->width) || (cy * (cut[2] + cut[3]) >= v->height))
			return 0;
		v->width -= cx * (cut[0] + cut[1]);
		v->height -= cy * (cut[2] + cut[3]);
	}
	depth[0] = get_ue(&b);
	depth[1] = get_ue(&b);
	if (b.bad || (v->chroma > 3) || (depth[0] > 8) || (depth[1] > 8) || !v->width || !v->height || ((uint64_t)v->width * v->height > VPCC_MAX_PIXELS))
		return 0;
	v->depth = 8 + (int)((depth[0] > depth[1]) ? depth[0] : depth[1]);
	return 1;
}

static int same(const VpccStream *s, const VpccVideo *v, const VpccUnit *u)
{
	return (u->type == v->type) && (u->map == v->map) && (u->aux == v->aux) && !u->part && ((v->type != VPCC_ATTRIBUTE) || (u->attr == s->seq.attr));
}

/* the NAL unit at pos, its length before it; 0 without */
static size_t nal_at(const VpccUnit *u, size_t pos)
{
	const uint8_t *d = u->data + pos;
	uint32_t n;
	if (pos + 4 > u->size)
		return 0;
	n = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
	return ((n < 3) || (n > 0x7ffffff0) || (n > u->size - pos - 4)) ? 0 : n;
}

int vpcc_video_next(const VpccStream *s, VpccVideo *v, const uint8_t **data, size_t *size)
{
	for (; v->unit < s->units; v->unit++, v->pos = 0)
	{
		const VpccUnit *u = &s->unit[v->unit];
		size_t pos = v->pos, n;
		int slices = 0;
		if (!same(s, v, u))
			continue;
		while ((n = nal_at(u, pos)) != 0)
		{
			const int type = (u->data[pos + 4] >> 1) & 63;
			/* a picture begins with its first slice, or with what precedes one */
			if (slices && ((type < 32) ? (u->data[pos + 6] & 128) : ((type <= 35) || (type == 39) || ((type >= 41) && (type <= 44)) || (type >= 48))))
				break;
			slices += type < 32;
			pos += 4 + n;
		}
		if (pos == v->pos)
			continue;
		*data = u->data + v->pos;
		*size = pos - v->pos;
		v->pos = pos;
		return 1;
	}
	return 0;
}

/* The configuration of the decoder, from the first parameter sets. */
static int read_config(VpccStream *s, VpccVideo *v)
{
	const uint8_t *set[3] = {NULL, NULL, NULL};
	size_t length[3] = {0, 0, 0}, total = 23, pos, n;
	uint8_t profile[12], *c;
	uint32_t i;
	int k, found = 0;
	for (i = 0; i < s->units; i++)
	{
		const VpccUnit *u = &s->unit[i];
		if (!same(s, v, u))
			continue;
		found = 1;
		for (pos = 0; (n = nal_at(u, pos)) != 0; pos += 4 + n)
		{
			k = ((u->data[pos + 4] >> 1) & 63) - 32;
			if ((k < 0) || (k > 2) || set[k] || (n > 65535))
				continue;
			set[k] = u->data + pos + 4;
			length[k] = n;
		}
	}
	if (!found || !set[1])
	{
		snprintf(s->message, 200, found ? "The video of the %s cannot be decoded" : "The video of the %s is missing", name_of(v->type));
		return VPCC_ERR_DAMAGED;
	}
	if (!read_sps(set[1], length[1], v, profile))
	{
		snprintf(s->message, 200, "The video of the %s cannot be decoded", name_of(v->type));
		return VPCC_ERR_DAMAGED;
	}
	if (v->depth > 10)
	{
		snprintf(s->message, 200, "The video of the %s has %d bits: 10 at most are read", name_of(v->type), v->depth);
		return VPCC_ERR_UNSUPPORTED;
	}
	for (k = 0; k < 3; k++)
		total += set[k] ? 5 + length[k] : 0;
	v->config = c = (uint8_t *)calloc(1, total);
	if (!c)
		return VPCC_ERR_MEMORY;
	v->config_size = total;
	c[0] = 1;
	memcpy(c + 1, profile, 12);
	c[13] = 0xF0;
	c[15] = 0xFC;
	c[16] = (uint8_t)(0xFC | v->chroma);
	c[17] = c[18] = (uint8_t)(0xF8 | (v->depth - 8));
	c[21] = 0x0F; /* one layer in time, lengths on 4 bytes */
	c += 23;
	for (k = 0; k < 3; k++)
	{
		if (!set[k])
			continue;
		v->config[22]++;
		c[0] = (uint8_t)(0x80 | (32 + k));
		c[2] = 1;
		c[3] = (uint8_t)(length[k] >> 8);
		c[4] = (uint8_t)length[k];
		memcpy(c + 5, set[k], length[k]);
		c += 5 + length[k];
	}
	return VPCC_OK;
}

static int add(VpccStream *s, int type, int map, int aux, int want)
{
	VpccVideo *v = &s->video[s->videos];
	const VpccSequence *q = &s->seq;
	const int depth = (type == VPCC_OCCUPANCY) ? q->occ_depth : (type == VPCC_GEOMETRY) ? q->geo_depth : q->attr_depth;
	if (depth > 10)
	{
		snprintf(s->message, 200, "The %s has %d bits: 10 at most are read", name_of(type), depth);
		return VPCC_ERR_UNSUPPORTED;
	}
	v->type = type;
	v->map = map;
	v->aux = aux;
	v->want = want;
	s->videos++;
	return read_config(s, v);
}

int vpcc_videos_find(VpccStream *s)
{
	const VpccSequence *q = &s->seq;
	const int maps = (q->maps > 1) ? 2 : 1, colours = (q->attr >= 0);
	int i, err;
	if (q->maps > 2)
	{
		snprintf(s->message, 200, "%d maps: two at most are read", q->maps);
		return VPCC_ERR_UNSUPPORTED;
	}
	if ((q->codec_group == 0) || (q->codec_group == 3))
	{
		snprintf(s->message, 200, "The videos of this file are in %s: only HEVC is read", q->codec_group ? "VVC" : "AVC");
		return VPCC_ERR_UNSUPPORTED;
	}
	/* occupancy, geometry and colours of two maps, and what the patches leave out */
	s->video = (VpccVideo *)calloc(7, sizeof(VpccVideo));
	if (!s->video)
		return VPCC_ERR_MEMORY;
	err = add(s, VPCC_OCCUPANCY, 0, 0, 1);
	for (i = 0; (i < (q->streams ? maps : 1)) && !err; i++)
	{
		err = add(s, VPCC_GEOMETRY, i, 0, q->streams ? 1 : maps);
		if (!err && colours)
			err = add(s, VPCC_ATTRIBUTE, i, 0, q->streams ? 1 : maps);
	}
	if (!err && s->aux && q->aux)
	{
		int raws = 0, eoms = 0;
		uint32_t n;
		for (n = 0; n < s->tiles; n++)
		{
			raws += s->tile[n].raws != 0;
			eoms += s->tile[n].eoms != 0;
		}
		if (raws)
			err = add(s, VPCC_GEOMETRY, 0, 1, 1);
		if ((raws || eoms) && !err && colours)
			err = add(s, VPCC_ATTRIBUTE, 0, 1, 1);
	}
	return err;
}

void vpcc_videos_free(VpccStream *s)
{
	int i, k;
	for (i = 0; i < s->videos; i++)
	{
		for (k = 0; k < 2; k++)
			vpcc_picture_free(&s->video[i].picture[k]);
		free(s->video[i].config);
	}
	free(s->video);
	s->video = NULL;
	s->videos = 0;
}

/* ------------------------------------------------------------- the pictures */

int vpcc_video_put(const VpccStream *s, VpccVideo *v, const VpccDecoded *in)
{
	const VpccSequence *q = &s->seq;
	const int type = v->type;
	const int depth = (type == VPCC_OCCUPANCY) ? q->occ_depth : (type == VPCC_GEOMETRY) ? q->geo_depth : q->attr_depth;
	const int msb = (type == VPCC_OCCUPANCY) ? q->occ_msb : (type == VPCC_GEOMETRY) ? q->geo_msb : q->attr_msb;
	/* the test model brings the samples to 8 or 10 bits, then to the depth told */
	const int middle = (depth <= 8) ? 8 : 10;
	const int planes = (type == VPCC_ATTRIBUTE) ? 3 : 1;
	const int bits = in->bits, shift = bits - middle, second = middle - depth;
	const uint32_t round = (shift > 0) ? 1u << (shift - 1) : 0, top = (1u << middle) - 1, last = (1u << depth) - 1;
	VpccPicture *out;
	int i;
	if (v->have >= v->want)
		return VPCC_OK;
	if ((planes == 3) && (in->chroma != 1) && (in->chroma != 3))
	{
		snprintf(s->message, 200, "Colours are read in 4:2:0 and 4:4:4 only");
		return VPCC_ERR_UNSUPPORTED;
	}
	if (!in->width || !in->height || ((uint64_t)in->width * in->height > VPCC_MAX_PIXELS) || ((planes == 3) && (in->chroma == 1) && ((in->width | in->height) & 1)))
		return VPCC_ERR_DAMAGED;
	out = &v->picture[v->have];
	out->width = in->width;
	out->height = in->height;
	out->full = (in->chroma == 3);
	for (i = 0; i < planes; i++)
	{
		const uint32_t w = (i && !out->full) ? in->width / 2 : in->width, h = (i && !out->full) ? in->height / 2 : in->height;
		const uint8_t *src = in->plane[i];
		uint16_t *dst;
		uint32_t x, y;
		dst = out->plane[i] = (uint16_t *)malloc((size_t)w * h * sizeof(uint16_t));
		if (!dst)
			return VPCC_ERR_MEMORY;
		for (y = 0; y < h; y++, src += in->stride[i])
		{
			for (x = 0; x < w; x++)
			{
				uint32_t p = (bits > 8) ? src[2 * x] | ((uint32_t)src[2 * x + 1] << 8) : src[x];
				if (shift > 0)
				{
					p = (p + round) >> shift;
					if (p > top)
						p = top;
				}
				if (second > 0)
				{
					if (msb)
						p >>= second;
					else if (p > last)
						p = last;
				}
				*dst++ = (uint16_t)p;
			}
		}
	}
	v->have++;
	return VPCC_OK;
}

int vpcc_video(const VpccStream *s, int type, int map, int aux, VpccPicture *picture, int want)
{
	int i, k;
	memset(picture, 0, (size_t)want * sizeof(*picture));
	for (i = 0; i < s->videos; i++)
	{
		VpccVideo *v = &s->video[i];
		if ((v->type != type) || (v->map != map) || (v->aux != aux) || (v->have < want))
			continue;
		for (k = 0; k < want; k++)
		{
			picture[k] = v->picture[k];
			memset(&v->picture[k], 0, sizeof(VpccPicture));
		}
		v->have = 0;
		return VPCC_OK;
	}
	snprintf(s->message, 200, "The video of the %s cannot be decoded", name_of(type));
	return VPCC_ERR_DAMAGED;
}
