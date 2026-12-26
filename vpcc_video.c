/*
 *  The videos of a V-PCC stream, decoded by libde265.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <libde265/de265.h>

#include "vpcc_internal.h"

void vpcc_picture_free(VpccPicture *picture)
{
	int i;
	for (i = 0; i < 3; i++)
	{
		free(picture->plane[i]);
		picture->plane[i] = NULL;
	}
}

static int keep(const VpccStream *s, int type, const struct de265_image *image, VpccPicture *out)
{
	const VpccSequence *q = &s->seq;
	const enum de265_chroma chroma = de265_get_chroma_format(image);
	const int depth = (type == VPCC_OCCUPANCY) ? q->occ_depth : (type == VPCC_GEOMETRY) ? q->geo_depth : q->attr_depth;
	const int msb = (type == VPCC_OCCUPANCY) ? q->occ_msb : (type == VPCC_GEOMETRY) ? q->geo_msb : q->attr_msb;
	/* the test model brings the samples to 8 or 10 bits, then to the depth told */
	const int middle = (depth <= 8) ? 8 : (depth <= 10) ? 10 : depth;
	const int planes = (type == VPCC_ATTRIBUTE) ? 3 : 1;
	int i;
	memset(out, 0, sizeof(*out));
	out->width = (uint32_t)de265_get_image_width(image, 0);
	out->height = (uint32_t)de265_get_image_height(image, 0);
	out->full = (chroma == de265_chroma_444);
	if (planes == 3 && (chroma != de265_chroma_444) && (chroma != de265_chroma_420))
	{
		snprintf(s->message, 200, "Colours are read in 4:2:0 and 4:4:4 only");
		return VPCC_ERR_UNSUPPORTED;
	}
	if (!out->width || !out->height || ((uint64_t)out->width * out->height > VPCC_MAX_PIXELS))
		return VPCC_ERR_DAMAGED;
	for (i = 0; i < planes; i++)
	{
		const uint32_t w = (uint32_t)de265_get_image_width(image, i), h = (uint32_t)de265_get_image_height(image, i);
		const int bits = de265_get_bits_per_pixel(image, i);
		const int shift = bits - middle, second = middle - depth;
		const uint32_t round = (shift > 0) ? 1u << (shift - 1) : 0, top = (1u << middle) - 1, last = (1u << depth) - 1;
		int stride;
		const uint8_t *src = de265_get_image_plane(image, i, &stride);
		uint16_t *dst;
		uint32_t x, y;
		if (!src || (i && ((w != (out->full ? out->width : out->width / 2)) || (h != (out->full ? out->height : out->height / 2)))))
			return VPCC_ERR_DAMAGED;
		dst = out->plane[i] = (uint16_t *)malloc((size_t)w * h * sizeof(uint16_t));
		if (!dst)
			return VPCC_ERR_MEMORY;
		for (y = 0; y < h; y++, src += stride)
		{
			for (x = 0; x < w; x++)
			{
				uint32_t v = (bits > 8) ? src[2 * x] | ((uint32_t)src[2 * x + 1] << 8) : src[x];
				if (shift > 0)
				{
					v = (v + round) >> shift;
					if (v > top)
						v = top;
				}
				if (second > 0)
				{
					if (msb)
						v >>= second;
					else if (v > last)
						v = last;
				}
				*dst++ = (uint16_t)v;
			}
		}
	}
	return VPCC_OK;
}

/* takes what is decoded; 1 once every picture wanted is there */
static int collect(const VpccStream *s, de265_decoder_context *dec, int type, VpccPicture *picture, int want, int *have, int *err)
{
	const struct de265_image *image;
	while (!*err && (*have < want) && ((image = de265_get_next_picture(dec)) != NULL))
	{
		*err = keep(s, type, image, &picture[*have]);
		(*have)++;
	}
	return *err || (*have == want);
}

static int run(const VpccStream *s, de265_decoder_context *dec, int type, VpccPicture *picture, int want, int *have, int *err)
{
	int more = 1;
	while (more)
	{
		const de265_error e = de265_decode(dec, &more);
		if (collect(s, dec, type, picture, want, have, err))
			return 1;
		if (e != DE265_OK)
			break;
	}
	return 0;
}

int vpcc_video(const VpccStream *s, int type, int map, int aux, VpccPicture *picture, int want)
{
	const char *name = (type == VPCC_OCCUPANCY) ? "occupancy" : (type == VPCC_GEOMETRY) ? "geometry" : "colours";
	de265_decoder_context *dec;
	int have = 0, err = VPCC_OK, done = 0, found = 0;
	uint32_t i;
	memset(picture, 0, (size_t)want * sizeof(*picture));
	if ((s->seq.codec_group == 0) || (s->seq.codec_group == 3))
	{
		snprintf(s->message, 200, "The videos of this file are in %s: only HEVC is read", s->seq.codec_group ? "VVC" : "AVC");
		return VPCC_ERR_UNSUPPORTED;
	}
	dec = de265_new_decoder();
	if (!dec)
		return VPCC_ERR_MEMORY;
	for (i = 0; (i < s->units) && !done; i++)
	{
		const VpccUnit *u = &s->unit[i];
		size_t pos = 0;
		if ((u->type != type) || (u->map != map) || (u->aux != aux) || u->part || ((type == VPCC_ATTRIBUTE) && (u->attr != s->seq.attr)))
			continue;
		found = 1;
		while ((pos + 4 <= u->size) && !done)
		{
			const uint8_t *d = u->data + pos;
			const uint32_t n = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
			pos += 4;
			if (!n || (n > u->size - pos) || (n > 0x7fffffff))
				break;
			if (n > 2)
			{
				if (de265_push_NAL(dec, u->data + pos, (int)n, 0, NULL) == DE265_ERROR_OUT_OF_MEMORY)
				{
					err = VPCC_ERR_MEMORY;
					done = 1;
				}
				else
					done = run(s, dec, type, picture, want, &have, &err);
			}
			pos += n;
		}
	}
	if (!done)
	{
		de265_flush_data(dec);
		run(s, dec, type, picture, want, &have, &err);
	}
	de265_free_decoder(dec);
	if (!err && (have < want))
		err = VPCC_ERR_DAMAGED;
	if (err)
	{
		if (!s->message[0])
			snprintf(s->message, 200, found ? "The video of the %s cannot be decoded" : "The video of the %s is missing", name);
		for (i = 0; i < (uint32_t)want; i++)
			vpcc_picture_free(&picture[i]);
	}
	return err;
}
