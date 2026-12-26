/*
 *  Decoder of V-PCC point clouds: from the stream to a PLY file.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vpcc_internal.h"

static uint8_t to_8(double v)
{
	v = round(v * 255.0);
	return (uint8_t)((v < 0) ? 0 : (v > 255) ? 255 : v);
}

static double chroma(uint16_t c)
{
	const double v = (c - 32768.0) / 65535.0;
	return (v < -0.5) ? -0.5 : (v > 0.5) ? 0.5 : v;
}

static void put32(uint8_t *out, float v)
{
	uint32_t bits;
	memcpy(&bits, &v, 4);
	out[0] = (uint8_t)bits;
	out[1] = (uint8_t)(bits >> 8);
	out[2] = (uint8_t)(bits >> 16);
	out[3] = (uint8_t)(bits >> 24);
}

static int write_ply(const VpccPoints *p, int colours, int rgb, VpccCloud *cloud)
{
	char head[300];
	const int n = snprintf(head, sizeof(head), "ply\nformat binary_little_endian 1.0\nelement vertex %u\nproperty float x\nproperty float y\nproperty float z\n%send_header\n", p->count,
						   colours ? "property uchar red\nproperty uchar green\nproperty uchar blue\n" : "");
	const size_t each = colours ? 15 : 12;
	uint8_t *out;
	uint32_t i;
	int k;
	cloud->size = (size_t)n + p->count * each;
	cloud->ply = out = (uint8_t *)malloc(cloud->size);
	if (!out)
		return VPCC_ERR_MEMORY;
	memcpy(out, head, (size_t)n);
	out += n;
	for (i = 0; i < p->count; i++, out += each)
	{
		const uint16_t *c = p->colour + 3 * (size_t)i;
		for (k = 0; k < 3; k++)
			put32(out + 4 * k, (float)p->pos[3 * (size_t)i + k]);
		if (!colours)
			continue;
		if (rgb)
		{
			for (k = 0; k < 3; k++)
				out[12 + k] = (uint8_t)c[k];
		}
		else
		{
			/* BT.709 */
			const double y = c[0] / 65535.0, u = chroma(c[1]), v = chroma(c[2]);
			out[12] = to_8(y + 1.57480 * v);
			out[13] = to_8(y - 0.18733 * u - 0.46813 * v);
			out[14] = to_8(y + 1.85563 * u);
		}
	}
	cloud->points = p->count;
	cloud->colours = colours;
	return VPCC_OK;
}

static int copy_points(const VpccPoints *from, VpccPoints *to)
{
	const size_t n = from->count;
	memset(to, 0, sizeof(*to));
	to->pos = (int32_t *)malloc(n * 12);
	to->colour = (uint16_t *)malloc(n * 6);
	if (!to->pos || !to->colour)
		return 0;
	memcpy(to->pos, from->pos, n * 12);
	memcpy(to->colour, from->colour, n * 6);
	to->count = from->count;
	return 1;
}

int vpcc_decode(const uint8_t *data, size_t size, VpccCloud *cloud)
{
	VpccStream s;
	VpccPoints points, before;
	int colours = 0, rgb = 0, err;
	memset(cloud, 0, sizeof(*cloud));
	memset(&s, 0, sizeof(s));
	memset(&points, 0, sizeof(points));
	memset(&before, 0, sizeof(before));
	s.message = cloud->message;
	err = vpcc_parse(data, size, &s);
	if (!err)
		err = vpcc_reconstruct(&s, &points, &colours, &rgb);
	if (!err && !points.count)
		err = VPCC_ERR_EMPTY;
	if (!err && s.post.smooth && (s.seq.reconstruction == 1))
	{
		if (colours && !copy_points(&points, &before))
			err = VPCC_ERR_MEMORY;
		if (!err)
			err = vpcc_smooth_geometry(&points, &s.post);
		if (!err && colours)
			err = vpcc_recolour(&before, &points, rgb);
	}
	if (!err && colours && s.post.colour && s.seq.reconstruction)
		err = vpcc_smooth_colour(&points, &s.post, s.seq.geo_depth3d);
	if (!err)
		err = write_ply(&points, colours, rgb, cloud);
	vpcc_points_free(&points);
	vpcc_points_free(&before);
	vpcc_close(&s);
	return err;
}

void vpcc_free(VpccCloud *cloud)
{
	free(cloud->ply);
	cloud->ply = NULL;
	cloud->size = 0;
}
