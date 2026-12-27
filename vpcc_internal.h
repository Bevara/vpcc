/*
 *  Decoder of V-PCC point clouds: what its files share.
 *
 *  The reconstruction follows the test model of MPEG (TMC2), whose notice is
 *  in LICENCE.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */
#ifndef VPCC_INTERNAL_H
#define VPCC_INTERNAL_H

#include "vpcc_decode.h"

#define VPCC_MAX_MAPS 16
#define VPCC_MAX_TILES 256
#define VPCC_MAX_PIXELS (36u << 20) /* the largest picture of HEVC */
#define VPCC_MAX_POINTS (32u << 20)

/* the units of the V3C stream that carry video */
enum
{
	VPCC_OCCUPANCY = 2,
	VPCC_GEOMETRY = 3,
	VPCC_ATTRIBUTE = 4
};

typedef struct
{
	const uint8_t *data;
	size_t size;
	uint8_t type, map, aux, attr, part;
} VpccUnit;

typedef struct
{
	int id;
	uint32_t width, height;
	int maps, streams; /* one video stream per map */
	uint8_t absolute[VPCC_MAX_MAPS];
	int aux;
	int occ_codec, occ_threshold, occ_depth, occ_msb;
	int geo_codec, geo_aux_codec, geo_depth, geo_msb, geo_depth3d;
	int attr; /* index of the colours among the attributes, -1 without */
	int attr_codec, attr_aux_codec, attr_depth, attr_msb, attr_absolute;
	int codec_group, reconstruction;
} VpccSequence;

typedef struct
{
	uint8_t interpolate, filling, min_depth, neighbour;
} VpccPlrMode;

typedef struct
{
	uint32_t u0, v0, su, sv; /* in blocks */
	uint32_t pixels_u, pixels_v;
	int32_t u1, v1, d1;
	uint32_t lod_x, lod_y;
	uint8_t normal, tangent, bitangent, mode, plane45, orientation;
	uint8_t plr;	 /* the mode of the patch, */
	uint8_t *plr_map; /* or of each block */
} VpccPatch;

typedef struct
{
	uint32_t u0, v0, su, sv;
	int32_t offset[3];
	uint32_t points;
} VpccRawPatch;

typedef struct
{
	uint32_t u0, v0, count;
	uint32_t patches, *index;
} VpccEomPatch;

typedef struct
{
	uint32_t x, y, w, h; /* in the atlas */
	uint32_t aux_y;
	int coded;
	int size_quantizer_x, size_quantizer_y;
	VpccPatch *patch;
	uint32_t patches, patch_room;
	VpccRawPatch *raw;
	uint32_t raws, raw_room;
	VpccEomPatch *eom;
	uint32_t eoms, eom_room;
} VpccTile;

typedef struct
{
	int smooth, grid, threshold;
	int synthesis, passes, filter, log2_threshold;
	int colour, colour_grid;
	double colour_threshold, colour_variation, colour_difference;
} VpccPost;

typedef struct
{
	VpccSequence seq;
	VpccUnit *unit;
	uint32_t units, unit_room;
	/* from the parameter sets of the first frame */
	int block; /* log2 of the size of a block */
	int size_quantized, interleaved, raw, eom, eom_bits, aux, plr, precedence;
	int remove_duplicates, thickness;
	VpccPlrMode plr_mode[16];
	int plr_modes;
	VpccTile *tile;
	uint32_t tiles;
	VpccPost post;
	char *message;
	struct VpccVideo *video;
	int videos;
} VpccStream;

int vpcc_parse(const uint8_t *data, size_t size, VpccStream *s);
void vpcc_close(VpccStream *s);

/* A decoded picture, 8 bits or more per sample, chroma halved unless full */
typedef struct
{
	uint16_t *plane[3];
	uint32_t width, height;
	int full;
} VpccPicture;

/* A video of the stream, that another filter decodes, and its first pictures,
   their samples brought to the bit depth the sequence gives. */
typedef struct VpccVideo
{
	int type, map, aux;
	int want, have;
	VpccPicture picture[2];
	uint32_t unit; /* where the reading is: a unit, and a place in it */
	size_t pos;
	uint32_t width, height;
	int chroma, depth;
	uint8_t *config;
	size_t config_size;
} VpccVideo;

/* the list of the videos the first cloud needs */
int vpcc_videos_find(VpccStream *s);
void vpcc_videos_free(VpccStream *s);
int vpcc_video_next(const VpccStream *s, VpccVideo *v, const uint8_t **data, size_t *size);
int vpcc_video_put(const VpccStream *s, VpccVideo *v, const VpccDecoded *in);
/* takes the pictures of a decoded video */
int vpcc_video(const VpccStream *s, int type, int map, int aux, VpccPicture *picture, int want);
void vpcc_picture_free(VpccPicture *picture);

typedef struct
{
	int32_t *pos;	  /* x y z */
	uint16_t *colour; /* 16 bits per component */
	uint8_t *edge;	  /* 1 on the border of a patch, 3 once moved */
	uint32_t *patch;
	uint16_t *tile;
	uint32_t count, room;
} VpccPoints;

int vpcc_reconstruct(const VpccStream *s, VpccPoints *points, int *colours, int *rgb);
int vpcc_point_add(VpccPoints *points, const int32_t *pos);
void vpcc_points_free(VpccPoints *points);

/* The neighbours of a point, in a tree */
typedef struct VpccTree VpccTree;
VpccTree *vpcc_tree_new(const int32_t *pos, uint32_t count);
void vpcc_tree_free(VpccTree *tree);
uint32_t vpcc_tree_search(const VpccTree *tree, const int32_t *point, uint32_t want, uint32_t *index, double *dist);

/* What removes the seams between the patches */
int vpcc_smooth_geometry(VpccPoints *points, const VpccPost *post);
int vpcc_smooth_colour(VpccPoints *points, const VpccPost *post, int depth3d);
int vpcc_recolour(const VpccPoints *source, VpccPoints *target, int lossless);

/* Occupancy synthesis: the occupancy of each patch, its border filtered */
typedef struct
{
	uint8_t *occupied; /* with a margin of border pixels around */
	int32_t *depth;
	int32_t width, height, border;
	/* what the neighbours need of it */
	int32_t *edge;
	uint32_t edges, edge_room;
	int32_t low[3], high[3];
} VpccLocal;

int vpcc_synthesis(const VpccStream *s, const VpccTile *tile, const uint32_t *block, const uint8_t *occupied, const VpccPicture *geometry, int precision, VpccLocal *local);
void vpcc_synthesis_free(VpccLocal *local, uint32_t count);

/* where a pixel of a patch lies in its tile; 0 when outside */
int vpcc_canvas(const VpccPatch *p, int block, uint32_t w, uint32_t h, uint32_t u, uint32_t v, uint32_t *x, uint32_t *y);
void vpcc_place(const VpccPatch *p, uint32_t u, uint32_t v, int32_t depth, int32_t *pos);

#endif
