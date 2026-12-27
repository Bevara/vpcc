/*
 *  Decoder of V-PCC point clouds (ISO/IEC 23090-5): what the filter calls.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */
#ifndef VPCC_DECODE_H
#define VPCC_DECODE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum
{
	VPCC_OK = 0,
	VPCC_ERR_DAMAGED,
	VPCC_ERR_UNSUPPORTED,
	VPCC_ERR_MEMORY,
	VPCC_ERR_EMPTY
};

typedef struct
{
	uint32_t points;
	int colours;
	uint8_t *ply; /* a binary PLY file */
	size_t size;
	char message[200];
} VpccCloud;

/* 1 when the bytes may be a V-PCC sample stream */
int vpcc_probe(const uint8_t *data, size_t size);

/* The decoding of the first cloud of a stream. Its videos are decoded elsewhere:
   vpcc_open() finds them, vpcc_next() gives their access units, vpcc_picture()
   takes their pictures, and vpcc_finish() makes the cloud of them. The data stays
   where it is until vpcc_end(). */
typedef struct VpccJob VpccJob;

typedef struct
{
	uint32_t width, height;
	int chroma, depth; /* 0 to 3, 8 or 10 */
	const uint8_t *config; /* as in the box hvcC, the length of a NAL unit on 4 bytes */
	size_t config_size;
} VpccVideoInfo;

typedef struct
{
	const uint8_t *plane[3];
	uint32_t stride[3]; /* in bytes */
	uint32_t width, height;
	int chroma; /* 1 to 3 */
	int bits;	/* above 8, two bytes per sample, the lowest first */
} VpccDecoded;

VpccJob *vpcc_open(const uint8_t *data, size_t size, VpccCloud *cloud, int *err);
int vpcc_videos(const VpccJob *job);
void vpcc_video_info(const VpccJob *job, int video, VpccVideoInfo *info);
/* the next access unit of a video, 0 at its end */
int vpcc_next(VpccJob *job, int video, const uint8_t **data, size_t *size);
/* the pictures the video still lacks */
int vpcc_wanted(const VpccJob *job, int video);
/* the next picture of a video, in the order they are shown */
int vpcc_picture(VpccJob *job, int video, const VpccDecoded *decoded);
int vpcc_finish(VpccJob *job);
void vpcc_end(VpccJob *job);
void vpcc_free(VpccCloud *cloud);

#ifdef __cplusplus
}
#endif

#endif
