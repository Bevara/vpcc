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
/* the first cloud of the stream */
int vpcc_decode(const uint8_t *data, size_t size, VpccCloud *cloud);
void vpcc_free(VpccCloud *cloud);

#ifdef __cplusplus
}
#endif

#endif
