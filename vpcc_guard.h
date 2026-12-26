/*
 *  Decoder of V-PCC point clouds, exceptions of the HEVC decoder caught.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */
#ifndef VPCC_GUARD_H
#define VPCC_GUARD_H

#include "vpcc_decode.h"

#ifdef __cplusplus
extern "C"
#endif
int vpcc_decode_guarded(const uint8_t *data, size_t size, VpccCloud *cloud);

#endif
