/*
 *  What the HEVC decoder may throw, for lack of memory or on a damaged stream,
 *  stops here: the player goes on.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */
#include <stdio.h>
#include <string.h>

#include "vpcc_guard.h"

extern "C" int vpcc_decode_guarded(const uint8_t *data, size_t size, VpccCloud *cloud)
{
	memset(cloud, 0, sizeof(*cloud));
	try
	{
		return vpcc_decode(data, size, cloud);
	}
	catch (...)
	{
		cloud->ply = NULL;
		cloud->size = 0;
		snprintf(cloud->message, sizeof(cloud->message), "Not enough memory, or a damaged video");
		return VPCC_ERR_MEMORY;
	}
}
