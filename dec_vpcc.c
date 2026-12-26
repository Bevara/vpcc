/*
 *			GPAC - Multimedia Framework C SDK
 *
 *  This file is part of GPAC / V-PCC point cloud decoder filter
 *
 *  Point clouds of MPEG V-PCC (ISO/IEC 23090-5). What leaves is a file, in PLY,
 *  that a viewer of 3D models draws: mesh3d, as a picture or as a scene. A
 *  sequence gives its first cloud.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include <gpac/filters.h>
#include <gpac/constants.h>
#include <string.h>

#include "vpcc_guard.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#else
#define EMSCRIPTEN_KEEPALIVE
#endif

typedef struct
{
	GF_FilterPid *ipid, *opid;
	Bool done;
} GF_VPCCDecCtx;

static GF_Err vpccdec_configure_pid(GF_Filter *filter, GF_FilterPid *pid, Bool is_remove)
{
	GF_VPCCDecCtx *ctx = (GF_VPCCDecCtx *)gf_filter_get_udta(filter);
	if (is_remove)
	{
		if (ctx->opid)
		{
			gf_filter_pid_remove(ctx->opid);
			ctx->opid = NULL;
		}
		ctx->ipid = NULL;
		return GF_OK;
	}
	if (!gf_filter_pid_check_caps(pid))
		return GF_NOT_SUPPORTED;
	ctx->ipid = pid;
	/* the whole file in one packet */
	gf_filter_pid_set_framing_mode(pid, GF_TRUE);
	return GF_OK;
}

static Bool vpccdec_process_event(GF_Filter *filter, const GF_FilterEvent *evt)
{
	/* what draws the PLY file seeks in it, not in this one */
	return GF_FALSE;
}

static GF_Err vpccdec_process(GF_Filter *filter)
{
	GF_VPCCDecCtx *ctx = (GF_VPCCDecCtx *)gf_filter_get_udta(filter);
	GF_FilterPacket *pck, *dst;
	VpccCloud cloud;
	const u8 *data;
	u8 *output;
	u32 size;
	int res;

	if (ctx->done)
		return GF_EOS;
	pck = gf_filter_pid_get_packet(ctx->ipid);
	if (!pck)
	{
		if (gf_filter_pid_is_eos(ctx->ipid))
		{
			ctx->done = GF_TRUE;
			return GF_EOS;
		}
		return GF_OK;
	}
	data = gf_filter_pck_get_data(pck, &size);
	if (!data)
	{
		gf_filter_pid_drop_packet(ctx->ipid);
		return GF_IO_ERR;
	}
	ctx->done = GF_TRUE;
	res = vpcc_decode_guarded(data, size, &cloud);
	gf_filter_pid_drop_packet(ctx->ipid);
	if (res)
	{
		GF_Err e = (res == VPCC_ERR_MEMORY) ? GF_OUT_OF_MEM : (res == VPCC_ERR_UNSUPPORTED) ? GF_NOT_SUPPORTED : GF_NON_COMPLIANT_BITSTREAM;
		GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[VPCCDec] %s\n", cloud.message[0] ? cloud.message : (res == VPCC_ERR_MEMORY) ? "Out of memory" : (res == VPCC_ERR_EMPTY) ? "No point in this file" : "Damaged file"));
		vpcc_free(&cloud);
		/* no output pid yet: without this, the session waits for one */
		gf_filter_setup_failure(filter, e);
		return e;
	}
	if (cloud.message[0])
		GF_LOG(GF_LOG_WARNING, GF_LOG_CODEC, ("[VPCCDec] %s\n", cloud.message));
	GF_LOG(GF_LOG_INFO, GF_LOG_CODEC, ("[VPCCDec] %u points%s\n", (u32)cloud.points, cloud.colours ? " in colour" : ""));

	ctx->opid = gf_filter_pid_new(filter);
	if (ctx->opid)
	{
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STREAM_TYPE, &PROP_UINT(GF_STREAM_FILE));
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_FILE_EXT, &PROP_STRING("ply"));
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_MIME, &PROP_STRING("model/ply"));
	}
	dst = (ctx->opid && (cloud.size < 0xFFFFFFFF)) ? gf_filter_pck_new_alloc(ctx->opid, (u32)cloud.size, &output) : NULL;
	if (!dst)
	{
		vpcc_free(&cloud);
		return GF_OUT_OF_MEM;
	}
	memcpy(output, cloud.ply, cloud.size);
	vpcc_free(&cloud);
	gf_filter_pck_set_framing(dst, GF_TRUE, GF_TRUE);
	gf_filter_pck_set_sap(dst, GF_FILTER_SAP_1);
	gf_filter_pck_send(dst);
	gf_filter_pid_set_eos(ctx->opid);
	return GF_EOS;
}

static const char *vpccdec_probe_data(const u8 *data, u32 size, GF_FilterProbeScore *score)
{
	if (!vpcc_probe(data, size))
		return NULL;
	*score = GF_FPROBE_MAYBE_SUPPORTED;
	return "application/x-vpcc";
}

static const GF_FilterCapability VPCCDecCaps[] =
	{
		CAP_UINT(GF_CAPS_INPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_FILE),
		CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_FILE_EXT, "vpcc"),
		CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_MIME, "application/x-vpcc"),
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_FILE),
};

GF_FilterRegister VPCCDecoderRegister = {
	.name = "vpccdec",
	GF_FS_SET_DESCRIPTION("V-PCC point cloud decoder")
		GF_FS_SET_HELP("This filter decodes point clouds compressed with MPEG V-PCC (ISO/IEC 23090-5) into PLY files, that a viewer of 3D models draws. A sequence gives its first cloud.")
			.private_size = sizeof(GF_VPCCDecCtx),
	/* a filter that turns a file into another one is only taken in the middle of a
	   chain with this flag: from the network to a scene of the compositor, say */
	.flags = GF_FS_REG_HIDE_WEIGHT,
	SETCAPS(VPCCDecCaps),
	.configure_pid = vpccdec_configure_pid,
	.process = vpccdec_process,
	.process_event = vpccdec_process_event,
	.probe_data = vpccdec_probe_data,
};

const GF_FilterRegister *EMSCRIPTEN_KEEPALIVE vpccdec_register(GF_FilterSession *session)
{
	return &VPCCDecoderRegister;
}
#include "filter_register.h"
__attribute__((constructor))
void register_vpccdec(void) {
    gf_filter_auto_register("vpccdec", vpccdec_register);
}
