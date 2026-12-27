/*
 *			GPAC - Multimedia Framework C SDK
 *
 *  This file is part of GPAC / V-PCC point cloud decoder filter
 *
 *  Point clouds of MPEG V-PCC (ISO/IEC 23090-5). What leaves is a file, in PLY,
 *  that a viewer of 3D models draws: mesh3d, as a picture or as a scene. A
 *  sequence gives its first cloud.
 *
 *  A V-PCC stream is a few videos and the way to fold them into a cloud. The
 *  videos are not decoded here:
 *
 *      file -> vpccdec -> cloud, as a PLY file
 *               ^   :
 *      libde265 |   :  (access units, by memory)
 *            <- vpccvideos
 *
 *  A filter cannot be fed by its own outputs, so there are two: vpccdec reads the
 *  file, and loads vpccvideos, a source without input that sends the videos. The
 *  decoders of HEVC come between them, one for each video.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include <gpac/filters.h>
#include <gpac/constants.h>
#include <string.h>

#include "vpcc_decode.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#else
#define EMSCRIPTEN_KEEPALIVE
#endif

/* on the pid of a video: its place in the list, from 1 */
#define PID_VIDEO GF_4CC('V', 'P', 'V', 'D')
/* asks the decoder for the pictures as they are coded */
#define PID_NATIVE GF_4CC('N', 'A', 'T', 'V')

/* pictures that a decoder may hold before it gives the first */
#define MAX_WAITING 20
#define MAX_VIDEOS 8

typedef struct
{
	GF_FilterPid *coded;   /* output of vpccvideos */
	GF_FilterPid *decoded; /* input of vpccdec */
	u32 sent;
	Bool ended;			   /* nothing more is sent */
	Bool finished;		   /* nothing more comes back */
} Video;

typedef struct
{
	GF_FilterPid *ipid, *opid;
	GF_Filter *videos_filter;
	GF_FilterPacket *pck; /* the file, held while its videos are sent */
	VpccJob *job;
	VpccCloud cloud;
	Video video[MAX_VIDEOS];
	u32 videos;
	int err;
	Bool done;
} GF_VPCCDecCtx;

typedef struct
{
	GF_VPCCDecCtx *dec;
	GF_Filter *dec_filter;
} GF_VPCCVideosCtx;

/* ------------------------------------------------------------ what goes out */

static void vpccvideos_open(GF_Filter *filter, GF_VPCCDecCtx *dec)
{
	for (dec->videos = 0; dec->videos < (u32)vpcc_videos(dec->job); dec->videos++)
	{
		VpccVideoInfo info;
		GF_FilterPid *pid = gf_filter_pid_new(filter);
		vpcc_video_info(dec->job, (int)dec->videos, &info);
		dec->video[dec->videos].coded = pid;
		gf_filter_pid_set_property(pid, GF_PROP_PID_STREAM_TYPE, &PROP_UINT(GF_STREAM_VISUAL));
		gf_filter_pid_set_property(pid, GF_PROP_PID_CODECID, &PROP_UINT(GF_CODECID_HEVC));
		gf_filter_pid_set_property(pid, GF_PROP_PID_TIMESCALE, &PROP_UINT(30));
		gf_filter_pid_set_property(pid, GF_PROP_PID_WIDTH, &PROP_UINT(info.width));
		gf_filter_pid_set_property(pid, GF_PROP_PID_HEIGHT, &PROP_UINT(info.height));
		gf_filter_pid_set_property(pid, GF_PROP_PID_DECODER_CONFIG, &PROP_DATA((u8 *)info.config, (u32)info.config_size));
		gf_filter_pid_set_property(pid, GF_PROP_PID_ID, &PROP_UINT(dec->videos + 1));
		gf_filter_pid_set_property(pid, PID_VIDEO, &PROP_UINT(dec->videos + 1));
		gf_filter_pid_set_property(pid, PID_NATIVE, &PROP_UINT(1));
	}
}

static GF_Err vpccvideos_process(GF_Filter *filter)
{
	GF_VPCCVideosCtx *ctx = (GF_VPCCVideosCtx *)gf_filter_get_udta(filter);
	GF_VPCCDecCtx *dec = ctx->dec;
	u32 i;
	/* called again by vpccdec */
	if (!dec || !dec->job)
		return GF_EOS;
	if (!dec->videos && !dec->done)
		vpccvideos_open(filter, dec);
	for (i = 0; i < dec->videos; i++)
	{
		Video *v = &dec->video[i];
		while (!v->ended)
		{
			const int wanted = dec->done ? 0 : vpcc_wanted(dec->job, (int)i);
			const u8 *data;
			size_t size;
			u8 *output;
			GF_FilterPacket *dst;
			GF_Err e;
			if ((wanted <= 0) || !vpcc_next(dec->job, (int)i, &data, &size))
			{
				v->ended = GF_TRUE;
				gf_filter_pid_set_eos(v->coded);
				break;
			}
			dst = gf_filter_pck_new_alloc(v->coded, (u32)size, &output);
			if (!dst)
			{
				dec->err = VPCC_ERR_MEMORY;
				gf_filter_post_process_task(ctx->dec_filter);
				return GF_OUT_OF_MEM;
			}
			memcpy(output, data, size);
			gf_filter_pck_set_cts(dst, v->sent);
			gf_filter_pck_set_dts(dst, v->sent);
			gf_filter_pck_set_duration(dst, 1);
			gf_filter_pck_set_framing(dst, GF_TRUE, GF_TRUE);
			gf_filter_pck_set_sap(dst, v->sent ? GF_FILTER_SAP_NONE : GF_FILTER_SAP_1);
			v->sent++;
			/* pending: the decoder is not there yet, the session keeps the packet */
			e = gf_filter_pck_send(dst);
			if (e && (e != GF_PENDING_PACKET))
				return e;
			/* the first pictures only: the others are sent if they do not come */
			if (v->sent % MAX_WAITING == 0)
				break;
		}
	}
	return GF_EOS;
}

static void vpccvideos_finalize(GF_Filter *filter)
{
	GF_VPCCDecCtx *dec = ((GF_VPCCVideosCtx *)gf_filter_get_udta(filter))->dec;
	if (dec)
		dec->videos_filter = NULL;
}

/* ---------------------------------------------------------- what comes back */

static int vpccdec_picture(GF_VPCCDecCtx *ctx, u32 i, const u8 *data, u32 size)
{
	GF_FilterPid *pid = ctx->video[i].decoded;
	const GF_PropertyValue *p;
	VpccDecoded in;
	u32 height;
	memset(&in, 0, sizeof(in));
	p = gf_filter_pid_get_property(pid, GF_PROP_PID_PIXFMT);
	switch (p ? p->value.uint : 0)
	{
	case GF_PIXEL_YUV: in.chroma = 1; in.bits = 8; break;
	case GF_PIXEL_YUV_10: in.chroma = 1; in.bits = 10; break;
	case GF_PIXEL_YUV422: in.chroma = 2; in.bits = 8; break;
	case GF_PIXEL_YUV422_10: in.chroma = 2; in.bits = 10; break;
	case GF_PIXEL_YUV444: in.chroma = 3; in.bits = 8; break;
	case GF_PIXEL_YUV444_10: in.chroma = 3; in.bits = 10; break;
	default: return VPCC_ERR_UNSUPPORTED;
	}
	p = gf_filter_pid_get_property(pid, GF_PROP_PID_WIDTH);
	in.width = p ? p->value.uint : 0;
	p = gf_filter_pid_get_property(pid, GF_PROP_PID_HEIGHT);
	in.height = p ? p->value.uint : 0;
	p = gf_filter_pid_get_property(pid, GF_PROP_PID_STRIDE);
	in.stride[0] = p ? p->value.uint : in.width * (in.bits > 8 ? 2 : 1);
	p = gf_filter_pid_get_property(pid, GF_PROP_PID_STRIDE_UV);
	in.stride[1] = in.stride[2] = p ? p->value.uint : (in.chroma == 3) ? in.stride[0] : in.stride[0] / 2;
	height = (in.chroma == 1) ? in.height / 2 : in.height;
	if ((in.stride[0] < in.width * (in.bits > 8 ? 2 : 1)) || ((u64)in.stride[0] * in.height + 2 * (u64)in.stride[1] * height > size))
		return VPCC_ERR_DAMAGED;
	in.plane[0] = data;
	in.plane[1] = data + (size_t)in.stride[0] * in.height;
	in.plane[2] = in.plane[1] + (size_t)in.stride[1] * height;
	return vpcc_picture(ctx->job, (int)i, &in);
}

/* 1 once every picture is there */
static Bool vpccdec_collect(GF_VPCCDecCtx *ctx)
{
	Bool all = ctx->videos ? GF_TRUE : GF_FALSE;
	u32 i;
	for (i = 0; (i < ctx->videos) && !ctx->err; i++)
	{
		Video *v = &ctx->video[i];
		GF_FilterPacket *pck;
		while (v->decoded && !ctx->err && (pck = gf_filter_pid_get_packet(v->decoded)))
		{
			u32 size;
			const u8 *data = gf_filter_pck_get_data(pck, &size);
			if (data && (vpcc_wanted(ctx->job, (int)i) > 0))
				ctx->err = vpccdec_picture(ctx, i, data, size);
			gf_filter_pid_drop_packet(v->decoded);
		}
		if (vpcc_wanted(ctx->job, (int)i) <= 0)
			continue;
		all = GF_FALSE;
		if (v->finished || (v->ended && v->decoded && gf_filter_pid_is_eos(v->decoded)))
		{
			if (!ctx->cloud.message[0])
				strcpy(ctx->cloud.message, "A video of this file cannot be decoded");
			ctx->err = VPCC_ERR_DAMAGED;
		}
	}
	return all;
}

/* ------------------------------------------------------------------ filters */

static GF_Err vpccdec_load_videos(GF_Filter *filter, GF_VPCCDecCtx *ctx)
{
	GF_Err e = GF_OK;
	GF_VPCCVideosCtx *videos;
	if (ctx->videos_filter)
		return GF_OK;
	/* RSID: its pids only go to a filter that asks for them, this one */
	ctx->videos_filter = gf_filter_connect_source(filter, "vpccvideos:RSID", NULL, GF_FALSE, &e);
	if (!ctx->videos_filter)
		return e ? e : GF_FILTER_NOT_FOUND;
	videos = (GF_VPCCVideosCtx *)gf_filter_get_udta(ctx->videos_filter);
	videos->dec = ctx;
	videos->dec_filter = filter;
	return gf_filter_set_source(filter, ctx->videos_filter, NULL);
}

static GF_Err vpccdec_configure_pid(GF_Filter *filter, GF_FilterPid *pid, Bool is_remove)
{
	GF_VPCCDecCtx *ctx = (GF_VPCCDecCtx *)gf_filter_get_udta(filter);
	const GF_PropertyValue *p;
	u32 i;
	if (is_remove)
	{
		for (i = 0; i < ctx->videos; i++)
		{
			if (ctx->video[i].decoded != pid)
				continue;
			ctx->video[i].decoded = NULL;
			ctx->video[i].finished = GF_TRUE;
			return GF_OK;
		}
		if (pid != ctx->ipid)
			return GF_OK;
		if (ctx->opid)
			gf_filter_pid_remove(ctx->opid);
		ctx->opid = NULL;
		ctx->ipid = NULL;
		return GF_OK;
	}
	if (!gf_filter_pid_check_caps(pid))
		return GF_NOT_SUPPORTED;

	/* the pictures of a video */
	p = gf_filter_pid_get_property(pid, PID_VIDEO);
	if (p)
	{
		if (!p->value.uint || (p->value.uint > ctx->videos))
			return GF_NOT_SUPPORTED;
		ctx->video[p->value.uint - 1].decoded = pid;
		gf_filter_pid_set_framing_mode(pid, GF_TRUE);
		return GF_OK;
	}
	p = gf_filter_pid_get_property(pid, GF_PROP_PID_STREAM_TYPE);
	if (!p || (p->value.uint != GF_STREAM_FILE))
		return GF_NOT_SUPPORTED;
	if (ctx->ipid && (ctx->ipid != pid))
		return GF_REQUIRES_NEW_INSTANCE;
	ctx->ipid = pid;
	/* the whole file in one packet */
	gf_filter_pid_set_framing_mode(pid, GF_TRUE);
	return vpccdec_load_videos(filter, ctx);
}

static Bool vpccdec_process_event(GF_Filter *filter, const GF_FilterEvent *evt)
{
	/* what draws the PLY file seeks in it, not in this one */
	return GF_FALSE;
}

/* The videos stop, and the file goes. */
static void vpccdec_close(GF_VPCCDecCtx *ctx)
{
	ctx->done = GF_TRUE;
	if (ctx->videos_filter)
		gf_filter_post_process_task(ctx->videos_filter);
	if (ctx->pck)
		gf_filter_pid_drop_packet(ctx->ipid);
	ctx->pck = NULL;
}

static GF_Err vpccdec_fail(GF_Filter *filter, GF_VPCCDecCtx *ctx)
{
	const int res = ctx->err;
	GF_Err e = (res == VPCC_ERR_MEMORY) ? GF_OUT_OF_MEM : (res == VPCC_ERR_UNSUPPORTED) ? GF_NOT_SUPPORTED : GF_NON_COMPLIANT_BITSTREAM;
	GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[VPCCDec] %s\n", ctx->cloud.message[0] ? ctx->cloud.message : (res == VPCC_ERR_MEMORY) ? "Out of memory" : (res == VPCC_ERR_EMPTY) ? "No point in this file" : "Damaged file"));
	vpccdec_close(ctx);
	/* no output pid yet: without this, the session waits for one */
	gf_filter_setup_failure(filter, e);
	return e;
}

static GF_Err vpccdec_process(GF_Filter *filter)
{
	GF_VPCCDecCtx *ctx = (GF_VPCCDecCtx *)gf_filter_get_udta(filter);
	GF_FilterPacket *dst;
	const u8 *data;
	u8 *output;
	u32 size, i;

	if (ctx->done)
	{
		for (i = 0; i < ctx->videos; i++)
			while (ctx->video[i].decoded && gf_filter_pid_get_packet(ctx->video[i].decoded))
				gf_filter_pid_drop_packet(ctx->video[i].decoded);
		return GF_EOS;
	}
	if (!ctx->ipid)
		return GF_OK;
	if (!ctx->job)
	{
		ctx->pck = gf_filter_pid_get_packet(ctx->ipid);
		if (!ctx->pck)
		{
			if (!gf_filter_pid_is_eos(ctx->ipid))
				return GF_OK;
			ctx->err = VPCC_ERR_DAMAGED;
			return vpccdec_fail(filter, ctx);
		}
		data = gf_filter_pck_get_data(ctx->pck, &size);
		if (!data)
			ctx->err = VPCC_ERR_DAMAGED;
		else
			ctx->job = vpcc_open(data, size, &ctx->cloud, &ctx->err);
		if (ctx->err)
			return vpccdec_fail(filter, ctx);
	}
	if (!vpccdec_collect(ctx))
	{
		if (ctx->err)
			return vpccdec_fail(filter, ctx);
		if (ctx->videos_filter)
			gf_filter_post_process_task(ctx->videos_filter);
		return GF_OK;
	}
	if (!ctx->err)
		ctx->err = vpcc_finish(ctx->job);
	if (ctx->err)
		return vpccdec_fail(filter, ctx);
	if (ctx->cloud.message[0])
		GF_LOG(GF_LOG_WARNING, GF_LOG_CODEC, ("[VPCCDec] %s\n", ctx->cloud.message));
	GF_LOG(GF_LOG_INFO, GF_LOG_CODEC, ("[VPCCDec] %u points%s\n", (u32)ctx->cloud.points, ctx->cloud.colours ? " in colour" : ""));
	vpccdec_close(ctx);

	ctx->opid = gf_filter_pid_new(filter);
	if (ctx->opid)
	{
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STREAM_TYPE, &PROP_UINT(GF_STREAM_FILE));
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_FILE_EXT, &PROP_STRING("ply"));
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_MIME, &PROP_STRING("model/ply"));
	}
	dst = (ctx->opid && (ctx->cloud.size < 0xFFFFFFFF)) ? gf_filter_pck_new_alloc(ctx->opid, (u32)ctx->cloud.size, &output) : NULL;
	if (!dst)
	{
		vpcc_free(&ctx->cloud);
		return GF_OUT_OF_MEM;
	}
	memcpy(output, ctx->cloud.ply, ctx->cloud.size);
	vpcc_free(&ctx->cloud);
	gf_filter_pck_set_framing(dst, GF_TRUE, GF_TRUE);
	gf_filter_pck_set_sap(dst, GF_FILTER_SAP_1);
	gf_filter_pck_send(dst);
	gf_filter_pid_set_eos(ctx->opid);
	return GF_EOS;
}

static GF_Err vpccdec_initialize(GF_Filter *filter)
{
	/* the file, and its videos once decoded */
	gf_filter_set_max_extra_input_pids(filter, MAX_VIDEOS);
	return GF_OK;
}

static void vpccdec_finalize(GF_Filter *filter)
{
	GF_VPCCDecCtx *ctx = (GF_VPCCDecCtx *)gf_filter_get_udta(filter);
	if (ctx->videos_filter)
		((GF_VPCCVideosCtx *)gf_filter_get_udta(ctx->videos_filter))->dec = NULL;
	vpcc_end(ctx->job);
	vpcc_free(&ctx->cloud);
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
		{0},
		/* the decoded videos: only once the filter is there, so that no other
		 * video is ever sent through it */
		CAP_UINT(GF_CAPS_INPUT_LOADED_FILTER, GF_PROP_PID_STREAM_TYPE, GF_STREAM_VISUAL),
		CAP_UINT(GF_CAPS_INPUT_LOADED_FILTER, GF_PROP_PID_CODECID, GF_CODECID_RAW),
};

static const GF_FilterCapability VPCCVideosCaps[] =
	{
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_VISUAL),
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_CODECID, GF_CODECID_HEVC),
};

GF_FilterRegister VPCCVideosRegister = {
	.name = "vpccvideos",
	GF_FS_SET_DESCRIPTION("Videos of a V-PCC point cloud")
		GF_FS_SET_HELP("This filter is loaded by vpccdec, and sends the videos of a V-PCC stream to the decoder of HEVC.")
			.flags = GF_FS_REG_EXPLICIT_ONLY,
	.private_size = sizeof(GF_VPCCVideosCtx),
	SETCAPS(VPCCVideosCaps),
	.process = vpccvideos_process,
	.finalize = vpccvideos_finalize,
};

GF_FilterRegister VPCCDecoderRegister = {
	.name = "vpccdec",
	GF_FS_SET_DESCRIPTION("V-PCC point cloud decoder")
		GF_FS_SET_HELP("This filter decodes point clouds compressed with MPEG V-PCC (ISO/IEC 23090-5) into PLY files, that a viewer of 3D models draws. A sequence gives its first cloud. Its videos are decoded by a filter for HEVC.")
			.private_size = sizeof(GF_VPCCDecCtx),
	/* a filter that turns a file into another one is only taken in the middle of a
	   chain with this flag: from the network to a scene of the compositor, say */
	.flags = GF_FS_REG_HIDE_WEIGHT,
	SETCAPS(VPCCDecCaps),
	.initialize = vpccdec_initialize,
	.finalize = vpccdec_finalize,
	.configure_pid = vpccdec_configure_pid,
	.process = vpccdec_process,
	.process_event = vpccdec_process_event,
	.probe_data = vpccdec_probe_data,
};

const GF_FilterRegister *EMSCRIPTEN_KEEPALIVE vpccdec_register(GF_FilterSession *session)
{
	return &VPCCDecoderRegister;
}

const GF_FilterRegister *EMSCRIPTEN_KEEPALIVE vpccvideos_register(GF_FilterSession *session)
{
	return &VPCCVideosRegister;
}
#include "filter_register.h"
__attribute__((constructor))
void register_vpccdec(void) {
    gf_filter_auto_register("vpccdec", vpccdec_register);
    gf_filter_auto_register("vpccvideos", vpccvideos_register);
}
