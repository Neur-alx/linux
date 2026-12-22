// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: PC Chen <pc.chen@mediatek.com>
 */

#include <linux/module.h>
#include <linux/slab.h>

#include "../vdec_drv_if.h"
#include "../mtk_vcodec_dec.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_vpu_if.h"
#include "../vdec_drv_base.h"

#define NAL_NON_IDR_SLICE			0x01
#define NAL_IDR_SLICE				0x05
#define NAL_H264_SEI				0x06
#define NAL_H264_SPS				0x07
#define NAL_H264_PPS				0x08
#define NAL_H264_AUD				0x09
#define NAL_H264_END_OF_SEQ			0x0a
#define NAL_H264_END_OF_STREAM			0x0b
#define NAL_H264_SUBSET_SPS			0x0f
#define NAL_TYPE(value)				((value) & 0x1F)

/* slice_type modulo 5 */
#define H264_SLICE_B				1
#define H264_SLICE_I				2
#define H264_SLICE_SI				4

#define BUF_PREDICTION_SZ			(32 * 1024)

/* the decoder reads the bitstream from a 16-byte aligned address */
#define H264_BS_ALIGN				16
/*
 * Room after a bitstream copied into a buffer of the driver's: the bitstream
 * reader (VLD) reads past the end of the NAL unit it is given. A slice copied
 * with 48 bytes left in its 64 KiB-rounded buffer made it fault on the first
 * byte of the next page (larb1 port 3, VLD) when that page was not mapped.
 */
#define H264_BS_TAIL				MTK_VDEC_BS_TAIL

#define MB_UNIT_LEN				16

/* motion vector size (bytes) for every macro block */
#define HW_MB_STORE_SZ				64

#define H264_MAX_FB_NUM				17
#define HDR_PARSING_BUF_SZ			1024

#define DEC_ERR_RET(ret)			((ret) >> 16)
#define H264_ERR_NOT_VALID			3

/**
 * struct h264_fb - h264 decode frame buffer information
 * @vdec_fb_va  : virtual address of struct vdec_fb
 * @y_fb_dma    : dma address of Y frame buffer (luma)
 * @c_fb_dma    : dma address of C frame buffer (chroma)
 * @poc         : picture order count of frame buffer
 * @reserved    : for 8 bytes alignment
 */
struct h264_fb {
	uint64_t vdec_fb_va;
	uint64_t y_fb_dma;
	uint64_t c_fb_dma;
	int32_t poc;
	uint32_t reserved;
};

/**
 * struct h264_ring_fb_list - ring frame buffer list
 * @fb_list   : frame buffer array
 * @read_idx  : read index
 * @write_idx : write index
 * @count     : buffer count in list
 * @reserved  : for 8 bytes alignment
 */
struct h264_ring_fb_list {
	struct h264_fb fb_list[H264_MAX_FB_NUM];
	unsigned int read_idx;
	unsigned int write_idx;
	unsigned int count;
	unsigned int reserved;
};

/**
 * struct vdec_h264_dec_info - decode information
 * @dpb_sz		: decoding picture buffer size
 * @resolution_changed  : resolution change happen
 * @realloc_mv_buf	: flag to notify driver to re-allocate mv buffer
 * @reserved		: for 8 bytes alignment
 * @bs_dma		: Input bit-stream buffer dma address
 * @y_fb_dma		: Y frame buffer dma address
 * @c_fb_dma		: C frame buffer dma address
 * @vdec_fb_va		: VDEC frame buffer struct virtual address
 */
struct vdec_h264_dec_info {
	uint32_t dpb_sz;
	uint32_t resolution_changed;
	uint32_t realloc_mv_buf;
	uint32_t reserved;
	uint64_t bs_dma;
	uint64_t y_fb_dma;
	uint64_t c_fb_dma;
	uint64_t vdec_fb_va;
};

/**
 * struct vdec_h264_vsi - shared memory for decode information exchange
 *                        between VPU and Host.
 *                        The memory is allocated by VPU then mapping to Host
 *                        in vpu_dec_init() and freed in vpu_dec_deinit()
 *                        by VPU.
 *                        AP-W/R : AP is writer/reader on this item
 *                        VPU-W/R: VPU is write/reader on this item
 * @hdr_buf      : Header parsing buffer (AP-W, VPU-R)
 * @pred_buf_dma : HW working prediction buffer dma address (AP-W, VPU-R)
 * @mv_buf_dma   : HW working motion vector buffer dma address (AP-W, VPU-R)
 * @list_free    : free frame buffer ring list (AP-W/R, VPU-W)
 * @list_disp    : display frame buffer ring list (AP-R, VPU-W)
 * @dec          : decode information (AP-R, VPU-W)
 * @pic          : picture information (AP-R, VPU-W)
 * @crop         : crop information (AP-R, VPU-W)
 */
struct vdec_h264_vsi {
	unsigned char hdr_buf[HDR_PARSING_BUF_SZ];
	uint64_t pred_buf_dma;
	uint64_t mv_buf_dma[H264_MAX_FB_NUM];
	struct h264_ring_fb_list list_free;
	struct h264_ring_fb_list list_disp;
	struct vdec_h264_dec_info dec;
	struct vdec_pic_info pic;
	struct v4l2_rect crop;
};

/**
 * struct vdec_h264_inst - h264 decoder instance
 * @num_nalu : how many nalus be decoded
 * @ctx      : point to mtk_vcodec_dec_ctx
 * @pred_buf : HW working prediction buffer
 * @mv_buf   : HW working motion vector buffer
 * @vpu      : VPU instance
 * @vsi      : VPU shared information
 * @bs_copy  : aligned copy of a NAL unit that is not aligned in the bitstream
 *	       buffer, or of the slices of a picture with other NAL units
 *	       between them
 * @need_key : skip pictures up to an IDR or I picture (after a flush)
 * @skip_b   : skip B pictures up to the next P or I picture (after an I
 *	       picture that ended a skip)
 */
struct vdec_h264_inst {
	unsigned int num_nalu;
	struct mtk_vcodec_dec_ctx *ctx;
	struct mtk_vcodec_mem pred_buf;
	struct mtk_vcodec_mem mv_buf[H264_MAX_FB_NUM];
	struct vdec_vpu_inst vpu;
	struct vdec_h264_vsi *vsi;
	struct mtk_vcodec_mem bs_copy;
	bool need_key;
	bool skip_b;
};

static unsigned int get_mv_buf_size(unsigned int width, unsigned int height)
{
	return HW_MB_STORE_SZ * (width/MB_UNIT_LEN) * (height/MB_UNIT_LEN);
}

static int allocate_prediction_buf(struct vdec_h264_inst *inst)
{
	int err = 0;

	inst->pred_buf.size = BUF_PREDICTION_SZ;
	err = mtk_vcodec_mem_alloc(inst->ctx, &inst->pred_buf);
	if (err) {
		mtk_vdec_err(inst->ctx, "failed to allocate ppl buf");
		return err;
	}

	inst->vsi->pred_buf_dma = inst->pred_buf.dma_addr;
	return 0;
}

static void free_prediction_buf(struct vdec_h264_inst *inst)
{
	struct mtk_vcodec_mem *mem = NULL;

	inst->vsi->pred_buf_dma = 0;
	mem = &inst->pred_buf;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);
}

static int alloc_mv_buf(struct vdec_h264_inst *inst, struct vdec_pic_info *pic)
{
	int i;
	int err;
	struct mtk_vcodec_mem *mem = NULL;
	unsigned int buf_sz = get_mv_buf_size(pic->buf_w, pic->buf_h);

	for (i = 0; i < H264_MAX_FB_NUM; i++) {
		mem = &inst->mv_buf[i];
		if (mem->va)
			mtk_vcodec_mem_free(inst->ctx, mem);
		mem->size = buf_sz;
		err = mtk_vcodec_mem_alloc(inst->ctx, mem);
		if (err) {
			mtk_vdec_err(inst->ctx, "failed to allocate mv buf");
			return err;
		}
		inst->vsi->mv_buf_dma[i] = mem->dma_addr;
	}

	return 0;
}

static void free_mv_buf(struct vdec_h264_inst *inst)
{
	int i;
	struct mtk_vcodec_mem *mem = NULL;

	for (i = 0; i < H264_MAX_FB_NUM; i++) {
		inst->vsi->mv_buf_dma[i] = 0;
		mem = &inst->mv_buf[i];
		if (mem->va)
			mtk_vcodec_mem_free(inst->ctx, mem);
	}
}

static int check_list_validity(struct vdec_h264_inst *inst, bool disp_list)
{
	struct h264_ring_fb_list *list;

	list = disp_list ? &inst->vsi->list_disp : &inst->vsi->list_free;

	if (list->count > H264_MAX_FB_NUM ||
	    list->read_idx >= H264_MAX_FB_NUM ||
	    list->write_idx >= H264_MAX_FB_NUM) {
		mtk_vdec_err(inst->ctx, "%s list err: cnt=%d r_idx=%d w_idx=%d",
			     disp_list ? "disp" : "free", list->count,
			     list->read_idx, list->write_idx);
		return -EINVAL;
	}

	return 0;
}

static void put_fb_to_free(struct vdec_h264_inst *inst, struct vdec_fb *fb)
{
	struct h264_ring_fb_list *list;

	if (fb) {
		if (check_list_validity(inst, false))
			return;

		list = &inst->vsi->list_free;
		if (list->count == H264_MAX_FB_NUM) {
			mtk_vdec_err(inst->ctx, "[FB] put fb free_list full");
			return;
		}

		mtk_vdec_debug(inst->ctx, "[FB] put fb into free_list @(%p, %llx)",
			       fb->base_y.va, (u64)fb->base_y.dma_addr);

		list->fb_list[list->write_idx].vdec_fb_va = (u64)(uintptr_t)fb;
		list->write_idx = (list->write_idx == H264_MAX_FB_NUM - 1) ?
				  0 : list->write_idx + 1;
		list->count++;
	}
}

static void get_pic_info(struct vdec_h264_inst *inst,
			 struct vdec_pic_info *pic)
{
	*pic = inst->vsi->pic;
	mtk_vdec_debug(inst->ctx, "pic(%d, %d), buf(%d, %d)",
		       pic->pic_w, pic->pic_h, pic->buf_w, pic->buf_h);
	mtk_vdec_debug(inst->ctx, "fb size: Y(%d), C(%d)", pic->fb_sz[0], pic->fb_sz[1]);
}

static void get_crop_info(struct vdec_h264_inst *inst, struct v4l2_rect *cr)
{
	cr->left = inst->vsi->crop.left;
	cr->top = inst->vsi->crop.top;
	cr->width = inst->vsi->crop.width;
	cr->height = inst->vsi->crop.height;

	mtk_vdec_debug(inst->ctx, "l=%d, t=%d, w=%d, h=%d", cr->left, cr->top,
		       cr->width, cr->height);
}

static void get_dpb_size(struct vdec_h264_inst *inst, unsigned int *dpb_sz)
{
	*dpb_sz = inst->vsi->dec.dpb_sz;
	mtk_vdec_debug(inst->ctx, "sz=%d", *dpb_sz);
}

static int vdec_h264_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_h264_inst *inst = NULL;
	int err;

	inst = kzalloc_obj(*inst);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;

	inst->vpu.id = IPI_VDEC_H264;
	inst->vpu.ctx = ctx;

	err = vpu_dec_init(&inst->vpu);
	if (err) {
		mtk_vdec_err(ctx, "vdec_h264 init err=%d", err);
		goto error_free_inst;
	}

	inst->vsi = (struct vdec_h264_vsi *)inst->vpu.vsi;
	inst->need_key = true;
	err = allocate_prediction_buf(inst);
	if (err)
		goto error_deinit;

	mtk_vdec_debug(ctx, "H264 Instance >> %p", inst);

	ctx->drv_handle = inst;
	return 0;

error_deinit:
	vpu_dec_deinit(&inst->vpu);

error_free_inst:
	kfree(inst);
	return err;
}

static void vdec_h264_deinit(void *h_vdec)
{
	struct vdec_h264_inst *inst = (struct vdec_h264_inst *)h_vdec;

	vpu_dec_deinit(&inst->vpu);
	free_prediction_buf(inst);
	free_mv_buf(inst);
	if (inst->bs_copy.va)
		mtk_vcodec_mem_free(inst->ctx, &inst->bs_copy);

	kfree(inst);
}

/**
 * struct h264_nal - one NAL unit of an Annex B byte stream
 * @start : offset of its three byte start code prefix
 * @end   : offset just past its last byte (trailing zero bytes excluded)
 * @hdr   : its first byte (forbidden_zero_bit, nal_ref_idc, nal_unit_type)
 */
struct h264_nal {
	size_t start;
	size_t end;
	u8 hdr;
};

/*
 * Find the next NAL unit at or after *pos in buf and advance *pos past it.
 * Emulation prevention guarantees that 00 00 00, 00 00 01 and 00 00 02 never
 * occur inside a NAL unit, and its last byte is never 0, so a NAL unit ends
 * where the next start code prefix or trailing zero bytes begin.
 */
static bool vdec_h264_next_nal(const u8 *buf, size_t size, size_t *pos,
			       struct h264_nal *nal)
{
	size_t i = *pos;

	for (; i + 3 < size; i++) {
		if (!buf[i] && !buf[i + 1] && buf[i + 2] == 1)
			break;
	}
	if (i + 3 >= size) {
		*pos = size;
		return false;
	}

	nal->start = i;
	nal->hdr = buf[i + 3];
	for (i += 4; i + 2 < size; i++) {
		if (!buf[i] && !buf[i + 1] && buf[i + 2] <= 1)
			break;
	}
	if (i + 2 >= size)
		i = size;
	while (i > nal->start + 4 && !buf[i - 1])
		i--;
	nal->end = i;
	*pos = i;

	return true;
}

static int vdec_h264_reserve_copy(struct vdec_h264_inst *inst, size_t size)
{
	struct mtk_vcodec_mem *mem = &inst->bs_copy;

	if (mem->size >= size + H264_BS_TAIL)
		return 0;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);
	mem->size = ALIGN(size + H264_BS_TAIL, SZ_64K);
	if (mtk_vcodec_mem_alloc(inst->ctx, mem)) {
		mem->size = 0;
		return -ENOMEM;
	}

	return 0;
}

/*
 * Pass one NAL unit, or the slices of one picture, to the firmware: it reads
 * the bitstream from bs_dma and is told the size and the first byte of the
 * (first) NAL unit. It parses SPS and PPS itself, the PPS from hdr_buf.
 *
 * The decoder behaves as if it started reading the bitstream at bs_dma rounded
 * down to 16 bytes and decoded from the first start code found there, which
 * can be the one of an earlier NAL unit. When only zero bytes (the leading
 * zero of a four byte start code, trailing zero bytes) lie between that
 * address and the NAL unit, the bitstream is passed from there. Otherwise the
 * NAL unit is copied to the start of a buffer of its own.
 */
static int vdec_h264_decode_nal(struct vdec_h264_inst *inst,
				struct mtk_vcodec_mem *bs, size_t start,
				size_t end, u8 hdr, struct vdec_fb *fb,
				bool *res_chg)
{
	struct vdec_vpu_inst *vpu = &inst->vpu;
	unsigned int nal_type = NAL_TYPE(hdr);
	unsigned int data[2];
	size_t lead;
	int err;

	if (nal_type == NAL_H264_PPS) {
		/* the PPS without its start code */
		if (end - start - 3 > HDR_PARSING_BUF_SZ)
			return -EILSEQ;
		memcpy(inst->vsi->hdr_buf, bs->va + start + 3, end - start - 3);
	}

	lead = (bs->dma_addr + start) & (H264_BS_ALIGN - 1);
	if (lead && nal_type != NAL_H264_PPS && start >= lead &&
	    !memchr_inv(bs->va + start - lead, 0, lead)) {
		start -= lead;
		lead = 0;
	}

	data[0] = end - start;
	data[1] = hdr;
	if (nal_type == NAL_H264_PPS)
		data[0] -= 3;

	if (lead) {
		err = vdec_h264_reserve_copy(inst, end - start);
		if (err)
			return err;
		memcpy(inst->bs_copy.va, bs->va + start, end - start);
		inst->vsi->dec.bs_dma = (u64)inst->bs_copy.dma_addr;
	} else {
		inst->vsi->dec.bs_dma = (u64)bs->dma_addr + start;
	}
	inst->vsi->dec.y_fb_dma = fb ? (u64)fb->base_y.dma_addr : 0;
	inst->vsi->dec.c_fb_dma = fb ? (u64)fb->base_c.dma_addr : 0;
	inst->vsi->dec.vdec_fb_va = (u64)(uintptr_t)fb;

	inst->num_nalu++;
	mtk_vdec_debug(inst->ctx, "+ NALU[%d] type %d, %u bytes at %zu%s",
		       inst->num_nalu, nal_type, data[0], start,
		       lead ? " (copied)" : "");

	err = vpu_dec_start(vpu, data, 2);
	if (err) {
		if (err > 0 && (DEC_ERR_RET(err) == H264_ERR_NOT_VALID)) {
			mtk_vdec_err(inst->ctx, "- error bitstream - err = %d -", err);
			err = -EIO;
		}
		return err;
	}

	*res_chg = inst->vsi->dec.resolution_changed;
	if (*res_chg) {
		struct vdec_pic_info pic;

		mtk_vdec_debug(inst->ctx, "- resolution changed -");
		get_pic_info(inst, &pic);

		if (inst->vsi->dec.realloc_mv_buf) {
			err = alloc_mv_buf(inst, &pic);
			if (err)
				return err;
		}
	}

	if (nal_type == NAL_NON_IDR_SLICE || nal_type == NAL_IDR_SLICE) {
		/* wait decoder done interrupt */
		err = mtk_vcodec_wait_for_done_ctx(inst->ctx,
						   MTK_INST_IRQ_RECEIVED,
						   WAIT_INTR_TIMEOUT_MS, 0);
		if (err)
			return err;

		vpu_dec_end(vpu);
	}

	return 0;
}

static bool vdec_h264_is_slice(unsigned int nal_type)
{
	return nal_type == NAL_NON_IDR_SLICE || nal_type == NAL_IDR_SLICE;
}

/*
 * NAL unit types that begin a new access unit when they follow the slices of
 * a picture (H.264 7.4.1.2.3). A slice begins one when it is the first slice
 * of a picture. Prefix NAL units (14) are left out: in SVC streams one comes
 * before every slice of the base layer.
 */
static bool vdec_h264_starts_au(unsigned int nal_type)
{
	return (nal_type >= NAL_H264_SEI && nal_type <= NAL_H264_AUD) ||
	       (nal_type >= NAL_H264_SUBSET_SPS && nal_type <= 18);
}

/*
 * Is the slice NAL unit at nal the first slice of a picture? Its
 * first_mb_in_slice, the first ue(v) of the slice header, is 0 if the first
 * bit after the NAL unit header is set.
 */
static bool vdec_h264_first_slice(const u8 *buf, const struct h264_nal *nal)
{
	return nal->end > nal->start + 4 && (buf[nal->start + 4] & 0x80);
}

/*
 * The slice_type of a slice, from the NAL unit (at its header byte) of len
 * bytes, or -1 if it cannot be read.
 */
static int vdec_h264_slice_type(const u8 *nal, size_t len)
{
	unsigned int avail = 0, zeros = 0, i, k;
	u64 bits = 0;
	int val = -1;

	/* the start of the RBSP, without emulation prevention bytes */
	for (i = 1; i < len && avail < 64; i++) {
		if (zeros >= 2 && nal[i] == 3) {
			zeros = 0;
			continue;
		}
		zeros = nal[i] ? 0 : zeros + 1;
		bits |= (u64)nal[i] << (56 - avail);
		avail += 8;
	}

	/* first_mb_in_slice, then slice_type, both ue(v) */
	for (k = 0; k < 2; k++) {
		unsigned int n;

		if (!bits)
			return -1;
		n = 2 * (64 - fls64(bits)) + 1;
		if (n > avail)
			return -1;
		val = (bits >> (64 - n)) - 1;
		bits <<= n;
		avail -= n;
	}

	return val;
}

/*
 * After a flush (a drain, a seek or a resolution change) the firmware has no
 * reference frames, and a picture that needs one makes it time out after a
 * second. Enough timeouts leave it unable to decode anything until the next
 * reboot. Pictures are therefore skipped up to a point decoding can resume
 * from: an IDR picture, or an I picture. After an I picture, B pictures are
 * also skipped up to the next P or I picture, as in an open GOP the B pictures
 * that follow it can refer to pictures from before it.
 */
static bool vdec_h264_want_picture(struct vdec_h264_inst *inst, const u8 *buf,
				   const struct h264_nal *slice)
{
	int type;

	if (NAL_TYPE(slice->hdr) == NAL_IDR_SLICE) {
		inst->need_key = false;
		inst->skip_b = false;
		return true;
	}
	if (!inst->need_key && !inst->skip_b)
		return true;

	type = vdec_h264_slice_type(buf + slice->start + 3,
				    slice->end - slice->start - 3);
	if (type < 0)
		return !inst->need_key;
	type %= 5;

	if (inst->need_key) {
		if (type != H264_SLICE_I && type != H264_SLICE_SI)
			return false;
		inst->need_key = false;
		inst->skip_b = true;
		return true;
	}
	if (type == H264_SLICE_B)
		return false;
	inst->skip_b = false;

	return true;
}

/*
 * Copy the slices of a picture between start and end, without the other NAL
 * units among them, to bs_copy.
 */
static int vdec_h264_gather_slices(struct vdec_h264_inst *inst,
				   struct mtk_vcodec_mem *bs, size_t start,
				   size_t end, size_t *size)
{
	struct h264_nal nal;
	size_t pos = start;
	int err;

	err = vdec_h264_reserve_copy(inst, end - start);
	if (err)
		return err;

	*size = 0;
	while (vdec_h264_next_nal(bs->va, end, &pos, &nal)) {
		if (!vdec_h264_is_slice(NAL_TYPE(nal.hdr)))
			continue;
		memcpy(inst->bs_copy.va + *size, bs->va + nal.start,
		       nal.end - nal.start);
		*size += nal.end - nal.start;
	}

	return 0;
}

/*
 * A buffer holds one access unit (V4L2_PIX_FMT_H264): any SPS, PPS, SEI and
 * other NAL units, then the slices of one picture. The firmware handles one
 * NAL unit per call, or the slices of one picture together, and is told only
 * the type of the first one, so the buffer is passed on in those pieces: each
 * SPS and PPS on its own, then all the slices. NAL units that carry nothing
 * the decoder needs (SEI, access unit delimiters, end of sequence, filler,
 * extensions) are skipped, also when they sit between the slices.
 *
 * Only the slices write into fb. When fb is NULL (looking for the stream
 * header) the slices are not decoded. After a resolution change the rest of
 * the buffer is left alone, as the caller passes it again once the new frame
 * buffers are there. A second picture in the buffer is dropped.
 *
 * Ryan Brue's tree for the Fire HD 10 (suez) handled access units on this
 * firmware first, and in this way: "media: mediatek: vcodec: Decode H.264
 * access units on MT8173" in github.com/ryanabx/linux.
 */
static int vdec_h264_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
			    struct vdec_fb *fb, bool *res_chg)
{
	struct vdec_h264_inst *inst = (struct vdec_h264_inst *)h_vdec;
	bool have_nal = false, in_pic = false, gaps = false, gap = false;
	bool fb_given = false, tail = false;
	struct h264_nal nal, pic = { };
	size_t pos = 0;
	int err = 0;

	*res_chg = false;

	/* bs NULL means flush decoder */
	if (!bs) {
		inst->need_key = true;
		return vpu_dec_reset(&inst->vpu);
	}

	/* the NAL units up to the end of the slices of the first picture */
	for (;;) {
		bool more = vdec_h264_next_nal(bs->va, bs->size, &pos, &nal);
		unsigned int nal_type = more ? NAL_TYPE(nal.hdr) : 0;

		have_nal |= more;
		if (in_pic) {
			if (!more)
				break;
			if (vdec_h264_starts_au(nal_type) ||
			    nal_type == NAL_H264_END_OF_SEQ ||
			    nal_type == NAL_H264_END_OF_STREAM ||
			    (vdec_h264_is_slice(nal_type) &&
			     vdec_h264_first_slice(bs->va, &nal))) {
				tail = true;
				break;
			}
			if (vdec_h264_is_slice(nal_type)) {
				gaps |= gap;
				pic.end = nal.end;
			} else {
				gap = true;
			}
			continue;
		}

		if (!more)
			break;

		if (vdec_h264_is_slice(nal_type)) {
			if (!fb)
				break;
			pic = nal;
			in_pic = true;
			continue;
		}

		if (nal_type != NAL_H264_SPS && nal_type != NAL_H264_PPS)
			continue;

		err = vdec_h264_decode_nal(inst, bs, nal.start, nal.end,
					   nal.hdr, NULL, res_chg);
		if (err)
			goto err_free_fb_out;
		if (*res_chg)
			break;
	}

	if (in_pic && vdec_h264_want_picture(inst, bs->va, &pic)) {
		fb_given = true;
		if (gaps) {
			struct mtk_vcodec_mem copy;
			size_t size;

			err = vdec_h264_gather_slices(inst, bs, pic.start,
						      pic.end, &size);
			if (err)
				goto err_free_fb_out;
			copy = inst->bs_copy;
			err = vdec_h264_decode_nal(inst, &copy, 0, size,
						   pic.hdr, fb, res_chg);
		} else {
			err = vdec_h264_decode_nal(inst, bs, pic.start, pic.end,
						   pic.hdr, fb, res_chg);
		}
		if (err)
			goto err_free_fb_out;
	} else if (in_pic) {
		mtk_vdec_debug(inst->ctx, "picture skipped, waiting for a keyframe");
	}

	/* anything after the picture that belongs to another access unit */
	if (tail) {
		do {
			unsigned int nal_type = NAL_TYPE(nal.hdr);

			if (vdec_h264_is_slice(nal_type) ||
			    vdec_h264_starts_au(nal_type)) {
				dev_warn_ratelimited(&inst->ctx->dev->plat_dev->dev,
						     "[MTK_VCODEC][%d]: NAL unit type %u after the picture: more than one access unit in a buffer, the rest is dropped\n",
						     inst->ctx->id, nal_type);
				break;
			}
		} while (vdec_h264_next_nal(bs->va, bs->size, &pos, &nal));
	}

	if (!have_nal) {
		mtk_vdec_err(inst->ctx, "no NAL unit in %zu bytes", bs->size);
		err = -EINVAL;
		goto err_free_fb_out;
	}

	/* the firmware has not seen fb, so it has to be handed back here */
	if (!fb_given)
		put_fb_to_free(inst, fb);

	return 0;

err_free_fb_out:
	put_fb_to_free(inst, fb);
	mtk_vdec_err(inst->ctx, "\n - NALU[%d] err=%d -\n", inst->num_nalu, err);
	return err;
}

static void vdec_h264_get_fb(struct vdec_h264_inst *inst,
			     struct h264_ring_fb_list *list,
			     bool disp_list, struct vdec_fb **out_fb)
{
	struct vdec_fb *fb;

	if (check_list_validity(inst, disp_list))
		return;

	if (list->count == 0) {
		mtk_vdec_debug(inst->ctx, "[FB] there is no %s fb", disp_list ? "disp" : "free");
		*out_fb = NULL;
		return;
	}

	fb = (struct vdec_fb *)
		(uintptr_t)list->fb_list[list->read_idx].vdec_fb_va;
	fb->status |= (disp_list ? FB_ST_DISPLAY : FB_ST_FREE);

	*out_fb = fb;
	mtk_vdec_debug(inst->ctx, "[FB] get %s fb st=%d poc=%d %llx",
		       disp_list ? "disp" : "free",
		       fb->status, list->fb_list[list->read_idx].poc,
		       list->fb_list[list->read_idx].vdec_fb_va);

	list->read_idx = (list->read_idx == H264_MAX_FB_NUM - 1) ?
			 0 : list->read_idx + 1;
	list->count--;
}

static int vdec_h264_get_param(void *h_vdec, enum vdec_get_param_type type,
			       void *out)
{
	struct vdec_h264_inst *inst = (struct vdec_h264_inst *)h_vdec;

	switch (type) {
	case GET_PARAM_DISP_FRAME_BUFFER:
		vdec_h264_get_fb(inst, &inst->vsi->list_disp, true, out);
		break;

	case GET_PARAM_FREE_FRAME_BUFFER:
		vdec_h264_get_fb(inst, &inst->vsi->list_free, false, out);
		break;

	case GET_PARAM_PIC_INFO:
		get_pic_info(inst, out);
		break;

	case GET_PARAM_DPB_SIZE:
		get_dpb_size(inst, out);
		break;

	case GET_PARAM_CROP_INFO:
		get_crop_info(inst, out);
		break;

	default:
		mtk_vdec_err(inst->ctx, "invalid get parameter type=%d", type);
		return -EINVAL;
	}

	return 0;
}

const struct vdec_common_if vdec_h264_if = {
	.init		= vdec_h264_init,
	.decode		= vdec_h264_decode,
	.get_param	= vdec_h264_get_param,
	.deinit		= vdec_h264_deinit,
};
