// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8173 CAMSV camera capture unit
 *
 * CAMSV takes the pixel stream of one seninf mux, cuts it with its own timing
 * generator (TG) and writes it to memory through the IMGO_SV DMA, with no
 * image processing. Each unit is a subdevice (sink pad from seninf, source
 * pad to memory) with its own video capture node.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "mtk_camsv_regs.h"

#define CAMSV_DRV_NAME			"mtk-camsv-mt8173"

#define CAMSV_PAD_SINK			0
#define CAMSV_PAD_SOURCE		1
#define CAMSV_NUM_PADS			2

/* seninf port@5 (mux 3) feeds camsv0, port@6 (mux 4) feeds camsv1 */
#define CAMSV_SENINF_FIRST_PORT		5
#define CAMSV_NUM_UNITS			2

#define CAMSV_MIN_WIDTH			80U
#define CAMSV_MIN_HEIGHT		60U
/* STRIDE [13:0] holds at most 16380 bytes for 16-bit samples, GRAB_LIN end is 13 bits */
#define CAMSV_MAX_WIDTH			8190U
#define CAMSV_MAX_HEIGHT		8190U
#define CAMSV_DEF_WIDTH			2048U
#define CAMSV_DEF_HEIGHT		1536U

#define CAMSV_RESET_TIMEOUT_US		1000
#define CAMSV_STOP_TIMEOUT_MS		250

/* Interrupts closer than this count as back to back; this many is a storm */
#define CAMSV_IRQ_STORM_GAP_NS		(50 * NSEC_PER_USEC)
#define CAMSV_IRQ_STORM_COUNT		16

#define CAMSV_INT_ERRORS		(CAMSV_INT_TG_ERR | CAMSV_INT_TG_GBERR | \
					 CAMSV_INT_TG_DROP | CAMSV_INT_IMGO_ERR | \
					 CAMSV_INT_IMGO_OVERR | CAMSV_INT_IMGO_DROP)
/*
 * Stock enables VS1, SOF1 and PASS1_DON only (0x481). The errors are enabled
 * too: whether the status latches a disabled cause is not known.
 */
#define CAMSV_INT_ENABLED		(CAMSV_INT_VS1 | CAMSV_INT_TG_SOF1 | \
					 CAMSV_INT_PASS1_DON | CAMSV_INT_ERRORS)
#define CAMSV_INT_HANDLED		CAMSV_INT_ENABLED

static const char * const camsv_clk_names[] = {
	"cam_sv", "cam_smi", "sen_tg", "sen_cam",
};

struct camsv_format {
	u32 fourcc;
	u32 code;
	u8 bpp;
	u8 tg_fmt;
	u8 pak_mode;
	u8 bytes_per_pixel;
};

/*
 * PAK_SEL bypasses the packer and writes one sample per 16-bit word, the 10
 * bits at [13:4] (colour bars verify it): a 14-bit sample whose low 4 bits are
 * zero. CAMSV does not process the samples, so the Bayer order (which a
 * sensor flip changes) only names the data.
 */
#define CAMSV_RAW10_UNPACKED(_order)					\
	{								\
		.fourcc = V4L2_PIX_FMT_S##_order##14,			\
		.code = MEDIA_BUS_FMT_S##_order##10_1X10,		\
		.bpp = 10,						\
		.tg_fmt = CAMSV_FMT_SEL_TG_FMT_RAW10,			\
		.pak_mode = CAMSV_PAK_MODE_RAW10,			\
		.bytes_per_pixel = 2,					\
	}

static const struct camsv_format camsv_formats[] = {
	CAMSV_RAW10_UNPACKED(GRBG),
	CAMSV_RAW10_UNPACKED(RGGB),
	CAMSV_RAW10_UNPACKED(BGGR),
	CAMSV_RAW10_UNPACKED(GBRG),
};

struct camsv_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t addr;
};

struct camsv_stats {
	u32 frames;
	u32 dropped;
	u32 lost_done;
	u32 spurious;
	u32 tg_err;
	u32 tg_gberr;
	u32 tg_drop;
	u32 imgo_err;
	u32 imgo_overr;
	u32 imgo_drop;
	/* Every handled interrupt, and the INT_STATUS bits seen since start */
	u32 irqs;
	u32 status_seen;
	u32 last_status;
};

/*
 * One per registration with seninf. Freed by the video device release, which
 * may come after the unit or seninf was unbound if the node is still open.
 */
struct camsv_video {
	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	/* Serialises the video node ioctls and the vb2 queue */
	struct mutex lock;
	struct mtk_camsv *cam;
};

struct mtk_camsv {
	/* Held by probe and by each registration of the subdevice */
	struct kref ref;
	struct device *dev;
	void __iomem *base;
	void __iomem *dma;
	struct clk_bulk_data clks[ARRAY_SIZE(camsv_clk_names)];
	int irq;
	unsigned int id;

	struct v4l2_subdev sd;
	struct media_pad pads[CAMSV_NUM_PADS];

	struct camsv_video *video;
	struct v4l2_pix_format_mplane pix;
	const struct camsv_format *fmt;
	struct media_pad *source_pad;

	/* Protects everything below; taken by the interrupt handler */
	spinlock_t irqlock;
	struct list_head queued;
	/* Buffer the DMA is writing during the current frame */
	struct camsv_buffer *cur;
	/* Buffer in IMGO_BASE_ADDR, latched by the hardware at the next SOF */
	struct camsv_buffer *next;
	bool streaming;
	bool stopping;
	bool frame_err;
	/* The interrupt was disabled by the storm guard */
	bool irq_storm;
	unsigned int irq_burst;
	u64 irq_last_ns;
	u32 sequence;
	struct camsv_stats stats;
	struct completion frame_done;

	struct dentry *debugfs;
};

static inline struct mtk_camsv *sd_to_camsv(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mtk_camsv, sd);
}

static inline struct camsv_video *vdev_to_video(struct video_device *vdev)
{
	return container_of(vdev, struct camsv_video, vdev);
}

static inline struct camsv_video *queue_to_video(struct vb2_queue *q)
{
	return container_of(q, struct camsv_video, queue);
}

static inline struct camsv_buffer *to_camsv_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct camsv_buffer, vb);
}

static const struct camsv_format *camsv_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(camsv_formats); i++)
		if (camsv_formats[i].fourcc == fourcc)
			return &camsv_formats[i];

	return NULL;
}

static const struct camsv_format *camsv_find_code(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(camsv_formats); i++)
		if (camsv_formats[i].code == code)
			return &camsv_formats[i];

	return NULL;
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

static u32 camsv_read(struct mtk_camsv *cam, u32 reg)
{
	return readl(cam->base + reg);
}

static void camsv_write(struct mtk_camsv *cam, u32 reg, u32 val)
{
	writel(val, cam->base + reg);
}

static void camsv_update(struct mtk_camsv *cam, u32 reg, u32 clear, u32 set)
{
	camsv_write(cam, reg, (camsv_read(cam, reg) & ~clear) | set);
}

static void camsv_dma_write(struct mtk_camsv *cam, u32 reg, u32 val)
{
	writel(val, cam->dma + reg);
}

static void camsv_hw_reset(struct mtk_camsv *cam)
{
	u32 val;
	int ret;

	/*
	 * Stock order: IMGO reset trigger, release, unit reset,
	 * release. Stock means to wait for IMGO_RST_ST but its poll is a
	 * no-op; wait for it here, bounded.
	 */
	camsv_write(cam, CAMSV_SW_CTL, CAMSV_SW_CTL_IMGO_RST_TRIG);
	ret = readl_poll_timeout(cam->base + CAMSV_SW_CTL, val,
				 val & CAMSV_SW_CTL_IMGO_RST_ST, 10,
				 CAMSV_RESET_TIMEOUT_US);
	if (ret)
		dev_warn_once(cam->dev, "IMGO reset not acknowledged\n");
	camsv_write(cam, CAMSV_SW_CTL, 0);
	camsv_write(cam, CAMSV_SW_CTL, CAMSV_SW_CTL_SW_RST);
	camsv_write(cam, CAMSV_SW_CTL, 0);
}

/*
 * The DMA registers of the second unit sit in the page of the first, and
 * whether a unit's reset reaches the other's DMA is unknown. Stock resets
 * the units only while none is running; do the same.
 */
static DEFINE_MUTEX(camsv_units_lock);
static unsigned long camsv_units_active;

static void camsv_hw_claim(struct mtk_camsv *cam)
{
	mutex_lock(&camsv_units_lock);
	if (!(camsv_units_active & ~BIT(cam->id)))
		camsv_hw_reset(cam);
	camsv_units_active |= BIT(cam->id);
	mutex_unlock(&camsv_units_lock);
}

static void camsv_hw_release(struct mtk_camsv *cam)
{
	mutex_lock(&camsv_units_lock);
	camsv_units_active &= ~BIT(cam->id);
	if (!camsv_units_active)
		camsv_hw_reset(cam);
	mutex_unlock(&camsv_units_lock);
}

static void camsv_hw_configure(struct mtk_camsv *cam, bool two_pixel)
{
	const struct camsv_format *fmt = cam->fmt;
	u32 width = cam->pix.width;
	u32 height = cam->pix.height;
	u32 bpl = cam->pix.plane_fmt[0].bytesperline;

	camsv_hw_claim(cam);

	/*
	 * In stock order, with the PAK_SEL (unpacked) module set.
	 * Two-pixel mode changes PAK DBL_MODE, the FMT_SEL bus size and
	 * TG DBL_DATA_BUS, nothing else.
	 */
	camsv_write(cam, CAMSV_INT_EN, CAMSV_INT_ENABLED);
	camsv_update(cam, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_SINGLE_MODE, 0);
	camsv_write(cam, CAMSV_MODULE_EN,
		    CAMSV_MODULE_EN_DB_EN | CAMSV_MODULE_EN_IMGO_EN |
		    CAMSV_MODULE_EN_PAK_SEL | CAMSV_MODULE_EN_PAK_EN |
		    CAMSV_MODULE_EN_TG_EN);
	camsv_write(cam, CAMSV_CLK_EN,
		    CAMSV_CLK_EN_DMA_DP | CAMSV_CLK_EN_PAK_DP |
		    CAMSV_CLK_EN_TG_DP);
	camsv_update(cam, CAMSV_PAK, CAMSV_PAK_MODE | CAMSV_PAK_DBL_MODE,
		     FIELD_PREP(CAMSV_PAK_MODE, fmt->pak_mode) |
		     (two_pixel ? CAMSV_PAK_DBL_MODE : 0));
	camsv_update(cam, CAMSV_FMT_SEL,
		     CAMSV_FMT_SEL_IMGO_BUS | CAMSV_FMT_SEL_IN_CLASS |
		     CAMSV_FMT_SEL_TG_FMT,
		     FIELD_PREP(CAMSV_FMT_SEL_IMGO_BUS, two_pixel ?
				CAMSV_FMT_SEL_IMGO_BUS_TWO_PIXEL :
				CAMSV_FMT_SEL_IMGO_BUS_ONE_PIXEL) |
		     FIELD_PREP(CAMSV_FMT_SEL_IN_CLASS,
				CAMSV_FMT_SEL_IN_CLASS_BAYER) |
		     FIELD_PREP(CAMSV_FMT_SEL_TG_FMT, fmt->tg_fmt));

	camsv_update(cam, CAMSV_TG_SEN_MODE, CAMSV_TG_SEN_MODE_DBL_DATA_BUS,
		     two_pixel ? CAMSV_TG_SEN_MODE_DBL_DATA_BUS : 0);
	camsv_update(cam, CAMSV_TG_SEN_MODE, 0, CAMSV_TG_SEN_MODE_CMOS_EN);
	camsv_update(cam, CAMSV_TG_SEN_MODE, 0, CAMSV_TG_SEN_MODE_STOCK_BIT2);
	/* Pixels as stock, in two-pixel mode too */
	camsv_write(cam, CAMSV_TG_SEN_GRAB_PXL,
		    FIELD_PREP(CAMSV_TG_SEN_GRAB_PXL_S, 0) |
		    FIELD_PREP(CAMSV_TG_SEN_GRAB_PXL_E, width));
	camsv_write(cam, CAMSV_TG_SEN_GRAB_LIN,
		    FIELD_PREP(CAMSV_TG_SEN_GRAB_LIN_S, 0) |
		    FIELD_PREP(CAMSV_TG_SEN_GRAB_LIN_E, height));
	camsv_update(cam, CAMSV_TG_PATH_CFG,
		     CAMSV_TG_PATH_CFG_SEN_IN_LSB | CAMSV_TG_PATH_CFG_JPEG_IN, 0);
	camsv_update(cam, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_SINGLE_MODE,
		     CAMSV_TG_VF_CON_STOCK_BIT12);

	camsv_dma_write(cam, CAMSV_IMGO_XSIZE,
			FIELD_PREP(CAMSV_IMGO_XSIZE_MASK,
				   width * fmt->bytes_per_pixel - 1));
	camsv_dma_write(cam, CAMSV_IMGO_YSIZE,
			FIELD_PREP(CAMSV_IMGO_YSIZE_MASK, height - 1));
	/* Stock bus size, in two-pixel mode too */
	camsv_dma_write(cam, CAMSV_IMGO_STRIDE,
			FIELD_PREP(CAMSV_IMGO_STRIDE_STRIDE, bpl) |
			FIELD_PREP(CAMSV_IMGO_STRIDE_BUS_SIZE,
				   CAMSV_IMGO_STRIDE_BUS_SIZE_16));
	camsv_dma_write(cam, CAMSV_IMGO_CON, CAMSV_IMGO_CON_VALUE);
	camsv_dma_write(cam, CAMSV_IMGO_CON2, CAMSV_IMGO_CON2_STOCK);
	camsv_dma_write(cam, CAMSV_IMGO_CROP, 0);

	/*
	 * The DMA drops every frame once FBC_CNT reaches FB_NUM, with FBC_EN
	 * clear too: FB_NUM 0 (reset) drops them all. One buffer credit, given
	 * back at each PASS1_DON: the driver retargets the DMA at each SOF and
	 * holds the last buffer when no other is queued. Stock
	 * order: FB_NUM, then FBC_EN.
	 */
	camsv_write(cam, CAMSV_IMGO_FBC, FIELD_PREP(CAMSV_IMGO_FBC_FB_NUM, 1));
	camsv_update(cam, CAMSV_IMGO_FBC, 0, CAMSV_IMGO_FBC_FBC_EN);
}

/* RCNT_INC does not clear itself on CAMSV: pulse it */
static void camsv_fbc_return(struct mtk_camsv *cam)
{
	camsv_update(cam, CAMSV_IMGO_FBC, 0, CAMSV_IMGO_FBC_RCNT_INC);
	camsv_update(cam, CAMSV_IMGO_FBC, CAMSV_IMGO_FBC_RCNT_INC, 0);
}

static void camsv_hw_stop(struct mtk_camsv *cam)
{
	camsv_update(cam, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_VFDATA_EN, 0);
	camsv_update(cam, CAMSV_TG_SEN_MODE, CAMSV_TG_SEN_MODE_CMOS_EN, 0);
	camsv_update(cam, CAMSV_IMGO_FBC, CAMSV_IMGO_FBC_FBC_EN, 0);
	camsv_write(cam, CAMSV_MODULE_EN, 0);
	camsv_write(cam, CAMSV_INT_EN, 0);
	camsv_hw_release(cam);
	camsv_read(cam, CAMSV_INT_STATUS);
}

static void camsv_print_stats(struct mtk_camsv *cam)
{
	struct camsv_stats s;

	spin_lock_irq(&cam->irqlock);
	s = cam->stats;
	spin_unlock_irq(&cam->irqlock);

	dev_info(cam->dev,
		 "frames %u dropped %u lost-done %u spurious %u tg-err %u tg-gberr %u tg-drop %u imgo-err %u imgo-overr %u imgo-drop %u; %u interrupts, status seen 0x%08x, last 0x%08x\n",
		 s.frames, s.dropped, s.lost_done, s.spurious, s.tg_err,
		 s.tg_gberr, s.tg_drop, s.imgo_err, s.imgo_overr, s.imgo_drop,
		 s.irqs, s.status_seen, s.last_status);
}

/* -----------------------------------------------------------------------------
 * Interrupt
 *
 * IMGO_BASE_ADDR is double-buffered: the hardware latches it at SOF, so the
 * address written while frame N is captured is used for frame N + 1.
 * At SOF the latched buffer becomes cur and the next queued one
 * is programmed; with nothing queued the latched buffer stays programmed and
 * its frame is dropped at PASS1_DON. The DMA therefore only ever targets
 * buffers owned by the driver.
 */

static void camsv_irq_errors(struct mtk_camsv *cam, u32 status)
{
	struct camsv_stats *s = &cam->stats;

	s->tg_err += !!(status & CAMSV_INT_TG_ERR);
	s->tg_gberr += !!(status & CAMSV_INT_TG_GBERR);
	s->tg_drop += !!(status & CAMSV_INT_TG_DROP);
	s->imgo_err += !!(status & CAMSV_INT_IMGO_ERR);
	s->imgo_overr += !!(status & CAMSV_INT_IMGO_OVERR);
	s->imgo_drop += !!(status & CAMSV_INT_IMGO_DROP);
	cam->frame_err = true;

	dev_err_ratelimited(cam->dev, "frame error, status 0x%08x\n", status);
}

static void camsv_irq_done(struct mtk_camsv *cam)
{
	struct camsv_buffer *buf = cam->cur;

	/* The frame is out of the DMA: its credit goes back at once */
	camsv_fbc_return(cam);

	if (cam->stopping)
		complete(&cam->frame_done);

	if (!buf) {
		cam->stats.spurious++;
		return;
	}

	cam->cur = NULL;

	if (buf == cam->next) {
		cam->stats.dropped++;
		return;
	}

	vb2_buffer_done(&buf->vb.vb2_buf, cam->frame_err ?
			VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	cam->stats.frames++;
}

static void camsv_irq_sof(struct mtk_camsv *cam, u64 ts)
{
	struct camsv_buffer *buf;

	if (cam->cur) {
		cam->stats.lost_done++;
		if (cam->cur != cam->next)
			vb2_buffer_done(&cam->cur->vb.vb2_buf,
					VB2_BUF_STATE_ERROR);
	}

	cam->cur = cam->next;
	cam->cur->vb.sequence = cam->sequence++;
	cam->cur->vb.vb2_buf.timestamp = ts;
	cam->frame_err = false;

	buf = list_first_entry_or_null(&cam->queued, struct camsv_buffer, list);
	if (buf) {
		list_del(&buf->list);
		cam->next = buf;
		camsv_dma_write(cam, CAMSV_IMGO_BASE_ADDR, buf->addr);
	}
}

/*
 * INT_STATUS is only inferred to clear on read, and the line is level
 * triggered: a status that does not clear would retrigger the handler at
 * once, for ever. Legitimate interrupts come a few per frame. Stop the unit
 * and disable the line after a burst of back-to-back interrupts.
 */
static bool camsv_irq_storm(struct mtk_camsv *cam, u64 ts, u32 status)
{
	if (ts - cam->irq_last_ns >= CAMSV_IRQ_STORM_GAP_NS) {
		cam->irq_burst = 0;
		cam->irq_last_ns = ts;
		return false;
	}

	cam->irq_last_ns = ts;
	if (++cam->irq_burst < CAMSV_IRQ_STORM_COUNT)
		return false;

	camsv_write(cam, CAMSV_INT_EN, 0);
	camsv_update(cam, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_VFDATA_EN, 0);
	disable_irq_nosync(cam->irq);
	cam->irq_storm = true;
	vb2_queue_error(&cam->video->queue);

	dev_err(cam->dev, "interrupt storm, status 0x%08x: unit stopped\n",
		status);

	return true;
}

static irqreturn_t camsv_irq(int irq, void *data)
{
	struct mtk_camsv *cam = data;
	u64 ts = ktime_get_ns();
	u32 status;

	/* Read-to-clear (inferred: stock never writes it back) */
	status = camsv_read(cam, CAMSV_INT_STATUS);
	if (!(status & CAMSV_INT_HANDLED))
		return IRQ_NONE;

	spin_lock(&cam->irqlock);

	cam->stats.irqs++;
	cam->stats.status_seen |= status;
	cam->stats.last_status = status;

	if (!cam->streaming) {
		cam->stats.spurious++;
		camsv_write(cam, CAMSV_INT_EN, 0);
		goto out;
	}

	if (cam->irq_storm || camsv_irq_storm(cam, ts, status))
		goto out;

	if (status & CAMSV_INT_ERRORS)
		camsv_irq_errors(cam, status);

	if (status & CAMSV_INT_PASS1_DON)
		camsv_irq_done(cam);

	if (status & CAMSV_INT_TG_SOF1)
		camsv_irq_sof(cam, ts);

out:
	spin_unlock(&cam->irqlock);

	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------
 * vb2 queue
 */

static int camsv_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			     unsigned int *num_planes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct mtk_camsv *cam = vb2_get_drv_priv(q);
	unsigned int size = cam->pix.plane_fmt[0].sizeimage;

	if (*num_planes)
		return (*num_planes != 1 || sizes[0] < size) ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;

	return 0;
}

static int camsv_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_camsv *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct camsv_buffer *buf = to_camsv_buffer(vb);
	unsigned long size = cam->pix.plane_fmt[0].sizeimage;

	if (vb2_plane_size(vb, 0) < size) {
		dev_dbg(cam->dev, "buffer too small (%lu < %lu)\n",
			vb2_plane_size(vb, 0), size);
		return -EINVAL;
	}

	vb2_set_plane_payload(vb, 0, size);
	buf->vb.field = V4L2_FIELD_NONE;
	buf->addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	return 0;
}

static void camsv_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_camsv *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct camsv_buffer *buf = to_camsv_buffer(vb);
	unsigned long flags;

	/*
	 * Only the SOF handler retargets the DMA: whether the hardware has
	 * latched the base address since the last SOF the driver saw cannot be
	 * told from here.
	 */
	spin_lock_irqsave(&cam->irqlock, flags);
	list_add_tail(&buf->list, &cam->queued);
	spin_unlock_irqrestore(&cam->irqlock, flags);
}

static void camsv_return_buffers(struct mtk_camsv *cam,
				 enum vb2_buffer_state state)
{
	struct camsv_buffer *buf, *tmp;

	spin_lock_irq(&cam->irqlock);

	if (cam->cur && cam->cur != cam->next)
		vb2_buffer_done(&cam->cur->vb.vb2_buf, state);
	if (cam->next)
		vb2_buffer_done(&cam->next->vb.vb2_buf, state);
	cam->cur = NULL;
	cam->next = NULL;

	list_for_each_entry_safe(buf, tmp, &cam->queued, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}

	spin_unlock_irq(&cam->irqlock);
}

static int camsv_validate_format(struct mtk_camsv *cam)
{
	const struct v4l2_mbus_framefmt *mf;
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(&cam->sd);
	mf = v4l2_subdev_state_get_format(state, CAMSV_PAD_SOURCE);

	if (mf->width != cam->pix.width || mf->height != cam->pix.height ||
	    mf->code != cam->fmt->code) {
		dev_dbg(cam->dev, "video format %ux%u does not match %ux%u/0x%04x\n",
			cam->pix.width, cam->pix.height, mf->width, mf->height,
			mf->code);
		ret = -EPIPE;
	}

	v4l2_subdev_unlock_state(state);

	return ret;
}

/*
 * The source decides how many pixels per clock it sends (seninf: from the
 * sensor pixel rate) and reports it as the width of its parallel bus. A
 * source that does not report its bus sends one pixel per clock.
 */
static int camsv_source_pixels_per_clock(struct mtk_camsv *cam,
					 struct v4l2_subdev *source,
					 unsigned int source_pad)
{
	struct v4l2_mbus_config cfg = {};
	unsigned int ppc;
	int ret;

	ret = v4l2_subdev_call(source, pad, get_mbus_config, source_pad, &cfg);
	if (ret == -ENOIOCTLCMD)
		return 1;
	if (ret) {
		dev_err(cam->dev, "cannot get the bus of %s: %d\n",
			source->name, ret);
		return ret;
	}

	if (cfg.type == V4L2_MBUS_PARALLEL &&
	    !(cfg.bus.parallel.bus_width % cam->fmt->bpp)) {
		ppc = cfg.bus.parallel.bus_width / cam->fmt->bpp;
		if (ppc == 1 || ppc == 2)
			return ppc;
	}

	dev_err(cam->dev, "unsupported bus from %s: type %u, %u bits\n",
		source->name, cfg.type, cfg.bus.parallel.bus_width);

	return -EPIPE;
}

/* Stop the TG and the DMA, then the interrupt, of a streaming unit */
static void camsv_halt(struct mtk_camsv *cam)
{
	bool storm;

	spin_lock_irq(&cam->irqlock);
	cam->streaming = false;
	storm = cam->irq_storm;
	spin_unlock_irq(&cam->irqlock);

	camsv_hw_stop(cam);

	/* The storm guard has disabled the line already */
	if (storm)
		synchronize_irq(cam->irq);
	else
		disable_irq(cam->irq);
}

static int camsv_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_camsv *cam = vb2_get_drv_priv(q);
	struct video_device *vdev = &queue_to_video(q)->vdev;
	struct camsv_buffer *buf;
	struct v4l2_subdev *source;
	struct media_pad *remote;
	int ppc, ret;

	ret = video_device_pipeline_alloc_start(vdev);
	if (ret) {
		dev_dbg(cam->dev, "pipeline start failed: %d\n", ret);
		goto err_return;
	}

	ret = camsv_validate_format(cam);
	if (ret)
		goto err_pipeline;

	remote = media_pad_remote_pad_unique(&cam->pads[CAMSV_PAD_SINK]);
	if (IS_ERR(remote) || !is_media_entity_v4l2_subdev(remote->entity)) {
		dev_err(cam->dev, "no source connected\n");
		ret = -ENOLINK;
		goto err_pipeline;
	}
	source = media_entity_to_v4l2_subdev(remote->entity);

	/* Asked before the source starts: it applies the same decision */
	ppc = camsv_source_pixels_per_clock(cam, source, remote->index);
	if (ppc < 0) {
		ret = ppc;
		goto err_pipeline;
	}
	dev_dbg(cam->dev, "%ux%u, %d pixel(s) per clock\n",
		cam->pix.width, cam->pix.height, ppc);

	ret = pm_runtime_resume_and_get(cam->dev);
	if (ret)
		goto err_pipeline;

	camsv_hw_configure(cam, ppc == 2);

	spin_lock_irq(&cam->irqlock);
	buf = list_first_entry_or_null(&cam->queued, struct camsv_buffer, list);
	if (buf) {
		list_del(&buf->list);
		cam->next = buf;
		cam->cur = NULL;
		cam->sequence = 0;
		cam->frame_err = false;
		cam->stopping = false;
		cam->irq_storm = false;
		cam->irq_burst = 0;
		cam->irq_last_ns = 0;
		memset(&cam->stats, 0, sizeof(cam->stats));
		/* Written directly while VF is off */
		camsv_dma_write(cam, CAMSV_IMGO_BASE_ADDR, buf->addr);
		cam->streaming = true;
	}
	spin_unlock_irq(&cam->irqlock);

	if (!buf) {
		ret = -EINVAL;
		goto err_hw;
	}

	ret = v4l2_subdev_enable_streams(source, remote->index, BIT(0));
	if (ret) {
		dev_err(cam->dev, "failed to start %s: %d\n",
			source->name, ret);
		goto err_hw;
	}
	cam->source_pad = remote;

	/* Clear stale status, then start the TG */
	camsv_read(cam, CAMSV_INT_STATUS);
	enable_irq(cam->irq);
	camsv_update(cam, CAMSV_TG_VF_CON, 0, CAMSV_TG_VF_CON_VFDATA_EN);

	return 0;

err_hw:
	spin_lock_irq(&cam->irqlock);
	cam->streaming = false;
	spin_unlock_irq(&cam->irqlock);
	camsv_hw_stop(cam);
	pm_runtime_put(cam->dev);
err_pipeline:
	video_device_pipeline_stop(vdev);
err_return:
	camsv_return_buffers(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void camsv_stop_streaming(struct vb2_queue *q)
{
	struct mtk_camsv *cam = vb2_get_drv_priv(q);
	struct v4l2_subdev *source;
	struct camsv_stats *s = &cam->stats;
	bool errors;

	/* Let the frame in flight end before the TG stops */
	reinit_completion(&cam->frame_done);
	spin_lock_irq(&cam->irqlock);
	cam->stopping = true;
	spin_unlock_irq(&cam->irqlock);
	if (!wait_for_completion_timeout(&cam->frame_done,
					 msecs_to_jiffies(CAMSV_STOP_TIMEOUT_MS)))
		dev_dbg(cam->dev, "no frame end before stop\n");
	camsv_update(cam, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_VFDATA_EN, 0);

	source = media_entity_to_v4l2_subdev(cam->source_pad->entity);
	v4l2_subdev_disable_streams(source, cam->source_pad->index, BIT(0));
	cam->source_pad = NULL;

	camsv_halt(cam);

	spin_lock_irq(&cam->irqlock);
	/* A stream that delivered nothing is worth a line too */
	errors = !s->frames || s->lost_done || s->spurious || s->tg_err ||
		 s->tg_gberr || s->tg_drop || s->imgo_err || s->imgo_overr ||
		 s->imgo_drop;
	spin_unlock_irq(&cam->irqlock);
	if (errors)
		camsv_print_stats(cam);

	camsv_return_buffers(cam, VB2_BUF_STATE_ERROR);
	pm_runtime_put(cam->dev);
	video_device_pipeline_stop(&queue_to_video(q)->vdev);
}

static const struct vb2_ops camsv_vb2_ops = {
	.queue_setup = camsv_queue_setup,
	.buf_prepare = camsv_buf_prepare,
	.buf_queue = camsv_buf_queue,
	.start_streaming = camsv_start_streaming,
	.stop_streaming = camsv_stop_streaming,
};

/* -----------------------------------------------------------------------------
 * Video node
 */

static void camsv_try_pix(struct v4l2_pix_format_mplane *pix,
			  const struct camsv_format **fmt_out)
{
	const struct camsv_format *fmt;
	u32 bpl;

	fmt = camsv_find_format(pix->pixelformat);
	if (!fmt)
		fmt = &camsv_formats[0];

	pix->pixelformat = fmt->fourcc;
	pix->width = clamp(round_down(pix->width, 2), CAMSV_MIN_WIDTH,
			   CAMSV_MAX_WIDTH);
	pix->height = clamp(round_down(pix->height, 2), CAMSV_MIN_HEIGHT,
			    CAMSV_MAX_HEIGHT);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->flags = 0;
	pix->num_planes = 1;

	/*
	 * Even width keeps the line a multiple of 4 bytes. That is
	 * also all two-pixel mode needs: pixel pairs, and a line of whole
	 * 32-bit words (stock _query_pix_mode_constraint).
	 */
	bpl = pix->width * fmt->bytes_per_pixel;
	pix->plane_fmt[0].bytesperline = bpl;
	pix->plane_fmt[0].sizeimage = bpl * pix->height;

	if (fmt_out)
		*fmt_out = fmt;
}

static int camsv_querycap(struct file *file, void *priv,
			  struct v4l2_capability *cap)
{
	strscpy(cap->driver, CAMSV_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, video_devdata(file)->name, sizeof(cap->card));

	return 0;
}

static int camsv_enum_fmt(struct file *file, void *priv,
			  struct v4l2_fmtdesc *f)
{
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(camsv_formats); i++) {
		if (f->mbus_code && f->mbus_code != camsv_formats[i].code)
			continue;
		if (n++ == f->index) {
			f->pixelformat = camsv_formats[i].fourcc;
			return 0;
		}
	}

	return -EINVAL;
}

static int camsv_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_camsv *cam = video_drvdata(file);

	f->fmt.pix_mp = cam->pix;

	return 0;
}

static int camsv_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	camsv_try_pix(&f->fmt.pix_mp, NULL);

	return 0;
}

static int camsv_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_camsv *cam = video_drvdata(file);

	if (vb2_is_busy(&vdev_to_video(video_devdata(file))->queue))
		return -EBUSY;

	camsv_try_pix(&f->fmt.pix_mp, &cam->fmt);
	cam->pix = f->fmt.pix_mp;

	return 0;
}

static int camsv_enum_framesizes(struct file *file, void *priv,
				 struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !camsv_find_format(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = CAMSV_MIN_WIDTH;
	fsize->stepwise.max_width = CAMSV_MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = CAMSV_MIN_HEIGHT;
	fsize->stepwise.max_height = CAMSV_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;

	return 0;
}

static int camsv_log_status(struct file *file, void *priv)
{
	camsv_print_stats(video_drvdata(file));

	return 0;
}

static const struct v4l2_ioctl_ops camsv_ioctl_ops = {
	.vidioc_querycap = camsv_querycap,
	.vidioc_enum_fmt_vid_cap = camsv_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane = camsv_g_fmt,
	.vidioc_s_fmt_vid_cap_mplane = camsv_s_fmt,
	.vidioc_try_fmt_vid_cap_mplane = camsv_try_fmt,
	.vidioc_enum_framesizes = camsv_enum_framesizes,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_log_status = camsv_log_status,
};

static const struct v4l2_file_operations camsv_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

static void camsv_video_release(struct video_device *vdev)
{
	struct camsv_video *video = vdev_to_video(vdev);

	mutex_destroy(&video->lock);
	kfree(video);
}

/*
 * A fresh video device for every registration: the previous one may still be
 * open, and a struct device cannot be registered again once released.
 */
static int camsv_video_register(struct mtk_camsv *cam)
{
	struct camsv_video *video;
	struct video_device *vdev;
	struct vb2_queue *q;
	int ret;

	video = kzalloc_obj(*video);
	if (!video)
		return -ENOMEM;

	video->cam = cam;
	mutex_init(&video->lock);
	vdev = &video->vdev;
	q = &video->queue;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = cam;
	q->buf_struct_size = sizeof(struct camsv_buffer);
	q->ops = &camsv_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC |
			     V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
	q->min_queued_buffers = 2;
	q->lock = &video->lock;
	q->dev = cam->dev;

	ret = vb2_queue_init(q);
	if (ret)
		goto err_free;

	video->pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	ret = media_entity_pads_init(&vdev->entity, 1, &video->pad);
	if (ret)
		goto err_free;

	snprintf(vdev->name, sizeof(vdev->name), "mtk-camsv%u", cam->id);
	vdev->fops = &camsv_fops;
	vdev->ioctl_ops = &camsv_ioctl_ops;
	vdev->release = camsv_video_release;
	vdev->v4l2_dev = cam->sd.v4l2_dev;
	vdev->dev_parent = cam->dev;
	vdev->queue = q;
	vdev->lock = &video->lock;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE |
			    V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, cam);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_entity;

	cam->video = video;

	ret = media_create_pad_link(&cam->sd.entity, CAMSV_PAD_SOURCE,
				    &vdev->entity, 0,
				    MEDIA_LNK_FL_IMMUTABLE |
				    MEDIA_LNK_FL_ENABLED);
	if (ret) {
		cam->video = NULL;
		/* The release callback frees the video device */
		vb2_video_unregister_device(vdev);
		return ret;
	}

	return 0;

err_entity:
	media_entity_cleanup(&vdev->entity);
err_free:
	mutex_destroy(&video->lock);
	kfree(video);
	return ret;
}

/* -----------------------------------------------------------------------------
 * Subdevice
 */

static void camsv_init_mbus(struct v4l2_mbus_framefmt *mf)
{
	mf->width = CAMSV_DEF_WIDTH;
	mf->height = CAMSV_DEF_HEIGHT;
	mf->code = camsv_formats[0].code;
	mf->field = V4L2_FIELD_NONE;
	mf->colorspace = V4L2_COLORSPACE_RAW;
	mf->xfer_func = V4L2_XFER_FUNC_NONE;
	mf->ycbcr_enc = V4L2_YCBCR_ENC_601;
	mf->quantization = V4L2_QUANTIZATION_FULL_RANGE;
}

static int camsv_sd_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	camsv_init_mbus(v4l2_subdev_state_get_format(state, CAMSV_PAD_SINK));
	camsv_init_mbus(v4l2_subdev_state_get_format(state, CAMSV_PAD_SOURCE));

	return 0;
}

static int camsv_sd_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	const struct v4l2_mbus_framefmt *mf;

	if (code->pad == CAMSV_PAD_SOURCE) {
		if (code->index)
			return -EINVAL;
		mf = v4l2_subdev_state_get_format(state, CAMSV_PAD_SINK);
		code->code = mf->code;
		return 0;
	}

	if (code->index >= ARRAY_SIZE(camsv_formats))
		return -EINVAL;

	code->code = camsv_formats[code->index].code;

	return 0;
}

static int camsv_sd_enum_frame_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || !camsv_find_code(fse->code))
		return -EINVAL;

	fse->min_width = CAMSV_MIN_WIDTH;
	fse->max_width = CAMSV_MAX_WIDTH;
	fse->min_height = CAMSV_MIN_HEIGHT;
	fse->max_height = CAMSV_MAX_HEIGHT;

	return 0;
}

static int camsv_sd_set_fmt(struct v4l2_subdev *sd,
			    const struct v4l2_subdev_client_info *ci,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_format *format)
{
	struct v4l2_mbus_framefmt *mf = &format->format;
	struct v4l2_mbus_framefmt *sink;

	if (format->pad == CAMSV_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, format);

	if (format->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    media_entity_is_streaming(&sd->entity))
		return -EBUSY;

	if (!camsv_find_code(mf->code))
		mf->code = camsv_formats[0].code;
	mf->width = clamp(round_down(mf->width, 2), CAMSV_MIN_WIDTH,
			  CAMSV_MAX_WIDTH);
	mf->height = clamp(round_down(mf->height, 2), CAMSV_MIN_HEIGHT,
			   CAMSV_MAX_HEIGHT);
	mf->field = V4L2_FIELD_NONE;

	sink = v4l2_subdev_state_get_format(state, CAMSV_PAD_SINK);
	*sink = *mf;
	*v4l2_subdev_state_get_format(state, CAMSV_PAD_SOURCE) = *mf;

	return 0;
}

static const struct v4l2_subdev_pad_ops camsv_sd_pad_ops = {
	.enum_mbus_code = camsv_sd_enum_mbus_code,
	.enum_frame_size = camsv_sd_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = camsv_sd_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_ops camsv_sd_ops = {
	.pad = &camsv_sd_pad_ops,
};

static void camsv_free(struct kref *ref)
{
	kfree(container_of(ref, struct mtk_camsv, ref));
}

static void camsv_put(void *data)
{
	struct mtk_camsv *cam = data;

	kref_put(&cam->ref, camsv_free);
}

static int camsv_sd_registered(struct v4l2_subdev *sd)
{
	struct mtk_camsv *cam = sd_to_camsv(sd);
	int ret;

	ret = camsv_video_register(cam);
	if (ret)
		return ret;

	/* Dropped by .release, which may run after the unit was unbound */
	kref_get(&cam->ref);

	return 0;
}

static void camsv_sd_unregistered(struct v4l2_subdev *sd)
{
	struct mtk_camsv *cam = sd_to_camsv(sd);
	struct camsv_video *video = cam->video;

	if (!video)
		return;

	/* Stops streaming; the release callback frees the video device */
	vb2_video_unregister_device(&video->vdev);
	cam->video = NULL;
}

static void camsv_sd_release(struct v4l2_subdev *sd)
{
	camsv_put(sd_to_camsv(sd));
}

static const struct v4l2_subdev_internal_ops camsv_sd_internal_ops = {
	.init_state = camsv_sd_init_state,
	.registered = camsv_sd_registered,
	.unregistered = camsv_sd_unregistered,
	.release = camsv_sd_release,
};

static const struct media_entity_operations camsv_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* -----------------------------------------------------------------------------
 * Probe
 */

static void __iomem *camsv_map(struct platform_device *pdev, const char *name,
			       resource_size_t min_size)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res) {
		dev_err(&pdev->dev, "missing \"%s\" registers\n", name);
		return IOMEM_ERR_PTR(-EINVAL);
	}

	if (resource_size(res) < min_size) {
		dev_err(&pdev->dev, "\"%s\" window too small: %pR\n", name, res);
		return IOMEM_ERR_PTR(-EINVAL);
	}

	/*
	 * Not claimed: camsv1's "dma" window lies inside camsv0's "camsv"
	 * window, so the two nodes describe overlapping ranges.
	 */
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static int camsv_parse_dt(struct mtk_camsv *cam)
{
	struct fwnode_handle *ep, *remote;
	struct fwnode_endpoint fwep;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(cam->dev), 0, 0, 0);
	if (!ep)
		return dev_err_probe(cam->dev, -EINVAL,
				     "no connected endpoint on port 0\n");

	remote = fwnode_graph_get_remote_endpoint(ep);
	fwnode_handle_put(ep);
	if (!remote)
		return dev_err_probe(cam->dev, -EINVAL,
				     "endpoint has no remote\n");

	ret = fwnode_graph_parse_endpoint(remote, &fwep);
	fwnode_handle_put(remote);
	if (ret)
		return dev_err_probe(cam->dev, ret,
				     "cannot parse remote endpoint\n");

	if (fwep.port < CAMSV_SENINF_FIRST_PORT ||
	    fwep.port >= CAMSV_SENINF_FIRST_PORT + CAMSV_NUM_UNITS)
		return dev_err_probe(cam->dev, -EINVAL,
				     "fed from seninf port %u, expected %u or %u\n",
				     fwep.port, CAMSV_SENINF_FIRST_PORT,
				     CAMSV_SENINF_FIRST_PORT + 1);

	cam->id = fwep.port - CAMSV_SENINF_FIRST_PORT;

	return 0;
}

/* -----------------------------------------------------------------------------
 * debugfs
 */

struct camsv_dump_reg {
	const char *name;
	u32 reg;
};

/* INT_STATUS is left out: it clears on read and belongs to the handler */
static const struct camsv_dump_reg camsv_top_dump[] = {
	{ "MODULE_EN", CAMSV_MODULE_EN },
	{ "FMT_SEL", CAMSV_FMT_SEL },
	{ "INT_EN", CAMSV_INT_EN },
	{ "SW_CTL", CAMSV_SW_CTL },
	{ "IMGO_FBC", CAMSV_IMGO_FBC },
	{ "CLK_EN", CAMSV_CLK_EN },
	{ "PAK", CAMSV_PAK },
	{ "TG_SEN_MODE", CAMSV_TG_SEN_MODE },
	{ "TG_VF_CON", CAMSV_TG_VF_CON },
	{ "TG_SEN_GRAB_PXL", CAMSV_TG_SEN_GRAB_PXL },
	{ "TG_SEN_GRAB_LIN", CAMSV_TG_SEN_GRAB_LIN },
	{ "TG_PATH_CFG", CAMSV_TG_PATH_CFG },
	{ "TG_INTER_ST", CAMSV_TG_INTER_ST },
};

static const struct camsv_dump_reg camsv_dma_dump[] = {
	{ "IMGO_BASE_ADDR", CAMSV_IMGO_BASE_ADDR },
	{ "IMGO_OFST_ADDR", CAMSV_IMGO_OFST_ADDR },
	{ "IMGO_XSIZE", CAMSV_IMGO_XSIZE },
	{ "IMGO_YSIZE", CAMSV_IMGO_YSIZE },
	{ "IMGO_STRIDE", CAMSV_IMGO_STRIDE },
	{ "IMGO_CON", CAMSV_IMGO_CON },
	{ "IMGO_CON2", CAMSV_IMGO_CON2 },
	{ "IMGO_CROP", CAMSV_IMGO_CROP },
};

static int camsv_status_show(struct seq_file *s, void *unused)
{
	struct mtk_camsv *cam = s->private;
	struct camsv_stats st;
	unsigned int i;

	spin_lock_irq(&cam->irqlock);
	st = cam->stats;
	spin_unlock_irq(&cam->irqlock);

	seq_printf(s, "frames %u dropped %u lost-done %u spurious %u\n",
		   st.frames, st.dropped, st.lost_done, st.spurious);
	seq_printf(s, "interrupts %u, status seen 0x%08x, last 0x%08x\n",
		   st.irqs, st.status_seen, st.last_status);

	/* Registers only while the unit is powered: the bus hangs otherwise */
	if (pm_runtime_get_if_in_use(cam->dev) <= 0) {
		seq_puts(s, "powered off\n");
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(camsv_top_dump); i++)
		seq_printf(s, "%-16s 0x%08x\n", camsv_top_dump[i].name,
			   camsv_read(cam, camsv_top_dump[i].reg));
	for (i = 0; i < ARRAY_SIZE(camsv_dma_dump); i++)
		seq_printf(s, "%-16s 0x%08x\n", camsv_dma_dump[i].name,
			   readl(cam->dma + camsv_dma_dump[i].reg));

	pm_runtime_put(cam->dev);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(camsv_status);

static void camsv_dump_window(struct seq_file *s, const char *name,
			      void __iomem *base, u32 from, u32 to)
{
	u32 off;

	for (off = from; off < to; off += 16)
		seq_printf(s, "%s+%03x: %08x %08x %08x %08x\n", name, off,
			   readl(base + off), readl(base + off + 4),
			   readl(base + off + 8), readl(base + off + 12));
}

/* Every word of the windows, INT_STATUS (0x00c) excepted */
static int camsv_regs_show(struct seq_file *s, void *unused)
{
	struct mtk_camsv *cam = s->private;

	if (pm_runtime_get_if_in_use(cam->dev) <= 0) {
		seq_puts(s, "powered off\n");
		return 0;
	}

	seq_printf(s, "top+000: %08x %08x %08x -------- (INT_STATUS skipped)\n",
		   camsv_read(cam, 0x000), camsv_read(cam, 0x004),
		   camsv_read(cam, 0x008));
	camsv_dump_window(s, "top", cam->base, 0x010, 0x080);
	camsv_dump_window(s, "top", cam->base, 0x400, 0x450);
	camsv_dump_window(s, "dma", cam->dma, 0x000, 0x020);

	pm_runtime_put(cam->dev);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(camsv_regs);

/* -----------------------------------------------------------------------------
 * Platform driver
 */

static int camsv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_camsv *cam;
	struct v4l2_subdev *sd;
	unsigned int i;
	int ret;

	cam = kzalloc_obj(*cam);
	if (!cam)
		return -ENOMEM;

	kref_init(&cam->ref);
	ret = devm_add_action_or_reset(dev, camsv_put, cam);
	if (ret)
		return ret;

	cam->dev = dev;
	platform_set_drvdata(pdev, cam);
	spin_lock_init(&cam->irqlock);
	INIT_LIST_HEAD(&cam->queued);
	init_completion(&cam->frame_done);

	cam->base = camsv_map(pdev, "camsv", CAMSV_WINDOW_MIN_SIZE);
	if (IS_ERR(cam->base))
		return PTR_ERR(cam->base);

	cam->dma = camsv_map(pdev, "dma", CAMSV_DMA_WINDOW_MIN_SIZE);
	if (IS_ERR(cam->dma))
		return PTR_ERR(cam->dma);

	for (i = 0; i < ARRAY_SIZE(camsv_clk_names); i++)
		cam->clks[i].id = camsv_clk_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(cam->clks), cam->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	ret = camsv_parse_dt(cam);
	if (ret)
		return ret;

	/*
	 * The DMA's larb2 port is unknown, so the node claims every larb2
	 * port; without translation a write would reach physical memory.
	 */
	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -ENODEV, "IOMMU translation required\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "no suitable DMA mask\n");

	ret = vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0)
		return cam->irq;

	ret = devm_request_irq(dev, cam->irq, camsv_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), cam);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request interrupt\n");

	cam->pix.pixelformat = camsv_formats[0].fourcc;
	cam->pix.width = CAMSV_DEF_WIDTH;
	cam->pix.height = CAMSV_DEF_HEIGHT;
	camsv_try_pix(&cam->pix, &cam->fmt);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	sd = &cam->sd;
	v4l2_subdev_init(sd, &camsv_sd_ops);
	sd->internal_ops = &camsv_sd_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->owner = THIS_MODULE;
	sd->dev = dev;
	sd->fwnode = dev_fwnode(dev);
	snprintf(sd->name, sizeof(sd->name), "mtk-camsv%u-sd", cam->id);
	v4l2_set_subdevdata(sd, cam);

	sd->entity.function = MEDIA_ENT_F_PROC_VIDEO_PIXEL_FORMATTER;
	sd->entity.ops = &camsv_entity_ops;
	cam->pads[CAMSV_PAD_SINK].flags = MEDIA_PAD_FL_SINK |
					  MEDIA_PAD_FL_MUST_CONNECT;
	cam->pads[CAMSV_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, CAMSV_NUM_PADS, cam->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto err_entity;

	ret = v4l2_async_register_subdev(sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register subdev\n");
		goto err_subdev;
	}

	cam->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("status", 0400, cam->debugfs, cam,
			    &camsv_status_fops);
	debugfs_create_file("regs", 0400, cam->debugfs, cam,
			    &camsv_regs_fops);

	return 0;

err_subdev:
	v4l2_subdev_cleanup(sd);
err_entity:
	media_entity_cleanup(&sd->entity);
	return ret;
}

static void camsv_remove(struct platform_device *pdev)
{
	struct mtk_camsv *cam = platform_get_drvdata(pdev);

	debugfs_remove_recursive(cam->debugfs);

	/* Unbinding from seninf unregisters the video node and stops streaming */
	v4l2_async_unregister_subdev(&cam->sd);

	if (READ_ONCE(cam->streaming)) {
		camsv_halt(cam);
		pm_runtime_put_sync(cam->dev);
	}

	v4l2_subdev_cleanup(&cam->sd);
	media_entity_cleanup(&cam->sd.entity);
}

static int camsv_runtime_suspend(struct device *dev)
{
	struct mtk_camsv *cam = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(ARRAY_SIZE(cam->clks), cam->clks);

	return 0;
}

static int camsv_runtime_resume(struct device *dev)
{
	struct mtk_camsv *cam = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(ARRAY_SIZE(cam->clks), cam->clks);
}

/*
 * Refused in .prepare, which runs for every device before any is suspended:
 * by .suspend time the sensors would already be powered down under a running
 * pipeline.
 */
static int camsv_prepare(struct device *dev)
{
	struct mtk_camsv *cam = dev_get_drvdata(dev);

	if (READ_ONCE(cam->streaming)) {
		dev_warn(dev, "cannot suspend while streaming\n");
		return -EBUSY;
	}

	return 0;
}

static const struct dev_pm_ops camsv_pm_ops = {
	.prepare = pm_sleep_ptr(camsv_prepare),
	RUNTIME_PM_OPS(camsv_runtime_suspend, camsv_runtime_resume, NULL)
};

static const struct of_device_id camsv_of_match[] = {
	{ .compatible = "mediatek,mt8173-camsv" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, camsv_of_match);

static struct platform_driver camsv_driver = {
	.probe = camsv_probe,
	.remove = camsv_remove,
	.driver = {
		.name = CAMSV_DRV_NAME,
		.of_match_table = camsv_of_match,
		.pm = pm_ptr(&camsv_pm_ops),
	},
};
module_platform_driver(camsv_driver);

MODULE_DESCRIPTION("MediaTek MT8173 CAMSV camera capture driver");
MODULE_LICENSE("GPL");
