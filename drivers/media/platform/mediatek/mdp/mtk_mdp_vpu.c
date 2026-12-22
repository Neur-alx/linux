// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015-2016 MediaTek Inc.
 * Author: Houlong Wei <houlong.wei@mediatek.com>
 *         Ming Hsiu Tsai <minghsiu.tsai@mediatek.com>
 */

#include "mtk_mdp_core.h"
#include "mtk_mdp_vpu.h"
#include "mtk_vpu.h"


static inline struct mtk_mdp_ctx *vpu_to_ctx(struct mtk_mdp_vpu *vpu)
{
	return container_of(vpu, struct mtk_mdp_ctx, vpu);
}

static void mtk_mdp_vpu_handle_init_ack(struct mtk_mdp_vpu *vpu,
					const struct mdp_ipi_comm_ack *msg)
{
	const size_t size = sizeof(struct mdp_process_vsi);
	void *vsi, *last;

	/*
	 * mapping VPU address to kernel virtual address: the whole job
	 * description must lie in one of the data memories of the VPU
	 */
	vsi = vpu_mapping_dm_addr(vpu->pdev, msg->vpu_inst_addr);
	last = vpu_mapping_dm_addr(vpu->pdev, msg->vpu_inst_addr + size - 1);
	if (IS_ERR_OR_NULL(vsi) || IS_ERR_OR_NULL(last) ||
	    last != vsi + size - 1) {
		vpu->vsi = NULL;
		vpu->failure = -EINVAL;
		return;
	}

	vpu->vsi = vsi;
	vpu->inst_addr = msg->vpu_inst_addr;
}

/*
 * Runs in interrupt context, and only while the sender of the message waits
 * for its reply (the VPU driver drops late replies). The reply names the
 * instance it is for; accept it only if that is the instance of the message
 * in flight and the reply is the ack of that message.
 */
static void mtk_mdp_vpu_ipi_handler(void *data, unsigned int len,
				    void *priv)
{
	const struct mdp_ipi_comm_ack *msg = data;
	struct mtk_mdp_dev *mdp = priv;
	struct mtk_mdp_vpu *vpu = mdp->ipi_vpu;

	if (!vpu || msg->ap_inst != (unsigned long)vpu ||
	    msg->msg_id != mdp->ipi_ack) {
		dev_err_ratelimited(&mdp->pdev->dev,
				    "unexpected VPU reply 0x%x for instance 0x%llx dropped\n",
				    msg->msg_id, msg->ap_inst);
		/*
		 * The VPU driver takes it for the reply all the same: the
		 * real one may still come, as the reply to the next message.
		 */
		WRITE_ONCE(mdp->ipi_bad_reply, true);
		return;
	}

	vpu->failure = msg->status;
	if (vpu->failure) {
		mtk_mdp_dbg(0, "[%d]:msg 0x%x, failure:%d", vpu_to_ctx(vpu)->id,
			    msg->msg_id, vpu->failure);
		return;
	}

	if (msg->msg_id == VPU_MDP_INIT_ACK)
		mtk_mdp_vpu_handle_init_ack(vpu, msg);
}

int mtk_mdp_vpu_register(struct platform_device *pdev)
{
	struct mtk_mdp_dev *mdp = platform_get_drvdata(pdev);
	int err;

	err = vpu_ipi_register(mdp->vpu_dev, IPI_MDP,
			       mtk_mdp_vpu_ipi_handler, "mdp_vpu", mdp);
	if (err)
		dev_err(&mdp->pdev->dev,
			"vpu_ipi_registration fail status=%d\n", err);

	return err;
}

/* the ack the firmware answers a message with */
static u32 mtk_mdp_vpu_ack_id(u32 msg_id)
{
	return msg_id - AP_MDP_INIT + VPU_MDP_INIT_ACK;
}

static int mtk_mdp_vpu_send_msg(void *msg, int len, struct mtk_mdp_vpu *vpu,
				int id)
{
	struct mtk_mdp_ctx *ctx = vpu_to_ctx(vpu);
	struct mtk_mdp_dev *mdp = ctx->mdp_dev;
	int err;

	if (!vpu->pdev) {
		mtk_mdp_dbg(1, "[%d]:vpu pdev is NULL", ctx->id);
		return -EINVAL;
	}

	mutex_lock(&mdp->vpulock);
	/* only the matching reply clears this */
	vpu->failure = -EIO;
	mdp->ipi_vpu = vpu;
	mdp->ipi_ack = mtk_mdp_vpu_ack_id(*(u32 *)msg);
	mdp->ipi_bad_reply = false;
	err = vpu_ipi_send(vpu->pdev, (enum ipi_id)id, msg, len);
	mdp->ipi_vpu = NULL;
	if (!err && READ_ONCE(mdp->ipi_bad_reply))
		err = -EPROTO;
	if (err)
		dev_err(&mdp->pdev->dev,
			"vpu_ipi_send fail status %d\n", err);
	mutex_unlock(&mdp->vpulock);

	return err;
}

static int mtk_mdp_vpu_send_ap_ipi(struct mtk_mdp_vpu *vpu, uint32_t msg_id)
{
	int err;
	struct mdp_ipi_comm msg;

	msg.msg_id = msg_id;
	msg.ipi_id = IPI_MDP;
	msg.vpu_inst_addr = vpu->inst_addr;
	msg.ap_inst = (unsigned long)vpu;
	err = mtk_mdp_vpu_send_msg((void *)&msg, sizeof(msg), vpu, IPI_MDP);
	if (!err && vpu->failure)
		err = -EINVAL;

	return err;
}

int mtk_mdp_vpu_init(struct mtk_mdp_vpu *vpu)
{
	int err;
	struct mdp_ipi_init msg;
	struct mtk_mdp_ctx *ctx = vpu_to_ctx(vpu);

	vpu->pdev = ctx->mdp_dev->vpu_dev;

	msg.msg_id = AP_MDP_INIT;
	msg.ipi_id = IPI_MDP;
	msg.ap_inst = (unsigned long)vpu;
	err = mtk_mdp_vpu_send_msg((void *)&msg, sizeof(msg), vpu, IPI_MDP);
	if (!err && vpu->failure)
		err = -EINVAL;

	return err;
}

int mtk_mdp_vpu_deinit(struct mtk_mdp_vpu *vpu)
{
	return mtk_mdp_vpu_send_ap_ipi(vpu, AP_MDP_DEINIT);
}

int mtk_mdp_vpu_process(struct mtk_mdp_vpu *vpu)
{
	return mtk_mdp_vpu_send_ap_ipi(vpu, AP_MDP_PROCESS);
}
