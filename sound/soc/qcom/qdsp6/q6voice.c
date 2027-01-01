// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include "q6afe.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"
#include "q6voice-cal-data.h"

/* Stock G0345D ADSP voice calibration (extracted from ACDB). */
#define Q6VOICE_DSP_SID		1
#define VSS_IMEMORY_CMD_MAP_PHYSICAL			0x00011334
#define VSS_ISTREAM_CMD_REGISTER_STATIC_CALIBRATION_DATA	0x0001307D
#define VSS_ISTREAM_CMD_DEREGISTER_STATIC_CALIBRATION_DATA	0x0001307E
#define VSS_IVOCPROC_CMD_REGISTER_STATIC_CALIBRATION_DATA	0x00013079
#define VSS_IVOCPROC_CMD_REGISTER_DYNAMIC_CALIBRATION_DATA	0x0001307B
#define VSS_ISTREAM_CMD_REGISTER_CALIBRATION_DATA_V2	0x00011369
#define VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG		0x00011371
#define VSS_IVOCPROC_CMD_REGISTER_CALIBRATION_DATA_V2	0x00011373
#define VSS_IVOCPROC_CMD_REGISTER_VOL_CALIBRATION_DATA	0x00011374
#define VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG	0x00011372
#define VSS_IVOCPROC_CMD_DEREGISTER_STATIC_CALIBRATION_DATA	0x0001307A
#define VSS_IVOCPROC_CMD_DEREGISTER_DYNAMIC_CALIBRATION_DATA	0x0001307C
#define Q6VOICE_MAX_COL_INFO_SIZE	324

enum q6voice_cal_type {
	Q6VOICE_CAL_CVS = 0,
	Q6VOICE_CAL_STATIC,
	Q6VOICE_CAL_DYNAMIC,
	Q6VOICE_CAL_DEVCFG,
	Q6VOICE_CAL_COUNT
};

struct q6voice_cal_block {
	void *cpu;
	dma_addr_t dma_addr;
	dma_addr_t phys;
	size_t size;
	u32 mem_handle;
};

struct q6voice_cal_profile {
	struct q6voice_cal_block blocks[Q6VOICE_CAL_COUNT];
};

struct vss_imemory_table_descriptor {
	u32 mem_address_lsw;
	u32 mem_address_msw;
	u32 mem_size;
} __packed;

struct vss_imemory_block {
	u64 mem_address;
	u32 mem_size;
} __packed;

struct vss_imemory_table {
	struct vss_imemory_table_descriptor next_table_descriptor;
	struct vss_imemory_block block;
} __packed;

struct vss_imemory_cmd_map_physical {
	struct apr_hdr hdr;
	struct vss_imemory_table_descriptor table_descriptor;
	bool is_cached;
	u16 cache_line_size;
	u32 access_mask;
	u32 page_align;
	u8 min_data_width;
	u8 max_data_width;
} __packed;

struct q6voice_cal_col_reg {
	u32 cal_mem_handle;
	u32 cal_mem_address_lsw;
	u32 cal_mem_address_msw;
	u32 cal_mem_size;
	u8 column_info[Q6VOICE_MAX_COL_INFO_SIZE];
} __packed;

struct q6voice_cal_devcfg_reg {
	u32 mem_handle;
	u32 mem_address_lsw;
	u32 mem_address_msw;
	u32 mem_size;
} __packed;

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;
	/* Ports/topology currently programmed into the DSP CVP. */
	u16 tx_afe_port;
	u16 rx_afe_port;
	u32 tx_topo;
	u32 rx_topo;
	bool v3;
	bool cvs_cal_registered;
	int cal_profile;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
};

struct q6voice {
	struct device *dev;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
	u32 rx_volume_step;

	/* Calibration buffers mapped into the ADSP over the MVM session. */
	struct q6voice_cal_profile cal_profiles[2]; /* handset, speaker */
	void *cal_table;
	dma_addr_t cal_table_dma;
	dma_addr_t cal_table_phys;
	/* Keeps all calibration IOVAs safely below the 4 GiB boundary. */
	void *cal_guard;
	dma_addr_t cal_guard_dma;
};


static dma_addr_t q6voice_dsp_phys(dma_addr_t dma_addr)
{
	return dma_addr | ((dma_addr_t)Q6VOICE_DSP_SID << 32);
}

static int q6voice_cal_block_init(struct device *dev,
				  struct q6voice_cal_block *b,
				  const u8 *data, size_t size)
{
	size_t alloc_size = PAGE_ALIGN(size);

	b->cpu = dma_alloc_coherent(dev, alloc_size, &b->dma_addr, GFP_KERNEL);
	if (!b->cpu) {
		dev_err(dev, "failed to allocate voice calibration memory (%zu)\n",
			size);
		return -ENOMEM;
	}
	memcpy(b->cpu, data, size);
	b->phys = q6voice_dsp_phys(b->dma_addr);
	b->size = size;
	b->mem_handle = 0;
	return 0;
}

static void q6voice_cal_block_free(struct device *dev,
				   struct q6voice_cal_block *b)
{
	if (b->cpu) {
		dma_free_coherent(dev, PAGE_ALIGN(b->size), b->cpu, b->dma_addr);
		b->cpu = NULL;
	}
}

static int q6voice_cal_profile_init(struct device *dev,
				    struct q6voice_cal_profile *profile,
				    const u8 *cvs_data, size_t cvs_size,
				    const u8 *static_data, size_t static_size,
				    const u8 *dynamic_data, size_t dynamic_size,
				    const u8 *devcfg_data, size_t devcfg_size)
{
	int ret;

	ret = q6voice_cal_block_init(dev, &profile->blocks[Q6VOICE_CAL_CVS],
				     cvs_data, cvs_size);
	if (ret)
		return ret;
	ret = q6voice_cal_block_init(dev, &profile->blocks[Q6VOICE_CAL_STATIC],
				     static_data, static_size);
	if (ret)
		goto err_cvs;
	ret = q6voice_cal_block_init(dev, &profile->blocks[Q6VOICE_CAL_DYNAMIC],
				     dynamic_data, dynamic_size);
	if (ret)
		goto err_static;
	ret = q6voice_cal_block_init(dev, &profile->blocks[Q6VOICE_CAL_DEVCFG],
				     devcfg_data, devcfg_size);
	if (ret)
		goto err_dynamic;
	return 0;

err_dynamic:
	q6voice_cal_block_free(dev, &profile->blocks[Q6VOICE_CAL_DYNAMIC]);
err_static:
	q6voice_cal_block_free(dev, &profile->blocks[Q6VOICE_CAL_STATIC]);
err_cvs:
	q6voice_cal_block_free(dev, &profile->blocks[Q6VOICE_CAL_CVS]);
	return ret;
}

static void q6voice_cal_profile_free(struct device *dev,
				     struct q6voice_cal_profile *profile)
{
	int i;

	for (i = 0; i < Q6VOICE_CAL_COUNT; i++)
		q6voice_cal_block_free(dev, &profile->blocks[i]);
}

#define Q6VOICE_CAL_GUARD_SIZE		SZ_64K

static int q6voice_cal_init(struct q6voice *v)
{
	int ret;

	/* The LPASS SMMU allocates IOVAs top-down from 4 GiB. A block that
	 * ends exactly at 4 GiB (0xfffff000..0x100000000) is rejected by the
	 * ADSP MAP_PHYSICAL command with ADSP_EFAILED, so reserve the top
	 * 64 KiB first. */
	v->cal_guard = dma_alloc_coherent(v->dev, Q6VOICE_CAL_GUARD_SIZE,
					  &v->cal_guard_dma, GFP_KERNEL);
	if (!v->cal_guard) {
		dev_err(v->dev, "failed to allocate voice calibration guard\n");
		return -ENOMEM;
	}

	ret = q6voice_cal_profile_init(v->dev, &v->cal_profiles[0],
				       q6voice_cal_cvs_static,
				       sizeof(q6voice_cal_cvs_static),
				       q6voice_cal_hand_static,
				       sizeof(q6voice_cal_hand_static),
				       q6voice_cal_hand_dynamic,
				       sizeof(q6voice_cal_hand_dynamic),
				       q6voice_cal_hand_devcfg,
				       sizeof(q6voice_cal_hand_devcfg));
	if (ret)
		goto err_guard;

	ret = q6voice_cal_profile_init(v->dev, &v->cal_profiles[1],
				       q6voice_cal_cvs_static,
				       sizeof(q6voice_cal_cvs_static),
				       q6voice_cal_spk_static,
				       sizeof(q6voice_cal_spk_static),
				       q6voice_cal_spk_dynamic,
				       sizeof(q6voice_cal_spk_dynamic),
				       q6voice_cal_spk_devcfg,
				       sizeof(q6voice_cal_spk_devcfg));
	if (ret) {
		q6voice_cal_profile_free(v->dev, &v->cal_profiles[0]);
		goto err_guard;
	}

	v->cal_table = dma_alloc_coherent(v->dev, PAGE_SIZE,
					  &v->cal_table_dma, GFP_KERNEL);
	if (!v->cal_table) {
		dev_err(v->dev, "failed to allocate voice calibration table\n");
		q6voice_cal_profile_free(v->dev, &v->cal_profiles[0]);
		q6voice_cal_profile_free(v->dev, &v->cal_profiles[1]);
		goto err_guard;
	}
	v->cal_table_phys = q6voice_dsp_phys(v->cal_table_dma);
	return 0;

err_guard:
	dma_free_coherent(v->dev, Q6VOICE_CAL_GUARD_SIZE, v->cal_guard,
			  v->cal_guard_dma);
	v->cal_guard = NULL;
	return ret;
}

static void q6voice_cal_free(struct q6voice *v)
{
	if (v->cal_table) {
		dma_free_coherent(v->dev, PAGE_SIZE, v->cal_table,
				  v->cal_table_dma);
		v->cal_table = NULL;
	}
	q6voice_cal_profile_free(v->dev, &v->cal_profiles[0]);
	q6voice_cal_profile_free(v->dev, &v->cal_profiles[1]);
	if (v->cal_guard) {
		dma_free_coherent(v->dev, Q6VOICE_CAL_GUARD_SIZE,
				  v->cal_guard, v->cal_guard_dma);
		v->cal_guard = NULL;
	}
}

static int q6voice_map_cal_block(struct q6voice *v,
				 struct q6voice_session *mvm,
				 struct q6voice_cal_block *b)
{
	struct vss_imemory_cmd_map_physical cmd;
	struct vss_imemory_table *table = v->cal_table;
	u32 map_handle = 0;
	int ret;

	memset(table, 0, sizeof(*table));
	table->block.mem_address = b->phys;
	table->block.mem_size = PAGE_ALIGN(b->size);
	dev_info(v->dev, "map cal block size %u at dma %pad phys %pad table %pad\n",
		 b->size, &b->dma_addr, &b->phys, &v->cal_table_phys);

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IMEMORY_CMD_MAP_PHYSICAL;
	cmd.table_descriptor.mem_address_lsw = lower_32_bits(v->cal_table_phys);
	cmd.table_descriptor.mem_address_msw = upper_32_bits(v->cal_table_phys);
	cmd.table_descriptor.mem_size = sizeof(*table);
	cmd.is_cached = true;
	cmd.cache_line_size = 128;
	cmd.access_mask = 3;
	cmd.page_align = PAGE_SIZE;
	cmd.min_data_width = 8;
	cmd.max_data_width = 64;

	ret = q6voice_common_send_map(mvm, &cmd.hdr, &map_handle);
	if (ret) {
		dev_warn(v->dev, "failed to map calibration memory: %d\n", ret);
		return ret;
	}
	b->mem_handle = map_handle;
	return 0;
}

static int q6voice_cvp_register_cal(struct q6voice_session *cvp,
				    u32 opcode,
				    struct q6voice_cal_block *b,
				    const u8 *column_info,
				    size_t column_size)
{
	struct {
		struct apr_hdr hdr;
		struct q6voice_cal_col_reg data;
	} __packed cmd;

	if (column_size > sizeof(cmd.data.column_info))
		return -EINVAL;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = opcode;
	cmd.data.cal_mem_handle = b->mem_handle;
	cmd.data.cal_mem_address_lsw = lower_32_bits(b->phys);
	cmd.data.cal_mem_address_msw = upper_32_bits(b->phys);
	cmd.data.cal_mem_size = b->size;
	if (column_info)
		memcpy(cmd.data.column_info, column_info, column_size);
	return q6voice_common_send(cvp, &cmd.hdr);
}

static int q6voice_cvp_register_devcfg(struct q6voice_session *cvp,
				       struct q6voice_cal_block *b)
{
	struct {
		struct apr_hdr hdr;
		struct q6voice_cal_devcfg_reg data;
	} __packed cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG;
	cmd.data.mem_handle = b->mem_handle;
	cmd.data.mem_address_lsw = lower_32_bits(b->phys);
	cmd.data.mem_address_msw = upper_32_bits(b->phys);
	cmd.data.mem_size = b->size;
	return q6voice_common_send(cvp, &cmd.hdr);
}

static int q6voice_register_cvp_calibration(struct q6voice *v,
					    struct q6voice_cal_profile *profile,
					    struct q6voice_session *mvm,
					    struct q6voice_session *cvp)
{
	struct q6voice_cal_block *blocks = profile->blocks;
	int i, ret;

	for (i = 0; i < Q6VOICE_CAL_COUNT; i++) {
		/* Like downstream, keep ADSP mappings alive for the lifetime
		 * of the calibration memory instead of remapping on every
		 * call session (duplicate maps return ADSP_EFAILED). */
		if (blocks[i].mem_handle)
			continue;
		ret = q6voice_map_cal_block(v, mvm, &blocks[i]);
		if (ret)
			return ret;
	}

	ret = q6voice_cvp_register_devcfg(cvp, &blocks[Q6VOICE_CAL_DEVCFG]);
	if (ret) {
		dev_warn(v->dev, "CVP device config register failed: %d\n", ret);
		return ret;
	}

	ret = q6voice_cvp_register_cal(cvp,
				       VSS_IVOCPROC_CMD_REGISTER_STATIC_CALIBRATION_DATA,
				       &blocks[Q6VOICE_CAL_STATIC],
				       q6voice_cal_static_col,
				       sizeof(q6voice_cal_static_col));
	if (ret) {
		dev_warn(v->dev, "CVP static calibration register failed: %d\n",
			 ret);
		return ret;
	}

	ret = q6voice_cvp_register_cal(cvp,
				       VSS_IVOCPROC_CMD_REGISTER_DYNAMIC_CALIBRATION_DATA,
				       &blocks[Q6VOICE_CAL_DYNAMIC],
				       q6voice_cal_dynamic_col,
				       sizeof(q6voice_cal_dynamic_col));
	if (ret)
		dev_warn(v->dev, "CVP volume calibration register failed: %d\n",
			 ret);
	return ret;
}

static int q6voice_deregister_cvp_calibration(struct q6voice *v,
					      struct q6voice_session *cvp)
{
	struct apr_pkt cmd;
	int ret;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_DEREGISTER_DYNAMIC_CALIBRATION_DATA;
	ret = q6voice_common_send(cvp, &cmd.hdr);
	if (ret)
		dev_warn(v->dev, "CVP volume calibration dereg failed: %d\n", ret);

	cmd.hdr.opcode = VSS_IVOCPROC_CMD_DEREGISTER_STATIC_CALIBRATION_DATA;
	ret = q6voice_common_send(cvp, &cmd.hdr);
	if (ret)
		dev_warn(v->dev, "CVP static calibration dereg failed: %d\n", ret);

	cmd.hdr.opcode = VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG;
	ret = q6voice_common_send(cvp, &cmd.hdr);
	if (ret)
		dev_warn(v->dev, "CVP device config dereg failed: %d\n", ret);

	return 0;
}

static void q6voice_register_calibration(struct q6voice *v,
					 struct q6voice_path_runtime *runtime,
					 struct q6voice_cal_profile *profile,
					 struct q6voice_session *mvm,
					 struct q6voice_session *cvs,
					 struct q6voice_session *cvp)
{
	struct q6voice_cal_block *blocks = profile->blocks;
	int i, ret;

	for (i = 0; i < Q6VOICE_CAL_COUNT; i++) {
		if (blocks[i].mem_handle)
			continue;
		ret = q6voice_map_cal_block(v, mvm, &blocks[i]);
		if (ret)
			return;
	}

	/* Same order as stock voice_setup_vocproc(). CVS calibration is
	 * common to all devices and is only registered once per session;
	 * de-register it before destroying that session as downstream does. */
	if (!runtime->cvs_cal_registered) {
		ret = q6voice_cvp_register_cal(cvs,
					       VSS_ISTREAM_CMD_REGISTER_STATIC_CALIBRATION_DATA,
					       &blocks[Q6VOICE_CAL_CVS],
					       q6voice_cal_static_col,
					       sizeof(q6voice_cal_static_col));
		if (ret)
			dev_warn(v->dev, "CVS calibration register failed: %d\n", ret);
		else
			runtime->cvs_cal_registered = true;
	}

	q6voice_register_cvp_calibration(v, profile, mvm, cvp);
}

static int q6voice_deregister_cvs_calibration(struct q6voice_session *cvs)
{
	struct apr_pkt cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_ISTREAM_CMD_DEREGISTER_STATIC_CALIBRATION_DATA;
	return q6voice_common_send(cvs, &cmd.hdr);
}

static int q6voice_path_start(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm, *cvs, *cvp;
	int ret;

	dev_dbg(dev, "start path %d\n", p->type);

	mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm))
			return PTR_ERR(mvm);
		p->runtime->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	{
		int verr = q6voice_common_get_version(mvm);
		if (verr)
			dev_warn(dev, "CVD version query failed: %d\n", verr);
	}

	cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];
	if (!cvs) {
		cvs = q6cvs_session_create(p->type);
		if (IS_ERR(cvs))
			return PTR_ERR(cvs);
		p->runtime->sessions[Q6VOICE_SERVICE_CVS] = cvs;
	}

	/*
	 * Downstream sends the dual control policy after both the MVM and the
	 * passive CVS sessions exist, and before setting up the CVP. The modem
	 * needs the matching passive CVS controller attached while the vocproc
	 * is configured.
	 */
	ret = q6mvm_set_dual_control(mvm);
	if (ret) {
		dev_err(dev, "failed to set dual control: %d\n", ret);
		return ret;
	}

	cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	if (!cvp) {
		u16 tx_port = q6afe_get_port_id(p->tx_port);
		u16 rx_port = q6afe_get_port_id(p->rx_port);
		static const struct {
			const char *label;
			bool v3;
			bool set_dev;
			u32 tx_topo;
			u32 rx_topo;
		} tries[] = {
			{ "V3-DEFAULT",        true,  false, Q6CVP_TOPO_TX_SM_ECNS, Q6CVP_TOPO_RX_DEFAULT },
			{ "V3-DEFAULT-SETDEV", true,  true,  Q6CVP_TOPO_TX_SM_ECNS, Q6CVP_TOPO_RX_DEFAULT },
			{ "V3-NONE",           true,  false, Q6CVP_TOPO_NONE,       Q6CVP_TOPO_NONE },
			{ "V2-DEFAULT",        false, false, Q6CVP_TOPO_TX_SM_ECNS, Q6CVP_TOPO_RX_DEFAULT },
		};
		int i;

		cvp = ERR_PTR(-EIO);
		for (i = 0; i < ARRAY_SIZE(tries); i++) {
			struct q6voice_session *cand;
			int err;

			if (tries[i].v3) {
				cand = q6cvp_session_create_v3_topo(p->type, tx_port, rx_port,
								    tries[i].tx_topo,
								    tries[i].rx_topo);
				if (IS_ERR(cand)) {
					dev_warn(dev, "CVP %s create failed: %ld\n",
						 tries[i].label, PTR_ERR(cand));
					continue;
				}
				if (tries[i].set_dev) {
					err = q6cvp_set_device_topo(cand, tx_port, rx_port,
								    tries[i].tx_topo,
								    tries[i].rx_topo);
					if (err)
						dev_warn(dev, "CVP %s set device failed: %d\n",
							 tries[i].label, err);
				}
				err = q6cvp_set_dev_channels(cand, 1, 1);
				if (err)
					dev_warn(dev, "CVP %s set dev channels failed: %d\n",
						 tries[i].label, err);
				/* This ADSP reports CVD 2.2; stock only sends the
				 * endpoint media format on CVD >= 2.3. Sending it here
				 * returns ADSP_EUNSUPPORTED (-5). */
				err = q6cvp_topology_commit(cand);
				if (err) {
					dev_warn(dev, "CVP %s topology commit failed: %d\n",
						 tries[i].label, err);
					q6voice_session_release(cand);
					continue;
				}
			} else {
				cand = q6cvp_session_create_v2_topo(p->type, tx_port, rx_port,
								    tries[i].tx_topo,
								    tries[i].rx_topo);
				if (IS_ERR(cand)) {
					dev_warn(dev, "CVP %s create failed: %ld\n",
						 tries[i].label, PTR_ERR(cand));
					continue;
				}
			}
			dev_info(dev, "q6voice: CVP %s ready tx=%#x rx=%#x topo=%#x/%#x\n",
				 tries[i].label, tx_port, rx_port,
				 tries[i].tx_topo, tries[i].rx_topo);
			cvp = cand;
			break;
		}
		if (IS_ERR(cvp))
			return PTR_ERR(cvp);
		p->runtime->sessions[Q6VOICE_SERVICE_CVP] = cvp;
		p->runtime->tx_afe_port = tx_port;
		p->runtime->rx_afe_port = rx_port;
		p->runtime->tx_topo = tries[i].tx_topo;
		p->runtime->rx_topo = tries[i].rx_topo;
		p->runtime->v3 = tries[i].v3;
	}
	p->runtime->cal_profile = (p->rx_port == QUATERNARY_MI2S_RX) ? 1 : 0;
	q6voice_register_calibration(p->v, p->runtime,
				     &p->v->cal_profiles[p->runtime->cal_profile],
				     mvm, cvs, cvp);

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		return ret;
	}

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		q6cvp_enable(cvp, false);
		return ret;
	}

	/* Like downstream, configure RX volume and unmute TX before the
	 * modem-controlled voice stream is started. */
	ret = q6cvp_set_rx_volume_step(cvp, READ_ONCE(p->v->rx_volume_step), 20);
	if (ret)
		dev_warn(dev, "q6voice: CVP RX volume step failed: %d\n", ret);

	ret = q6cvs_set_tx_mute(cvs, false);
	if (ret)
		dev_warn(dev, "q6voice: CVS TX unmute failed: %d\n", ret);

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto start_err;
	}

	return 0;

start_err:
	q6mvm_attach(mvm, cvp, false);
	q6cvp_enable(cvp, false);
	return ret;
}

int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime) {
		p->runtime = kzalloc(sizeof(*p->runtime), GFP_KERNEL);
		if (!p->runtime) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (p->runtime->started & BIT(capture)) {
		ret = -EALREADY;
		goto out;
	}

	p->runtime->started |= BIT(capture);

	/* FIXME: For now we only start if both RX/TX are active */
	if (p->runtime->started != 3)
		goto out;

	ret = q6voice_path_start(p);
	if (ret) {
		p->runtime->started &= ~BIT(capture);
		dev_err(v->dev, "failed to start path %d: %d\n", path, ret);
		goto out;
	}

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_start);

static void q6voice_path_stop(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	int ret;

	dev_dbg(dev, "stop path %d\n", p->type);

	ret = q6mvm_start(mvm, false);
	if (ret)
		dev_err(dev, "failed to stop voice: %d\n", ret);

	ret = q6mvm_attach(mvm, cvp, false);
	if (ret)
		dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);

	ret = q6cvp_enable(cvp, false);
	if (ret)
		dev_err(dev, "failed to disable cvp: %d\n", ret);
}

static void q6voice_path_release_sessions(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	struct q6voice_session *cvs = runtime->sessions[Q6VOICE_SERVICE_CVS];
	enum q6voice_service_type svc;
	int ret;

	if (runtime->cvs_cal_registered && cvs) {
		ret = q6voice_deregister_cvs_calibration(cvs);
		if (ret)
			dev_warn(p->v->dev, "q6voice: CVS calibration dereg failed: %d\n",
				 ret);
		runtime->cvs_cal_registered = false;
	}

	for (svc = 0; svc < Q6VOICE_SERVICE_COUNT; ++svc) {
		if (runtime->sessions[svc]) {
			q6voice_session_release(runtime->sessions[svc]);
			runtime->sessions[svc] = NULL;
		}
	}
	runtime->tx_afe_port = 0;
	runtime->rx_afe_port = 0;
	runtime->tx_topo = 0;
	runtime->rx_topo = 0;
	runtime->v3 = false;
	runtime->cal_profile = 0;
}

static void q6voice_path_destroy(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;

	q6voice_path_release_sessions(p);

	p->runtime = NULL;
	kfree(runtime);
}

int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime || !(p->runtime->started & BIT(capture)))
		goto out;

	if (p->runtime->started == 3) {
		q6voice_path_stop(p);
		/*
		 * Release the DSP sessions as well, otherwise reopening the
		 * capture stream while playback stays open would reuse a CVP
		 * still configured for the previous RX endpoint and register
		 * its calibration a second time.
		 */
		q6voice_path_release_sessions(p);
	}

	p->runtime->started &= ~BIT(capture);

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	enum q6voice_path_type path;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime) {
			dev_warn(v->dev,
				 "q6voice_remove() called while path %d is active\n",
				 path);

			if (p->runtime->started == 3)
				q6voice_path_stop(p);
			q6voice_path_destroy(p);
		}
		mutex_unlock(&p->lock);
		mutex_destroy(&p->lock);
	}

	q6voice_cal_free(v);
}

struct q6voice *q6voice_create(struct device *dev)
{
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		mutex_init(&p->lock);
	}

	ret = q6voice_cal_init(v);
	if (ret)
		return ERR_PTR(ret);

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret) {
		q6voice_cal_free(v);
		return ERR_PTR(ret);
	}

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

/* Reprogram the active CVP for a new AFE endpoint without destroying the MVM,
 * CVS or CVP sessions. Mirrors stock voc_disable_device()/voc_enable_device():
 * pause the modem voice stream, swap the device/config/calibration, commit the
 * topology and resume. This avoids tearing down q6voice and reopening PCMs
 * when switching between earpiece and speaker during a call. */
int q6voice_update_ports(struct q6voice *v, enum q6voice_path_type path)
{
	struct q6voice_path *p = &v->paths[path];
	struct q6voice_path_runtime *rt = p->runtime;
	struct q6voice_session *mvm, *cvp;
	u16 tx_port, rx_port;
	int profile, ret = 0;

	mutex_lock(&p->lock);
	if (!rt || rt->started != 3) {
		ret = -EINVAL;
		goto out;
	}
	if (!p->tx_port || !p->rx_port) {
		ret = -EINVAL;
		goto out;
	}
	if (!rt->v3) {
		dev_warn(v->dev, "q6voice: runtime switch requires V3 CVP\n");
		ret = -EOPNOTSUPP;
		goto out;
	}

	tx_port = q6afe_get_port_id(p->tx_port);
	rx_port = q6afe_get_port_id(p->rx_port);
	if (tx_port == rt->tx_afe_port && rx_port == rt->rx_afe_port) {
		ret = 0;
		goto out;
	}

	mvm = rt->sessions[Q6VOICE_SERVICE_MVM];
	cvp = rt->sessions[Q6VOICE_SERVICE_CVP];
	profile = (p->rx_port == QUATERNARY_MI2S_RX) ? 1 : 0;

	dev_info(v->dev,
		 "q6voice: runtime switch path %d tx=%#x rx=%#x profile=%d\n",
		 path, tx_port, rx_port, profile);

	q6mvm_pause(mvm);

	if (profile != rt->cal_profile)
		q6voice_deregister_cvp_calibration(v, cvp);

	ret = q6cvp_set_device_topo(cvp, tx_port, rx_port,
				   rt->tx_topo, rt->rx_topo);
	if (ret)
		dev_warn(v->dev, "q6voice: set_device failed: %d\n", ret);

	ret = q6cvp_set_dev_channels(cvp, 1, 1);
	if (ret)
		dev_warn(v->dev, "q6voice: set_dev_channels failed: %d\n", ret);

	ret = q6cvp_topology_commit(cvp);
	if (ret)
		dev_warn(v->dev, "q6voice: topology commit failed: %d\n", ret);

	if (profile != rt->cal_profile) {
		q6voice_register_cvp_calibration(v,
						 &v->cal_profiles[profile],
						 mvm, cvp);
		rt->cal_profile = profile;
	}

	ret = q6mvm_start(mvm, true);
	if (ret)
		dev_warn(v->dev, "q6voice: resume voice failed: %d\n", ret);
	else {
		struct q6voice_session *cvs =
			rt->sessions[Q6VOICE_SERVICE_CVS];

		if (cvs)
			q6cvs_set_tx_mute(cvs, false);
		q6cvp_set_rx_volume_step(cvp,
					 READ_ONCE(v->rx_volume_step), 20);
	}

	rt->tx_afe_port = tx_port;
	rt->rx_afe_port = rx_port;

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_update_ports);

int q6voice_set_rx_volume_step(struct q6voice *v, u32 step, u16 ramp_ms)
{
	int ret = 0;
	int i;

	if (step > 5)
		return -EINVAL;

	WRITE_ONCE(v->rx_volume_step, step);
	for (i = 0; i < Q6VOICE_PATH_COUNT; i++) {
		struct q6voice_path *p = &v->paths[i];
		struct q6voice_session *cvp;

		mutex_lock(&p->lock);
		if (p->runtime) {
			cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
			if (cvp)
				ret = q6cvp_set_rx_volume_step(cvp, step, ramp_ms);
		}
		mutex_unlock(&p->lock);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_rx_volume_step);

u32 q6voice_get_rx_volume_step(struct q6voice *v)
{
	return READ_ONCE(v->rx_volume_step);
}
EXPORT_SYMBOL_GPL(q6voice_get_rx_volume_step);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_port;
	else
		return p->rx_port;
}
EXPORT_SYMBOL_GPL(q6voice_get_port);

void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_port = index;
	else
		p->rx_port = index;
}
EXPORT_SYMBOL_GPL(q6voice_set_port);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL v2");
