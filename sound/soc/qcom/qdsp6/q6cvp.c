// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvp.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_DIRECTION_RX	0
#define VSS_IVOCPROC_DIRECTION_TX	1
#define VSS_IVOCPROC_DIRECTION_RX_TX	2

#define VSS_IVOCPROC_PORT_ID_NONE	0xFFFF

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_DM_FLUENCE		0x00010F72

#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77
/* Stock G0345D ACDB voice topology IDs returned for its handset/speaker
 * voice calibration (rx acdb 7/14, tx acdb 4/11). */
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_G0345D		0x00010F8A
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_G0345D		0x00010F89

#define VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING		0x00010F7C
#define VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING		0x00010F7D

#define VSS_ICOMMON_CAL_NETWORK_ID_NONE			0x0001135E

#define VSS_IVOCPROC_CMD_ENABLE				0x000100C6
#define VSS_IVOCPROC_CMD_DISABLE			0x000110E1

#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2	0x000112BF
#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3	0x00013169
#define VSS_IVOCPROC_CMD_SET_DEVICE_V3			0x0001316A
#define VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS	0x00013199
#define VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT		0x00013198
#define VSS_IVOLUME_CMD_SET_STEP			0x000112C2
#define VSS_IVOLUME_DIRECTION_RX			1
#define VSS_ICOMMON_CMD_SET_PARAM_V2			0x0001133D
#define VSS_ICOMMON_CMD_SET_PARAM_V3			0x00013245
#define VSS_MODULE_CVD_GENERIC				0x0001316E
#define VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO		0x00013253
#define VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO		0x00013254
#define VSS_NUM_CHANNELS_MAX				8

struct vss_ivocproc_cmd_topology_set_dev_channels {
	struct apr_hdr hdr;
	u16 tx_num_channels;
	u16 rx_num_channels;
} __packed;

struct vss_param_endpoint_media_format_info {
	u32 port_id;
	u16 num_channels;
	u16 bits_per_sample;
	u32 sample_rate;
	u8 channel_mapping[VSS_NUM_CHANNELS_MAX];
} __packed;

struct vss_icommon_param_hdr_v1 {
	u32 module_id;
	u32 param_id;
	u16 param_size;
	u16 reserved;
} __packed;

struct vss_icommon_param_hdr_v3 {
	u32 module_id;
	u16 instance_id;
	u16 reserved;
	u32 param_id;
	u32 param_size;
} __packed;

struct vss_icommon_cmd_set_param_v1 {
	struct apr_hdr hdr;
	u32 mem_handle;
	u64 mem_address;
	u32 payload_size;
	struct vss_icommon_param_hdr_v1 phdr;
	struct vss_param_endpoint_media_format_info media_format;
} __packed;

struct vss_icommon_cmd_set_param_v3 {
	struct apr_hdr hdr;
	u32 mem_handle;
	u64 mem_address;
	u32 payload_size;
	struct vss_icommon_param_hdr_v3 phdr;
	struct vss_param_endpoint_media_format_info media_format;
} __packed;

struct vss_ivocproc_cmd_create_full_control_session_v2_cmd {
	struct apr_hdr hdr;

	/*
	 * Vocproc direction. The supported values:
	 * VSS_IVOCPROC_DIRECTION_RX
	 * VSS_IVOCPROC_DIRECTION_TX
	 * VSS_IVOCPROC_DIRECTION_RX_TX
	 */
	u16 direction;

	/*
	 * Tx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 tx_port_id;

	/*
	 * Tx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 tx_topology_id;

	/*
	 * Rx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 rx_port_id;

	/*
	 * Rx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 rx_topology_id;

	/* Voice calibration profile ID. */
	u32 profile_id;

	/*
	 * Vocproc mode. The supported values:
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING
	 */
	u32 vocproc_mode;

	/*
	 * Port ID to which the vocproc connects for receiving echo
	 * cancellation reference signal. If a port ID is not being supplied,
	 * set this to #VSS_IVOCPROC_PORT_ID_NONE. This parameter value is
	 * ignored when the vocproc_mode parameter is set to
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING.
	 */
	u16 ec_ref_port_id;

	/*
	 * Session name string used to identify a session that can be shared
	 * with passive controllers (optional).
	 */
	char name[20];
} __packed;

static struct q6voice_session *
q6cvp_create_session_topo(enum q6voice_path_type path, u16 tx_port, u16 rx_port,
			  u32 opcode, u32 tx_topo, u32 rx_topo)
{
	struct vss_ivocproc_cmd_create_full_control_session_v2_cmd cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = opcode;
	cmd.tx_topology_id = tx_topo;
	cmd.rx_topology_id = rx_topo;
	cmd.direction = VSS_IVOCPROC_DIRECTION_RX_TX;
	cmd.tx_port_id = tx_port;
	cmd.rx_port_id = rx_port;
	cmd.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE;
	cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
	cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;

	return q6voice_session_create(Q6VOICE_SERVICE_CVP, path, &cmd.hdr);
}

struct q6voice_session *q6cvp_session_create_v2_topo(enum q6voice_path_type path,
						     u16 tx_port, u16 rx_port,
						     u32 tx_topo, u32 rx_topo)
{
	return q6cvp_create_session_topo(path, tx_port, rx_port,
					 VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2,
					 tx_topo, rx_topo);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create_v2_topo);

struct q6voice_session *q6cvp_session_create_v3_topo(enum q6voice_path_type path,
						     u16 tx_port, u16 rx_port,
						     u32 tx_topo, u32 rx_topo)
{
	return q6cvp_create_session_topo(path, tx_port, rx_port,
					 VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3,
					 tx_topo, rx_topo);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create_v3_topo);

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port)
{
	return q6cvp_session_create_v2_topo(path, tx_port, rx_port,
					    VSS_IVOCPROC_TOPOLOGY_ID_TX_G0345D,
					    VSS_IVOCPROC_TOPOLOGY_ID_RX_G0345D);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create);

struct q6voice_session *q6cvp_session_create_v3(enum q6voice_path_type path,
						u16 tx_port, u16 rx_port)
{
	return q6cvp_session_create_v3_topo(path, tx_port, rx_port,
					    VSS_IVOCPROC_TOPOLOGY_ID_TX_G0345D,
					    VSS_IVOCPROC_TOPOLOGY_ID_RX_G0345D);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create_v3);

struct vss_ivocproc_cmd_set_device_v3 {
	struct apr_hdr hdr;
	u16 tx_port_id;
	u32 tx_topology_id;
	u16 rx_port_id;
	u32 rx_topology_id;
	u32 vocproc_mode;
	u16 ec_ref_port_id;
} __packed;

int q6cvp_set_device_topo(struct q6voice_session *cvp, u16 tx_port, u16 rx_port,
			  u32 tx_topo, u32 rx_topo)
{
	struct vss_ivocproc_cmd_set_device_v3 cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_SET_DEVICE_V3;
	cmd.tx_port_id = tx_port;
	cmd.rx_port_id = rx_port;
	cmd.tx_topology_id = tx_topo;
	cmd.rx_topology_id = rx_topo;
	cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
	cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_set_device_topo);

int q6cvp_set_device(struct q6voice_session *cvp, u16 tx_port, u16 rx_port)
{
	return q6cvp_set_device_topo(cvp, tx_port, rx_port,
				     VSS_IVOCPROC_TOPOLOGY_ID_TX_G0345D,
				     VSS_IVOCPROC_TOPOLOGY_ID_RX_G0345D);
}
EXPORT_SYMBOL_GPL(q6cvp_set_device);

int q6cvp_set_dev_channels(struct q6voice_session *cvp, u16 tx_ch, u16 rx_ch)
{
	struct vss_ivocproc_cmd_topology_set_dev_channels cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_TOPOLOGY_SET_DEV_CHANNELS;
	cmd.tx_num_channels = tx_ch;
	cmd.rx_num_channels = rx_ch;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_set_dev_channels);

int q6cvp_send_media_format(struct q6voice_session *cvp, u32 port_id,
			    bool is_tx, u16 num_channels, u32 sample_rate)
{
	struct vss_icommon_cmd_set_param_v3 cmd3;
	struct vss_icommon_cmd_set_param_v1 cmd1;
	int ret;

	/* CVD 2.3+ requires endpoint media format params before the topology
	 * commit, using SET_PARAM_V3 with a v3 parameter header. Older CVD
	 * (2.2) uses SET_PARAM_V2 with the v1 parameter header. Try the v3
	 * form first and fall back so both firmware revisions work. */
	memset(&cmd3, 0, sizeof(cmd3));
	cmd3.hdr.pkt_size = sizeof(cmd3);
	cmd3.hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V3;
	cmd3.payload_size = sizeof(struct vss_icommon_param_hdr_v3) +
			    sizeof(struct vss_param_endpoint_media_format_info);
	cmd3.phdr.module_id = VSS_MODULE_CVD_GENERIC;
	cmd3.phdr.instance_id = 0;
	cmd3.phdr.param_id = is_tx ? VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO
				   : VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO;
	cmd3.phdr.param_size = sizeof(struct vss_param_endpoint_media_format_info);
	cmd3.media_format.port_id = port_id;
	cmd3.media_format.num_channels = num_channels;
	cmd3.media_format.bits_per_sample = 16;
	cmd3.media_format.sample_rate = sample_rate;
	cmd3.media_format.channel_mapping[0] = 1;
	ret = q6voice_common_send(cvp, &cmd3.hdr);
	if (!ret)
		return 0;

	memset(&cmd1, 0, sizeof(cmd1));
	cmd1.hdr.pkt_size = sizeof(cmd1);
	cmd1.hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V2;
	cmd1.payload_size = sizeof(struct vss_icommon_param_hdr_v1) +
			    sizeof(struct vss_param_endpoint_media_format_info);
	cmd1.phdr.module_id = VSS_MODULE_CVD_GENERIC;
	cmd1.phdr.param_id = is_tx ? VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO
				   : VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO;
	cmd1.phdr.param_size = sizeof(struct vss_param_endpoint_media_format_info);
	cmd1.phdr.reserved = 0;
	cmd1.media_format.port_id = port_id;
	cmd1.media_format.num_channels = num_channels;
	cmd1.media_format.bits_per_sample = 16;
	cmd1.media_format.sample_rate = sample_rate;
	cmd1.media_format.channel_mapping[0] = 1;

	return q6voice_common_send(cvp, &cmd1.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_send_media_format);

int q6cvp_topology_commit(struct q6voice_session *cvp)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_topology_commit);


struct vss_ivolume_cmd_set_step {
	struct apr_hdr hdr;

	u16 direction;
	u32 value;
	u16 ramp_duration_ms;
} __packed;

int q6cvp_set_rx_volume_step(struct q6voice_session *cvp, u32 step,
			     u16 ramp_duration_ms)
{
	struct vss_ivolume_cmd_set_step cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOLUME_CMD_SET_STEP;
	cmd.direction = VSS_IVOLUME_DIRECTION_RX;
	cmd.value = step;
	cmd.ramp_duration_ms = ramp_duration_ms;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_set_rx_volume_step);

int q6cvp_enable(struct q6voice_session *cvp, bool state)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = state ? VSS_IVOCPROC_CMD_ENABLE : VSS_IVOCPROC_CMD_DISABLE;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_enable);

static int q6cvp_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVP);
}

static const struct of_device_id q6cvp_device_id[]  = {
	{ .compatible = "qcom,q6cvp" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvp_device_id);

static struct apr_driver qcom_q6cvp_driver = {
	.probe = q6cvp_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvp",
		.of_match_table = of_match_ptr(q6cvp_device_id),
	},
};

module_apr_driver(qcom_q6cvp_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Processor");
MODULE_LICENSE("GPL v2");
