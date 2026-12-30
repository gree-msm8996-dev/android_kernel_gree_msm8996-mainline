// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/string.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvs.h"
#include "q6voice-common.h"

#define VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x00011140
#define VSS_IVOLUME_CMD_MUTE_V2				0x0001138B
#define VSS_IVOLUME_DIRECTION_TX			0
#define VSS_IVOLUME_MUTE_OFF				0
#define DEFAULT_MUTE_RAMP_DURATION			500

struct vss_istream_cmd_create_passive_control_session_cmd {
	struct apr_hdr hdr;

	/* A variable-sized stream name. */
	char name[20];
} __packed;

struct vss_ivolume_cmd_mute_v2 {
	struct apr_hdr hdr;

	u16 direction;
	u16 mute_flag;
	u16 ramp_duration_ms;
} __packed;

static const char *q6cvs_session_name(enum q6voice_path_type path)
{
	switch (path) {
	case Q6VOICE_PATH_VOICE:
		return "default modem voice";
	case Q6VOICE_PATH_VOLTE:
		/* G0345D MSM8996 MPSS uses VOICEMMODE1 (0x11C05000) for VoLTE */
		return "11C05000";
	default:
		return NULL;
	}
}

struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path)
{
	struct vss_istream_cmd_create_passive_control_session_cmd cmd;
	const char *session_name;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.opcode = VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION;

	session_name = q6cvs_session_name(path);
	if (session_name) {
		size_t n = strscpy(cmd.name, session_name, sizeof(cmd.name));
		cmd.hdr.pkt_size = sizeof(struct apr_hdr) + n + 1;
	} else {
		cmd.hdr.pkt_size = sizeof(cmd);
	}

	return q6voice_session_create(Q6VOICE_SERVICE_CVS, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_session_create);

int q6cvs_set_tx_mute(struct q6voice_session *cvs, bool mute)
{
	struct vss_ivolume_cmd_mute_v2 cmd;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOLUME_CMD_MUTE_V2;
	cmd.direction = VSS_IVOLUME_DIRECTION_TX;
	cmd.mute_flag = mute ? 1 : VSS_IVOLUME_MUTE_OFF;
	cmd.ramp_duration_ms = DEFAULT_MUTE_RAMP_DURATION;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_set_tx_mute);

static int q6cvs_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVS);
}

static const struct of_device_id q6cvs_device_id[]  = {
	{ .compatible = "qcom,q6cvs" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvs_device_id);

static struct apr_driver qcom_q6cvs_driver = {
	.probe = q6cvs_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvs",
		.of_match_table = of_match_ptr(q6cvs_device_id),
	},
};

module_apr_driver(qcom_q6cvs_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Stream");
MODULE_LICENSE("GPL v2");
