/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

struct q6voice_session;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port);
#define Q6CVP_TOPO_TX_G0345D	0x00010F89
#define Q6CVP_TOPO_RX_G0345D	0x00010F8A
#define Q6CVP_TOPO_TX_SM_ECNS	0x00010F71
#define Q6CVP_TOPO_RX_DEFAULT	0x00010F77
#define Q6CVP_TOPO_NONE		0x00010F70

struct q6voice_session *q6cvp_session_create_v3(enum q6voice_path_type path,
						u16 tx_port, u16 rx_port);
struct q6voice_session *q6cvp_session_create_v3_topo(enum q6voice_path_type path,
						     u16 tx_port, u16 rx_port,
						     u32 tx_topo, u32 rx_topo);
struct q6voice_session *q6cvp_session_create_v2_topo(enum q6voice_path_type path,
						     u16 tx_port, u16 rx_port,
						     u32 tx_topo, u32 rx_topo);
int q6cvp_set_device(struct q6voice_session *cvp, u16 tx_port, u16 rx_port);
int q6cvp_set_device_topo(struct q6voice_session *cvp, u16 tx_port, u16 rx_port,
			  u32 tx_topo, u32 rx_topo);
int q6cvp_set_dev_channels(struct q6voice_session *cvp, u16 tx_ch, u16 rx_ch);
int q6cvp_send_media_format(struct q6voice_session *cvp, u32 port_id,
			    bool is_tx, u16 num_channels, u32 sample_rate);
int q6cvp_topology_commit(struct q6voice_session *cvp);
int q6cvp_set_rx_volume_step(struct q6voice_session *cvp, u32 step,
			     u16 ramp_duration_ms);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);

#endif /*_Q6_CVP_H */
