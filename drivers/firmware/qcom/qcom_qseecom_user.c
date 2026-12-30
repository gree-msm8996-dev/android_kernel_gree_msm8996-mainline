// SPDX-License-Identifier: GPL-2.0-only
/*
 * Userspace /dev/qseecom and legacy /dev/ion compat bridge on top of
 * mainline qcom_scm for Qualcomm MSM8996 QSEE Trusted Applications.
 */

#include <linux/clk.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/ioctl.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/firmware/qcom/qcom_scm.h>

#include "qcom_scm.h"

/* ======================== Legacy /dev/ion compat ======================== */

#define ION_IOC_MAGIC		'I'

struct compat_ion_allocation_data {
	u64 len;
	u64 align;
	u32 heap_id_mask;
	u32 flags;
	s32 handle;
	s32 pad;
};

struct compat_ion_fd_data {
	s32 handle;
	s32 fd;
};

struct compat_ion_handle_data {
	s32 handle;
};

#define COMPAT_ION_IOC_ALLOC	_IOWR(ION_IOC_MAGIC, 0, struct compat_ion_allocation_data)
#define COMPAT_ION_IOC_FREE	_IOWR(ION_IOC_MAGIC, 1, struct compat_ion_handle_data)
#define COMPAT_ION_IOC_MAP	_IOWR(ION_IOC_MAGIC, 2, struct compat_ion_fd_data)
#define COMPAT_ION_IOC_SHARE	_IOWR(ION_IOC_MAGIC, 4, struct compat_ion_fd_data)

struct qsee_ion_buf {
	struct kref ref;
	struct device *dev;
	void *vaddr;
	dma_addr_t phys;
	size_t size;
};

struct qsee_ion_client {
	struct mutex lock;
	struct idr handles;
};

static struct device *qsee_dma_dev;

static void qsee_ion_buf_free(struct kref *ref)
{
	struct qsee_ion_buf *buf = container_of(ref, struct qsee_ion_buf, ref);

	dma_free_coherent(buf->dev, buf->size, buf->vaddr, buf->phys);
	kfree(buf);
}

static void qsee_ion_buf_put(struct qsee_ion_buf *buf)
{
	kref_put(&buf->ref, qsee_ion_buf_free);
}

static struct sg_table *qsee_ion_map_dma_buf(struct dma_buf_attachment *attach,
					     enum dma_data_direction dir)
{
	struct qsee_ion_buf *buf = attach->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	ret = dma_get_sgtable(buf->dev, sgt, buf->vaddr, buf->phys, buf->size);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	sg_dma_address(sgt->sgl) = buf->phys;
	sg_dma_len(sgt->sgl) = buf->size;
	return sgt;
}

static void qsee_ion_unmap_dma_buf(struct dma_buf_attachment *attach,
				   struct sg_table *sgt,
				   enum dma_data_direction dir)
{
	sg_free_table(sgt);
	kfree(sgt);
}

static void qsee_ion_dmabuf_release(struct dma_buf *dmabuf)
{
	struct qsee_ion_buf *buf = dmabuf->priv;

	qsee_ion_buf_put(buf);
}

static int qsee_ion_dmabuf_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct qsee_ion_buf *buf = dmabuf->priv;

	return dma_mmap_coherent(buf->dev, vma, buf->vaddr, buf->phys, buf->size);
}

static const struct dma_buf_ops qsee_ion_dmabuf_ops = {
	.map_dma_buf = qsee_ion_map_dma_buf,
	.unmap_dma_buf = qsee_ion_unmap_dma_buf,
	.release = qsee_ion_dmabuf_release,
	.mmap = qsee_ion_dmabuf_mmap,
};

static int qsee_ion_open(struct inode *inode, struct file *file)
{
	struct qsee_ion_client *client;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;

	mutex_init(&client->lock);
	idr_init(&client->handles);
	file->private_data = client;
	return 0;
}

static int qsee_ion_release(struct inode *inode, struct file *file)
{
	struct qsee_ion_client *client = file->private_data;
	struct qsee_ion_buf *buf;
	int id;

	mutex_lock(&client->lock);
	idr_for_each_entry(&client->handles, buf, id)
		qsee_ion_buf_put(buf);
	idr_destroy(&client->handles);
	mutex_unlock(&client->lock);
	kfree(client);
	return 0;
}

static long qsee_ion_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qsee_ion_client *client = file->private_data;

	switch (cmd) {
	case COMPAT_ION_IOC_ALLOC: {
		struct compat_ion_allocation_data data;
		struct qsee_ion_buf *buf;
		size_t len;
		int id;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;
		len = PAGE_ALIGN(data.len);
		if (!len || len > (32 * 1024 * 1024))
			return -EINVAL;

		buf = kzalloc(sizeof(*buf), GFP_KERNEL);
		if (!buf)
			return -ENOMEM;

		buf->vaddr = dma_alloc_coherent(qsee_dma_dev, len, &buf->phys, GFP_KERNEL);
		if (!buf->vaddr) {
			kfree(buf);
			return -ENOMEM;
		}
		buf->dev = qsee_dma_dev;
		buf->size = len;
		kref_init(&buf->ref);

		mutex_lock(&client->lock);
		id = idr_alloc(&client->handles, buf, 1, 0, GFP_KERNEL);
		mutex_unlock(&client->lock);
		if (id < 0) {
			qsee_ion_buf_put(buf);
			return id;
		}
		data.handle = id;
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		return 0;
	}
	case COMPAT_ION_IOC_FREE: {
		struct compat_ion_handle_data data;
		struct qsee_ion_buf *buf;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;

		mutex_lock(&client->lock);
		buf = idr_remove(&client->handles, data.handle);
		mutex_unlock(&client->lock);
		if (!buf)
			return -EINVAL;
		qsee_ion_buf_put(buf);
		return 0;
	}
	case COMPAT_ION_IOC_MAP:
	case COMPAT_ION_IOC_SHARE: {
		struct compat_ion_fd_data data;
		struct qsee_ion_buf *buf;
		DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
		struct dma_buf *dmabuf;
		int fd;

		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;

		mutex_lock(&client->lock);
		buf = idr_find(&client->handles, data.handle);
		if (buf)
			kref_get(&buf->ref);
		mutex_unlock(&client->lock);
		if (!buf)
			return -EINVAL;

		exp_info.ops = &qsee_ion_dmabuf_ops;
		exp_info.size = buf->size;
		exp_info.flags = O_RDWR;
		exp_info.priv = buf;

		dmabuf = dma_buf_export(&exp_info);
		if (IS_ERR(dmabuf)) {
			qsee_ion_buf_put(buf);
			return PTR_ERR(dmabuf);
		}
		fd = dma_buf_fd(dmabuf, O_CLOEXEC);
		if (fd < 0) {
			dma_buf_put(dmabuf);
			return fd;
		}
		data.fd = fd;
		if (copy_to_user((void __user *)arg, &data, sizeof(data)))
			return -EFAULT;
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations qsee_ion_fops = {
	.owner = THIS_MODULE,
	.open = qsee_ion_open,
	.release = qsee_ion_release,
	.unlocked_ioctl = qsee_ion_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice qsee_ion_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ion",
	.fops = &qsee_ion_fops,
	.mode = 0666,
};

static int qseecom_get_ion_dmabuf(int fd, struct dma_buf **out_db,
				  struct qsee_ion_buf **out_buf)
{
	struct dma_buf *db;

	if (fd < 0)
		return -EINVAL;
	db = dma_buf_get(fd);
	if (IS_ERR(db))
		return PTR_ERR(db);
	if (db->ops != &qsee_ion_dmabuf_ops) {
		dma_buf_put(db);
		return -EINVAL;
	}
	*out_db = db;
	*out_buf = db->priv;
	return 0;
}

/* ======================== /dev/qseecom driver ======================== */

#define QSEECOM_IOC_MAGIC		0x97
#define MAX_APP_NAME_SIZE		64
#define MAX_ION_FD			4

struct qseecom_register_listener_req {
	u32 listener_id;
	s32 ifd_data_fd;
	void __user *virt_sb_base;
	u32 sb_size;
	u32 pad;
};

struct qseecom_send_cmd_req {
	void __user *cmd_req_buf;
	u32 cmd_req_len;
	u32 pad1;
	void __user *resp_buf;
	u32 resp_len;
	u32 pad2;
};

struct qseecom_ion_fd_info {
	s32 fd;
	u32 cmd_buf_offset;
};

struct qseecom_send_modfd_cmd_req {
	void __user *cmd_req_buf;
	u32 cmd_req_len;
	u32 pad1;
	void __user *resp_buf;
	u32 resp_len;
	u32 pad2;
	struct qseecom_ion_fd_info ifd_data[MAX_ION_FD];
};

struct qseecom_send_modfd_listener_resp {
	void __user *resp_buf_ptr;
	u32 resp_len;
	u32 pad;
	struct qseecom_ion_fd_info ifd_data[MAX_ION_FD];
};

struct qseecom_load_img_req {
	u32 mdt_len;
	u32 img_len;
	s32 ifd_data_fd;
	char img_name[MAX_APP_NAME_SIZE];
	u32 app_arch;
	u32 app_id;
};

struct qseecom_set_sb_mem_param_req {
	s32 ifd_data_fd;
	u32 pad1;
	void __user *virt_sb_base;
	u32 sb_len;
	u32 pad2;
};

struct qseecom_qseos_version_req {
	u32 qseos_version;
};

struct qseecom_qseos_app_load_query {
	char app_name[MAX_APP_NAME_SIZE];
	u32 app_id;
	u32 app_arch;
};

struct qseecom_send_svc_cmd_req {
	u32 cmd_id;
	u32 pad1;
	void __user *cmd_req_buf;
	u32 cmd_req_len;
	u32 pad2;
	void __user *resp_buf;
	u32 resp_len;
	u32 pad3;
};

#define QSEECOM_IOCTL_REGISTER_LISTENER_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 1, struct qseecom_register_listener_req)
#define QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ \
	_IO(QSEECOM_IOC_MAGIC, 2)
#define QSEECOM_IOCTL_SEND_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 3, struct qseecom_send_cmd_req)
#define QSEECOM_IOCTL_SEND_MODFD_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 4, struct qseecom_send_modfd_cmd_req)
#define QSEECOM_IOCTL_RECEIVE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 5)
#define QSEECOM_IOCTL_SEND_RESP_REQ \
	_IO(QSEECOM_IOC_MAGIC, 6)
#define QSEECOM_IOCTL_LOAD_APP_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 7, struct qseecom_load_img_req)
#define QSEECOM_IOCTL_SET_MEM_PARAM_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 8, struct qseecom_set_sb_mem_param_req)
#define QSEECOM_IOCTL_UNLOAD_APP_REQ \
	_IO(QSEECOM_IOC_MAGIC, 9)
#define QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 10, struct qseecom_qseos_version_req)
#define QSEECOM_IOCTL_PERF_ENABLE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 12)
#define QSEECOM_IOCTL_PERF_DISABLE_REQ \
	_IO(QSEECOM_IOC_MAGIC, 13)
#define QSEECOM_IOCTL_LOAD_EXTERNAL_ELF_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 13, struct qseecom_load_img_req)
#define QSEECOM_IOCTL_UNLOAD_EXTERNAL_ELF_REQ \
	_IO(QSEECOM_IOC_MAGIC, 14)
#define QSEECOM_IOCTL_APP_LOADED_QUERY_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 15, struct qseecom_qseos_app_load_query)
#define QSEECOM_IOCTL_SEND_CMD_SERVICE_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 16, struct qseecom_send_svc_cmd_req)
#define QSEECOM_IOCTL_SEND_MODFD_RESP \
	_IOWR(QSEECOM_IOC_MAGIC, 21, struct qseecom_send_modfd_listener_resp)
#define QSEECOM_IOCTL_SET_BUS_SCALING_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 23, int)
#define QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 35, struct qseecom_send_modfd_cmd_req)
#define QSEECOM_IOCTL_SEND_MODFD_RESP_64 \
	_IOWR(QSEECOM_IOC_MAGIC, 36, struct qseecom_send_modfd_listener_resp)

#define QSEE_OWNER_SIP			2
#define QSEE_OWNER_TZ_APPS		48
#define QSEE_OWNER_QSEE_OS		50

#define QSEE_SVC_APP_MGR		1
#define QSEE_SVC_LISTENER		2
#define QSEE_SVC_EXTERNAL		3
#define QSEE_SVC_INFO			6

#define QSEE_CMD_APP_START		1
#define QSEE_CMD_APP_SHUTDOWN		2
#define QSEE_CMD_APP_LOOKUP		3

#define QSEE_CMD_REGISTER_LISTENER	1
#define QSEE_CMD_DEREGISTER_LISTENER	2
#define QSEE_CMD_LISTENER_RESP		3

#define QSEE_CMD_LOAD_EXTERNAL_ELF	1
#define QSEE_CMD_UNLOAD_EXTERNAL_ELF	2

#define QSEE_CMD_INFO_VERSION		3
#define QSEE_CMD_APP_SEND		1

#define QSEE_RES_SUCCESS		0
#define QSEE_RES_INCOMPLETE		1
#define QSEE_RES_BLOCKED_ON_LISTENER	2
#define QSEE_RES_FAILURE		0xFFFFFFFFULL
#define QSEE_RES_TYPE_APP_ID		0xEE01
#define QSEE_RES_TYPE_LISTENER_ID	0xEE02

struct qseecom_listener {
	struct list_head list;
	u32 id;
	struct dma_buf *sb_db;
	struct qsee_ion_buf *sb_buf;
	void __user *virt_sb_base;
	u32 sb_len;
	wait_queue_head_t rcv_wq;
	wait_queue_head_t resp_wq;
	int rcv_flag;
	int resp_flag;
	int resp_status;
	bool abort;
	struct dma_buf *modfd_dbs[MAX_ION_FD];
	int modfd_cnt;
};

struct qseecom_loaded_app {
	struct list_head list;
	u32 app_id;
	u32 refcnt;
	char name[MAX_APP_NAME_SIZE];
};

enum qseecom_handle_type {
	QSEECOM_UNSET = 0,
	QSEECOM_CLIENT,
	QSEECOM_LISTENER,
	QSEECOM_EXTERNAL_ELF,
};

struct qseecom_dev_handle {
	enum qseecom_handle_type type;
	u32 app_id;
	char app_name[MAX_APP_NAME_SIZE];
	struct dma_buf *sb_db;
	struct qsee_ion_buf *sb_buf;
	void __user *virt_sb_base;
	u32 sb_len;
	struct qseecom_listener *listener;
};

static DEFINE_MUTEX(qsee_cmd_lock);
static DEFINE_MUTEX(qsee_list_lock);
static LIST_HEAD(qsee_listeners);
static LIST_HEAD(qsee_apps);
static struct clk *qsee_ce1_clk;
static bool qsee_ce1_enabled;
static void *qsee_tzlog_vaddr;
static dma_addr_t qsee_tzlog_phys;
static bool qsee_tzlog_reg;
#define QSEE_TZLOG_SIZE 16384

static void qsee_dump_tzlog(void)
{
	const char *buf;
	size_t buf_len = QSEE_TZLOG_SIZE - 4;
	u16 wrap, off;
	size_t dump_len = 2500, idx, n;
	char line[160];
	size_t pos = 0;

	if (!qsee_tzlog_vaddr)
		return;
	wrap = ((u16 *)qsee_tzlog_vaddr)[0];
	off = ((u16 *)qsee_tzlog_vaddr)[1];
	buf = (const char *)qsee_tzlog_vaddr + 4;
	pr_info("tzlog: wrap=%u off=%u\n", wrap, off);
	if (off >= buf_len)
		off = 0;
	if (!wrap && off < dump_len)
		dump_len = off;
	idx = (off + buf_len - dump_len) % buf_len;
	for (n = 0; n < dump_len; n++) {
		unsigned char c = buf[(idx + n) % buf_len];
		if (c == '\n' || c == '\r' || c == '\0') {
			if (pos > 1) {
				line[pos] = '\0';
				pr_info("tzlog: %s\n", line);
			}
			pos = 0;
		} else if (c >= 0x20 && c < 0x7f) {
			if (pos < sizeof(line) - 1)
				line[pos++] = c;
		}
	}
	if (pos > 1) {
		line[pos] = '\0';
		pr_info("tzlog: %s\n", line);
	}
}

static void qsee_ensure_tzlog_locked(void)
{
	struct qcom_scm_desc desc = {};
	struct qcom_scm_res res = {};
	int ret;

	if (qsee_tzlog_reg)
		return;
	qsee_tzlog_reg = true;
	qsee_tzlog_vaddr = dma_alloc_coherent(qsee_dma_dev, QSEE_TZLOG_SIZE,
					      &qsee_tzlog_phys, GFP_KERNEL);
	if (!qsee_tzlog_vaddr)
		return;
	desc.owner = QSEE_OWNER_QSEE_OS;
	desc.svc = QSEE_SVC_APP_MGR;
	desc.cmd = 6; /* TZ_OS_REGISTER_LOG_BUFFER_ID */
	desc.arginfo = QCOM_SCM_ARGS(2, QCOM_SCM_RW, QCOM_SCM_VAL);
	desc.args[0] = qsee_tzlog_phys;
	desc.args[1] = QSEE_TZLOG_SIZE;
	ret = qcom_scm_qseecom_raw_call(&desc, &res);
	pr_info("qseecom: reg_tzlog phys=0x%llx ret=%d res=0x%llx\n",
		(u64)qsee_tzlog_phys, ret, res.result[0]);
}

static void qsee_ensure_ce1_clk(void)
{
	struct device_node *np;
	int ret;

	if (qsee_ce1_enabled)
		return;
	np = of_find_compatible_node(NULL, NULL, "qcom,qseecom-user");
	if (!np)
		return;
	qsee_ce1_clk = of_clk_get_by_name(np, "ce1_clk");
	of_node_put(np);
	if (IS_ERR(qsee_ce1_clk)) {
		pr_warn("qseecom: ce1_clk get failed: %ld\n", PTR_ERR(qsee_ce1_clk));
		qsee_ce1_clk = NULL;
		return;
	}
	ret = clk_set_rate(qsee_ce1_clk, 160000000);
	if (ret)
		pr_warn("qseecom: ce1_clk set_rate(160M) ret=%d\n", ret);
	ret = clk_prepare_enable(qsee_ce1_clk);
	if (ret) {
		pr_warn("qseecom: ce1_clk enable failed: %d\n", ret);
		clk_put(qsee_ce1_clk);
		qsee_ce1_clk = NULL;
		return;
	}
	qsee_ce1_enabled = true;
	pr_info("qseecom: enabled ce1_clk (rate=%lu)\n", clk_get_rate(qsee_ce1_clk));
}

static struct qseecom_listener *qsee_find_listener_locked(u32 id)
{
	struct qseecom_listener *l;

	list_for_each_entry(l, &qsee_listeners, list) {
		if (l->id == id)
			return l;
	}
	return NULL;
}

static void qsee_release_listener_modfds(struct qseecom_listener *l)
{
	int i;

	for (i = 0; i < l->modfd_cnt; i++) {
		if (l->modfd_dbs[i]) {
			dma_buf_put(l->modfd_dbs[i]);
			l->modfd_dbs[i] = NULL;
		}
	}
	l->modfd_cnt = 0;
}

static int qsee_scm_call_locked(const struct qcom_scm_desc *initial_desc,
				struct qcom_scm_res *res)
{
	struct qcom_scm_desc desc = *initial_desc;
	int ret;

	for (;;) {
		memset(res, 0, sizeof(*res));
		ret = qcom_scm_qseecom_raw_call(&desc, res);
		if (ret) {
			static bool dumped_tzlog;
			pr_warn_ratelimited("qseecom: scm_call(owner=%u svc=%u cmd=%u) ret=%d res=0x%llx/0x%llx/0x%llx\n",
					    desc.owner, desc.svc, desc.cmd, ret,
					    res->result[0], res->result[1], res->result[2]);
			if (!dumped_tzlog) {
				dumped_tzlog = true;
				qsee_dump_tzlog();
			}
			return ret;
		}

		if (res->result[0] == QSEE_RES_BLOCKED_ON_LISTENER ||
		    (res->result[0] == QSEE_RES_INCOMPLETE &&
		     res->result[1] == QSEE_RES_TYPE_LISTENER_ID)) {
			u32 lid = (u32)res->result[2];
			struct qseecom_listener *l;
			int status = 0;

			mutex_lock(&qsee_list_lock);
			l = qsee_find_listener_locked(lid);
			if (l && !l->abort) {
				l->resp_flag = 0;
				l->rcv_flag = 1;
				wake_up_interruptible(&l->rcv_wq);
			} else {
				l = NULL;
			}
			mutex_unlock(&qsee_list_lock);

			if (!l) {
				pr_warn("qseecom: listener %u not registered\n", lid);
				status = -1;
			} else {
				long wr = wait_event_interruptible_timeout(
					l->resp_wq, l->resp_flag || l->abort,
					msecs_to_jiffies(30000));
				if (wr <= 0 || l->abort) {
					pr_warn("qseecom: listener %u timed out/aborted (wr=%ld)\n", lid, wr);
					status = -1;
				} else {
					status = l->resp_status;
				}
			}

			memset(&desc, 0, sizeof(desc));
			desc.owner = QSEE_OWNER_QSEE_OS;
			desc.svc = QSEE_SVC_LISTENER;
			desc.cmd = QSEE_CMD_LISTENER_RESP;
			desc.arginfo = QCOM_SCM_ARGS(2, QCOM_SCM_VAL, QCOM_SCM_VAL);
			desc.args[0] = lid;
			desc.args[1] = (u32)status;
			continue;
		}
		break;
	}
	return 0;
}

static int qsee_app_lookup(const char *name, u32 *app_id)
{
	struct qcom_scm_desc desc = {};
	struct qcom_scm_res res = {};
	void *buf;
	dma_addr_t phys;
	size_t nlen = strnlen(name, MAX_APP_NAME_SIZE - 1);
	int ret;

	if (!nlen)
		return -EINVAL;

	buf = dma_alloc_coherent(qsee_dma_dev, PAGE_SIZE, &phys, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	memcpy(buf, name, nlen);

	desc.owner = QSEE_OWNER_QSEE_OS;
	desc.svc = QSEE_SVC_APP_MGR;
	desc.cmd = QSEE_CMD_APP_LOOKUP;
	desc.arginfo = QCOM_SCM_ARGS(2, QCOM_SCM_RW, QCOM_SCM_VAL);
	desc.args[0] = phys;
	desc.args[1] = nlen;

	mutex_lock(&qsee_cmd_lock);
	ret = qsee_scm_call_locked(&desc, &res);
	mutex_unlock(&qsee_cmd_lock);

	dma_free_coherent(qsee_dma_dev, PAGE_SIZE, buf, phys);

	if (ret)
		return ret;
	if (res.result[0] == QSEE_RES_SUCCESS && res.result[1] == QSEE_RES_TYPE_APP_ID) {
		*app_id = (u32)res.result[2];
		return 0;
	}
	return -ENOENT;
}

static int qseecom_open(struct inode *inode, struct file *file)
{
	struct qseecom_dev_handle *data;

	mutex_lock(&qsee_cmd_lock);
	qsee_ensure_ce1_clk();
	qsee_ensure_tzlog_locked();
	mutex_unlock(&qsee_cmd_lock);

	data = kzalloc(sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	file->private_data = data;
	return 0;
}

static void qseecom_unload_app_handle(struct qseecom_dev_handle *data)
{
	struct qseecom_loaded_app *app, *found = NULL;
	bool do_shutdown = false;
	u32 app_id = data->app_id;

	if (!app_id)
		return;

	mutex_lock(&qsee_list_lock);
	list_for_each_entry(app, &qsee_apps, list) {
		if (app->app_id == app_id) {
			found = app;
			if (app->refcnt > 0)
				app->refcnt--;
			if (app->refcnt == 0) {
				list_del(&app->list);
				do_shutdown = true;
			}
			break;
		}
	}
	mutex_unlock(&qsee_list_lock);

	if (do_shutdown) {
		struct qcom_scm_desc desc = {};
		struct qcom_scm_res res = {};

		desc.owner = QSEE_OWNER_QSEE_OS;
		desc.svc = QSEE_SVC_APP_MGR;
		desc.cmd = QSEE_CMD_APP_SHUTDOWN;
		desc.arginfo = QCOM_SCM_ARGS(1, QCOM_SCM_VAL);
		desc.args[0] = app_id;

		mutex_lock(&qsee_cmd_lock);
		qsee_scm_call_locked(&desc, &res);
		mutex_unlock(&qsee_cmd_lock);
		kfree(found);
	}
	data->app_id = 0;
}

static void qseecom_unregister_listener_handle(struct qseecom_dev_handle *data)
{
	struct qseecom_listener *l = data->listener;
	struct qcom_scm_desc desc = {};
	struct qcom_scm_res res = {};

	if (!l)
		return;

	mutex_lock(&qsee_list_lock);
	l->abort = true;
	list_del(&l->list);
	wake_up_interruptible(&l->rcv_wq);
	wake_up_interruptible(&l->resp_wq);
	mutex_unlock(&qsee_list_lock);

	desc.owner = QSEE_OWNER_QSEE_OS;
	desc.svc = QSEE_SVC_LISTENER;
	desc.cmd = QSEE_CMD_DEREGISTER_LISTENER;
	desc.arginfo = QCOM_SCM_ARGS(1, QCOM_SCM_VAL);
	desc.args[0] = l->id;

	mutex_lock(&qsee_cmd_lock);
	qsee_scm_call_locked(&desc, &res);
	mutex_unlock(&qsee_cmd_lock);

	qsee_release_listener_modfds(l);
	if (l->sb_db)
		dma_buf_put(l->sb_db);
	kfree(l);
	data->listener = NULL;
}

static int qseecom_release(struct inode *inode, struct file *file)
{
	struct qseecom_dev_handle *data = file->private_data;

	if (!data)
		return 0;

	if (data->type == QSEECOM_CLIENT)
		qseecom_unload_app_handle(data);
	else if (data->type == QSEECOM_LISTENER)
		qseecom_unregister_listener_handle(data);

	if (data->sb_db) {
		dma_buf_put(data->sb_db);
		data->sb_db = NULL;
		data->sb_buf = NULL;
	}
	kfree(data);
	return 0;
}

static int qseecom_do_send_cmd(struct qseecom_dev_handle *data,
			       void __user *cmd_req_buf, u32 cmd_req_len,
			       void __user *resp_buf, u32 resp_len,
			       struct qseecom_ion_fd_info *ifd_data, bool is_64)
{
	struct qcom_scm_desc desc = {};
	struct qcom_scm_res res = {};
	struct dma_buf *mod_dbs[MAX_ION_FD] = {};
	uintptr_t sb_base = (uintptr_t)data->virt_sb_base;
	uintptr_t req_off, rsp_off;
	int i, ret;

	if (!data->sb_buf || !data->app_id) {
		pr_warn_ratelimited("qseecom: send_cmd invalid state sb=%p app_id=%u\n",
				    data->sb_buf, data->app_id);
		return -EINVAL;
	}

	if ((uintptr_t)cmd_req_buf < sb_base || (uintptr_t)resp_buf < sb_base) {
		pr_warn_ratelimited("qseecom: send_cmd ptr below sb_base req=%px rsp=%px base=%px\n",
				    cmd_req_buf, resp_buf, data->virt_sb_base);
		return -EINVAL;
	}

	req_off = (uintptr_t)cmd_req_buf - sb_base;
	rsp_off = (uintptr_t)resp_buf - sb_base;

	if (req_off > data->sb_buf->size || cmd_req_len > data->sb_buf->size - req_off) {
		pr_warn_ratelimited("qseecom: send_cmd req OOB off=%zu len=%u size=%zu\n",
				    (size_t)req_off, cmd_req_len, data->sb_buf->size);
		return -EINVAL;
	}
	if (rsp_off > data->sb_buf->size || resp_len > data->sb_buf->size - rsp_off) {
		pr_warn_ratelimited("qseecom: send_cmd rsp OOB off=%zu len=%u size=%zu\n",
				    (size_t)rsp_off, resp_len, data->sb_buf->size);
		return -EINVAL;
	}

	if (ifd_data) {
		for (i = 0; i < MAX_ION_FD; i++) {
			struct qsee_ion_buf *mbuf;
			u32 off = ifd_data[i].cmd_buf_offset;

			if (ifd_data[i].fd <= 0)
				continue;
			ret = qseecom_get_ion_dmabuf(ifd_data[i].fd, &mod_dbs[i], &mbuf);
			if (ret)
				goto out_put;

			if (is_64) {
				if (off + sizeof(u64) > cmd_req_len) {
					ret = -EINVAL;
					goto out_put;
				}
				*(u64 *)((u8 *)data->sb_buf->vaddr + req_off + off) = (u64)mbuf->phys;
			} else {
				if (off + sizeof(u32) > cmd_req_len) {
					ret = -EINVAL;
					goto out_put;
				}
				*(u32 *)((u8 *)data->sb_buf->vaddr + req_off + off) = (u32)mbuf->phys;
			}
		}
	}

	desc.owner = QSEE_OWNER_TZ_APPS;
	desc.svc = 0;
	desc.cmd = QSEE_CMD_APP_SEND;
	desc.arginfo = QCOM_SCM_ARGS(5, QCOM_SCM_VAL,
				     QCOM_SCM_RW, QCOM_SCM_VAL,
				     QCOM_SCM_RW, QCOM_SCM_VAL);
	desc.args[0] = data->app_id;
	desc.args[1] = data->sb_buf->phys + req_off;
	desc.args[2] = cmd_req_len;
	desc.args[3] = data->sb_buf->phys + rsp_off;
	desc.args[4] = resp_len;

	mutex_lock(&qsee_cmd_lock);
	ret = qsee_scm_call_locked(&desc, &res);
	mutex_unlock(&qsee_cmd_lock);

	if (!ret && res.result[0] != QSEE_RES_SUCCESS) {
		pr_warn("qseecom: app %u send_cmd failed res=0x%llx\n",
			data->app_id, res.result[0]);
		ret = -EIO;
	}

out_put:
	for (i = 0; i < MAX_ION_FD; i++) {
		if (mod_dbs[i])
			dma_buf_put(mod_dbs[i]);
	}
	return ret;
}

static long qseecom_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qseecom_dev_handle *data = file->private_data;
	int ret = 0;

	switch (cmd) {
	case QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ: {
		struct qseecom_qseos_version_req req = {};

		/*
		 * CAF qseecom returns driver ABI version QSEOS_VERSION_14 (0x14)
		 * on QSEE 4.x (MSM8996). libQSEEComAPI checks == 0x14 for
		 * QSEECom_receive_req memcpy and 64-byte command/response alignment.
		 */
		req.qseos_version = 0x14;
		if (copy_to_user((void __user *)arg, &req, sizeof(req)))
			return -EFAULT;
		return 0;
	}
	case QSEECOM_IOCTL_SET_MEM_PARAM_REQ: {
		struct qseecom_set_sb_mem_param_req req;
		struct dma_buf *db;
		struct qsee_ion_buf *buf;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		ret = qseecom_get_ion_dmabuf(req.ifd_data_fd, &db, &buf);
		if (ret)
			return ret;
		if (data->sb_db)
			dma_buf_put(data->sb_db);
		data->sb_db = db;
		data->sb_buf = buf;
		data->virt_sb_base = req.virt_sb_base;
		data->sb_len = req.sb_len;
		return 0;
	}
	case QSEECOM_IOCTL_APP_LOADED_QUERY_REQ: {
		struct qseecom_qseos_app_load_query req;
		u32 app_id = 0;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		req.app_name[MAX_APP_NAME_SIZE - 1] = '\0';
		ret = qsee_app_lookup(req.app_name, &app_id);
		if (ret == 0) {
			req.app_id = app_id;
			if (copy_to_user((void __user *)arg, &req, sizeof(req)))
				return -EFAULT;
			return -EEXIST;
		}
		if (ret == -ENOENT) {
			req.app_id = 0;
			if (copy_to_user((void __user *)arg, &req, sizeof(req)))
				return -EFAULT;
			return 0;
		}
		return ret;
	}
	case QSEECOM_IOCTL_LOAD_APP_REQ: {
		struct qseecom_load_img_req req;
		struct dma_buf *img_db = NULL;
		struct qsee_ion_buf *img_buf = NULL;
		struct qseecom_loaded_app *app;
		u32 app_id = 0;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		req.img_name[MAX_APP_NAME_SIZE - 1] = '\0';

		if (qsee_app_lookup(req.img_name, &app_id) == 0) {
			mutex_lock(&qsee_list_lock);
			list_for_each_entry(app, &qsee_apps, list) {
				if (app->app_id == app_id) {
					app->refcnt++;
					break;
				}
			}
			mutex_unlock(&qsee_list_lock);
			req.app_id = app_id;
			data->type = QSEECOM_CLIENT;
			data->app_id = app_id;
			strscpy(data->app_name, req.img_name, sizeof(data->app_name));
			if (copy_to_user((void __user *)arg, &req, sizeof(req)))
				return -EFAULT;
			return 0;
		}

		ret = qseecom_get_ion_dmabuf(req.ifd_data_fd, &img_db, &img_buf);
		if (ret)
			return ret;

		{
			struct qcom_scm_desc desc = {};
			struct qcom_scm_res res = {};

			desc.owner = QSEE_OWNER_QSEE_OS;
			desc.svc = QSEE_SVC_APP_MGR;
			desc.cmd = QSEE_CMD_APP_START;
			desc.arginfo = QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL);
			desc.args[0] = req.mdt_len;
			desc.args[1] = req.img_len;
			desc.args[2] = img_buf->phys;

			mutex_lock(&qsee_cmd_lock);
			ret = qsee_scm_call_locked(&desc, &res);
			mutex_unlock(&qsee_cmd_lock);

			dma_buf_put(img_db);

			if (ret)
				return ret;
			if (res.result[0] != QSEE_RES_SUCCESS) {
				pr_err("qseecom: load_app %s failed res=0x%llx type=0x%llx data=0x%llx\n",
				       req.img_name, res.result[0], res.result[1], res.result[2]);
				return -EINVAL;
			}
			app_id = (u32)res.result[2];
		}

		app = kzalloc(sizeof(*app), GFP_KERNEL);
		if (app) {
			app->app_id = app_id;
			app->refcnt = 1;
			strscpy(app->name, req.img_name, sizeof(app->name));
			mutex_lock(&qsee_list_lock);
			list_add_tail(&app->list, &qsee_apps);
			mutex_unlock(&qsee_list_lock);
		}
		pr_info("qseecom: loaded TA '%s' app_id=%u\n", req.img_name, app_id);
		req.app_id = app_id;
		data->type = QSEECOM_CLIENT;
		data->app_id = app_id;
		strscpy(data->app_name, req.img_name, sizeof(data->app_name));
		if (copy_to_user((void __user *)arg, &req, sizeof(req)))
			return -EFAULT;
		return 0;
	}
	case QSEECOM_IOCTL_UNLOAD_APP_REQ:
		qseecom_unload_app_handle(data);
		return 0;
	case QSEECOM_IOCTL_LOAD_EXTERNAL_ELF_REQ: {
		struct qseecom_load_img_req req;
		struct dma_buf *img_db;
		struct qsee_ion_buf *img_buf;
		struct qcom_scm_desc desc = {};
		struct qcom_scm_res res = {};

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		ret = qseecom_get_ion_dmabuf(req.ifd_data_fd, &img_db, &img_buf);
		if (ret)
			return ret;

		desc.owner = QSEE_OWNER_QSEE_OS;
		desc.svc = QSEE_SVC_EXTERNAL;
		desc.cmd = QSEE_CMD_LOAD_EXTERNAL_ELF;
		desc.arginfo = QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL);
		desc.args[0] = req.mdt_len;
		desc.args[1] = req.img_len;
		desc.args[2] = img_buf->phys;

		mutex_lock(&qsee_cmd_lock);
		ret = qsee_scm_call_locked(&desc, &res);
		mutex_unlock(&qsee_cmd_lock);
		dma_buf_put(img_db);

		if (ret)
			return ret;
		if (res.result[0] != QSEE_RES_SUCCESS) {
			pr_err("qseecom: load_external_elf %s failed res=0x%llx\n",
			       req.img_name, res.result[0]);
			return -EINVAL;
		}
		data->type = QSEECOM_EXTERNAL_ELF;
		pr_info("qseecom: loaded external ELF '%s'\n", req.img_name);
		return 0;
	}
	case QSEECOM_IOCTL_UNLOAD_EXTERNAL_ELF_REQ: {
		struct qcom_scm_desc desc = {};
		struct qcom_scm_res res = {};

		desc.owner = QSEE_OWNER_QSEE_OS;
		desc.svc = QSEE_SVC_EXTERNAL;
		desc.cmd = QSEE_CMD_UNLOAD_EXTERNAL_ELF;
		desc.arginfo = QCOM_SCM_ARGS(0);

		mutex_lock(&qsee_cmd_lock);
		ret = qsee_scm_call_locked(&desc, &res);
		mutex_unlock(&qsee_cmd_lock);
		return ret;
	}
	case QSEECOM_IOCTL_REGISTER_LISTENER_REQ: {
		struct qseecom_register_listener_req req;
		struct qseecom_listener *l;
		struct dma_buf *db;
		struct qsee_ion_buf *buf;
		struct qcom_scm_desc desc = {};
		struct qcom_scm_res res = {};

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		ret = qseecom_get_ion_dmabuf(req.ifd_data_fd, &db, &buf);
		if (ret)
			return ret;

		l = kzalloc(sizeof(*l), GFP_KERNEL);
		if (!l) {
			dma_buf_put(db);
			return -ENOMEM;
		}
		l->id = req.listener_id;
		l->sb_db = db;
		l->sb_buf = buf;
		l->virt_sb_base = req.virt_sb_base;
		l->sb_len = req.sb_size;
		init_waitqueue_head(&l->rcv_wq);
		init_waitqueue_head(&l->resp_wq);

		desc.owner = QSEE_OWNER_QSEE_OS;
		desc.svc = QSEE_SVC_LISTENER;
		desc.cmd = QSEE_CMD_REGISTER_LISTENER;
		desc.arginfo = QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL);
		desc.args[0] = req.listener_id;
		desc.args[1] = buf->phys;
		desc.args[2] = req.sb_size;

		mutex_lock(&qsee_cmd_lock);
		ret = qsee_scm_call_locked(&desc, &res);
		mutex_unlock(&qsee_cmd_lock);

		if (ret || res.result[0] != QSEE_RES_SUCCESS) {
			pr_err("qseecom: register_listener %u failed ret=%d res=0x%llx\n",
			       req.listener_id, ret, res.result[0]);
			dma_buf_put(db);
			kfree(l);
			return ret ? ret : -EINVAL;
		}

		mutex_lock(&qsee_list_lock);
		list_add_tail(&l->list, &qsee_listeners);
		mutex_unlock(&qsee_list_lock);

		data->type = QSEECOM_LISTENER;
		data->listener = l;
		pr_info("qseecom: registered listener %u (sb=0x%llx len=%u)\n",
			l->id, (u64)buf->phys, l->sb_len);
		return 0;
	}
	case QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ:
		qseecom_unregister_listener_handle(data);
		return 0;
	case QSEECOM_IOCTL_RECEIVE_REQ: {
		struct qseecom_listener *l = data->listener;

		if (!l)
			return -EINVAL;
		ret = wait_event_interruptible(l->rcv_wq, l->rcv_flag || l->abort);
		if (ret)
			return ret;
		if (l->abort)
			return -ECANCELED;
		l->rcv_flag = 0;
		qsee_release_listener_modfds(l);
		return 0;
	}
	case QSEECOM_IOCTL_SEND_RESP_REQ: {
		struct qseecom_listener *l = data->listener;

		if (!l)
			return -EINVAL;
		l->resp_status = 0;
		l->resp_flag = 1;
		wake_up_interruptible(&l->resp_wq);
		return 0;
	}
	case QSEECOM_IOCTL_SEND_MODFD_RESP:
	case QSEECOM_IOCTL_SEND_MODFD_RESP_64: {
		struct qseecom_listener *l = data->listener;
		struct qseecom_send_modfd_listener_resp req;
		bool is_64 = (cmd == QSEECOM_IOCTL_SEND_MODFD_RESP_64);
		uintptr_t off;
		int i;

		if (!l)
			return -EINVAL;
		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		if ((uintptr_t)req.resp_buf_ptr < (uintptr_t)l->virt_sb_base)
			return -EINVAL;
		off = (uintptr_t)req.resp_buf_ptr - (uintptr_t)l->virt_sb_base;
		qsee_release_listener_modfds(l);
		for (i = 0; i < MAX_ION_FD; i++) {
			struct dma_buf *mdb;
			struct qsee_ion_buf *mbuf;
			u32 boff = req.ifd_data[i].cmd_buf_offset;

			if (req.ifd_data[i].fd <= 0)
				continue;
			ret = qseecom_get_ion_dmabuf(req.ifd_data[i].fd, &mdb, &mbuf);
			if (ret)
				return ret;
			l->modfd_dbs[l->modfd_cnt++] = mdb;
			if (is_64) {
				if (off + boff + sizeof(u64) <= l->sb_buf->size)
					*(u64 *)((u8 *)l->sb_buf->vaddr + off + boff) = (u64)mbuf->phys;
			} else {
				if (off + boff + sizeof(u32) <= l->sb_buf->size)
					*(u32 *)((u8 *)l->sb_buf->vaddr + off + boff) = (u32)mbuf->phys;
			}
		}
		l->resp_status = 0;
		l->resp_flag = 1;
		wake_up_interruptible(&l->resp_wq);
		return 0;
	}
	case QSEECOM_IOCTL_SEND_CMD_REQ: {
		struct qseecom_send_cmd_req req;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		return qseecom_do_send_cmd(data, req.cmd_req_buf, req.cmd_req_len,
					   req.resp_buf, req.resp_len, NULL, false);
	}
	case QSEECOM_IOCTL_SEND_MODFD_CMD_REQ:
	case QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ: {
		struct qseecom_send_modfd_cmd_req req;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		return qseecom_do_send_cmd(data, req.cmd_req_buf, req.cmd_req_len,
					   req.resp_buf, req.resp_len, req.ifd_data,
					   cmd == QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ);
	}
	case QSEECOM_IOCTL_SEND_CMD_SERVICE_REQ: {
		struct qseecom_send_svc_cmd_req req;
		struct qcom_scm_desc desc = {};
		struct qcom_scm_res res = {};
		uintptr_t req_off, rsp_off;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		if (!data->sb_buf)
			return -EINVAL;
		req_off = (uintptr_t)req.cmd_req_buf - (uintptr_t)data->virt_sb_base;
		rsp_off = (uintptr_t)req.resp_buf - (uintptr_t)data->virt_sb_base;
		if (req_off + req.cmd_req_len > data->sb_buf->size ||
		    rsp_off + req.resp_len > data->sb_buf->size)
			return -EINVAL;

		desc.owner = QSEE_OWNER_QSEE_OS;
		desc.svc = QSEE_SVC_APP_MGR;
		desc.cmd = req.cmd_id & 0xff;
		desc.arginfo = QCOM_SCM_ARGS(4, QCOM_SCM_RW, QCOM_SCM_VAL,
					     QCOM_SCM_RW, QCOM_SCM_VAL);
		desc.args[0] = data->sb_buf->phys + req_off;
		desc.args[1] = req.cmd_req_len;
		desc.args[2] = data->sb_buf->phys + rsp_off;
		desc.args[3] = req.resp_len;

		mutex_lock(&qsee_cmd_lock);
		ret = qsee_scm_call_locked(&desc, &res);
		mutex_unlock(&qsee_cmd_lock);
		return ret ? ret : (res.result[0] == QSEE_RES_SUCCESS ? 0 : -EIO);
	}
	case QSEECOM_IOCTL_PERF_ENABLE_REQ:
	case QSEECOM_IOCTL_PERF_DISABLE_REQ:
	case QSEECOM_IOCTL_SET_BUS_SCALING_REQ:
		return 0;
	default:
		pr_warn("qseecom: unsupported ioctl 0x%x\n", cmd);
		return -ENOTTY;
	}
}

static const struct file_operations qseecom_fops = {
	.owner = THIS_MODULE,
	.open = qseecom_open,
	.release = qseecom_release,
	.unlocked_ioctl = qseecom_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice qseecom_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qseecom",
	.fops = &qseecom_fops,
	.mode = 0666,
};

static int __init qcom_qseecom_user_init(void)
{
	int ret;

	if (!qcom_scm_is_available())
		return -ENODEV;

	ret = misc_register(&qsee_ion_misc);
	if (ret) {
		pr_err("qseecom: failed to register /dev/ion: %d\n", ret);
		return ret;
	}
	qsee_dma_dev = qsee_ion_misc.this_device;
	qsee_dma_dev->coherent_dma_mask = DMA_BIT_MASK(32);
	qsee_dma_dev->dma_mask = &qsee_dma_dev->coherent_dma_mask;

	ret = misc_register(&qseecom_misc);
	if (ret) {
		pr_err("qseecom: failed to register /dev/qseecom: %d\n", ret);
		misc_deregister(&qsee_ion_misc);
		return ret;
	}
	pr_info("qseecom: registered /dev/qseecom and /dev/ion compat\n");
	return 0;
}
late_initcall(qcom_qseecom_user_init);

MODULE_DESCRIPTION("Qualcomm QSEECOM userspace and legacy ION compat bridge");
MODULE_LICENSE("GPL");
