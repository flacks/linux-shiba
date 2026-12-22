/* SPDX-License-Identifier: GPL-2.0-only */
/* Included only on temporary one-reply builds. Removing the host sysfs
 * group drains active callbacks before the SCSI host is torn down.
 */
#include <linux/capability.h>
#include <ufs/shiba-rpmb.h>

static DEFINE_MUTEX(trial_lock);
static const char *trial_result;

static ssize_t shiba_storage_first_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	if (!capable(CAP_SYS_ADMIN))
		return -EACCES;
	guard(mutex)(&trial_lock);
	return sysfs_emit(buf, "%s\n", trial_result ?: "idle");
}

static ssize_t shiba_storage_first_store(struct device *dev, struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct ufs_hba *hba = dev_get_drvdata(dev);
	struct shiba_ufs_rpmb *ctx;

	if (!capable(CAP_SYS_ADMIN))
		return -EACCES;
	if (count != 5 || memcmp(buf, "read\n", 5))
		return -EINVAL;
	if (!hba || hba->dev != dev || !hba->ufs_device_wlun)
		return -ENODEV;

	guard(mutex)(&trial_lock);
	if (trial_result)
		return -EALREADY;
	trial_result = "resume-error";
	if (ufshcd_rpm_get_sync(hba) >= 0) {
		trial_result = "open-error";
		ctx = shiba_ufs_rpmb_open(hba);
		if (!IS_ERR(ctx)) {
			trial_result = shiba_storage_trial(ctx);
			shiba_ufs_rpmb_close(ctx);
		}
	}
	ufshcd_rpm_put_sync(hba);
	return count;
}
static DEVICE_ATTR_ADMIN_RW(shiba_storage_first);
