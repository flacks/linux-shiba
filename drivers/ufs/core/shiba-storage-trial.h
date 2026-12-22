/* SPDX-License-Identifier: GPL-2.0-only */
/* Included only on temporary diagnostic builds. Removing the host sysfs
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
#ifdef CONFIG_SHIBA_DEVELOPMENT_UNLOCK
	static const char trigger[] = "development-luks\n";
#elif defined(CONFIG_SHIBA_STORAGE_FOLLOW_TEST)
	static const char trigger[] = "disposable-luks\n";
#elif defined(CONFIG_SHIBA_STORAGE_GENERATE_TEST)
	static const char trigger[] = "ready-generate\n";
#elif defined(CONFIG_SHIBA_STORAGE_READY_TEST)
	static const char trigger[] = "ready-once\n";
#elif defined(CONFIG_SHIBA_STORAGE_FALLBACK_TEST)
	static const char trigger[] = "missing-both\n";
#elif defined(CONFIG_SHIBA_STORAGE_MISSING_TEST)
	static const char trigger[] = "missing-once\n";
#elif defined(CONFIG_SHIBA_STORAGE_OPEN_TEST)
	static const char trigger[] = "inspect-open\n";
#elif defined(CONFIG_SHIBA_STORAGE_WALK_TEST)
	static const char trigger[] = "read-walk\n";
#elif defined(CONFIG_SHIBA_STORAGE_PAIR_TEST)
	static const char trigger[] = "read-pair\n";
#elif defined(CONFIG_SHIBA_STORAGE_LAST_TEST)
	static const char trigger[] = "read-last\n";
#elif defined(CONFIG_SHIBA_STORAGE_THIRD_TEST)
	static const char trigger[] = "read-third\n";
#elif defined(CONFIG_SHIBA_STORAGE_COUNTER_TEST)
	static const char trigger[] = "read-counter\n";
#else
	static const char trigger[] = "read\n";
#endif
	struct ufs_hba *hba = dev_get_drvdata(dev);
	struct shiba_ufs_rpmb *ctx;

	if (!capable(CAP_SYS_ADMIN))
		return -EACCES;
	if (count != sizeof(trigger) - 1 || memcmp(buf, trigger, sizeof(trigger) - 1))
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
#ifdef CONFIG_SHIBA_STORAGE_READY_TEST
static ssize_t shiba_storage_ready_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	if (!capable(CAP_SYS_ADMIN))
		return -EACCES;
	return sysfs_emit(buf, "%s\n", shiba_storage_ready_phase());
}
static DEVICE_ATTR_ADMIN_RO(shiba_storage_ready);
#endif
