/* SPDX-License-Identifier: GPL-2.0-only */
/* Only included by ufshcd.c for the USB Phosh SCSI trial. */

#define SHIBA_SCSI_UNITS (SHIBA_UFS_DISKS + 3)

static bool shiba_scsi_bound(struct ufs_hba *hba, struct scsi_device *sdev,
			     unsigned int index)
{
	struct device *dev = &sdev->sdev_gendev;

	if (sdev->host != hba->host || sdev->channel || sdev->id || !sdev->is_visible ||
	    !dev->bus || !dev->bus->pm || !dev->bus->pm->suspend || !dev->bus->pm->resume)
		return false;
	if (index < SHIBA_UFS_DISKS)
		return sdev->lun == index && sdev->type == TYPE_DISK &&
		       shiba_ufs_queue_state(sdev, 0, true) && shiba_sd_pm_ready(sdev, false);

	if (sdev->type != TYPE_WLUN || !shiba_ufs_wlun_ready(sdev, 0, false))
		return false;
	if (index != SHIBA_SCSI_UNITS - 1)
		return !dev->driver;

	return sdev == hba->ufs_device_wlun && is_device_wlun(sdev) &&
	       dev->driver && dev->driver->pm &&
	       dev->driver->pm->suspend == ufshcd_wl_suspend &&
	       dev->driver->pm->resume == ufshcd_wl_resume;
}

#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
struct shiba_scsi_walk {
	struct ufs_hba *hba;
	struct scsi_device **units;
};

static bool shiba_scsi_check_walk(void *data, bool suspended)
{
	struct shiba_scsi_walk *walk = data;
	struct ufs_hba *hba = walk->hba;
	int i;

	if (hba->is_sys_suspended != suspended || !hba->complete_put ||
	    hba->dev->power.is_suspended != suspended || hba->dev->power.direct_complete)
		return false;
	for (i = 0; i < SHIBA_SCSI_UNITS; i++) {
		struct scsi_device *sdev = walk->units[i];
		struct device *dev = &sdev->sdev_gendev;
		bool valid;

		if (!device_trylock(dev))
			return false;
		valid = dev->power.is_suspended == suspended && !dev->power.direct_complete &&
			shiba_ufs_queue_state(sdev, 0, suspended) &&
			shiba_ufs_probe_queue(sdev->request_queue, suspended) &&
			(i >= SHIBA_UFS_DISKS || shiba_sd_pm_ready(sdev, suspended));
		device_unlock(dev);
		if (!valid)
			return false;
	}
	return true;
}
#endif

/*
 * The caller owns scan_mutex and has already drained the four disks.
 * Do the same timed drain for all three WLUNs before entering the SCSI
 * bus. Its scsi_device_quiesce() is idempotent for this same task.
 * Boot and RPMB have no bound driver and receive no commands.
 */
static int shiba_ufs_scsi_trial(struct ufs_hba *hba, struct scsi_device **disks)
{
	static const u8 wluns[] = { UFS_UPIU_BOOT_WLUN, UFS_UPIU_RPMB_WLUN,
				    UFS_UPIU_UFS_DEVICE_WLUN };
	struct scsi_device *units[SHIBA_SCSI_UNITS] = {};
	struct scsi_device *sdev;
	struct device *dev;
	int locked = 0, pinned = 0;
#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	struct shiba_scsi_walk walk = { .hba = hba, .units = units };
#else
	int suspended = 0;
#endif
	int i, ret = -EBUSY;

	if (READ_ONCE(shiba_ufs_callback_owner) || pm_runtime_get_if_active(hba->dev) <= 0)
		return -EBUSY;
	for (i = 0; i < SHIBA_UFS_DISKS; i++)
		units[i] = disks[i];
	for (i = 0; i < ARRAY_SIZE(wluns); i++) {
		u64 lun = ufshcd_upiu_wlun_to_scsi_wlun(wluns[i]);

		sdev = scsi_device_lookup(hba->host, 0, 0, lun);
		units[SHIBA_UFS_DISKS + i] = sdev;
		if (!sdev || sdev->lun != lun)
			goto out;
	}

	/* Take active references without waking a suspended unit. Never
	 * wait for a peer's device lock while holding the other devices.
	 */
	for (i = 0; i < SHIBA_SCSI_UNITS; i++) {
		dev = &units[i]->sdev_gendev;
		if (!device_trylock(dev))
			goto out;
		locked++;
		if (pm_runtime_get_if_active(dev) <= 0)
			goto out;
		pinned++;
		if (!shiba_scsi_bound(hba, units[i], i))
			goto out;
	}
	for (i = SHIBA_UFS_DISKS; i < SHIBA_SCSI_UNITS; i++)
		if (shiba_ufs_wlun_quiesce(units[i]))
			goto out;

	WRITE_ONCE(shiba_ufs_callback_owner, current);
#ifdef CONFIG_SHIBA_PHOSH_DEVPM_TEST
	/* The PM core takes each device lock itself. Keep active references
	 * and queue ownership, and never dispatch on a different task.
	 */
	while (locked)
		device_unlock(&units[--locked]->sdev_gendev);
	ret = shiba_dpm_cycle(shiba_scsi_check_walk, &walk);
	for (i = SHIBA_SCSI_UNITS - 1; i >= SHIBA_UFS_DISKS; i--)
		if (units[i]->quiesced_by == current)
			scsi_device_resume(units[i]);
#else
	for (i = 0; i < SHIBA_SCSI_UNITS; i++) {
		sdev = units[i];
		dev = &sdev->sdev_gendev;
		if (!shiba_ufs_queue_state(sdev, 0, true) ||
		    !shiba_ufs_probe_queue(sdev->request_queue, true) ||
		    dev->bus->pm->suspend(dev))
			goto resume;
		suspended++;
		if (i < SHIBA_UFS_DISKS && !shiba_sd_pm_ready(sdev, true))
			goto resume;
	}
	ret = ufshcd_system_suspend(hba->dev);
	if (!ret)
		ret = ufshcd_system_resume(hba->dev);
resume:
	/* Even a failed driver resume releases its SCSI queue. Always
	 * visit every earlier success, including after a host error.
	 */
	while (suspended) {
		sdev = units[--suspended];
		dev = &sdev->sdev_gendev;
		if (dev->bus->pm->resume(dev) ||
		    !shiba_ufs_queue_state(sdev, 0, false) ||
		    !shiba_ufs_probe_queue(sdev->request_queue, false) ||
		    (suspended < SHIBA_UFS_DISKS && !shiba_sd_pm_ready(sdev, false)))
			ret = -EIO;
	}
#endif
	WRITE_ONCE(shiba_ufs_callback_owner, NULL);
out:
	/* A failed bus suspend may already have released its queue.
	 * The enclosing disk drain owns any remaining data queues.
	 */
	for (i = locked - 1; i >= SHIBA_UFS_DISKS; i--)
		if (units[i]->quiesced_by == current)
			scsi_device_resume(units[i]);
	while (pinned)
		pm_runtime_put_noidle(&units[--pinned]->sdev_gendev);
	while (locked)
		device_unlock(&units[--locked]->sdev_gendev);
	for (i = SHIBA_SCSI_UNITS - 1; i >= SHIBA_UFS_DISKS; i--)
		if (units[i])
			scsi_device_put(units[i]);
	pm_runtime_put_noidle(hba->dev);
	if (!ret)
		pr_info("shiba-ufs: scsi bus suspended=7 resumed=7 disks=4 unbound=2 host=1\n");
	return ret;
}
