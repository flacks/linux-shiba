/* SPDX-License-Identifier: GPL-2.0-only */
/* Only included by the Shiba USB task freezer test in ufshcd.c. */

#define SHIBA_UFS_DISKS 4

/* Require the early boot storage client to have released its claim. */
static bool shiba_ufs_host_ready(struct ufs_hba *hba)
{
	struct Scsi_Host *host = hba->host;
	unsigned long flags;
	bool closed;

	spin_lock_irqsave(&hba->shiba_rpmb.lock, flags);
	closed = hba->shiba_rpmb.closed && !hba->shiba_rpmb.owner;
	spin_unlock_irqrestore(&hba->shiba_rpmb.lock, flags);

	return closed && scsi_get_host_state(host) == SHOST_RUNNING &&
	       !scsi_host_in_recovery(host) && !host->host_self_blocked &&
	       !mutex_is_locked(&hba->dev_cmd.lock) &&
	       !work_busy(&hba->eh_work) && !work_busy(&hba->eeh_work) &&
	       !work_busy(&hba->ufs_rtc_update_work.work);
}

/* scan_mutex excludes removal until all queues have been unfrozen.
 * The caller puts every reference, including on a partial match.
 */
static int shiba_ufs_collect(struct Scsi_Host *host, struct scsi_device **disks)
{
	struct scsi_device *sdev;
	unsigned long flags;
	unsigned int count = 0;

	spin_lock_irqsave(host->host_lock, flags);
	__shost_for_each_device(sdev, host) {
		if (scsi_device_is_pseudo_dev(sdev) || scsi_is_wlun(sdev->lun))
			continue;
		if (sdev->host != host || sdev->channel || sdev->id ||
		    sdev->type != TYPE_DISK || sdev->lun >= SHIBA_UFS_DISKS ||
		    disks[sdev->lun] || scsi_device_get(sdev)) {
			count = 0;
			break;
		}
		disks[sdev->lun] = sdev;
		count++;
	}
	spin_unlock_irqrestore(host->host_lock, flags);
	return count == SHIBA_UFS_DISKS ? 0 : -ENODEV;
}

/* Caller holds the SCSI device lock. */
static bool shiba_ufs_queue_state(struct scsi_device *sdev, int depth, bool pm_only)
{
	struct request_queue *q = sdev->request_queue;

	return sdev->sdev_state == (pm_only ? SDEV_QUIESCE : SDEV_RUNNING) &&
	       sdev->quiesced_by == (pm_only ? current : NULL) &&
	       pm_runtime_active(&sdev->sdev_gendev) && !work_busy(&sdev->requeue_work) &&
	       q && q->queuedata == sdev && q->tag_set == &sdev->host->tag_set &&
	       queue_is_mq(q) && !blk_queue_dying(q) && !blk_queue_quiesced(q) &&
	       blk_queue_pm_only(q) == pm_only && queue_rpm_status(q) == RPM_ACTIVE &&
	       READ_ONCE(q->mq_freeze_depth) == depth;
}

/* Do not rely on sd probe order. Inspect the gendisk only with the
 * SCSI disk driver bound and the device locked.
 */
static bool shiba_ufs_queue_ready(struct scsi_device *sdev, unsigned int lun,
				  int depth, bool pm_only)
{
	static const sector_t sectors[SHIBA_UFS_DISKS] = { 499490816, 65536, 65536, 8192 };
	struct device *dev = &sdev->sdev_gendev;
	struct request_queue *q = sdev->request_queue;
	struct gendisk *disk;
	bool ok = false;

	if (!device_trylock(dev))
		return false;
	if (!dev->driver || strcmp(dev->driver->name, "sd") ||
	    sdev->lun != lun || !sdev->is_visible ||
	    !shiba_ufs_queue_state(sdev, depth, pm_only) || !blk_queue_registered(q))
		goto out;

	disk = q->disk;
	ok = disk && disk->queue == q && disk_to_dev(disk)->parent == dev &&
	     disk->private_data && disk->private_data == dev_get_drvdata(dev) &&
	     disk_live(disk) && get_disk_ro(disk) == !!lun &&
	     get_capacity(disk) == sectors[lun] &&
	     queue_logical_block_size(q) == 4096 && queue_physical_block_size(q) == 4096;
out:
	device_unlock(dev);
	return ok;
}

/* Probe admission without allocating a request or sending a command. */
static bool shiba_ufs_probe_queue(struct request_queue *q, bool pm_only)
{
	int ret = blk_queue_enter(q, BLK_MQ_REQ_NOWAIT);

	if (!ret)
		blk_queue_exit(q);
	if (ret != (pm_only ? -EAGAIN : 0))
		return false;
	if (blk_queue_enter(q, BLK_MQ_REQ_NOWAIT | BLK_MQ_REQ_PM))
		return false;
	blk_queue_exit(q);
	return true;
}

static bool shiba_ufs_admission(struct scsi_device **disks, bool pm_only)
{
	int i;

	for (i = 0; i < SHIBA_UFS_DISKS; i++)
		if (!shiba_ufs_queue_ready(disks[i], i, 0, pm_only) ||
		    !shiba_ufs_probe_queue(disks[i]->request_queue, pm_only))
			return false;
	return true;
}

/* The device WLUN has a runtime PM queue but no registered disk. */
static bool shiba_ufs_wlun_ready(struct scsi_device *wlun, int depth, bool pm_only)
{
	struct request_queue *q = wlun->request_queue;

	return shiba_ufs_queue_state(wlun, depth, pm_only) &&
	       q->dev == &wlun->sdev_gendev && !q->disk && !blk_queue_registered(q);
}

/*
 * All four disks are already quiesced. Drain only the device WLUN,
 * nesting the SCSI freeze as for the disks. Only the wait for queue
 * users is timed. The caller holds both active references throughout.
 */
static int shiba_ufs_wlun_quiesce(struct scsi_device *wlun)
{
	struct request_queue *q = wlun->request_queue;
	unsigned long deadline, now;
	int ret;

	if (!shiba_ufs_wlun_ready(wlun, 0, false))
		return -EBUSY;

	deadline = jiffies + msecs_to_jiffies(500);
	blk_freeze_queue_start(q);
	now = jiffies;
	if (time_after_eq(now, deadline) ||
	    !blk_mq_freeze_queue_wait_timeout(q, deadline - now) ||
	    time_after_eq(jiffies, deadline))
		ret = -ETIMEDOUT;
	else if (!shiba_ufs_wlun_ready(wlun, 1, false))
		ret = -EBUSY;
	else
		ret = scsi_device_quiesce(wlun);

	blk_mq_unfreeze_queue_nomemrestore(q);
	return ret;
}

#ifdef CONFIG_SHIBA_PHOSH_SCSI_TEST
static int shiba_ufs_scsi_trial(struct ufs_hba *hba, struct scsi_device **disks);
#else
static int shiba_ufs_retained_trial(struct ufs_hba *hba);
#endif

static int shiba_ufs_drain(struct device *dev, const struct shiba_ufs_counts *initial)
{
	struct scsi_device *disks[SHIBA_UFS_DISKS] = {};
	struct shiba_ufs_counts drained;
	unsigned int started = 0, quiesced = 0, memflags;
	unsigned long deadline, now;
	struct Scsi_Host *host = NULL;
	struct ufs_hba *hba;
	int i, ret = -EBUSY;

	if (current->plug || !device_trylock(dev))
		return -EBUSY;
	hba = dev_get_drvdata(dev);
	if (dev->driver && !strcmp(dev->driver->name, "exynos-ufshc") &&
	    hba && hba->dev == dev && hba->host && hba->host->dma_dev == dev &&
	    shost_priv(hba->host) == hba)
		host = scsi_host_get(hba->host);
	device_unlock(dev);
	if (!host)
		return -ENODEV;
	if (!mutex_trylock(&host->scan_mutex))
		goto put_host;

	if (!shiba_ufs_host_ready(hba) || shiba_ufs_collect(host, disks))
		goto put_disks;
	for (i = 0; i < SHIBA_UFS_DISKS; i++)
		if (!shiba_ufs_queue_ready(disks[i], i, 0, false))
			goto put_disks;

	/*
	 * Close admission on each ordinary LUN. No UFS submission locks
	 * across dispatch or wait. All four waits share one budget. The
	 * starts themselves and the final RCU unwind are not timed waits.
	 */
	memflags = memalloc_noio_save();
	deadline = jiffies + msecs_to_jiffies(500);
	for (i = 0; i < SHIBA_UFS_DISKS; i++) {
		if (time_after_eq(jiffies, deadline) ||
		    READ_ONCE(disks[i]->request_queue->mq_freeze_depth))
			goto release;
		blk_freeze_queue_start(disks[i]->request_queue);
		started++;
	}
	for (i = 0; i < SHIBA_UFS_DISKS; i++) {
		now = jiffies;
		if (time_after_eq(now, deadline) ||
		    !blk_mq_freeze_queue_wait_timeout(disks[i]->request_queue, deadline - now)) {
			ret = -ETIMEDOUT;
			goto release;
		}
	}
	/* A wait can return 1 if the last reference drops on expiry. */
	if (time_after_eq(jiffies, deadline)) {
		ret = -ETIMEDOUT;
		goto release;
	}
	for (i = 0; i < SHIBA_UFS_DISKS; i++)
		if (!shiba_ufs_queue_ready(disks[i], i, 1, false))
			goto release;

	if (!shiba_ufs_host_ready(hba) || shiba_ufs_sample(dev, &drained) ||
	    memcmp(initial, &drained, sizeof(drained)))
		goto release;

	/*
	 * SCSI nests its freeze inside ours. No new queue user can enter
	 * between the timed drain and its wait for zero users. Its RCU
	 * barrier and state mutex are outside the drain deadline.
	 */
	for (i = 0; i < SHIBA_UFS_DISKS; i++) {
		if (scsi_device_quiesce(disks[i]))
			goto release;
		quiesced++;
	}
	ret = 0;
release:
	/* Drop the outer freezes before testing the SCSI admission policy. */
	while (started)
		blk_mq_unfreeze_queue_nomemrestore(disks[--started]->request_queue);

	if (!ret && (!shiba_ufs_admission(disks, true) ||
		     !shiba_ufs_host_ready(hba) || shiba_ufs_sample(dev, &drained) ||
		     memcmp(initial, &drained, sizeof(drained))))
		ret = -EBUSY;

	if (!ret) {
#ifdef CONFIG_SHIBA_PHOSH_SCSI_TEST
		ret = shiba_ufs_scsi_trial(hba, disks);
#else
		ret = shiba_ufs_retained_trial(hba);
#endif
	}

	/* SCSI rolls back its own failed call. Resume only our successes. */
	while (quiesced) {
		struct scsi_device *sdev = disks[--quiesced];

		if (sdev->quiesced_by == current)
			scsi_device_resume(sdev);
	}
	if (!ret && !shiba_ufs_admission(disks, false))
		ret = -EBUSY;
	memalloc_noio_restore(memflags);
put_disks:
	mutex_unlock(&host->scan_mutex);
	for (i = SHIBA_UFS_DISKS - 1; i >= 0; i--)
		if (disks[i])
			scsi_device_put(disks[i]);
put_host:
	scsi_host_put(host);
	return ret;
}
