// SPDX-License-Identifier: GPL-2.0
// uperf-lite FEAS-like kernel module precheck / prototype
// Hooks MTK fpsgo queue-end notifications and applies small frame-aware
// CPU frequency floors through freq_qos on the two big clusters (p4/p7).
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/ktime.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/pm_qos.h>
#include <linux/cpufreq.h>
#include <linux/jiffies.h>
#include <linux/err.h>

#define FEAS_NAME "feas"

extern void (*fpsgo_notify_qudeq_fp)(int qudeq,
		unsigned int startend, int pid, unsigned long long identifier);
extern void (*fpsgo_notify_connect_fp)(int pid,
		int connectedAPI, unsigned long long identifier);

static void (*orig_qudeq_fp)(int qudeq, unsigned int startend,
		int pid, unsigned long long identifier);
static void (*orig_connect_fp)(int pid, int connectedAPI,
		unsigned long long identifier);

/* module params (0644 writable by root, 0444 stats) */
static int feas_enabled = 0;
static int target_fps = 120;
static int jank_ratio_pct = 115;
static int normal_ratio_pct = 105;
static int jank_keep = 3;
static int normal_keep = 30;
static int max_boost = 5;
static int hold_ms = 500;
static int force_pid = 0;
static int debug = 0;

static unsigned long stat_frames;
static unsigned long stat_janks;
static unsigned long stat_connect_events;
static unsigned long stat_q0s0;
static unsigned long stat_q0s1;
static unsigned long stat_q1s0;
static unsigned long stat_q1s1;
static unsigned long stat_interval_us;
static unsigned long stat_avg_interval_us;
static unsigned long stat_boost_level;
static unsigned long stat_applied_p4;
static unsigned long stat_applied_p7;
static unsigned long stat_active_pid;

static DEFINE_SPINLOCK(feas_lock);
static DEFINE_MUTEX(feas_apply_lock);
static struct delayed_work feas_dwork;

/* state protected by feas_lock */
static int active_pid;
static u64 last_event_ns;
static u64 last_frame_ns;
static int boost_level;
static u32 jank_streak;
static u32 normal_streak;
static u64 avg_interval_us;

/* fixed frequency floors in kHz for boost levels 1..5 (xaga p4/p7) */
static const unsigned int feas_floors[6] = {
	0, 1200000, 1400000, 1600000, 1800000, 2000000
};

static struct cpufreq_policy *policy_p4;
static struct cpufreq_policy *policy_p7;
static struct freq_qos_request req_p4;
static struct freq_qos_request req_p7;
static bool req_p4_active;
static bool req_p7_active;

static void feas_apply_level(int level)
{
	unsigned int floor_khz = 0;
	int ret4 = 0, ret7 = 0;

	if (level < 0)
		level = 0;
	if (level > 5)
		level = 5;
	if (level > 0)
		floor_khz = feas_floors[level];

	mutex_lock(&feas_apply_lock);
	if (req_p4_active) {
		ret4 = freq_qos_update_request(&req_p4, floor_khz);
		if (ret4 < 0 && debug)
			pr_warn(FEAS_NAME ": p4 qos update %u failed %d\n",
				floor_khz, ret4);
		WRITE_ONCE(stat_applied_p4, floor_khz);
	}
	if (req_p7_active) {
		ret7 = freq_qos_update_request(&req_p7, floor_khz);
		if (ret7 < 0 && debug)
			pr_warn(FEAS_NAME ": p7 qos update %u failed %d\n",
				floor_khz, ret7);
		WRITE_ONCE(stat_applied_p7, floor_khz);
	}
	mutex_unlock(&feas_apply_lock);
}

static void feas_work_fn(struct work_struct *work)
{
	unsigned long flags;
	int level;
	u64 last, now;
	int reset = 0;
	int rearm_ms = 0;

	spin_lock_irqsave(&feas_lock, flags);
	level = boost_level;
	last = last_event_ns;
	if (!READ_ONCE(feas_enabled) || READ_ONCE(target_fps) <= 0) {
		if (level > 0) {
			boost_level = 0;
			jank_streak = 0;
			normal_streak = 0;
			level = 0;
		}
	}
	spin_unlock_irqrestore(&feas_lock, flags);

	feas_apply_level(level);

	if (level > 0) {
		now = ktime_get_ns();
		if (last && now - last < (u64)READ_ONCE(hold_ms) * 1000000ULL) {
			u64 remain_ns = (u64)READ_ONCE(hold_ms) * 1000000ULL -
					(now - last);
			rearm_ms = (int)((remain_ns + 999999ULL) / 1000000ULL);
			if (rearm_ms < 1)
				rearm_ms = 1;
		} else {
			/* no frames for hold_ms: drop boost */
			spin_lock_irqsave(&feas_lock, flags);
			if (boost_level == level) {
				boost_level = 0;
				jank_streak = 0;
				normal_streak = 0;
				reset = 1;
			}
			spin_unlock_irqrestore(&feas_lock, flags);
		}
	}

	if (reset) {
		WRITE_ONCE(stat_boost_level, 0);
		feas_apply_level(0);
	} else if (rearm_ms > 0) {
		schedule_delayed_work(&feas_dwork, msecs_to_jiffies(rearm_ms));
	}
}

static void feas_process_frame_locked(int pid, u64 now)
{
	unsigned long target_us, jank_thr, normal_thr;
	u64 delta_ns, interval_us;
	int changed = 0;
	int enabled;

	if (READ_ONCE(force_pid) > 0 && pid != READ_ONCE(force_pid))
		return;

	if (active_pid != pid) {
		if (!active_pid || !last_event_ns ||
		    now - last_event_ns > 200000000ULL) {
			active_pid = pid;
			last_frame_ns = 0;
			jank_streak = 0;
			normal_streak = 0;
			avg_interval_us = 0;
			if (boost_level > 0) {
				boost_level = 0;
				changed = 1;
			}
		} else {
			return;
		}
	}
	last_event_ns = now;
	WRITE_ONCE(stat_active_pid, pid);

	if (!last_frame_ns) {
		last_frame_ns = now;
		goto out;
	}

	delta_ns = now - last_frame_ns;
	last_frame_ns = now;
	if (delta_ns < 1000000ULL || delta_ns > 500000000ULL)
		goto out;

	interval_us = delta_ns / 1000ULL;
	WRITE_ONCE(stat_interval_us, (unsigned long)interval_us);
	WRITE_ONCE(stat_frames, stat_frames + 1);

	if (!avg_interval_us)
		avg_interval_us = interval_us;
	else
		avg_interval_us = (avg_interval_us * 7 + interval_us) / 8;
	WRITE_ONCE(stat_avg_interval_us, (unsigned long)avg_interval_us);

	enabled = READ_ONCE(feas_enabled);
	if (!enabled || READ_ONCE(target_fps) <= 0)
		goto out;

	target_us = 1000000 / (unsigned long)READ_ONCE(target_fps);
	if (!target_us)
		target_us = 8333;
	jank_thr = target_us * (unsigned long)READ_ONCE(jank_ratio_pct) / 100;
	normal_thr = target_us * (unsigned long)READ_ONCE(normal_ratio_pct) / 100;

	if (interval_us > jank_thr) {
		jank_streak++;
		normal_streak = 0;
		WRITE_ONCE(stat_janks, stat_janks + 1);
		if (jank_streak >= (u32)READ_ONCE(jank_keep) &&
		    boost_level < READ_ONCE(max_boost)) {
			boost_level++;
			jank_streak = 0;
			changed = 1;
		}
	} else if (interval_us <= normal_thr) {
		normal_streak++;
		jank_streak = 0;
		if (normal_streak >= (u32)READ_ONCE(normal_keep) &&
		    boost_level > 0) {
			boost_level--;
			normal_streak = 0;
			changed = 1;
		}
	} else {
		jank_streak = 0;
		normal_streak = 0;
	}

out:
	if (changed) {
		WRITE_ONCE(stat_boost_level, boost_level);
		schedule_delayed_work(&feas_dwork, 0);
	}
}

static void feas_qudeq_hook(int qudeq, unsigned int startend, int pid,
		unsigned long long identifier)
{
	unsigned long flags;
	u64 now;

	if (orig_qudeq_fp)
		orig_qudeq_fp(qudeq, startend, pid, identifier);

	spin_lock_irqsave(&feas_lock, flags);
	if (qudeq == 0 && startend == 0) {
		WRITE_ONCE(stat_q0s0, stat_q0s0 + 1);
	} else if (qudeq == 0 && startend == 1) {
		WRITE_ONCE(stat_q0s1, stat_q0s1 + 1);
	} else if (qudeq == 1 && startend == 0) {
		WRITE_ONCE(stat_q1s0, stat_q1s0 + 1);
		now = ktime_get_ns();
		feas_process_frame_locked(pid, now);
	} else {
		WRITE_ONCE(stat_q1s1, stat_q1s1 + 1);
	}
	spin_unlock_irqrestore(&feas_lock, flags);
}

static void feas_connect_hook(int pid, int connectedAPI,
		unsigned long long identifier)
{
	if (orig_connect_fp)
		orig_connect_fp(pid, connectedAPI, identifier);
	WRITE_ONCE(stat_connect_events, stat_connect_events + 1);
}

static int feas_enabled_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_int(val, kp);

	if (!ret) {
		unsigned long flags;

		spin_lock_irqsave(&feas_lock, flags);
		if (!READ_ONCE(feas_enabled)) {
			boost_level = 0;
			jank_streak = 0;
			normal_streak = 0;
			WRITE_ONCE(stat_boost_level, 0);
		}
		spin_unlock_irqrestore(&feas_lock, flags);
		schedule_delayed_work(&feas_dwork, 0);
	}
	return ret;
}

static const struct kernel_param_ops feas_enabled_ops = {
	.set = feas_enabled_set,
	.get = param_get_int,
};

module_param_cb(enabled, &feas_enabled_ops, &feas_enabled, 0644);
module_param(target_fps, int, 0644);
module_param(jank_ratio_pct, int, 0644);
module_param(normal_ratio_pct, int, 0644);
module_param(jank_keep, int, 0644);
module_param(normal_keep, int, 0644);
module_param(max_boost, int, 0644);
module_param(hold_ms, int, 0644);
module_param(force_pid, int, 0644);
module_param(debug, int, 0644);

module_param_named(frames, stat_frames, ulong, 0444);
module_param_named(janks, stat_janks, ulong, 0444);
module_param_named(connect_events, stat_connect_events, ulong, 0444);
module_param_named(q0s0, stat_q0s0, ulong, 0444);
module_param_named(q0s1, stat_q0s1, ulong, 0444);
module_param_named(q1s0, stat_q1s0, ulong, 0444);
module_param_named(q1s1, stat_q1s1, ulong, 0444);
module_param_named(interval_us, stat_interval_us, ulong, 0444);
module_param_named(avg_interval_us, stat_avg_interval_us, ulong, 0444);
module_param_named(boost_level, stat_boost_level, ulong, 0444);
module_param_named(applied_p4, stat_applied_p4, ulong, 0444);
module_param_named(applied_p7, stat_applied_p7, ulong, 0444);
module_param_named(active_pid, stat_active_pid, ulong, 0444);

static int __init feas_init(void)
{
	int ret;

	spin_lock_init(&feas_lock);
	INIT_DELAYED_WORK(&feas_dwork, feas_work_fn);

	policy_p4 = cpufreq_cpu_get(4);
	if (policy_p4) {
		ret = freq_qos_add_request(&policy_p4->constraints, &req_p4,
					FREQ_QOS_MIN, 0);
		if (ret < 0) {
			pr_warn(FEAS_NAME ": add p4 freq_qos failed %d\n", ret);
			cpufreq_cpu_put(policy_p4);
			policy_p4 = NULL;
		} else {
			req_p4_active = true;
		}
	}
	policy_p7 = cpufreq_cpu_get(7);
	if (policy_p7) {
		ret = freq_qos_add_request(&policy_p7->constraints, &req_p7,
					FREQ_QOS_MIN, 0);
		if (ret < 0) {
			pr_warn(FEAS_NAME ": add p7 freq_qos failed %d\n", ret);
			cpufreq_cpu_put(policy_p7);
			policy_p7 = NULL;
		} else {
			req_p7_active = true;
		}
	}

	orig_qudeq_fp = READ_ONCE(fpsgo_notify_qudeq_fp);
	orig_connect_fp = READ_ONCE(fpsgo_notify_connect_fp);
	WRITE_ONCE(fpsgo_notify_qudeq_fp, feas_qudeq_hook);
	WRITE_ONCE(fpsgo_notify_connect_fp, feas_connect_hook);

	pr_info(FEAS_NAME ": loaded (enabled=%d target_fps=%d p4=%d p7=%d)\n",
		feas_enabled, target_fps, req_p4_active, req_p7_active);
	return 0;
}

static void __exit feas_exit(void)
{
	cancel_delayed_work_sync(&feas_dwork);
	feas_apply_level(0);

	if (READ_ONCE(fpsgo_notify_qudeq_fp) == feas_qudeq_hook)
		WRITE_ONCE(fpsgo_notify_qudeq_fp, orig_qudeq_fp);
	if (READ_ONCE(fpsgo_notify_connect_fp) == feas_connect_hook)
		WRITE_ONCE(fpsgo_notify_connect_fp, orig_connect_fp);

	if (req_p4_active) {
		freq_qos_remove_request(&req_p4);
		req_p4_active = false;
	}
	if (policy_p4)
		cpufreq_cpu_put(policy_p4);
	if (req_p7_active) {
		freq_qos_remove_request(&req_p7);
		req_p7_active = false;
	}
	if (policy_p7)
		cpufreq_cpu_put(policy_p7);
	pr_info(FEAS_NAME ": unloaded\n");
}

module_init(feas_init);
module_exit(feas_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("uperf-lite");
MODULE_DESCRIPTION("FEAS-like frame-aware CPU boost prototype for xaga");
