// SPDX-License-Identifier: GPL-2.0
// uperf-lite FEAS-like kernel module (v0.2)
// Hooks MTK fpsgo queue-end notifications, tracks per-pid frame intervals
// with multi-pid slots and adaptive/fixed target fps, applies OPP-table
// based CPU frequency floors via freq_qos on the two big clusters (p4/p7).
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
#include <linux/slab.h>
#include <linux/string.h>

#define FEAS_NAME "feas"
#define FEAS_MAX_SLOTS 8
#define FEAS_INTERVAL_RING 8

extern void (*fpsgo_notify_qudeq_fp)(int qudeq,
		unsigned int startend, int pid, unsigned long long identifier);
extern void (*fpsgo_notify_connect_fp)(int pid,
		int connectedAPI, unsigned long long identifier);

static void (*orig_qudeq_fp)(int qudeq, unsigned int startend,
		int pid, unsigned long long identifier);
static void (*orig_connect_fp)(int pid, int connectedAPI,
		unsigned long long identifier);

/* module params (0644 writable by root, 0444 stats) */
static int feas_enabled;
static int target_fps;		/* 0 = auto detect from frame intervals */
static int jank_ratio_pct = 115;
static int normal_ratio_pct = 105;
static int jank_keep = 3;
static int normal_keep = 30;
static int max_boost = 5;
static int hold_ms = 500;
static int force_pid;
static int debug;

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
static unsigned long stat_effective_fps;
static unsigned long stat_slot_count;

struct feas_slot {
	int pid;
	bool used;
	u64 last_event_ns;
	u64 last_frame_ns;
	u64 last_apply_ns;
	u64 avg_interval_us;
	u32 jank_streak;
	u32 normal_streak;
	u32 level;
	u32 frames;
	u32 janks;
	u32 ring[FEAS_INTERVAL_RING];
	u8 ring_idx;
	u8 ring_count;
	u32 eff_fps;
};

static struct feas_slot slots[FEAS_MAX_SLOTS];

static DEFINE_SPINLOCK(feas_lock);
static DEFINE_MUTEX(feas_apply_lock);
static struct delayed_work feas_dwork;
static int global_level;

static struct cpufreq_policy *policy_p4;
static struct cpufreq_policy *policy_p7;
static struct freq_qos_request req_p4;
static struct freq_qos_request req_p7;
static bool req_p4_active;
static bool req_p7_active;
static unsigned int floors_p4[6];
static unsigned int floors_p7[6];
static const unsigned int fallback_floors[6] = {
	0, 1200000, 1400000, 1600000, 1800000, 2000000
};
static const unsigned int boost_pct[6] = { 0, 45, 52, 59, 66, 73 };
static const unsigned int common_fps[] = { 30, 45, 48, 60, 90, 120, 144 };

static unsigned int feas_pick_opp(struct cpufreq_policy *policy,
		unsigned int target_khz)
{
	struct cpufreq_frequency_table *pos;
	unsigned int best = 0;
	unsigned int best_diff = ~0u;

	if (policy && policy->freq_table) {
		for (pos = policy->freq_table; pos->frequency != CPUFREQ_TABLE_END;
		     pos++) {
			unsigned int f = pos->frequency;
			unsigned int diff;

			if (f == CPUFREQ_ENTRY_INVALID || f == 0)
				continue;
			if (f > target_khz && best)
				diff = f - target_khz;
			else
				diff = target_khz > f ? target_khz - f : f - target_khz;
			if (diff < best_diff) {
				best_diff = diff;
				best = f;
			}
		}
	}
	return best ? best : target_khz;
}

static void feas_init_floors(struct cpufreq_policy *policy,
		unsigned int out[6])
{
	unsigned int max_freq = 0;
	int i;

	if (policy && policy->freq_table) {
		struct cpufreq_frequency_table *pos;

		for (pos = policy->freq_table;
		     pos->frequency != CPUFREQ_TABLE_END; pos++) {
			if (pos->frequency == CPUFREQ_ENTRY_INVALID)
				continue;
			if (pos->frequency > max_freq)
				max_freq = pos->frequency;
		}
	}
	if (!max_freq && policy)
		max_freq = policy->cpuinfo.max_freq;

	for (i = 0; i < 6; i++) {
		if (i == 0 || !max_freq) {
			out[i] = fallback_floors[i];
			continue;
		}
		out[i] = feas_pick_opp(policy,
				max_freq * boost_pct[i] / 100);
		if (!out[i])
			out[i] = fallback_floors[i];
	}
}

static void feas_apply_level(int level)
{
	unsigned int f4 = 0, f7 = 0;
	int ret;

	if (level < 0)
		level = 0;
	if (level > 5)
		level = 5;
	if (level > 0) {
		f4 = floors_p4[level];
		f7 = floors_p7[level];
	}

	mutex_lock(&feas_apply_lock);
	if (req_p4_active) {
		ret = freq_qos_update_request(&req_p4, f4);
		if (ret < 0 && debug)
			pr_warn(FEAS_NAME ": p4 qos update %u failed %d\n",
				f4, ret);
		WRITE_ONCE(stat_applied_p4, f4);
	}
	if (req_p7_active) {
		ret = freq_qos_update_request(&req_p7, f7);
		if (ret < 0 && debug)
			pr_warn(FEAS_NAME ": p7 qos update %u failed %d\n",
				f7, ret);
		WRITE_ONCE(stat_applied_p7, f7);
	}
	mutex_unlock(&feas_apply_lock);
}

static unsigned int feas_auto_fps(const struct feas_slot *s)
{
	unsigned int vals[FEAS_INTERVAL_RING];
	unsigned int median, best_period = 0, best_diff = ~0u;
	unsigned int i, j, n;

	if (!s->ring_count)
		return 0;

	n = s->ring_count;
	for (i = 0; i < n; i++) {
		vals[i] = s->ring[i];
		for (j = i; j > 0 && vals[j - 1] > vals[j]; j--) {
			unsigned int t = vals[j - 1];

			vals[j - 1] = vals[j];
			vals[j] = t;
		}
	}
	median = vals[n / 2];

	for (i = 0; i < ARRAY_SIZE(common_fps); i++) {
		unsigned int period = 1000000 / common_fps[i];
		unsigned int diff = period > median ? period - median :
				median - period;

		if (diff < best_diff) {
			best_diff = diff;
			best_period = period;
		}
	}
	if (!best_period)
		return 0;
	if (best_period > median) {
		/* keep target at least as high as observed median */
	}
	return 1000000 / best_period;
}

static void feas_recompute_global_locked(void)
{
	int i, max = 0;

	for (i = 0; i < FEAS_MAX_SLOTS; i++) {
		if (slots[i].used && (int)slots[i].level > max)
			max = slots[i].level;
	}
	if (max > READ_ONCE(max_boost))
		max = READ_ONCE(max_boost);
	global_level = max;
	WRITE_ONCE(stat_boost_level, max);
}

static void feas_process_frame_locked(struct feas_slot *s, u64 now)
{
	unsigned long target_us, jank_thr, normal_thr;
	u64 delta_ns, interval_us;
	unsigned int fps;
	int32_t extra = 0;
	bool level_changed = false;

	delta_ns = now - s->last_frame_ns;
	s->last_frame_ns = now;
	s->last_event_ns = now;
	WRITE_ONCE(stat_active_pid, s->pid);

	if (!s->last_frame_ns || delta_ns < 1000000ULL ||
	    delta_ns > 500000000ULL)
		return;

	interval_us = delta_ns / 1000ULL;
	WRITE_ONCE(stat_interval_us, (unsigned long)interval_us);
	WRITE_ONCE(stat_frames, stat_frames + 1);
	s->frames++;

	if (!s->avg_interval_us)
		s->avg_interval_us = interval_us;
	else
		s->avg_interval_us = (s->avg_interval_us * 7 + interval_us) / 8;
	WRITE_ONCE(stat_avg_interval_us, (unsigned long)s->avg_interval_us);

	s->ring[s->ring_idx] = (u32)interval_us;
	s->ring_idx = (s->ring_idx + 1) % FEAS_INTERVAL_RING;
	if (s->ring_count < FEAS_INTERVAL_RING)
		s->ring_count++;

	if (!READ_ONCE(feas_enabled))
		return;

	fps = READ_ONCE(target_fps) > 0 ? (unsigned int)READ_ONCE(target_fps) :
			feas_auto_fps(s);
	if (!fps)
		return;
	s->eff_fps = fps;
	WRITE_ONCE(stat_effective_fps, fps);

	target_us = 1000000 / fps;
	if (!target_us)
		target_us = 8333;
	jank_thr = target_us * (unsigned long)READ_ONCE(jank_ratio_pct) / 100;
	normal_thr = target_us * (unsigned long)READ_ONCE(normal_ratio_pct) / 100;

	if (interval_us > jank_thr) {
		/* severe stalls jump faster (rescue) */
		if (interval_us > target_us * 2)
			extra = 2;
		else if (interval_us > target_us * 150 / 100)
			extra = 1;
		s->jank_streak += 1 + extra;
		s->normal_streak = 0;
		WRITE_ONCE(stat_janks, stat_janks + 1);
		s->janks++;
		if (s->jank_streak >= (u32)READ_ONCE(jank_keep) &&
		    s->level < (u32)READ_ONCE(max_boost)) {
			s->level++;
			s->jank_streak = 0;
			level_changed = true;
		}
	} else if (interval_us <= normal_thr) {
		s->normal_streak++;
		s->jank_streak = 0;
		if (s->normal_streak >= (u32)READ_ONCE(normal_keep) &&
		    s->level > 0) {
			s->level--;
			s->normal_streak = 0;
			level_changed = true;
		}
	} else {
		s->jank_streak = 0;
		s->normal_streak = 0;
	}

	if (level_changed) {
		s->last_apply_ns = now;
		feas_recompute_global_locked();
		schedule_delayed_work(&feas_dwork, 0);
	}
}

struct feas_slot *feas_get_slot_locked(int pid, u64 now)
{
	int i, free_idx = -1, oldest = 0;
	u64 oldest_ts = ~0ULL;

	if (READ_ONCE(force_pid) > 0 && pid != READ_ONCE(force_pid))
		return NULL;

	for (i = 0; i < FEAS_MAX_SLOTS; i++) {
		if (slots[i].used && slots[i].pid == pid)
			return &slots[i];
		if (!slots[i].used && free_idx < 0)
			free_idx = i;
		if (slots[i].used && slots[i].last_event_ns < oldest_ts) {
			oldest_ts = slots[i].last_event_ns;
			oldest = i;
		}
	}
	if (free_idx >= 0) {
		memset(&slots[free_idx], 0, sizeof(slots[free_idx]));
		slots[free_idx].used = true;
		slots[free_idx].pid = pid;
		return &slots[free_idx];
	}
	if (now - oldest_ts > (u64)READ_ONCE(hold_ms) * 1000000ULL) {
		memset(&slots[oldest], 0, sizeof(slots[oldest]));
		slots[oldest].used = true;
		slots[oldest].pid = pid;
		return &slots[oldest];
	}
	return NULL;
}

static void feas_work_fn(struct work_struct *work)
{
	unsigned long flags;
	u64 now = ktime_get_ns();
	u64 hold_ns = (u64)READ_ONCE(hold_ms) * 1000000ULL;
	int i;
	bool stale_changed = false;

	spin_lock_irqsave(&feas_lock, flags);
	for (i = 0; i < FEAS_MAX_SLOTS; i++) {
		if (!slots[i].used)
			continue;
		if (!slots[i].last_event_ns ||
		    now - slots[i].last_event_ns >= hold_ns) {
			if (slots[i].level > 0 || slots[i].jank_streak ||
			    slots[i].normal_streak) {
				slots[i].level = 0;
				slots[i].jank_streak = 0;
				slots[i].normal_streak = 0;
				stale_changed = true;
			}
			slots[i].used = false;
		}
	}
	if (stale_changed)
		feas_recompute_global_locked();
	spin_unlock_irqrestore(&feas_lock, flags);

	feas_apply_level(global_level);

	/* if boosting, keep a watchdog to release after idle hold_ms */
	if (global_level > 0)
		schedule_delayed_work(&feas_dwork, msecs_to_jiffies(hold_ms));
}

static void feas_qudeq_hook(int qudeq, unsigned int startend, int pid,
		unsigned long long identifier)
{
	unsigned long flags;
	u64 now;
	struct feas_slot *s;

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
		s = feas_get_slot_locked(pid, now);
		if (s)
			feas_process_frame_locked(s, now);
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
		int i;

		spin_lock_irqsave(&feas_lock, flags);
		if (!READ_ONCE(feas_enabled)) {
			for (i = 0; i < FEAS_MAX_SLOTS; i++) {
				slots[i].level = 0;
				slots[i].jank_streak = 0;
				slots[i].normal_streak = 0;
			}
			global_level = 0;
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
module_param_named(effective_fps, stat_effective_fps, ulong, 0444);
module_param_named(slot_count, stat_slot_count, ulong, 0444);

static int __init feas_init(void)
{
	int ret;

	memset(slots, 0, sizeof(slots));
	spin_lock_init(&feas_lock);
	INIT_DELAYED_WORK(&feas_dwork, feas_work_fn);

	policy_p4 = cpufreq_cpu_get(4);
	if (policy_p4) {
		feas_init_floors(policy_p4, floors_p4);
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
		feas_init_floors(policy_p7, floors_p7);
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
	if (!policy_p4 && !policy_p7) {
		pr_warn(FEAS_NAME ": no cpufreq policies; stats only\n");
	}

	orig_qudeq_fp = READ_ONCE(fpsgo_notify_qudeq_fp);
	orig_connect_fp = READ_ONCE(fpsgo_notify_connect_fp);
	WRITE_ONCE(fpsgo_notify_qudeq_fp, feas_qudeq_hook);
	WRITE_ONCE(fpsgo_notify_connect_fp, feas_connect_hook);

	pr_info(FEAS_NAME ": loaded (enabled=%d target_fps=%d p4=%d p7=%d floors p4=%u/%u/%u/%u/%u p7=%u/%u/%u/%u/%u)\n",
		feas_enabled, target_fps, req_p4_active, req_p7_active,
		floors_p4[1], floors_p4[2], floors_p4[3], floors_p4[4],
		floors_p4[5], floors_p7[1], floors_p7[2], floors_p7[3],
		floors_p7[4], floors_p7[5]);
	return 0;
}

static void __exit feas_exit(void)
{
	int i;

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
	for (i = 0; i < FEAS_MAX_SLOTS; i++)
		slots[i].used = false;
	pr_info(FEAS_NAME ": unloaded\n");
}

module_init(feas_init);
module_exit(feas_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("uperf-lite");
MODULE_DESCRIPTION("FEAS-like frame-aware CPU boost for xaga (v0.2)");
