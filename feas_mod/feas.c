// SPDX-License-Identifier: GPL-2.0
// uperf-lite FEAS-like kernel module (v0.3.4)
// Hooks MTK fpsgo queue-end notifications, tracks per-pid frame intervals
// with multi-pid slots and adaptive/fixed target fps, applies OPP-table
// based CPU frequency floors via freq_qos on the two big clusters (p4/p7).
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/ktime.h>
#include <linux/spinlock.h>
#include <linux/sched.h>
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
/* -1 = autonomous (legacy); 0..5 = uperf FrameController executor level */
static int force_boost = -1;
static int hold_ms = 500;
static int force_pid;
static int debug;
/* Game-specialization params (v0.3) */
static int phase_aware = 1;	/* filter GPU/display-bound late frames */
static int cpu_bound_pct = 50;	/* render >= pct of interval = CPU-bound */
static int connect_boost_ms = 1000;	/* fpsgo connect launch boost window */
static int connect_boost_level = 2;	/* 0 disables connect boost */
static int game_pid;		/* foreground game tgid, written by uperf-lite */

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
static unsigned long stat_render_us;
static unsigned long stat_wait_us;
static unsigned long stat_cpu_janks;
static unsigned long stat_gpu_janks;
static unsigned long stat_phase_frames;
static unsigned long stat_render_tid;
static unsigned long stat_render_tgid;
static unsigned long stat_connect_boosts;
static unsigned long stat_last_connect_pid;
static unsigned long stat_last_connect_api;

struct feas_slot {
	int pid;
	int tgid;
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
	u64 last_deq_ns;
};

static struct feas_slot slots[FEAS_MAX_SLOTS];

static DEFINE_SPINLOCK(feas_lock);
static DEFINE_MUTEX(feas_apply_lock);
static struct delayed_work feas_dwork;
static int global_level;
static u64 connect_until_ns;
static u32 connect_level;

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
	int effective;
	u64 now = ktime_get_ns();

	if (READ_ONCE(force_boost) >= 0) {
		effective = READ_ONCE(force_boost);
		if (effective > READ_ONCE(max_boost))
			effective = READ_ONCE(max_boost);
		if (effective < 0)
			effective = 0;
		WRITE_ONCE(stat_boost_level, (unsigned long)effective);
		return;
	}
	for (i = 0; i < FEAS_MAX_SLOTS; i++) {
		if (slots[i].used && (int)slots[i].level > max)
			max = slots[i].level;
	}
	if (max > READ_ONCE(max_boost))
		max = READ_ONCE(max_boost);
	global_level = max;
	effective = max;
	if (READ_ONCE(feas_enabled) && now < connect_until_ns &&
	    (int)connect_level > effective)
		effective = connect_level;
	if (effective > READ_ONCE(max_boost))
		effective = READ_ONCE(max_boost);
	if (effective < 0)
		effective = 0;
	WRITE_ONCE(stat_boost_level, (unsigned long)effective);
}

static void feas_process_frame_locked(struct feas_slot *s, u64 now)
{
	unsigned long target_us, jank_thr, normal_thr;
	u64 delta_ns, interval_us;
	u64 prev_frame_ns = s->last_frame_ns;
	u64 last_deq_ns = s->last_deq_ns;
	unsigned long render_us = 0, wait_us = 0;
	bool phase_valid = false;
	bool gpu_bound = false;
	unsigned int fps;
	int32_t extra = 0;
	bool level_changed = false;

	delta_ns = prev_frame_ns ? now - prev_frame_ns : 0;
	s->last_frame_ns = now;
	s->last_event_ns = now;
	WRITE_ONCE(stat_active_pid, s->pid);

	if (!prev_frame_ns || delta_ns < 1000000ULL ||
	    delta_ns > 500000000ULL)
		return;

	interval_us = delta_ns / 1000ULL;
	WRITE_ONCE(stat_interval_us, (unsigned long)interval_us);
	WRITE_ONCE(stat_frames, stat_frames + 1);
	s->frames++;

	if (last_deq_ns > prev_frame_ns && last_deq_ns <= now) {
		phase_valid = true;
		render_us = (unsigned long)((now - last_deq_ns) / 1000ULL);
		wait_us = (unsigned long)((last_deq_ns - prev_frame_ns) / 1000ULL);
		WRITE_ONCE(stat_render_us, render_us);
		WRITE_ONCE(stat_wait_us, wait_us);
		WRITE_ONCE(stat_phase_frames, stat_phase_frames + 1);
	}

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
	/* Executor mode: the daemon's FrameController is the only decision maker.
	 * Keep frame/interval telemetry above, but do not run the internal
	 * jank/connect boost state machine against the forced level.
	 */
	if (READ_ONCE(force_boost) >= 0)
		return;

	target_us = 1000000 / fps;
	if (!target_us)
		target_us = 8333;
	jank_thr = target_us * (unsigned long)READ_ONCE(jank_ratio_pct) / 100;
	normal_thr = target_us * (unsigned long)READ_ONCE(normal_ratio_pct) / 100;

	if (READ_ONCE(phase_aware) && phase_valid && interval_us > 0) {
		unsigned int pct = READ_ONCE(cpu_bound_pct);
		if (pct > 100)
			pct = 100;
		gpu_bound = render_us * 100ULL < interval_us * (u64)pct;
	}

	if (interval_us > jank_thr) {
		WRITE_ONCE(stat_janks, stat_janks + 1);
		s->janks++;
		if (gpu_bound) {
			/* GPU/display queue bound: CPU floors will not help.
			 * Decay any existing CPU boost instead of escalating.
			 */
			WRITE_ONCE(stat_gpu_janks, stat_gpu_janks + 1);
			s->jank_streak = 0;
			if (s->level > 0) {
				s->normal_streak++;
				if (s->normal_streak >=
						(u32)READ_ONCE(normal_keep)) {
					s->level--;
					s->normal_streak = 0;
					level_changed = true;
				}
			} else {
				s->normal_streak = 0;
			}
		} else {
			WRITE_ONCE(stat_cpu_janks, stat_cpu_janks + 1);
			/* severe stalls jump faster (rescue) */
			if (interval_us > target_us * 2)
				extra = 2;
			else if (interval_us > target_us * 150 / 100)
				extra = 1;
			s->jank_streak += 1 + extra;
			s->normal_streak = 0;
			if (s->jank_streak >= (u32)READ_ONCE(jank_keep) &&
			    s->level < (u32)READ_ONCE(max_boost)) {
				s->level++;
				s->jank_streak = 0;
				level_changed = true;
			}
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
		if (gpu_bound) {
			/* Mid-zone frame while CPU render is light: keep
			 * counting toward decay so GPU/display pacing jitter
			 * cannot pin a stale CPU-boost level.
			 */
			s->jank_streak = 0;
			if (s->level > 0) {
				s->normal_streak++;
				if (s->normal_streak >=
						(u32)READ_ONCE(normal_keep)) {
					s->level--;
					s->normal_streak = 0;
					level_changed = true;
				}
			} else {
				s->normal_streak = 0;
			}
		} else {
			s->jank_streak = 0;
			s->normal_streak = 0;
		}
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
	int level;
	u32 cl;
	u64 until;

	spin_lock_irqsave(&feas_lock, flags);
	for (i = 0; i < FEAS_MAX_SLOTS; i++) {
		u64 last_activity;
		if (!slots[i].used)
			continue;
		last_activity = slots[i].last_event_ns;
		if (slots[i].last_deq_ns > last_activity)
			last_activity = slots[i].last_deq_ns;
		if (!last_activity || now - last_activity >= hold_ns) {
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
	level = global_level;
	cl = connect_level;
	until = connect_until_ns;
	spin_unlock_irqrestore(&feas_lock, flags);

	if (!READ_ONCE(feas_enabled)) {
		level = 0;
	} else if (READ_ONCE(force_boost) >= 0) {
		level = READ_ONCE(force_boost);
	} else if (now < until && (int)cl > level) {
		level = cl;
	}
	if (level > READ_ONCE(max_boost))
		level = READ_ONCE(max_boost);
	if (level < 0)
		level = 0;
	WRITE_ONCE(stat_boost_level, (unsigned long)level);
	feas_apply_level(level);

	/* if boosting, keep a watchdog to release after idle hold_ms; also
	 * wake at connect-boost expiry when it is shorter.
	 */
	if (level > 0) {
		unsigned long delay_ms = READ_ONCE(hold_ms);
		if (now < until) {
			u64 rem_ms = (until - now + 999999ULL) / 1000000ULL;
			if (rem_ms < (u64)delay_ms)
				delay_ms = (unsigned long)rem_ms;
		}
		if (delay_ms < 1)
			delay_ms = 1;
		schedule_delayed_work(&feas_dwork, msecs_to_jiffies(delay_ms));
	}
}

static void feas_qudeq_hook(int qudeq, unsigned int startend, int pid,
		unsigned long long identifier)
{
	unsigned long flags;
	u64 now;
	struct feas_slot *s;
	unsigned long cur_tid = (unsigned long)current->pid;
	unsigned long cur_tgid = (unsigned long)current->tgid;

	if (orig_qudeq_fp)
		orig_qudeq_fp(qudeq, startend, pid, identifier);

	spin_lock_irqsave(&feas_lock, flags);
	if (qudeq == 0 && startend == 0) {
		WRITE_ONCE(stat_q0s0, stat_q0s0 + 1);
		now = ktime_get_ns();
		s = feas_get_slot_locked(pid, now);
		if (s)
			s->last_deq_ns = now;
	} else if (qudeq == 0 && startend == 1) {
		WRITE_ONCE(stat_q0s1, stat_q0s1 + 1);
		now = ktime_get_ns();
		s = feas_get_slot_locked(pid, now);
		if (s)
			s->last_deq_ns = now;
	} else if (qudeq == 1 && startend == 0) {
		WRITE_ONCE(stat_q1s0, stat_q1s0 + 1);
		WRITE_ONCE(stat_render_tid, cur_tid);
		WRITE_ONCE(stat_render_tgid, cur_tgid);
		now = ktime_get_ns();
		s = feas_get_slot_locked(pid, now);
		if (s) {
			s->tgid = (int)cur_tgid;
			feas_process_frame_locked(s, now);
		}
	} else {
		WRITE_ONCE(stat_q1s1, stat_q1s1 + 1);
	}
	spin_unlock_irqrestore(&feas_lock, flags);
}

static bool feas_connect_pid_locked(int pid, unsigned long cur_tgid)
{
	int gp = READ_ONCE(game_pid);
	int i;

	if (gp <= 0)
		return false;
	if (pid == gp || (int)cur_tgid == gp)
		return true;
	for (i = 0; i < FEAS_MAX_SLOTS; i++) {
		if (slots[i].used && slots[i].tgid == gp &&
		    (slots[i].pid == pid || slots[i].pid == (int)cur_tgid))
			return true;
	}
	return false;
}

static void feas_connect_hook(int pid, int connectedAPI,
		unsigned long long identifier)
{
	unsigned long flags;
	unsigned int ms = READ_ONCE(connect_boost_ms);
	u32 lvl = READ_ONCE(connect_boost_level);
	unsigned long cur_tgid = (unsigned long)current->tgid;
	u64 now;

	if (orig_connect_fp)
		orig_connect_fp(pid, connectedAPI, identifier);
	WRITE_ONCE(stat_connect_events, stat_connect_events + 1);
	WRITE_ONCE(stat_last_connect_pid,
		   (unsigned long)(pid > 0 ? pid : 0));
	WRITE_ONCE(stat_last_connect_api, (unsigned long)connectedAPI);
	if (!ms || !lvl)
		return;
	if (READ_ONCE(force_boost) >= 0)
		return;
	now = ktime_get_ns();
	spin_lock_irqsave(&feas_lock, flags);
	/* fpsgo connect notifications are global (SystemUI/other apps fire
	 * them constantly while a game runs). Only honour connect events
	 * from the foreground game tgid supplied by uperf-lite.
	 */
	if (!READ_ONCE(feas_enabled) ||
	    !feas_connect_pid_locked(pid, cur_tgid)) {
		spin_unlock_irqrestore(&feas_lock, flags);
		return;
	}
	if (lvl > 5)
		lvl = 5;
	connect_level = lvl;
	connect_until_ns = now + (u64)ms * 1000000ULL;
	WRITE_ONCE(stat_connect_boosts, stat_connect_boosts + 1);
	spin_unlock_irqrestore(&feas_lock, flags);
	schedule_delayed_work(&feas_dwork, 0);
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
				slots[i].last_deq_ns = 0;
			}
			global_level = 0;
			connect_until_ns = 0;
			connect_level = 0;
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

static int feas_force_boost_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_int(val, kp);
	int v;

	if (ret)
		return ret;
	v = READ_ONCE(force_boost);
	if (v < -1)
		WRITE_ONCE(force_boost, -1);
	else if (v > 5)
		WRITE_ONCE(force_boost, 5);
	schedule_delayed_work(&feas_dwork, 0);
	return 0;
}

static const struct kernel_param_ops feas_force_boost_ops = {
	.set = feas_force_boost_set,
	.get = param_get_int,
};

module_param_cb(enabled, &feas_enabled_ops, &feas_enabled, 0644);
module_param_cb(force_boost, &feas_force_boost_ops, &force_boost, 0644);
module_param(target_fps, int, 0644);
module_param(jank_ratio_pct, int, 0644);
module_param(normal_ratio_pct, int, 0644);
module_param(jank_keep, int, 0644);
module_param(normal_keep, int, 0644);
module_param(max_boost, int, 0644);
module_param(hold_ms, int, 0644);
module_param(force_pid, int, 0644);
module_param(debug, int, 0644);
module_param(phase_aware, int, 0644);
module_param(cpu_bound_pct, int, 0644);
module_param(connect_boost_ms, int, 0644);
module_param(connect_boost_level, int, 0644);
module_param(game_pid, int, 0644);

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
module_param_named(render_us, stat_render_us, ulong, 0444);
module_param_named(wait_us, stat_wait_us, ulong, 0444);
module_param_named(cpu_janks, stat_cpu_janks, ulong, 0444);
module_param_named(gpu_janks, stat_gpu_janks, ulong, 0444);
module_param_named(phase_frames, stat_phase_frames, ulong, 0444);
module_param_named(render_tid, stat_render_tid, ulong, 0444);
module_param_named(render_tgid, stat_render_tgid, ulong, 0444);
module_param_named(connect_boosts, stat_connect_boosts, ulong, 0444);
module_param_named(last_connect_pid, stat_last_connect_pid, ulong, 0444);
module_param_named(last_connect_api, stat_last_connect_api, ulong, 0444);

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

	pr_info(FEAS_NAME ": loaded (enabled=%d target_fps=%d phase_aware=%d cpu_bound_pct=%d connect=%dms/%d p4=%d p7=%d floors p4=%u/%u/%u/%u/%u p7=%u/%u/%u/%u/%u)\n",
		feas_enabled, target_fps, phase_aware, cpu_bound_pct,
		connect_boost_ms, connect_boost_level, req_p4_active,
		req_p7_active, floors_p4[1], floors_p4[2], floors_p4[3],
		floors_p4[4], floors_p4[5], floors_p7[1], floors_p7[2],
		floors_p7[3], floors_p7[4], floors_p7[5]);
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
MODULE_DESCRIPTION("FEAS-like frame-aware CPU boost for xaga (v0.3.4)");
