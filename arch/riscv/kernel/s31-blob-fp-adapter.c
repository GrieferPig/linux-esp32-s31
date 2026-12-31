/* SPDX-License-Identifier: GPL-2.0-only */
/* Task-owned FP protocol. Radio cache-risk fence policy is retained. */
#include <linux/panic.h>
#include <linux/export.h>
#include <linux/errno.h>
#include <linux/sched/task_stack.h>
#include <linux/interrupt.h>
#include <linux/percpu.h>
#include <linux/preempt.h>
#include <linux/sched.h>
#include <linux/sched/cputime.h>
#include <linux/kernel_stat.h>
#include <linux/slab.h>
#include <linux/task_work.h>
#include <linux/cpumask.h>
#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/mutex.h>
#include <asm/switch_to.h>
#include <asm/esp32s31_radio_view.h>
#include <asm/csr.h>
#include <asm/ptrace.h>
#include <asm/page.h>
#include <asm/thread_info.h>
#include <asm/esp32s31_blob_fp.h>
#include <asm/esp32s31_radio_task.h>
#include <asm/esp32s31_ext.h>
#include "s31-blob-fp-protocol.h"

extern void s31_fp_bank_save_rv32(struct s31_fp_bank *);
extern void s31_fp_bank_restore_rv32(const struct s31_fp_bank *);
static DEFINE_PER_CPU(struct s31_fp_cpu, s31_fp_cpu_state);
/* These void interfaces cannot reject use and let the caller keep executing
 * FP or switching tasks. Invariant failures stop the kernel before clobber.
 */
static void require_transition(int error, const char *transition)
{
    if (error)
        panic("s31 blob FP: %s rejected (%d)", transition, error);
}
static void bank_save(void *unused, struct s31_fp_bank *bank)
{ s31_fp_bank_save_rv32(bank); }
static void bank_restore(void *unused, const struct s31_fp_bank *bank)
{ s31_fp_bank_restore_rv32(bank); }
static void bank_fs(void *unused, unsigned int enabled)
{
    if (enabled) csr_set(CSR_SSTATUS, SR_FS);
    else csr_clear(CSR_SSTATUS, SR_FS);
}
static const struct s31_fp_ops fp_ops = {bank_save, bank_restore, bank_fs, NULL};

/* Only before first wake: the caller owns a dormant PF_KTHREAD task.
 * A globally mapped kzalloc object must never be replaced with a SRAM cookie.
 */
int esp32s31_blob_fp_attach(struct task_struct *task)
{
    struct s31_fp_state *state;
    if (!task || task == current || !(task->flags & PF_KTHREAD) ||
        task_thread_info(task)->s31_blob_fp || task_thread_info(task)->s31_radio_context ||
        (task_pt_regs(task)->status & SR_FS) != SR_FS_OFF)
        return -EINVAL;
    state = kzalloc(sizeof(*state), GFP_KERNEL);
    if (!state) return -ENOMEM;
    state->valid = 1; /* Initial file and fcsr are all zero. */
    task_thread_info(task)->s31_blob_fp = state;
    return 0;
}
EXPORT_SYMBOL_GPL(esp32s31_blob_fp_attach);

/* The globally mapped wrapper is the canonical admission record. Driver
 * data may live in low SRAM; only the driver, while it owns init_mm, may
 * dereference it. Switch hooks use the FP member alone. */
struct s31_radio_domain_task;
struct s31_radio_task_context {
    struct s31_fp_state fp;
    const void *owner;
    void *driver_data;
    struct s31_radio_domain_task *domain_task;
};

/* Included by the architecture FP adapter: canonical task metadata and its
 * lifetime remain in globally mapped kernel memory after FP detachment. */
#include "s31-radio-domain-core.h"
static_assert(ESP32S31_RADIO_DOMAIN_FOREIGN == S31_DOMAIN_FOREIGN);
static_assert(ESP32S31_RADIO_DOMAIN_IRQ == S31_DOMAIN_IRQ);

struct esp32s31_radio_domain {
				raw_spinlock_t lock;
				struct mutex reap_lock;
				struct list_head tasks;
				struct s31_domain_state state;
				bool persistent_fp;
				unsigned int creating;
				int *errno_slot;
};

struct s31_radio_domain_task {
				struct s31_radio_task_context context;
				struct task_exit_work exit;
				struct list_head node;
				struct task_struct *thread;
				struct esp32s31_radio_domain *domain;
				bool fp_detached, retired, checked;
				int *errno_slot;
				int errno_value;
};

/* Picolibc's relocated cell is an ABI register, banked at real task switches.
 * The loader owns its globally mapped backing until domain destruction. */
int esp32s31_radio_domain_bind_errno(struct esp32s31_radio_domain *domain, int *slot)
{
				unsigned long flags;
				int ret = 0;

				if (!domain || !slot || ((unsigned long)slot & (sizeof(*slot) - 1)) ||
								!is_linear_mapping((unsigned long)slot) || !virt_addr_valid(slot))
								return -EINVAL;
				if (in_interrupt())
					return -EWOULDBLOCK;
				raw_spin_lock_irqsave(&domain->lock, flags);
				if (raw_smp_processor_id() != 0)
					ret = -EXDEV;
				else if (domain->state.closing)
					ret = -ESHUTDOWN;
				else if (domain->errno_slot || domain->state.task_admitted || domain->creating)
								ret = -EBUSY;
				else
								WRITE_ONCE(domain->errno_slot, slot);
				raw_spin_unlock_irqrestore(&domain->lock, flags);
				return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_bind_errno);

bool esp32s31_radio_task_errno_native(const void *owner)
{
				struct s31_radio_task_context *context;
				struct s31_radio_domain_task *task;

				if (!owner || !(current->flags & PF_KTHREAD))
					return false;
				context = READ_ONCE(current_thread_info()->s31_radio_context);
				if (!context || context->owner != owner)
					return false;
				task = context->domain_task;
				return task && READ_ONCE(task->errno_slot) && !READ_ONCE(task->fp_detached);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_task_errno_native);

static struct s31_radio_domain_task *s31_radio_errno_task(struct task_struct *thread)
{
				struct s31_radio_task_context *context = task_thread_info(thread)->s31_radio_context;
				struct s31_radio_domain_task *task;

				if (!context)
					return NULL;
				task = context->domain_task;
				if (!task || !task->errno_slot || task->fp_detached)
					return NULL;
				/* These hooks run after switch_mm: no low SRAM, module callback,
 * allocation, sleeping, or caller-owned memory is touched here. */
				if (raw_smp_processor_id() != 0)
								panic("s31 radio errno: task escaped CPU0");
				return task;
}

static void s31_radio_errno_pre_switch(struct task_struct *prev)
{
				struct s31_radio_domain_task *task = s31_radio_errno_task(prev);
				if (task)
					WRITE_ONCE(task->errno_value, READ_ONCE(*task->errno_slot));
}

static void s31_radio_errno_post_switch(struct task_struct *next)
{
				struct s31_radio_domain_task *task = s31_radio_errno_task(next);
				if (task)
					WRITE_ONCE(*task->errno_slot, READ_ONCE(task->errno_value));
}

static void s31_radio_domain_exit(struct task_exit_work *work)
{
				struct s31_radio_domain_task *task = container_of(work, struct s31_radio_domain_task, exit);
				struct esp32s31_radio_domain *domain = task->domain;
				unsigned long flags;

				if (task->thread != current || !READ_ONCE(task->retired) ||
								!READ_ONCE(task->fp_detached) || READ_ONCE(task->checked) ||
								current_thread_info()->s31_radio_context != &task->context ||
								current_thread_info()->s31_blob_fp || task->context.driver_data)
								panic("s31 radio domain: task exited without complete retirement");
				WRITE_ONCE(current_thread_info()->s31_radio_context, NULL);
				raw_spin_lock_irqsave(&domain->lock, flags);
				task->checked = true;
				raw_spin_unlock_irqrestore(&domain->lock, flags);
				/* Generic exit-work publishes done AFTER this kernel callback returns.
 * No module callback, destructor or memory release runs under this lock. */
}

/* reap_lock prevents a join waiter from observing an object another reaper
 * frees. No vendor callback or task exit takes this lifecycle mutex. */
static void s31_radio_domain_reap_locked(struct esp32s31_radio_domain *domain)
{
				struct s31_radio_domain_task *task, *next;
				unsigned long flags;
				LIST_HEAD(done);

				raw_spin_lock_irqsave(&domain->lock, flags);
				list_for_each_entry_safe(task, next, &domain->tasks, node) {
								if (!completion_done(&task->exit.done))
									continue;
								if (!task->checked || !task->retired || !task->fp_detached)
												panic("s31 radio domain: completed task lacks retirement");
								list_move(&task->node, &done);
								if (s31_domain_put(&domain->state, S31_DOMAIN_TASK))
												panic("s31 radio domain: task reference underflow");
				}
				raw_spin_unlock_irqrestore(&domain->lock, flags);
				list_for_each_entry_safe(task, next, &done, node) {
								list_del(&task->node);
								put_task_struct(task->thread);
								kfree(task);
				}
}

static void s31_radio_domain_reap(struct esp32s31_radio_domain *domain)
{
				mutex_lock(&domain->reap_lock);
				s31_radio_domain_reap_locked(domain);
				mutex_unlock(&domain->reap_lock);
}

struct esp32s31_radio_domain *esp32s31_radio_domain_create(bool persistent_fp)
{
				struct esp32s31_radio_domain *domain;
				if (in_interrupt() || in_atomic() || irqs_disabled())
					return ERR_PTR(-EWOULDBLOCK);
				domain = kzalloc(sizeof(*domain), GFP_KERNEL);
				if (!domain)
					return ERR_PTR(-ENOMEM);
				raw_spin_lock_init(&domain->lock);
				mutex_init(&domain->reap_lock);
				INIT_LIST_HEAD(&domain->tasks);
				domain->persistent_fp = persistent_fp;
				return domain;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_create);

void esp32s31_radio_domain_close(struct esp32s31_radio_domain *domain)
{
				unsigned long flags;
				raw_spin_lock_irqsave(&domain->lock, flags);
				domain->state.closing = 1;
				raw_spin_unlock_irqrestore(&domain->lock, flags);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_close);

int esp32s31_radio_domain_get(struct esp32s31_radio_domain *domain, unsigned int kind)
{
				unsigned long flags;
				int ret;
				/* Task references belong to the monitored attach/reap protocol. */
				if (!domain || kind == S31_DOMAIN_TASK)
					return -EINVAL;
				raw_spin_lock_irqsave(&domain->lock, flags);
				ret = s31_domain_get(&domain->state, kind);
				raw_spin_unlock_irqrestore(&domain->lock, flags);
				return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_get);

int esp32s31_radio_domain_put(struct esp32s31_radio_domain *domain, unsigned int kind)
{
				unsigned long flags;
				int ret;
				if (!domain || kind == S31_DOMAIN_TASK)
					return -EINVAL;
				raw_spin_lock_irqsave(&domain->lock, flags);
				ret = s31_domain_put(&domain->state, kind);
				raw_spin_unlock_irqrestore(&domain->lock, flags);
				return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_put);

int esp32s31_radio_domain_destroy(struct esp32s31_radio_domain *domain)
{
				unsigned long flags;
				int ret;
				if (!domain || in_interrupt() || in_atomic() || irqs_disabled())
					return -EINVAL;
				mutex_lock(&domain->reap_lock);
				s31_radio_domain_reap_locked(domain);
				raw_spin_lock_irqsave(&domain->lock, flags);
				ret = s31_domain_destroyable(&domain->state);
				if (!ret && (!list_empty(&domain->tasks) || domain->creating))
					ret = -EBUSY;
				raw_spin_unlock_irqrestore(&domain->lock, flags);
				mutex_unlock(&domain->reap_lock);
				if (ret)
					return ret; /* A refusal preserves the domain and live owners. */

				kfree(domain);
				return 0;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_destroy);

int esp32s31_radio_domain_join_tasks(struct esp32s31_radio_domain *domain)
{
				struct s31_radio_domain_task *task;
				unsigned long flags;
				int ret = 0;
				if (!domain || in_interrupt() || in_atomic() || irqs_disabled())
					return -EINVAL;
				mutex_lock(&domain->reap_lock);
				raw_spin_lock_irqsave(&domain->lock, flags);
				if (!domain->state.closing)
					ret = -EINVAL;
				else if (domain->creating)
					ret = -EBUSY;
				raw_spin_unlock_irqrestore(&domain->lock, flags);
				if (ret)
					goto out;
				/* The caller has quiesced creators and stopped live task bodies. Also
 * join self-exited tasks no longer present in the driver's live list. */
				while (!list_empty(&domain->tasks)) {
								task = list_first_entry(&domain->tasks, struct s31_radio_domain_task, node);
								wait_for_completion(&task->exit.done);
								s31_radio_domain_reap_locked(domain);
				}
out:
				mutex_unlock(&domain->reap_lock);
				return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_join_tasks);

static int s31_radio_domain_task_attach(struct task_struct *thread,
																																							struct esp32s31_radio_domain *domain, void *data,
																																							bool own_current, int initial_errno)
{
				struct s31_radio_domain_task *task;
				unsigned long flags;
				int ret;

				if (in_interrupt() || in_atomic() || irqs_disabled())
					return -EWOULDBLOCK;
				if (!domain || !data || !thread || (!own_current && thread == current) ||
								!(thread->flags & PF_KTHREAD) || task_thread_info(thread)->s31_blob_fp ||
								task_thread_info(thread)->s31_radio_context ||
								(task_pt_regs(thread)->status & SR_FS) != SR_FS_OFF)
								return -EINVAL;
				/* The creator binds before admission. Runtime user affinity changes
 * cannot move a kthread_bind task; kernel clients retain that policy. */
				if (!cpumask_equal(thread->cpus_ptr, cpumask_of(0)))
					return -EXDEV;
				task = kzalloc(sizeof(*task), GFP_KERNEL);
				if (!task)
					return -ENOMEM;
				task->context.fp.valid = 1;
				task->context.fp.radio = 1;
				task->context.fp.native = domain->persistent_fp;
				task->context.owner = domain;
				task->context.driver_data = data;
				task->context.domain_task = task;
				task->domain = domain;
				task->thread = thread;
				task->errno_value = initial_errno;
				raw_spin_lock_irqsave(&domain->lock, flags);
				ret = own_current && !domain->errno_slot ? -EAGAIN :
								s31_domain_get(&domain->state, S31_DOMAIN_TASK);
				if (!ret) {
								domain->creating++;
								task->errno_slot = domain->errno_slot;
				}
				raw_spin_unlock_irqrestore(&domain->lock, flags);
				if (ret) {
					kfree(task);
					return ret;
				}
				s31_radio_domain_reap(domain);
				get_task_struct(thread);
				ret = task_exit_work_add(thread, &task->exit, s31_radio_domain_exit);
				if (ret) {
								put_task_struct(thread);
								raw_spin_lock_irqsave(&domain->lock, flags);
								if (s31_domain_put(&domain->state, S31_DOMAIN_TASK))
												panic("s31 radio domain: failed task lost reference");
								domain->creating--;
								raw_spin_unlock_irqrestore(&domain->lock, flags);
								kfree(task);
								return ret;
				}
				raw_spin_lock_irqsave(&domain->lock, flags);
				list_add(&task->node, &domain->tasks);
				domain->creating--;
				raw_spin_unlock_irqrestore(&domain->lock, flags);
				if (own_current) {
								/* Publish both switch-hook banks and the current errno cell as one
 * local transition. No sleeping or module callback under this guard. */
								preempt_disable();
								local_irq_save(flags);
								WRITE_ONCE(task_thread_info(thread)->s31_radio_context, &task->context);
								WRITE_ONCE(task_thread_info(thread)->s31_blob_fp, &task->context.fp);
								WRITE_ONCE(*task->errno_slot, task->errno_value);
								local_irq_restore(flags);
								preempt_enable();
				} else {
								WRITE_ONCE(task_thread_info(thread)->s31_radio_context, &task->context);
								WRITE_ONCE(task_thread_info(thread)->s31_blob_fp, &task->context.fp);
				}
				return 0;
}

int esp32s31_radio_domain_task_attach(struct task_struct *thread,
																																					struct esp32s31_radio_domain *domain, void *data)
{
				return s31_radio_domain_task_attach(thread, domain, data, false, 0);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_task_attach);

/* Bootstrap has ended on this owner's Linux stack, with no installed foreign
 * window or FP borrower. The driver retains the domain and data through exact
 * owner-side finalization, detach, retirement and generic exit completion. */
int esp32s31_radio_domain_current_attach(struct esp32s31_radio_domain *domain,
																																								void *data, int initial_errno)
{
				struct s31_fp_cpu *cpu;
				unsigned long flags;
				int ret = 0;

				if (in_interrupt() || in_atomic() || irqs_disabled())
					return -EWOULDBLOCK;
				if (!object_is_on_stack(&flags) || !domain || !domain->persistent_fp || !data ||
								(current->flags & (PF_KTHREAD | PF_NO_SETAFFINITY)) !=
												(PF_KTHREAD | PF_NO_SETAFFINITY))
						return -EINVAL;
				if (raw_smp_processor_id() != 0 ||
								!cpumask_equal(current->cpus_ptr, cpumask_of(0)) ||
								!current->mm || current->mm != current->active_mm ||
								!esp32s31_current_uses_init_mm())
						return -EXDEV;
				preempt_disable();
				local_irq_save(flags);
				cpu = this_cpu_ptr(&s31_fp_cpu_state);
				if (cpu->owner || cpu->borrower || cpu->kernel_borrow || cpu->foreign_active)
								ret = -EBUSY;
				local_irq_restore(flags);
				preempt_enable();
				if (ret)
					return ret;
				/* This task has no bank yet. Synchronous allocation/exit registration
 * may sleep, but a balanced switch/IRQ/kernel borrow cannot create one.
 * The common path rejects any prior admission and a missing errno cell. */
				return s31_radio_domain_task_attach(current, domain, data, true, initial_errno);
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_current_attach);

static void s31_radio_domain_fp_detached(struct s31_radio_task_context *context)
{
				struct s31_radio_domain_task *task = context->domain_task;
				if (!task || task->thread != current || task->fp_detached)
								panic("s31 radio domain: invalid FP detachment");
				WRITE_ONCE(task->fp_detached, true);
}

int esp32s31_radio_domain_task_retire(struct esp32s31_radio_domain *domain)
{
				struct s31_radio_task_context *context;
				struct s31_radio_domain_task *task;
				unsigned long flags;
				int ret = 0;
				if (in_interrupt() || in_atomic() || irqs_disabled())
					return -EWOULDBLOCK;
				preempt_disable();
				local_irq_save(flags);
				context = current_thread_info()->s31_radio_context;
				task = context ? context->domain_task : NULL;
				if (!task || task->domain != domain || task->thread != current || task->retired)
								ret = -EINVAL;
				else if (!task->fp_detached || current_thread_info()->s31_blob_fp || context->driver_data)
								ret = -EBUSY;
				if (!ret) {
								WRITE_ONCE(task->retired, true);
								raw_spin_lock(&domain->lock);
								raw_spin_unlock(&domain->lock);
				}
				local_irq_restore(flags);
				preempt_enable();
				return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_domain_task_retire);

int esp32s31_radio_task_attach(struct task_struct *task, const void *owner, void *data,
                               bool persistent_fp)
{
    struct s31_radio_task_context *context;

    if (!owner || !data || !task || task == current || !(task->flags & PF_KTHREAD) ||
        task_thread_info(task)->s31_blob_fp || task_thread_info(task)->s31_radio_context ||
        (task_pt_regs(task)->status & SR_FS) != SR_FS_OFF)
        return -EINVAL;
    context = kzalloc(sizeof(*context), GFP_KERNEL);
    if (!context) return -ENOMEM;
    context->fp.valid = 1;
    context->fp.radio = 1;
    context->fp.native = persistent_fp;
    context->owner = owner;
    context->driver_data = data;
    WRITE_ONCE(task_thread_info(task)->s31_radio_context, context);
    WRITE_ONCE(task_thread_info(task)->s31_blob_fp, &context->fp);
    return 0;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_task_attach);

void *esp32s31_radio_task_current_data(const void *owner)
{
    struct s31_radio_task_context *context;

    if (!owner || !(current->flags & PF_KTHREAD)) return NULL;
    context = READ_ONCE(current_thread_info()->s31_radio_context);
    if (!context) return NULL;
    return context->owner == owner ? context->driver_data : NULL;
}
EXPORT_SYMBOL_GPL(esp32s31_radio_task_current_data);

/* Only the owning current task may detach, before returning from threadfn.
 * External detach after join is not supported: the task may already be freed.
 * A refusal leaves state intact; callers must abort cleanup, never ignore it.
 */
int esp32s31_blob_fp_detach(struct task_struct *task)
{
    struct s31_fp_state *state;
    struct s31_fp_cpu *cpu;
    struct s31_radio_task_context *context;
    unsigned long flags;
    int error = 0;
    if (task != current || in_interrupt())
        return -EINVAL;
    preempt_disable();
    local_irq_save(flags);
    state = current_thread_info()->s31_blob_fp;
    context = current_thread_info()->s31_radio_context;
    cpu = this_cpu_ptr(&s31_fp_cpu_state);
    if ((context && &context->fp != state) || (state && state->radio && !context))
        error = -EINVAL;
    if (!error && state && state->native)
        error = s31_fp_finish(cpu, state, &fp_ops);
    if (!error && state && (state->process || state->active || cpu->owner ||
                  cpu->borrower || cpu->kernel_borrow ||
                  cpu->foreign_active))
        error = -EBUSY;
    if (!error) {
        current_thread_info()->s31_blob_fp = NULL;
        if (context) {

            WRITE_ONCE(context->driver_data, NULL);
            if (context->domain_task)
                s31_radio_domain_fp_detached(context);
            else
                WRITE_ONCE(current_thread_info()->s31_radio_context, NULL);
        }
    }
    local_irq_restore(flags);
    preempt_enable();
    if (!error) {
        if (context) {
            if (!context->domain_task) kfree(context);
        }
        else
            kfree(state);
    }
    return error;
}
EXPORT_SYMBOL_GPL(esp32s31_blob_fp_detach);

/* Logical payload ownership survives a hardware checkpoint at pre_switch.
 * No low SRAM cookie, driver object or borrowed task stack is followed. The
 * scheduler owns the task/context lifetime. Otherwise query only current;
 * pinning a foreign task_struct alone cannot prevent owner-side detachment. */
bool esp32s31_blob_fp_radio_payload_active(struct task_struct *task)
{
    struct s31_fp_state *state = READ_ONCE(task_thread_info(task)->s31_blob_fp);
    return state && state->radio && state->native && state->active && state->payload;
}
EXPORT_SYMBOL_GPL(esp32s31_blob_fp_radio_payload_active);

void esp32s31_blob_fp_pre_switch(struct task_struct *prev)
{
    /* switch_mm has ALREADY happened. Only task/thread_info and global state
     * can be touched. No kthread_data(), stack/cookie/driver task dereference. */
    s31_radio_errno_pre_switch(prev);
    if ((prev->flags & PF_KTHREAD) && task_thread_info(prev)->s31_blob_fp &&
        (task_pt_regs(prev)->status & SR_FS) != SR_FS_OFF)
        panic("s31 blob FP: attached kthread acquired a user FP bank");
    require_transition(s31_fp_pre_switch(this_cpu_ptr(&s31_fp_cpu_state),
                                   task_thread_info(prev)->s31_blob_fp, &fp_ops), "pre-switch");
}
void esp32s31_blob_fp_post_switch(struct task_struct *next)
{
    /* current/tp is still prev; use explicit next. Do this after every generic
     * FPU/vector/ESP clobber and before __switch_to installs the next integer SP.
     */
    require_transition(s31_fp_post_switch(this_cpu_ptr(&s31_fp_cpu_state),
                                    task_thread_info(next)->s31_blob_fp, &fp_ops), "post-switch");
    s31_radio_errno_post_switch(next);
}
void esp32s31_blob_fp_enter(void)
{
    unsigned long flags;
    preempt_disable(); local_irq_save(flags);
    require_transition(s31_fp_enter(this_cpu_ptr(&s31_fp_cpu_state),
                              current_thread_info()->s31_blob_fp, &fp_ops), "enter");
    local_irq_restore(flags); preempt_enable();
}
EXPORT_SYMBOL_GPL(esp32s31_blob_fp_enter);
void esp32s31_blob_fp_pause(void)
{
    unsigned long flags;
    preempt_disable(); local_irq_save(flags);
    require_transition(s31_fp_pause(this_cpu_ptr(&s31_fp_cpu_state),
                              current_thread_info()->s31_blob_fp, &fp_ops), "pause");
    local_irq_restore(flags); preempt_enable();
}
EXPORT_SYMBOL_GPL(esp32s31_blob_fp_pause);
void esp32s31_blob_fp_kernel_begin(void)
{
    unsigned long flags;
    /* Called AFTER generic kernel_fpu_begin's preempt_disable, BEFORE its
     * generic fstate_save. Phase 1 requires process context and cache on.
     * Invalid context/ownership is rejected before generic FP clobber.
     */
    if (in_interrupt())
        panic("s31 blob FP: generic kernel FPU in interrupt context");
    local_irq_save(flags);
    if ((current->flags & PF_KTHREAD) && current_thread_info()->s31_blob_fp &&
        (task_pt_regs(current)->status & SR_FS) != SR_FS_OFF)
        panic("s31 blob FP: kernel borrow found a user FP bank");
    require_transition(s31_fp_kernel_begin(this_cpu_ptr(&s31_fp_cpu_state), &fp_ops), "kernel-begin");
    local_irq_restore(flags);
}
void esp32s31_blob_fp_kernel_end_check(void)
{
    unsigned long flags;
    /* Reject an unmatched/foreign/nested end BEFORE generic restore. */
    if (in_interrupt())
        panic("s31 blob FP: generic kernel FPU end in interrupt context");
    local_irq_save(flags);
    require_transition(s31_fp_kernel_end_check(this_cpu_ptr(&s31_fp_cpu_state)),
                       "kernel-end-admission");
    local_irq_restore(flags);
}
void esp32s31_blob_fp_kernel_end(void)
{
    unsigned long flags;
    /* AFTER generic kernel_fpu_end's fstate_restore, BEFORE preempt_enable. */
    local_irq_save(flags);
    require_transition(s31_fp_kernel_end(this_cpu_ptr(&s31_fp_cpu_state), &fp_ops), "kernel-end");
    local_irq_restore(flags);
}

/* These admission transitions are cache-on bridge operations. They must not
 * be called inside a cache-disabled closed payload span. A retained outer
 * foreign preemption fence/migration pin owns the whole installed window.
 */
void esp32s31_blob_fp_foreign_enter(void)
{
    unsigned long flags;
    /* A retained outer foreign preemption fence/migration pin owns the whole
     * installed window. On kernels with preemption counting the fence is a
     * real preempt_disable; on voluntary kernels preempt_disable() is a
     * barrier and preempt_count() is always zero in process context, so the
     * enforceable contract there is the migration pin (which owns the
     * per-CPU installation) plus never-in-IRQ. Preemption safety itself for
     * BT windows comes from the per-CPU FP owner/switch-hook protocol, not
     * from this count. */
#ifdef CONFIG_PREEMPT_COUNT
    if (!preempt_count() || in_interrupt())
        panic("s31 blob FP: foreign enter outside its process fence");
#else
    if (in_interrupt() || !current->migration_disabled)
        panic("s31 blob FP: foreign enter outside its process fence");
#endif
    preempt_disable(); local_irq_save(flags);
    require_transition(s31_fp_foreign_enter(this_cpu_ptr(&s31_fp_cpu_state)),
                       "foreign-enter");
    local_irq_restore(flags); preempt_enable();
}
EXPORT_SYMBOL_GPL(esp32s31_blob_fp_foreign_enter);
void esp32s31_blob_fp_foreign_leave(void)
{
    unsigned long flags;
    /* Same config-aware contract as foreign_enter (see above). */
#ifdef CONFIG_PREEMPT_COUNT
    if (!preempt_count() || in_interrupt())
        panic("s31 blob FP: foreign leave outside its process fence");
#else
    if (in_interrupt() || !current->migration_disabled)
        panic("s31 blob FP: foreign leave outside its process fence");
#endif
    preempt_disable(); local_irq_save(flags);
    require_transition(s31_fp_foreign_leave(this_cpu_ptr(&s31_fp_cpu_state)),
                       "foreign-leave");
    local_irq_restore(flags); preempt_enable();
}
EXPORT_SYMBOL_GPL(esp32s31_blob_fp_foreign_leave);

/* Per-syscall process ownership. This admits FP ownership only, not low
 * radio mappings or opaque entry. Caller must end on the same Linux stack
 * before returning to userspace. No init_mm borrowing or user-frame zeroing. */
struct s31_process_fp {
    struct s31_fp_state state;
    struct task_exit_work exit;
    unsigned long user_fs;
    bool retired;
};

static void s31_process_fp_exit(struct task_exit_work *work)
{
    struct s31_process_fp *process = container_of(work, struct s31_process_fp, exit);

    if (!READ_ONCE(process->retired))
        panic("s31 blob FP: process exited before user-bank retirement");
}

bool esp32s31_blob_fp_user_active(struct task_struct *task)
{
    struct s31_fp_state *state = READ_ONCE(task_thread_info(task)->s31_blob_fp);

    return state && READ_ONCE(state->process) && READ_ONCE(state->active);
}

void esp32s31_blob_fp_user_return_check(void)
{
    struct s31_fp_state *state = READ_ONCE(current_thread_info()->s31_blob_fp);

    if (state && READ_ONCE(state->process))
        panic("s31 blob FP: process returned before user-bank retirement");
}

int esp32s31_blob_fp_process_begin(void)
{
    struct s31_process_fp *process;
    struct s31_fp_cpu *cpu;
    struct pt_regs *regs = task_pt_regs(current);
    unsigned long flags;
    int ret = 0;

    if ((current->flags & PF_KTHREAD) || !current->mm || in_interrupt() ||
        in_atomic() || irqs_disabled())
        return -EWOULDBLOCK;
    if (raw_smp_processor_id() != 0 ||
        !cpumask_equal(&current->cpus_mask, cpumask_of(0)))
        return -EXDEV;
    if (READ_ONCE(current_thread_info()->s31_blob_fp))
        return -EBUSY;
    process = kzalloc(sizeof(*process), GFP_KERNEL);
    if (!process)
        return -ENOMEM;
    ret = task_exit_work_add(current, &process->exit, s31_process_fp_exit);
    if (ret) { kfree(process); return ret; }
    /* A migrate pin survives active scheduling and paused bridge sleeps.
     * No process-affinity restoration or low mapping is hidden in this API. */
    migrate_disable();
    preempt_disable(); local_irq_save(flags);
    cpu = this_cpu_ptr(&s31_fp_cpu_state);
    if (cpu->owner || cpu->borrower || cpu->kernel_borrow || cpu->foreign_active)
        ret = -EBUSY;
    if (!ret) {
        process->user_fs = regs->status & SR_FS;
        fstate_save(current, regs); /* Dirty user file -> its native bank. */
        process->state.valid = 1; /* Blob starts with zero file/fcsr. */
        process->state.process = 1;
        WRITE_ONCE(current_thread_info()->s31_blob_fp, &process->state);
    } else {
        WRITE_ONCE(process->retired, true);
    }
    local_irq_restore(flags); preempt_enable();
    if (ret) {
        if (task_exit_work_finish_current(&process->exit))
            panic("s31 blob FP: refused process monitor did not finish");
        migrate_enable();
        kfree(process);
    }
    return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_blob_fp_process_begin);

int esp32s31_blob_fp_process_end(void)
{
    struct s31_fp_state *state;
    struct s31_process_fp *process;
    struct s31_fp_cpu *cpu;
    struct pt_regs *regs = task_pt_regs(current);
    unsigned long flags;
    int ret = 0;

    if ((current->flags & PF_KTHREAD) || in_interrupt() || in_atomic() || irqs_disabled())
        return -EWOULDBLOCK;
    preempt_disable(); local_irq_save(flags);
    state = current_thread_info()->s31_blob_fp;
    cpu = this_cpu_ptr(&s31_fp_cpu_state);
    if (!state || !state->process)
        ret = -EINVAL;
    else if (esp32s31_radio_mm_active(current) || state->active || cpu->owner || cpu->borrower ||
             cpu->kernel_borrow || cpu->foreign_active)
        ret = -EBUSY;
    if (ret) { local_irq_restore(flags); preempt_enable(); return ret; }
    process = container_of(state, struct s31_process_fp, state);
    fstate_restore(current, regs); /* Native user bank, never the blob bank. */
    regs->status = (regs->status & ~SR_FS) | process->user_fs;
    WRITE_ONCE(current_thread_info()->s31_blob_fp, NULL);
    WRITE_ONCE(process->retired, true);
    local_irq_restore(flags); preempt_enable();
    if (task_exit_work_finish_current(&process->exit))
        panic("s31 blob FP: retired process monitor did not finish");
    migrate_enable();
    kfree(process);
    return 0;
}
EXPORT_SYMBOL_GPL(esp32s31_blob_fp_process_end);
