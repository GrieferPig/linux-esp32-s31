/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include "agx_21b91_protocol.h"
#ifdef AGX_ABI_HOST_TEST
#include <string.h>
#else
#include <linux/string.h>
#endif
#define AGX21_MSG_INIT (0x81ULL<<48)
#define AGX21_MSG_DOORBELL (0x83ULL<<48)
static u32 read32(const u8 *p)
{
 const volatile u8 *v=p;
 return (u32)v[0]|((u32)v[1]<<8)|((u32)v[2]<<16)|((u32)v[3]<<24);
}
static u64 read64(const u8 *p)
{
 return read32(p)|((u64)read32(p+4)<<32);
}
static void write32(u8 *p,u32 v)
{
 unsigned int i;
 for (i=0;i<4;i++) p[i]=(u8)(v>>(8*i));
}
static void write64(u8 *p,u64 v)
{
 write32(p,(u32)v);write32(p+4,(u32)(v>>32));
}
static int fail(struct agx21_protocol *p,int error)
{
 p->phase=AGX21_PROTOCOL_FAILED;
 p->error=error;
 return error;
}
int agx21_protocol_open(struct agx21_protocol *p,struct agx21_memory *m,
 const struct agx21_protocol_io *io)
{
 struct agx21_protocol_io saved;
 unsigned long a=(unsigned long)p;
 const u8 *buffers[5];size_t sizes[5];unsigned int i;
 if (!p || !m || !io || !io->send || !io->now_ms || !io->sleep_ms ||
     !io->crashed || !io->release || !io->acquire || m->published ||
     m->size!=AGX21_ARENA_BYTES || !m->arena || !m->init_cpu ||
     a>(~0UL)-sizeof(*p)) return -22;
 saved=*io;
 buffers[0]=m->arena;sizes[0]=m->size;
 buffers[1]=m->init_cpu;sizes[1]=AGX21_PAGE;
 buffers[2]=m->table_cpu;sizes[2]=AGX21_PAGE;
 buffers[3]=m->boot_cpu;sizes[3]=AGX21_PAGE;
 buffers[4]=(const u8 *)m;sizes[4]=sizeof(*m);
 for (i=0;i<5;i++) {
  unsigned long b=(unsigned long)buffers[i];
  if (!b || b>(~0UL)-sizes[i] || (a<b+sizes[i] && b<a+sizeof(*p))) return -22;
 }
 if (agx21_bind_init_graph(&m->graph)) return -22;
 memset(p,0,sizeof(*p));p->memory=m;p->io=saved;
 return 0;
}
static int drain_events(struct agx21_protocol *p)
{
 struct agx21_memory *m=p->memory;
 u8 *state=agx21_memory_cpu(m,AGX21_MEM_EVENT_STATE);
 u8 *ring=agx21_memory_cpu(m,AGX21_MEM_EVENT_RING);
 u32 r=read32(state),w=read32(state+0x20),type;
 u64 bitmap[2];
 if (r>=256 || w>=256) return fail(p,-5);
 while (r!=w) {
  int ret=agx21_decode_event(ring+r*AGX21_EVENT_RECORD_SIZE,
   AGX21_EVENT_RECORD_SIZE,&type,bitmap);
  if (ret<0) return fail(p,-5);
  /* Even a matching notification is not a completion proof. */
  p->event_records++;r=(r+1)&255;
 }
 p->io.release(p->io.cookie);write32(state,r);
 return 0;
}
/* Outbound state is 0x30 bytes per native allocation. Six logging states
 * share one array; trace/statistics each have one state. Discard records only
 * after acquire, then publish consumer with release, avoiding log backpressure.
 */
static int drain_diagnostics(struct agx21_protocol *p)
{
 static const unsigned int ids[]={AGX21_MEM_LOG_STATES,
  AGX21_MEM_TRACE_STATE,AGX21_MEM_STATS_STATE};
 unsigned int i,j;
 for (i=0;i<3;i++) {
  u8 *state=agx21_memory_cpu(p->memory,ids[i]);
  for (j=0;j<(i==0?6U:1U);j++) {
   u8 *one=state+0x30*j;u32 r=read32(one),w=read32(one+0x20);
   if (r>=256 || w>=256) return fail(p,-74);
   if (r!=w) { p->io.release(p->io.cookie);write32(one,w); }
  }
 }
 return 0;
}
int agx21_protocol_drain_idle(struct agx21_protocol *p)
{
 if (!p || !p->memory || !p->io.acquire || !p->io.release)
  return -22;
 if (p->phase!=AGX21_PROTOCOL_READY &&
     p->phase!=AGX21_PROTOCOL_COMPLETE &&
     p->phase!=AGX21_PROTOCOL_VERIFIED)
  return 0; /* synchronous submit/wait owns all consumers */
 if (p->io.crashed(p->io.cookie)) return fail(p,-5);
 p->io.acquire(p->io.cookie);
 if (drain_events(p) || drain_diagnostics(p)) return p->error;
 return 0;
}
int agx21_protocol_init(struct agx21_protocol *p,u32 timeout_ms)
{
 u64 start;
 u8 *status;
 if (!p || !p->memory || !p->io.send || p->phase!=AGX21_PROTOCOL_NEW || !timeout_ms || timeout_ms>30000)
  return -22;
 status=agx21_memory_cpu(p->memory,AGX21_MEM_STARTUP);
 if (p->io.crashed(p->io.cookie) || read32(status+0x14)) return fail(p,-5);
 p->io.release(p->io.cookie);
 p->memory->published=1;p->phase=AGX21_PROTOCOL_INIT_SENT;
 start=p->io.now_ms(p->io.cookie);
 if (p->io.send(p->io.cookie,0x20,AGX21_MSG_INIT|p->memory->init_pa))
  return fail(p,-5);
 for (;;) {
  u32 ack;
  if (p->io.crashed(p->io.cookie)) return fail(p,-5);
  p->io.acquire(p->io.cookie);
  if (drain_diagnostics(p)) return p->error;
  ack=read32(status+0x14);
  if (ack==1) { p->phase=AGX21_PROTOCOL_READY;return 0; }
  if (ack) return fail(p,-74);
  if (p->io.now_ms(p->io.cookie)-start>=timeout_ms) return fail(p,-110);
  p->io.sleep_ms(p->io.cookie,1);
 }
}
int agx21_protocol_submit(struct agx21_protocol *p,u32 expected,u64 trace_token,
 u64 queue_metadata,u64 completion_primary_va,u64 completion_retire_va)
{
 struct agx21_memory *m;
 u8 *state,*ring,*command,*scratch,*queue,*queue_info,*queue_gbuf,*pointers,*event_control,*microseq;
 u32 next,w,event_offset,counter_offset;
 u64 command_va,queue_va;
 unsigned int command_id,microseq_id,event_id,scratch_id;
 if (!p || !p->memory || !p->io.send || p->phase!=AGX21_PROTOCOL_READY ||
     p->jobs>=(p->max_jobs ? p->max_jobs : 2) ||
     agx21_next_stamp(p->stamp,p->stamp,&next) || expected!=next ||
     !completion_primary_va || !completion_retire_va ||
     completion_primary_va==completion_retire_va)
  return -22;
 m=p->memory;
 command_id=p->custom_job?p->command_object:AGX21_MEM_COMMAND;
 microseq_id=p->custom_job?p->microseq_object:AGX21_MEM_MICROSEQUENCE;
 event_id=p->custom_job?p->event_object:AGX21_MEM_EVENT_CONTROL;
 scratch_id=p->custom_job?p->scratch_object:AGX21_MEM_SCRATCH;
 event_offset=p->custom_job?0:p->jobs*192;
 counter_offset=p->custom_job?0x20:0x20+p->jobs*4;
 state=agx21_memory_cpu(m,AGX21_MEM_INPUT_STATE_BASE+2);
 ring=agx21_memory_cpu(m,AGX21_MEM_INPUT_RING_BASE+2);
 command=agx21_memory_cpu(m,command_id);
 microseq=agx21_memory_cpu(m,microseq_id);
 scratch=agx21_memory_cpu(m,scratch_id);
 event_control=agx21_memory_cpu(m,event_id);
 queue=agx21_memory_cpu(m,AGX21_MEM_QUEUE_RING);
 queue_info=agx21_memory_cpu(m,AGX21_MEM_QUEUE_INFO);
 queue_gbuf=agx21_memory_cpu(m,AGX21_MEM_QUEUE_GBUF);
 pointers=agx21_memory_cpu(m,AGX21_MEM_QUEUE_POINTERS);
 command_va=agx21_memory_firmware_va(m,command_id);
 queue_va=agx21_memory_firmware_va(m,AGX21_MEM_QUEUE_INFO);
 if (p->io.crashed(p->io.cookie)) return fail(p,-5);
 p->io.acquire(p->io.cookie);w=read32(state+0x20);
 if (!state || !ring || !pointers || !command || !scratch || !queue ||
     !queue_info || !queue_gbuf || !microseq || !m->queue_header_initialized || !m->queue_context_initialized ||
     !m->event_control_initialized || !m->event_control_armed || !event_control ||
     m->objects[event_id].size<event_offset+192 ||
     read64(event_control+event_offset)!=
       agx21_memory_firmware_va(m,scratch_id)+counter_offset ||
     read64(event_control+event_offset+168)!=~0ULL ||
     read32(pointers+0x50)!=256 || read32(queue_info+0x30)!=0 ||
     /* Firmware advances ptrs[0] as it retires each command. BadApple's
      * repeated queue pushes do not require this word to remain zero. */
     read32(pointers)!=p->jobs || read32(pointers+0x40)!=p->jobs ||
     w!=p->jobs || read32(state)!=p->jobs || read32(state+4)>w ||
     read32(queue_info+0x20)!=p->jobs || read32(queue_info+0x28)!=p->jobs ||
     read32(pointers+0x30)!=p->jobs ||
     ((w+1)&255)==read32(state) || read32(command)!=3 ||
     (p->context && (p->context<AGX21_TEST_CONTEXT ||
       p->context>=AGX21_CONTEXTS ||
       !(m->graph.context_masks[p->context/32] & (1U<<(p->context%32))))) ||
     read32(command+0x10)!=(p->context ? p->context : AGX21_TEST_CONTEXT) ||
     read64(command+0x1f0)!=agx21_memory_firmware_va(m,microseq_id) ||
     (read64(command+0x1f8)!=320 && read64(command+0x1f8)!=384) ||
     read64(command+0x1f8)>m->objects[microseq_id].size ||
     (read32(microseq)&63)!=(read64(command+0x1f8)==384 ? 31U : 41U) ||
     read64(command+0x14)!=agx21_memory_firmware_va(m,event_id)+event_offset ||
     read64(command+0x278)!=completion_primary_va ||
     read64(command+0x280)!=completion_retire_va ||
     completion_primary_va!=agx21_memory_firmware_va(m,scratch_id)+0x14 ||
     completion_retire_va!=agx21_memory_firmware_va(m,scratch_id)+0x10 ||
     read64(command+0x70)==0 || read64(command+0x78)==0 ||
     read64(microseq+264)!=completion_retire_va ||
     read32(microseq+272)!=expected ||
     read32(command+0x288)!=expected ||
     /* Native 0x842c4a4 copies a qword from a2's virtual getter at +216
      * into +0x288; firmware 0x1ac44 uses its low word for tracing.
      * It is NOT the completion stamp at scratch+0x10/+0x14. */
     read64(command+0x288)!=trace_token ||
     read32(command+0x298)!=(u32)queue_metadata ||
     read32(command+0x290)!=0 ||
     read32(scratch+0x10)!=p->stamp ||
     read32(scratch+0x14)!=p->stamp) return fail(p,-5);
 memset(ring+w*AGX21_RUN_RECORD_SIZE,0,AGX21_RUN_RECORD_SIZE);
 if (agx21_patch_compute_run(ring+w*AGX21_RUN_RECORD_SIZE,
       AGX21_RUN_RECORD_SIZE,queue_va,w+1,3,1)) return fail(p,-5);
 write64(queue+w*8,command_va);
 /* Native channel enqueue (0x842a054): publish command pointer before
  * advancing the queue producer; its +256 metadata ring receives the
  * fourth argument, descriptor+256 in WorkCommandCP 0x842c9ec. */
 write64(queue_gbuf+w*8,queue_metadata);
 p->io.release(p->io.cookie);write32(pointers+0x40,w+1);
 p->io.release(p->io.cookie);write32(state+0x20,(w+1)&255);
 p->io.release(p->io.cookie);p->stamp=expected;p->jobs++;p->phase=AGX21_PROTOCOL_JOB_SENT;
 if (p->io.send(p->io.cookie,0x21,AGX21_MSG_DOORBELL|2)) return fail(p,-5);
 return 0;
}
int agx21_protocol_wait(struct agx21_protocol *p,u32 timeout_ms)
{
 u8 *scratch,*command;u64 start;
 if (!p || !p->memory || !p->io.send || p->phase!=AGX21_PROTOCOL_JOB_SENT || !timeout_ms || timeout_ms>30000)
  return -22;
 scratch=agx21_memory_cpu(p->memory,p->custom_job?p->scratch_object:AGX21_MEM_SCRATCH);
 command=agx21_memory_cpu(p->memory,p->custom_job?p->command_object:AGX21_MEM_COMMAND);
 start=p->io.now_ms(p->io.cookie);
 for (;;) {
  if (p->io.crashed(p->io.cookie)) return fail(p,-5);
  p->io.acquire(p->io.cookie);
  if (read32(command+0x2e0)) return fail(p,-5);
  if (drain_events(p) || drain_diagnostics(p)) return p->error;
  if (read32(scratch+0x10)==p->stamp && read32(scratch+0x14)==p->stamp) {
   p->phase=AGX21_PROTOCOL_COMPLETE;return 0;
  }
  if (p->io.now_ms(p->io.cookie)-start>=timeout_ms) return fail(p,-110);
  p->io.sleep_ms(p->io.cookie,1);
 }
}

int agx21_protocol_precheck_output(struct agx21_protocol *p,unsigned int object,
 u32 words,const u32 *expected)
{
 u8 *output;unsigned long a,b;u32 i;
 if (!p || !p->memory || p->phase!=AGX21_PROTOCOL_READY || !expected ||
     !words || object<AGX21_MEM_DYNAMIC_BASE || object>=AGX21_MAX_OBJECTS ||
     words>p->memory->objects[object].size/4) return -22;
 a=(unsigned long)expected;b=(unsigned long)p->memory->arena;
 if (a>(~0UL)-(size_t)words*4 ||
     (a<b+p->memory->size && b<a+(size_t)words*4)) return -22;
 output=agx21_memory_cpu(p->memory,object);
 if (!output) return -22;
 p->io.acquire(p->io.cookie);
 for (i=0;i<words;i++)
  if (read32(output+4*i)!=0xa5a5a5a5U || expected[i]==0xa5a5a5a5U)
   return -74;
 p->output_object=object;p->output_words=words;p->output_prechecked=1;
 return 0;
}

int agx21_protocol_wait_output(struct agx21_protocol *p,unsigned int object,
 u32 words,const u32 *expected,u32 timeout_ms)
{
 u8 *command,*output,*state;u64 start;u32 i,matched;
 if (!p || !p->memory || p->phase!=AGX21_PROTOCOL_JOB_SENT ||
     !expected || !words || !timeout_ms || timeout_ms>30000 ||
     object<AGX21_MEM_DYNAMIC_BASE || object>=AGX21_MAX_OBJECTS ||
     words>p->memory->objects[object].size/4 ||
     !p->output_prechecked || object!=p->output_object ||
     words!=p->output_words) return -22;
 command=agx21_memory_cpu(p->memory,p->custom_job?p->command_object:AGX21_MEM_COMMAND);
 output=agx21_memory_cpu(p->memory,object);
 state=agx21_memory_cpu(p->memory,AGX21_MEM_INPUT_STATE_BASE+2);
 if (!command || !output || !state) return -22;
 start=p->io.now_ms(p->io.cookie);
 for (;;) {
  if (p->io.crashed(p->io.cookie)) return fail(p,-5);
  p->io.acquire(p->io.cookie);
  if (read32(command+0x2e0)) return fail(p,-5);
  if (drain_events(p) || drain_diagnostics(p)) return p->error;
  matched=1;
  for (i=0;i<words;i++) if (read32(output+4*i)!=expected[i]) {matched=0;break;}
  if (matched) {
   /* Output is the proof; ring consumption adds useful diagnostic context. */
   p->phase=AGX21_PROTOCOL_COMPLETE;return 0;
  }
  if (p->io.now_ms(p->io.cookie)-start>=timeout_ms) return fail(p,-110);
  p->io.sleep_ms(p->io.cookie,1);
 }
}

int agx21_protocol_check_output(struct agx21_protocol *p,unsigned int object,
 u32 words,const u32 *expected)
{
 u8 *output;unsigned long a,b;u32 i;
 if (!p || !p->memory || p->phase!=AGX21_PROTOCOL_COMPLETE || !expected ||
     !words || object<AGX21_MEM_DYNAMIC_BASE || object>=AGX21_MAX_OBJECTS ||
     words>p->memory->objects[object].size/4) return -22;
 a=(unsigned long)expected;b=(unsigned long)p->memory->arena;
 if (a>(~0UL)-(size_t)words*4 ||
     (a<b+p->memory->size && b<a+(size_t)words*4)) return -22;
 output=agx21_memory_cpu(p->memory,object);
 if (!output) return -22;
 p->io.acquire(p->io.cookie);
 for (i=0;i<words;i++) if (read32(output+4*i)!=expected[i]) return fail(p,-74);
 p->phase=AGX21_PROTOCOL_VERIFIED;return 0;
}
int agx21_protocol_accept_completion(struct agx21_protocol *p)
{
 u8 *scratch;
 if (!p || !p->generic_mode || !p->memory ||
     p->phase!=AGX21_PROTOCOL_COMPLETE || !p->jobs ||
     p->io.crashed(p->io.cookie)) return -22;
 scratch=agx21_memory_cpu(p->memory,
  p->custom_job?p->scratch_object:AGX21_MEM_SCRATCH);
 if (!scratch) return -22;
 p->io.acquire(p->io.cookie);
 if (read32(scratch+0x10)!=p->stamp ||
     read32(scratch+0x14)!=p->stamp) return fail(p,-5);
 p->phase=AGX21_PROTOCOL_VERIFIED;
 return 0;
}

int agx21_protocol_retired(struct agx21_protocol *p)
{
 u8 *state,*queue_info,*pointers,*scratch;
 u32 n;
 if (!p || !p->memory || p->phase!=AGX21_PROTOCOL_VERIFIED ||
     !p->jobs || p->jobs>(p->max_jobs ? p->max_jobs : 2) ||
     p->stamp!=p->jobs*0x100) return -22;
 n=p->jobs;
 state=agx21_memory_cpu(p->memory,AGX21_MEM_INPUT_STATE_BASE+2);
 queue_info=agx21_memory_cpu(p->memory,AGX21_MEM_QUEUE_INFO);
 pointers=agx21_memory_cpu(p->memory,AGX21_MEM_QUEUE_POINTERS);
 scratch=agx21_memory_cpu(p->memory,
  p->custom_job?p->scratch_object:AGX21_MEM_SCRATCH);
 if (!state || !queue_info || !pointers || !scratch ||
     p->io.crashed(p->io.cookie)) return fail(p,-5);
 p->io.acquire(p->io.cookie);
 if (read32(state)!=n || read32(state+4)!=n || read32(state+0x20)!=n ||
     read32(queue_info+0x20)!=n || read32(queue_info+0x28)!=n ||
     read32(pointers)!=n || read32(pointers+0x30)!=n ||
     read32(pointers+0x40)!=n ||
     read32(scratch+0x10)!=p->stamp || read32(scratch+0x14)!=p->stamp)
  return fail(p,-5);
 return 0;
}
int agx21_protocol_rearm_next(struct agx21_protocol *p)
{
 if (!p || p->jobs>=(p->max_jobs ? p->max_jobs : 2)) return -22;
 if (agx21_protocol_retired(p)) return p->error ? p->error : -22;
 p->output_prechecked=0;p->phase=AGX21_PROTOCOL_READY;
 return 0;
}

int agx21_protocol_select_job(struct agx21_protocol *p, unsigned int command,
 unsigned int microseq, unsigned int event, unsigned int scratch)
{
 struct agx21_memory *m;
 if (!p || !p->memory || p->phase!=AGX21_PROTOCOL_READY ||
     (!p->generic_mode && p->jobs!=1 &&
      !(p->max_jobs==3 && p->jobs==2 && p->custom_job)) ||
     (!p->generic_mode && (command<AGX21_MEM_DYNAMIC_BASE ||
      microseq<AGX21_MEM_DYNAMIC_BASE || event<AGX21_MEM_DYNAMIC_BASE ||
      scratch<AGX21_MEM_DYNAMIC_BASE)) ||
     command>=AGX21_MAX_OBJECTS || microseq>=AGX21_MAX_OBJECTS ||
     event>=AGX21_MAX_OBJECTS || scratch>=AGX21_MAX_OBJECTS ||
     command==microseq || command==event || command==scratch ||
     microseq==event || microseq==scratch || event==scratch)
  return -22;
 m=p->memory;
 if (!p->generic_mode && p->custom_job &&
     (command==p->command_object || microseq==p->microseq_object ||
      event==p->event_object || scratch==p->scratch_object)) return -22;
 if (!m->published || m->objects[command].size<AGX21_PAGE ||
     m->objects[microseq].size<AGX21_PAGE ||
     m->objects[event].size<192 || m->objects[scratch].size<0x28)
  return -22;
 p->command_object=command;p->microseq_object=microseq;
 p->event_object=event;p->scratch_object=scratch;p->custom_job=1;
 return 0;
}
