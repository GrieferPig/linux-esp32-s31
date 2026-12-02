/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include "agx_21b91_queue.h"
#include "agx_21b91_memory.h"
#ifdef AGX_ABI_HOST_TEST
#include <string.h>
#else
#include <linux/string.h>
#endif
static void le32(u8 *p,u32 v)
{
 unsigned int i;for(i=0;i<4;i++)p[i]=(u8)(v>>(8*i));
}
static void le64(u8 *p,u64 v)
{
 le32(p,(u32)v);le32(p+4,(u32)(v>>32));
}
static int queue_header_for_ids(struct agx21_memory *m,
 const unsigned int ids[5])
{
 static const u32 minimum[]={0x24c0,0x54,256*8,0x18,0x28};
 unsigned int i,j;u8 *q,*ptr,*list;
 if(!m||m->published||!m->arena||m->size!=AGX21_ARENA_BYTES)return -1;
 for(i=0;i<5;i++){
  const struct agx21_memory_object *o;
  if(ids[i]>=AGX21_MAX_OBJECTS)return -1;
  o=&m->objects[ids[i]];
  if(o->size<minimum[i]||o->offset>m->size-minimum[i]||
     o->size>m->size-o->offset||
     !agx21_memory_firmware_va(m,ids[i]))return -1;
  for(j=0;j<i;j++){
   const struct agx21_memory_object *other=&m->objects[ids[j]];
   if(o->offset<other->offset+other->size&&other->offset<o->offset+o->size)return -1;
  }
 }
 q=agx21_memory_cpu(m,ids[0]);
 ptr=agx21_memory_cpu(m,ids[1]);
 list=agx21_memory_cpu(m,ids[3]);
 memset(q,0,0x24c0);memset(ptr,0,0x54);memset(list,0,0x18);
 /* 21B91 native base queue constructor 0x8428730. */
 le64(q,agx21_memory_firmware_va(m,ids[1]));
 le64(q+8,agx21_memory_firmware_va(m,ids[2]));
 le64(q+0x10,agx21_memory_firmware_va(m,ids[3]));
 le64(q+0x18,agx21_memory_firmware_va(m,ids[0])+0xb0);
 le64(q+0xa8,agx21_memory_firmware_va(m,ids[4]));
 le32(q+0x2c,0xffffffff);le32(q+0x30,4);
 le32(q+0x4c,0xffffffff);le32(q+0x54,0xffffffff);
 le32(q+0x50,0);le32(ptr+0x50,256);
 le64(list+8,agx21_memory_firmware_va(m,ids[3]));
 return 0;
}
int agx21_queue_initialize(struct agx21_memory *m)
{
 static const unsigned int ids[]={AGX21_MEM_QUEUE_INFO,AGX21_MEM_QUEUE_POINTERS,
  AGX21_MEM_QUEUE_RING,AGX21_MEM_JOB_LIST,AGX21_MEM_QUEUE_CONTEXT};
 if(!m||m->queue_header_initialized||queue_header_for_ids(m,ids))return -1;
 m->queue_header_initialized=1;
 return 0;
}
int agx21_queue_initialize_render_staging(struct agx21_memory *m,
 const struct agx21_render_staging *ids)
{
 unsigned int ch,k,j;
 if(!m||!ids||!m->render_staging_reserved||m->published||
    m->render_queue_headers_initialized)return -1;
 if(memcmp(ids,&m->render_ids,sizeof(*ids)))return -1;
 /* Validate both transactions before any writes. The reservation function
  * provides 10 disjoint, one-page queue objects plus two command pages. */
 for(ch=0;ch<2;ch++)for(k=0;k<5;k++){
  const struct agx21_memory_object *o;
  if(ids->queue[ch][k]<AGX21_MEM_DYNAMIC_BASE||
     ids->queue[ch][k]>=m->dynamic_next)return -1;
  o=&m->objects[ids->queue[ch][k]];
  if(!o->size||o->reserved!=AGX21_PAGE)return -1;
  for(j=0;j<ch*5+k;j++){
   unsigned int other=ids->queue[j/5][j%5];
   if(ids->queue[ch][k]==other)return -1;
  }
 }
 /* queue_header_for_ids validates the native field-size minima. The first
  * write cannot partially commit if the second set is malformed. */
 for(ch=0;ch<2;ch++){
  static const u32 min[]={0x24c0,0x54,256*8,0x18,0x28};
  for(k=0;k<5;k++)if(m->objects[ids->queue[ch][k]].size<min[k])return -1;
 }
 for(ch=0;ch<2;ch++)if(queue_header_for_ids(m,ids->queue[ch]))return -1;
 m->render_queue_headers_initialized=1;
 return 0;
}
int agx21_queue_stage_render_policy_candidate(struct agx21_memory *m)
{
 static const u32 units[2]={1,0};
 unsigned int ch;
 if(!m||m->published||!m->render_queue_headers_initialized||
    m->render_policy_candidate_ready)return -1;
 for(ch=0;ch<2;ch++){
  u8 *q=agx21_memory_cpu(m,m->render_ids.queue[ch][0]);
  u8 *c=agx21_memory_cpu(m,m->render_ids.queue[ch][4]);
  if(!q||!c||m->objects[m->render_ids.queue[ch][0]].size<0x58||
     m->objects[m->render_ids.queue[ch][4]].size<0x28||
     q[0x30]!=4||q[0x31]||q[0x32]||q[0x33])return -1;
 }
 for(ch=0;ch<2;ch++){
  u8 *q=agx21_memory_cpu(m,m->render_ids.queue[ch][0]);
  u8 *c=agx21_memory_cpu(m,m->render_ids.queue[ch][4]);
  memset(c,0,0x28);c[0]=0xff;c[1]=0xff;c[5]=1;
  c[34]=0xff;c[39]=0; /* explicit unverified client policy */
  le64(q+0x38,~0xffffULL);
  le32(q+0x44,0);le32(q+0x48,1);
  le32(q+0x30,0);le32(q+0x34,0);
  le32(q+0x40,units[ch]);
 }
 m->render_policy_candidate_ready=1;
 return 0;
}

int agx21_queue_set_test_priority_zero(struct agx21_memory *m,u32 flags)
{
 u8 *q;
 if(!m||m->published||!m->queue_header_initialized||
    m->objects[AGX21_MEM_QUEUE_INFO].size<0x58||flags)
  return -1;
 q=agx21_memory_cpu(m,AGX21_MEM_QUEUE_INFO);
 if(!q||q[0x30]!=4||q[0x31]||q[0x32]||q[0x33])return -1;
 /* 0x845541c priority-0 case: x9=-0x10000, w10=0, w11=1,
  * w8=1; w3 (the caller's flags) is explicit and zero here. */
 le64(q+0x38,~0xffffULL);
 le32(q+0x44,flags);
 le32(q+0x48,1);
 le32(q+0x30,0);
 le32(q+0x34,0);
 le32(q+0x40,1);
 return 0;
}

/* Native parent queue start, 0x842f8e0..0x842f918. The final byte comes
 * from its client policy object and remains an explicit caller input. */
int agx21_queue_context_initialize(struct agx21_memory *m,u8 native_policy)
{
 u8 *c;
 if(!m||m->published||!m->queue_header_initialized||m->queue_context_initialized||
    m->objects[AGX21_MEM_QUEUE_CONTEXT].size<0x28)return -1;
 c=agx21_memory_cpu(m,AGX21_MEM_QUEUE_CONTEXT);if(!c)return -1;
 memset(c,0,0x28);c[0]=0xff;c[1]=0xff;c[5]=1;c[34]=0xff;c[39]=native_policy;
 m->queue_context_initialized=1;return 0;
}

int agx21_event_control_initialize(struct agx21_memory *m)
{
 u8 *control,*scratch;
 const struct agx21_memory_object *ec,*sc;
 u64 counter_va;
 if(!m||m->published||m->event_control_initialized||!m->arena||
    m->size!=AGX21_ARENA_BYTES)return -1;
 ec=&m->objects[AGX21_MEM_EVENT_CONTROL];
 sc=&m->objects[AGX21_MEM_SCRATCH];
 if(ec->size<192||sc->size<0x24||ec->offset>m->size-ec->size||
    sc->offset>m->size-sc->size||
    (ec->offset<sc->offset+sc->size&&sc->offset<ec->offset+ec->size))return -1;
 counter_va=agx21_memory_firmware_va(m,AGX21_MEM_SCRATCH)+0x20;
 if(!counter_va)return -1;
 control=agx21_memory_cpu(m,AGX21_MEM_EVENT_CONTROL);
 scratch=agx21_memory_cpu(m,AGX21_MEM_SCRATCH);
 if(!control||!scratch)return -1;
 /* Native AGXCommandBuffer allocates 36 x 192-byte controls and writes
  * each control's first qword to the matching separate counter VA.
  * A single serialized compute test needs the first slot only.
  */
 memset(control,0,192);memset(scratch+0x20,0,4);
 le64(control,counter_va);
 m->event_control_initialized=1;
 return 0;
}

int agx21_event_control_arm(struct agx21_memory *m,u32 sequence,u32 budget)
{
 u8 *control,*scratch;
 u64 counter_va;
 if(!m||m->published||!m->event_control_initialized||m->event_control_armed||
    !budget)return -1;
 control=agx21_memory_cpu(m,AGX21_MEM_EVENT_CONTROL);
 scratch=agx21_memory_cpu(m,AGX21_MEM_SCRATCH);
 counter_va=agx21_memory_firmware_va(m,AGX21_MEM_SCRATCH)+0x20;
 if(!control||!scratch||!counter_va)return -1;
 /* Native 0x842d814 writes the counter VA again after clearing. Its
  * event budget comes from the configured client limit, not from the
  * firmware descriptor or a shared-data guess. */
 memset(control,0,192);memset(scratch+0x20,0,4);
 le64(control,counter_va);le32(control+8,sequence);
 le32(control+16,budget);le64(control+168,~0ULL);
 m->event_control_armed=1;return 0;
}
