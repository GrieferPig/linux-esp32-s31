/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include "agx_21b91_memory.h"
#include "agx_21b91_queue.h"
#ifdef AGX_ABI_HOST_TEST
#include <string.h>
#else
#include <linux/string.h>
#endif

static void write_le(u8 *p, u64 value, unsigned int size)
{
 unsigned int i;
 for (i=0;i<size;i++) p[i]=(u8)(value>>(8*i));
}
static u64 read_le(const u8 *p, unsigned int size)
{
 u64 value=0;
 unsigned int i;
 for (i=0;i<size;i++) value|=(u64)p[i]<<(8*i);
 return value;
}
static int physical_ok(u64 pa, u64 size)
{
 /* The native G11 GPU walker masks GPU PAs to 40 bits. Its initial physical
  * InitData mapping is wider, but using the stricter bound avoids truncation.
  */
 return pa && !(pa&(AGX21_PAGE-1)) && size && pa<(1ULL<<40) &&
        size <= (1ULL<<40)-pa;
}
static int allocate_at(struct agx21_memory *m, unsigned int id, u32 bytes)
{
 u32 start, reserved;
 if (!m || m->size!=AGX21_ARENA_BYTES || m->published || id>=AGX21_MAX_OBJECTS || !bytes ||
     bytes>m->size || m->objects[id].size || m->used>m->size) return -1;
 start=(m->used+AGX21_PAGE-1)&~(AGX21_PAGE-1);
 reserved=(bytes+AGX21_PAGE-1)&~(AGX21_PAGE-1);
 if (start>m->size || reserved>m->size-start) return -1;
 m->objects[id].offset=start;
 m->objects[id].size=bytes;
 m->objects[id].reserved=reserved;
 m->used=start+reserved;
 return 0;
}
u8 *agx21_memory_cpu(struct agx21_memory *m, unsigned int id)
{
 if (!m || !m->arena || id>=AGX21_MAX_OBJECTS || !m->objects[id].size) return NULL;
 return m->arena+m->objects[id].offset;
}
u64 agx21_memory_firmware_va(const struct agx21_memory *m, unsigned int id)
{
 if (!m || id>=AGX21_MAX_OBJECTS || !m->objects[id].size) return 0;
 return m->firmware_va+m->objects[id].offset;
}
u64 agx21_memory_physical(const struct agx21_memory *m, unsigned int id)
{
 if (!m || id>=AGX21_MAX_OBJECTS || !m->objects[id].size) return 0;
 return m->arena_pa+m->objects[id].offset;
}
int agx21_memory_allocate(struct agx21_memory *m, u32 bytes, unsigned int *id)
{
 unsigned int next;
 if (!m || !id || m->published) return -1;
 next=m->dynamic_next;
 if (next<AGX21_MEM_DYNAMIC_BASE || next>=AGX21_MAX_OBJECTS ||
     allocate_at(m,next,bytes)) return -1;
 m->dynamic_next=next+1;
 memset(m->arena+m->objects[next].offset,0,m->objects[next].reserved);
 *id=next;
 return 0;
}
int agx21_memory_reserve_render_staging(struct agx21_memory *m,
 struct agx21_render_staging *out)
{
 static const u32 sizes[6]={0x24c0,0x100,256*8,0x100,0x100,AGX21_PAGE};
 struct agx21_render_staging staged;
 unsigned int next,k,ch,field,id;
 u32 start;
 if (!m || !out || !m->arena || m->published || m->render_staging_reserved ||
     m->size!=AGX21_ARENA_BYTES || m->used>m->size ||
     m->dynamic_next<AGX21_MEM_DYNAMIC_BASE ||
     m->dynamic_next>AGX21_MAX_OBJECTS-12) return -1;
 next=m->dynamic_next;
 start=(m->used+AGX21_PAGE-1)&~(AGX21_PAGE-1);
 /* Every object consumes exactly one 16 KiB reservation. Preflight the
  * whole transaction so a short arena/object table cannot half-allocate. */
 if (start>m->size || 12U>(m->size-start)/AGX21_PAGE) return -1;
 for (k=0;k<12;k++) if (m->objects[next+k].size) return -1;
 for (ch=0;ch<2;ch++) {
  for (field=0;field<5;field++) {
   if (agx21_memory_allocate(m,sizes[field],&id)) return -1;
   staged.queue[ch][field]=id;
  }
  if (agx21_memory_allocate(m,sizes[5],&id)) return -1;
  staged.command[ch]=id;
 }
 *out=staged;
 m->render_ids=staged;
 m->render_staging_reserved=1;
 return 0;
}
int agx21_memory_reserve_render_resources(struct agx21_memory *m,
 struct agx21_render_resources *out)
{
 static const u32 bytes[10]={AGX21_PAGE,AGX21_RENDER_TILEMAP_BYTES,AGX21_RENDER_TPC_BYTES,0x820000,
  4*AGX21_PAGE,3*AGX21_PAGE,4*AGX21_PAGE,4*AGX21_PAGE,4*AGX21_PAGE,
  AGX21_PAGE};
 struct agx21_render_resources staged;
 unsigned int id,next,k,ids[10];
 u32 start;
 if(!m||!out||!m->arena||m->size!=AGX21_ARENA_BYTES||m->published||
    !m->render_staging_reserved||!m->render_queue_headers_initialized||
    m->render_resources_reserved||m->used>m->size||
    m->dynamic_next>AGX21_MAX_OBJECTS-10)return -1;
 next=m->dynamic_next;
 start=(m->used+AGX21_PAGE-1)&~(AGX21_PAGE-1);
 /* Bounded up-to-2048x2160 scene: metadata/tile/TPC, an 8 MiB parameter
  * allocation with 128 KiB headroom for physical alignment,
  * independent scene descriptor, 3 preempt pages and three 64 KiB
  * parameter-manager state buffers, and the 16 KiB firmware-side PM slot
  * table. No CP object is reused. */
 if(start>m->size||562U>(m->size-start)/AGX21_PAGE)return -1;
 for(k=0;k<10;k++)if(m->objects[next+k].size)return -1;
 for(k=0;k<10;k++){
  if(agx21_memory_allocate(m,bytes[k],&id))return -1;
  ids[k]=id;
 }
 staged=(struct agx21_render_resources){ids[0],ids[1],ids[2],ids[3],
  ids[4],ids[5],ids[6],ids[7],ids[8],ids[9]};
 *out=staged;m->render_resources=staged;m->render_resources_reserved=1;
 return 0;
}
int agx21_render_bind_pm_slots(struct agx21_memory *m)
{
 u8 *region_b, *slots;
 u64 fw_va, gpu_va;
 unsigned int id;
 if(!m || !m->render_resources_reserved || !m->render_staging_reserved ||
    m->published || m->objects[AGX21_MEM_B].size<0x2d8)return -1;
 id=m->render_resources.pm_slots;
 if(id>=AGX21_MAX_OBJECTS || m->objects[id].size!=AGX21_PAGE)return -1;
 region_b=agx21_memory_cpu(m,AGX21_MEM_B);
 slots=agx21_memory_cpu(m,id);
 fw_va=agx21_memory_firmware_va(m,id);
 gpu_va=AGX21_GPU_SHARED_VA+m->objects[id].offset;
 if(!region_b || !slots || !fw_va || (fw_va & 7) ||
    read_le(region_b+0x2c8,8) || read_le(region_b+0x2d0,8))return -1;
 /* Native 21B91 kernel 0x8460a28/0x8460a68 publishes both aliases.
  * Firmware 0x97a4..0x97a8 loads the GPU alias into SGX+0x14430;
  * InitBuffer fills the same table through the firmware alias. */
 write_le(region_b+0x2c8,gpu_va,8);
 write_le(region_b+0x2d0,fw_va,8);
 return 0;
}
static void graph_buffer(struct agx21_memory *m, struct agx21_init_buffer *b,
                         unsigned int id)
{
 b->cpu=agx21_memory_cpu(m,id);
 b->size=m->objects[id].size;
 b->firmware_va=agx21_memory_firmware_va(m,id);
}
int agx21_memory_prepare(struct agx21_memory *m, u8 *arena, u64 arena_pa,
 u8 *init_cpu, u64 init_pa, u8 *table_cpu, u64 table_pa, u8 *boot_cpu, u64 boot_pa)
{
 static const u32 bytes[AGX21_MEM_INPUT_STATE_BASE]={
  AGX21_REGION_B_SIZE,AGX21_REGION_C_SIZE,AGX21_STARTUP_SIZE,AGX21_AUX_SIZE,
  AGX21_POWER_REQUESTS_SIZE,AGX21_HWDATA_SIZE,AGX21_HWDATA_A_SIZE,
  AGX21_TA_STATS_SIZE,AGX21_3D_STATS_SIZE,AGX21_COMPUTE_STATS_SIZE,
  AGX21_FAULT_INFO_SIZE,0x88,4*AGX21_CONTEXTS,4*AGX21_CONTEXTS,
  8*AGX21_CONTEXTS,0x100,256*AGX21_MEMDESC_SIZE,0x100,
  /* Native CP control helper 0x848901c probes command+0x920/+0x928
   * and publishes pointers through +0x938. Reserve one full GPU page;
   * the older 0x300-byte allocation covered only the firmware base. */
  256*AGX21_EVENT_RECORD_SIZE,AGX21_PAGE,0x200,0x200,0x100,
  0x24c0,0x100,256*8,0x100,0x100,AGX21_PAGE,
  0x51000,0x120,0x15000,0x30,0x7000,0x30,0x4000
 };
 u8 *buffers[4]={arena,init_cpu,table_cpu,boot_cpu};
 u64 physical[4]={arena_pa,init_pa,table_pa,boot_pa};
 u32 sizes[4]={AGX21_ARENA_BYTES,AGX21_PAGE,AGX21_PAGE,AGX21_PAGE};
 struct agx21_init_graph *g;
 unsigned int i,j;
 if (!m) return -1;
 for (i=0;i<4;i++) {
  unsigned long p=(unsigned long)buffers[i], owner=(unsigned long)m;
  if (!buffers[i] || !physical_ok(physical[i],sizes[i]) ||
      p>(~0UL)-sizes[i] || owner>(~0UL)-sizeof(*m) ||
      (owner<p+sizes[i] && p<owner+sizeof(*m))) return -1;
  for (j=0;j<i;j++) {
   unsigned long other=(unsigned long)buffers[j];
   if ((p<other+sizes[j] && other<p+sizes[i]) ||
       (physical[i]<physical[j]+sizes[j] && physical[j]<physical[i]+sizes[i])) return -1;
  }
 }
 memset(m,0,sizeof(*m));
 m->arena=arena;m->arena_pa=arena_pa;m->size=AGX21_ARENA_BYTES;
 m->firmware_va=AGX21_FIRMWARE_SHARED_VA;
 m->init_cpu=init_cpu;m->init_pa=init_pa;m->table_cpu=table_cpu;
 m->table_pa=table_pa;m->boot_cpu=boot_cpu;m->boot_pa=boot_pa;
 for (i=0;i<AGX21_MEM_INPUT_STATE_BASE;i++)
  if (allocate_at(m,i,bytes[i])) return -1;
 for (i=0;i<13;i++)
  if (allocate_at(m,AGX21_MEM_INPUT_STATE_BASE+i,0x100) ||
      allocate_at(m,AGX21_MEM_INPUT_RING_BASE+i,
       256*(i==12?AGX21_CONTROL_RECORD_SIZE:AGX21_RUN_RECORD_SIZE))) return -1;
 for (i=0;i<AGX21_CONTEXTS;i++)
  if (allocate_at(m,AGX21_MEM_PC_BASE+i,AGX21_PAGE)) return -1;
 if (allocate_at(m,AGX21_MEM_SHARED_PD,AGX21_PAGE)) return -1;
 for (i=0;i<6;i++)
  if (allocate_at(m,AGX21_MEM_SHARED_PT_BASE+i,AGX21_PAGE)) return -1;
 m->dynamic_next=AGX21_MEM_DYNAMIC_BASE;
 /* All framing and bounded planning succeeded. Initialize actual owned RAM. */
 for (i=0;i<4;i++) memset(buffers[i],0,sizes[i]);
 if (agx21_write_memdesc(table_cpu,AGX21_PAGE,m->firmware_va,arena_pa,
      AGX21_ARENA_BYTES/AGX21_PAGE,1)) return -1;
 g=&m->graph;
 g->init=(struct agx21_init_buffer){init_cpu,AGX21_INIT_SIZE,0};
 graph_buffer(m,&g->region_b,AGX21_MEM_B);graph_buffer(m,&g->region_c,AGX21_MEM_C);
 graph_buffer(m,&g->startup,AGX21_MEM_STARTUP);graph_buffer(m,&g->auxiliary,AGX21_MEM_AUX);
 graph_buffer(m,&g->power,AGX21_MEM_POWER);
 graph_buffer(m,&g->hardware_a,AGX21_MEM_HWA);
 g->descriptor_table_pa=table_pa;g->descriptor_count=1;g->native_boot_buffer_pa=boot_pa;
 g->host_generations_va=agx21_memory_firmware_va(m,AGX21_MEM_HOST_GEN);
 g->catalogues_va=agx21_memory_firmware_va(m,AGX21_MEM_CATALOGUES);
 g->context_masks[AGX21_TEST_CONTEXT/32]=1U<<(AGX21_TEST_CONTEXT%32);
 g->region_b_pointers.hardware_b_va=agx21_memory_firmware_va(m,AGX21_MEM_HWB);
 g->region_b_pointers.hardware_a_va=agx21_memory_firmware_va(m,AGX21_MEM_HWA);
 g->region_b_pointers.header_10_va=agx21_memory_firmware_va(m,AGX21_MEM_HEADER10);
 /* Native allocation table at 0x8445a34..0x8445a48: host CPU+1328,
  * mapped+1344, 331776 bytes. Publication 0x8454684 binds B+0x1f8. */
 g->region_b_pointers.header_1f8_va=agx21_memory_firmware_va(m,AGX21_MEM_LOG_PAYLOAD);
 g->logging=(struct agx21_output_binding){
  agx21_memory_firmware_va(m,AGX21_MEM_LOG_STATES),
  agx21_memory_firmware_va(m,AGX21_MEM_LOG_RING)};
 g->trace=(struct agx21_output_binding){
  agx21_memory_firmware_va(m,AGX21_MEM_TRACE_STATE),
  agx21_memory_firmware_va(m,AGX21_MEM_TRACE_RING)};
 g->statistics=(struct agx21_output_binding){
  agx21_memory_firmware_va(m,AGX21_MEM_STATS_STATE),
  agx21_memory_firmware_va(m,AGX21_MEM_STATS_RING)};
 g->region_b_pointers.ta_stats_va=agx21_memory_firmware_va(m,AGX21_MEM_TA_STATS);
 g->region_b_pointers.render_stats_va=agx21_memory_firmware_va(m,AGX21_MEM_3D_STATS);
 g->region_b_pointers.compute_stats_va=agx21_memory_firmware_va(m,AGX21_MEM_CP_STATS);
 g->region_b_pointers.fault_info_va=agx21_memory_firmware_va(m,AGX21_MEM_FAULT);
 g->region_b_pointers.firmware_generations_va=agx21_memory_firmware_va(m,AGX21_MEM_FW_GEN);
 for (i=0;i<13;i++) {
  u64 state=agx21_memory_firmware_va(m,AGX21_MEM_INPUT_STATE_BASE+i);
  g->inputs[i]=(struct agx21_input_binding){state,state+4,state+0x20,
    agx21_memory_firmware_va(m,AGX21_MEM_INPUT_RING_BASE+i)};
 }
 g->event_state_va=agx21_memory_firmware_va(m,AGX21_MEM_EVENT_STATE);
 g->event_ring_va=agx21_memory_firmware_va(m,AGX21_MEM_EVENT_RING);
 g->mapping_state_va=agx21_memory_firmware_va(m,AGX21_MEM_MAP_STATE);
 g->mapping_ring_va=agx21_memory_firmware_va(m,AGX21_MEM_MAP_RING);
 /* Shared GPU window: exact native u32 root / u64 directory / u64 leaf
  * format. Each page-table allocation is 16 KiB, including unused padding.
  */
 for (i=0;i<6;i++) {
  u8 *pt=agx21_memory_cpu(m,AGX21_MEM_SHARED_PT_BASE+i);
  for (j=0;j<128;j++) write_le(pt+j*8,arena_pa+(u64)i*0x200000+j*AGX21_PAGE+1,8);
  write_le(agx21_memory_cpu(m,AGX21_MEM_SHARED_PD)+i*8,
   agx21_memory_physical(m,AGX21_MEM_SHARED_PT_BASE+i)|3,8);
 }
 for (i=0;i<AGX21_CONTEXTS;i++) {
  write_le(agx21_memory_cpu(m,AGX21_MEM_PC_BASE+i)+(AGX21_GPU_SHARED_VA>>30)*4,
   ((agx21_memory_physical(m,AGX21_MEM_SHARED_PD)>>12)<<4)|1,4);
  write_le(agx21_memory_cpu(m,AGX21_MEM_CATALOGUES)+i*8,
   agx21_memory_physical(m,AGX21_MEM_PC_BASE+i),8);
 }
 return agx21_queue_initialize(m);
}
/* Translate a page-table physical address only if it names an entire owned,
 * aligned 16 KiB allocation. Never cast a hardware-provided PA to a CPU VA.
 */
static u8 *table_from_pa(struct agx21_memory *m, u64 pa)
{
 unsigned int i;
 for (i=AGX21_MEM_PC_BASE;i<AGX21_MAX_OBJECTS;i++)
  if (m->objects[i].size==AGX21_PAGE && agx21_memory_physical(m,i)==pa)
   return agx21_memory_cpu(m,i);
 return NULL;
}
int agx21_memory_enable_context(struct agx21_memory *m, unsigned int ctx)
{
 if (!m || !m->arena || m->size!=AGX21_ARENA_BYTES || m->published ||
     ctx<AGX21_TEST_CONTEXT || ctx>=AGX21_CONTEXTS ||
     !agx21_memory_cpu(m,AGX21_MEM_PC_BASE+ctx)) return -1;
 m->graph.context_masks[ctx/32] |= 1U << (ctx%32);
 return 0;
}
int agx21_memory_map_page_ctx(struct agx21_memory *m, unsigned int ctx,
 u64 va, u64 pa, int write)
{
 u32 i0,i1,i2,need=0,start,next;
 u8 *pc,*pd=NULL,*pt=NULL;
 u64 root,entry=0,pd_pa=0,pt_pa=0;
 unsigned int id,k;
 if (!m || !m->arena || m->size!=AGX21_ARENA_BYTES || m->published ||
     ctx<AGX21_TEST_CONTEXT || ctx>=AGX21_CONTEXTS ||
     !(m->graph.context_masks[ctx/32] & (1U << (ctx%32))) ||
     (write!=0 && write!=1) || (va&(AGX21_PAGE-1)) || (pa&(AGX21_PAGE-1)) ||
     va>=AGX21_GPU_SHARED_VA || pa<m->arena_pa ||
     pa>m->arena_pa+m->size-AGX21_PAGE) return -1;
 i0=(u32)(va>>30);i1=(u32)((va>>21)&511);i2=(u32)((va>>14)&127);
 pc=agx21_memory_cpu(m,AGX21_MEM_PC_BASE+ctx);
 root=read_le(pc+i0*4,4);
 if (root&1) {
  pd_pa=(root&0xfffffff0ULL)<<8;
  pd=table_from_pa(m,pd_pa);
  if (!pd) return -1;
  entry=read_le(pd+i1*8,8);
  if (entry&1) {
   pt_pa=entry&0xfffffffc00ULL;
   pt=table_from_pa(m,pt_pa);
   if (!pt || read_le(pt+i2*8,8)) return -1;
  } else {
   if (entry) return -1;
   need=1;
  }
 } else {
  if (root) return -1;
  need=2;
 }
 /* Reserve capacity for the whole operation BEFORE touching page-table
  * links. A short pool cannot leave a partially installed root/directory.
  * Caller serializes this private, pre-publication owner.
  */
 next=m->dynamic_next;
 if (m->used>m->size || next<AGX21_MEM_DYNAMIC_BASE || next>AGX21_MAX_OBJECTS ||
     need>AGX21_MAX_OBJECTS-next) return -1;
 start=(m->used+AGX21_PAGE-1)&~(AGX21_PAGE-1);
 if (start>m->size || need>(m->size-start)/AGX21_PAGE) return -1;
 for (k=0;k<need;k++) if (m->objects[next+k].size) return -1;
 if (!pd) {
  if (agx21_memory_allocate(m,AGX21_PAGE,&id)) return -1;
  pd=agx21_memory_cpu(m,id);pd_pa=agx21_memory_physical(m,id);
 }
 if (!pt) {
  if (agx21_memory_allocate(m,AGX21_PAGE,&id)) return -1;
  pt=agx21_memory_cpu(m,id);pt_pa=agx21_memory_physical(m,id);
 }
 write_le(pt+i2*8,pa|(write?1:3),8);
 if (!entry) write_le(pd+i1*8,pt_pa|3,8);
 if (!root) write_le(pc+i0*4,((pd_pa>>12)<<4)|1,4);
 return 0;
}
int agx21_memory_map_page(struct agx21_memory *m, u64 va, u64 pa, int write)
{
 return agx21_memory_map_page_ctx(m,AGX21_TEST_CONTEXT,va,pa,write);
}
int agx21_memory_replace_owned_page_ctx(struct agx21_memory *m,
 unsigned int ctx,u64 va,u64 expected_pa,u64 replacement_pa)
{
 u8 *pc,*pd,*pt;
 u64 root,entry,pte;
 u32 i0,i1,i2;
 if (!m || !m->arena || m->size!=AGX21_ARENA_BYTES || !m->published ||
     ctx<AGX21_TEST_CONTEXT || ctx>=AGX21_CONTEXTS ||
     !(m->graph.context_masks[ctx/32] & (1U << (ctx%32))) ||
     (va&(AGX21_PAGE-1)) || va>=AGX21_GPU_SHARED_VA ||
     !physical_ok(expected_pa,AGX21_PAGE) ||
     !physical_ok(replacement_pa,AGX21_PAGE) ||
     expected_pa==replacement_pa || expected_pa<m->arena_pa ||
     replacement_pa<m->arena_pa ||
     expected_pa>m->arena_pa+m->size-AGX21_PAGE ||
     replacement_pa>m->arena_pa+m->size-AGX21_PAGE) return -1;
 i0=(u32)(va>>30);i1=(u32)((va>>21)&511);i2=(u32)((va>>14)&127);
 pc=agx21_memory_cpu(m,AGX21_MEM_PC_BASE+ctx);
 if (!pc) return -1;
 root=read_le(pc+i0*4,4);
 if (!(root&1)) return -1;
 pd=table_from_pa(m,(root&0xfffffff0ULL)<<8);
 if (!pd) return -1;
 entry=read_le(pd+i1*8,8);
 if (!(entry&1)) return -1;
 pt=table_from_pa(m,entry&0xfffffffc00ULL);
 if (!pt) return -1;
 pte=read_le(pt+i2*8,8);
 if (pte!=(expected_pa|1ULL)) return -1;
 write_le(pt+i2*8,replacement_pa|1ULL,8);
 return 0;
}
int agx21_memory_request_tlb_flush(struct agx21_memory *m,
 unsigned int ctx,u32 *old_fw_generation,u32 *new_host_generation)
{
 u8 *host,*firmware;
 u32 fw,next;
 if (!m || !m->arena || m->size!=AGX21_ARENA_BYTES || !m->published ||
     ctx<AGX21_TEST_CONTEXT || ctx>=AGX21_CONTEXTS ||
     !(m->graph.context_masks[ctx/32] & (1U << (ctx%32))) ||
     !old_fw_generation || !new_host_generation) return -1;
 host=agx21_memory_cpu(m,AGX21_MEM_HOST_GEN);
 firmware=agx21_memory_cpu(m,AGX21_MEM_FW_GEN);
 if (!host || !firmware ||
     m->objects[AGX21_MEM_HOST_GEN].size<(ctx+1)*4 ||
     m->objects[AGX21_MEM_FW_GEN].size<(ctx+1)*4) return -1;
 fw=(u32)read_le(firmware+ctx*4,4);
 next=fw+(1U<<22);
 write_le(host+ctx*4,next,4);
 *old_fw_generation=fw;*new_host_generation=next;
 return 0;
}
